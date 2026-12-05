#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 2026 半舵缩头步兵下板控制模块：2舵2全向半舵逆解 + PowerControl功控 + DM6006 Yaw + M2006拨弹门控 / Lower board controller for Half-Helm infantry
depends:
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/PowerControl@same-or-dev
- QDU-Robomaster/Referee@same-or-dev
- SCNU-Vanguard/HalfHelmHead@same-or-dev
- SCNU-Vanguard/NeckGimbal@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "GimbalMbc.hpp"
#include "HelmProtocol.hpp"
#include "Motor.hpp"
#include "PowerControl.hpp"
#include "Referee.hpp"
#include "cycle_value.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"

struct HalfHelmBaseParam
{
  // DM6006 Yaw 串级 PID 与零点
  LibXR::PID<float>::Param pid_yaw_angle = {1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 14.0f, true};
  LibXR::PID<float>::Param pid_yaw_omega = {1.0f, 0.6f, 0.01f, 0.0f, 2.0f, 5.0f, false};
  float yaw_mit_kp = 0.0f;
  float yaw_mit_kd = 0.0f;
  float yaw_torque_max = 5.0f;
  float yaw_forward_zero = 1.98917198f;
  float yaw_follow_zero = -0.417201281f;
  float yaw_shrink_zero = 0.391506672f;

  // 半舵底盘几何与零点 (m, rad)
  float chassis_radius = 0.280f;
  float helm_wheel_radius = 0.058f;
  float omni_wheel_radius = 0.065f;
  float helm_reduction_ratio = 15.7647f;
  float omni_reduction_ratio = 19.20321f;
  float helm_zero_0 = 2.3469908f;   ///< 3060 / 8192 * 2*pi
  float helm_zero_1 = 5.4890432f;   ///< 7157 / 8192 * 2*pi
  float helm_mount_0 = -0.78539816f;  ///< -pi/4
  float helm_mount_1 = 2.35619449f;   ///< 3*pi/4
  float omni_mount_0 = -2.35619449f;  ///< -3*pi/4
  float omni_mount_1 = 0.78539816f;   ///< pi/4
  float steer_flip_hyst_rad = 0.08f;
  float low_speed_deadband = 0.03f;
  float low_omega_deadband = 0.05f;
  float follow_deadband = 0.03f;
  float follow_sign = 1.0f;
  float rotor_omega_rads = 5.0f;

  // 底盘随动 & 轮速 & 舵向 PID (输出为归一化电流 [-1, 1])
  LibXR::PID<float>::Param pid_chassis_follow = {1.0f, 4.5f, 0.0f, 0.0f, 0.0f, 5.0f, true};
  LibXR::PID<float>::Param pid_drive_speed = {1.0f, 0.015f, 0.002f, 0.0f, 0.2f, 1.0f, false};
  LibXR::PID<float>::Param pid_steer_angle = {1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 15.0f, false};
  LibXR::PID<float>::Param pid_steer_omega = {1.0f, 0.12f, 0.01f, 0.0f, 0.1f, 1.0f, false};

  // 功率限制回退与超电增益
  float offline_power_limit_w = 45.0f;
  float power_buffer_target_j = 35.0f;
  float power_buffer_gain = 1.0f;
  float cap_boost_power_w = 25.0f;
  float cap_boost_min_ratio = 0.15f;

  // M2006 拨弹 (5 ms 慢环)
  LibXR::PID<float>::Param pid_trig_speed = {1.0f, 0.008f, 0.0128f, 0.0f, 4.6875f, 0.9f, false};
  LibXR::PID<float>::Param pid_trig_angle = {1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 12.0f, false};
  float trig_reduction_ratio = 36.0f;
  uint8_t bullets_per_rev = 8U;
  float fire_rate_ramp = 20.0f;
  float stop_brake_curr_norm = 0.3f;
  float stop_release_rotor_rpm = 36.0f;
  float jam_curr_norm_threshold = 0.88f;
  float jam_torque_threshold = 0.027f;
  uint32_t jam_confirm_ms = 300U;
  uint32_t jam_process_ms = 1000U;
  float jam_motion_reset_rad = 0.314159f;
  float jam_back_angle_rad = 0.261799f;
  float jam_arrive_rad = 0.5f;
  uint8_t max_jam_retries = 3U;
  float heat_per_shot = 10.0f;
  float heat_margin = 20.0f;
  bool allow_ref_offline_bench_test = false;

  // 超时参数
  uint32_t ctrl_sync_timeout_ms = 20U;
  uint32_t ref_timeout_ms = 500U;

  // Topic 名称
  const char* ctrl_sync_topic = "helm_ctrl_sync";
  const char* base_status_topic = "helm_base_status";
  const char* chassis_ref_topic = "chassis_ref";
  const char* launcher_ref_topic = "launcher_ref";
  const char* robot_game_ref_topic = "robot_game_ref";

  uint32_t task_stack_depth = 2048U;
  LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;

  GimbalMbc::Param mbc{};
};

/**
 * @brief 2026 半舵缩头步兵下板控制器（1 kHz 主环 + 5 ms 拨弹慢环）。
 */
class HalfHelmBase
{
 public:
  enum class JamState : uint8_t
  {
    NORMAL = 0U,
    SUSPECT = 1U,
    CONFIRM = 2U,
    PROCESS = 3U,
    FAULT_LATCHED = 4U,
  };

  using Param = HalfHelmBaseParam;

  HalfHelmBase(Motor& motor_drive_0, Motor& motor_drive_1, Motor& motor_drive_2,
               Motor& motor_drive_3, Motor& motor_steer_0, Motor& motor_steer_1,
               Motor& motor_yaw, Motor& motor_feeder, PowerControl& power_control,
               const Param& param = {})
      : drives_{&motor_drive_0, &motor_drive_1, &motor_drive_2, &motor_drive_3},
        steers_{&motor_steer_0, &motor_steer_1},
        motor_yaw_(motor_yaw),
        motor_feeder_(motor_feeder),
        power_control_(power_control),
        param_(param),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_follow_(param.pid_chassis_follow),
        pid_drive_{LibXR::PID<float>(param.pid_drive_speed),
                   LibXR::PID<float>(param.pid_drive_speed),
                   LibXR::PID<float>(param.pid_drive_speed),
                   LibXR::PID<float>(param.pid_drive_speed)},
        pid_steer_angle_{LibXR::PID<float>(param.pid_steer_angle),
                         LibXR::PID<float>(param.pid_steer_angle)},
        pid_steer_omega_{LibXR::PID<float>(param.pid_steer_omega),
                         LibXR::PID<float>(param.pid_steer_omega)},
        pid_trig_speed_(param.pid_trig_speed),
        pid_trig_angle_(param.pid_trig_angle),
        mbc_(param.mbc),
        mbc_yaw_valid_(param.mbc.enable_yaw && GimbalMbc::Valid(param.mbc)),
        topic_ctrl_sync_(
            LibXR::Topic::CreateTopic<HelmInfantry::HelmCtrlSync>(param.ctrl_sync_topic)),
        topic_base_status_(
            LibXR::Topic::CreateTopic<HelmInfantry::HelmBaseStatus>(param.base_status_topic))
  {
    thread_.Create(this, ThreadFunc, "half_helm_base", param_.task_stack_depth,
                   param_.thread_priority);
  }

  void OnMonitor() {}

 private:
  static constexpr float RM_MAX_LSB = 16384.0f;

  static float WrapPi(float angle)
  {
    return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
  }

  static void ThreadFunc(HalfHelmBase* self) { self->RunLoop(); }

  static uint8_t DeriveBootId()
  {
    const uint32_t us = static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds());
    const uint8_t id = static_cast<uint8_t>((us ^ (us >> 8) ^ 0xA5U) & 0xFFU);
    return (id == 0U) ? 1U : id;
  }

  static uint8_t NextEpoch(uint8_t cur)
  {
    return static_cast<uint8_t>((cur == 255U) ? 1U : (cur + 1U));
  }

  static bool ValidSync(const HelmInfantry::HelmCtrlSync& s)
  {
    return (s.proto_ver == HelmInfantry::PROTO_VERSION) && (s.head_boot_id != 0U) &&
           std::isfinite(s.vx_mps) && std::isfinite(s.vy_mps) &&
           std::isfinite(s.vw_rads) && std::isfinite(s.target_yaw_rad) &&
           std::isfinite(s.ins_yaw_rad) && std::isfinite(s.ins_yaw_gyro_rads) &&
           std::isfinite(s.feed_rate_hz) && std::isfinite(s.ins_pit_rad);
  }

  static void DriveYawDM(Motor& motor, const Motor::Feedback& fb, float torque,
                         float mit_kp, float mit_kd, LibXR::PID<float>& pid_ang,
                         LibXR::PID<float>& pid_vel)
  {
    if (fb.temp > 90.0f)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.Disable();
      return;
    }
    if (fb.state == 0U)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.Enable();
    }
    else if (fb.state != 1U)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.ClearError();
    }
    else
    {
      Motor::MotorCmd cmd{};
      cmd.mode = Motor::ControlMode::MODE_MIT;
      cmd.kp = mit_kp;
      cmd.kd = mit_kd;
      cmd.torque = torque;
      motor.Control(cmd);
    }
  }

  void ResetChassisPids()
  {
    pid_follow_.Reset();
    for (size_t i = 0; i < 4U; ++i)
    {
      pid_drive_[i].Reset();
    }
    for (size_t i = 0; i < 2U; ++i)
    {
      pid_steer_angle_[i].Reset();
      pid_steer_omega_[i].Reset();
    }
  }

  void UpdateFeederSlow(bool sync_fresh, const HelmInfantry::HelmCtrlSync& sync,
                        bool ref_fresh, const Referee::LauncherPack& ref_launch,
                        bool yaw_healthy, uint32_t dt_ms)
  {
    const float dt = static_cast<float>(dt_ms) * 0.001f;
    const bool feeder_ok = (motor_feeder_.Update() == LibXR::ErrorCode::OK);
    const auto& fb_trig = motor_feeder_.GetFeedback();
    feeder_online_ = feeder_ok;

    if (!feeder_ok || !std::isfinite(fb_trig.omega) || !std::isfinite(fb_trig.abs_angle))
    {
      auth_epoch_ = NextEpoch(auth_epoch_);
      waiting_release_ = true;
      jam_state_ = JamState::NORMAL;
      jam_timer_ms_ = 0U;
      jam_retries_ = 0U;
      fire_rate_ramp_ = 0.0f;
      pid_trig_speed_.Reset();
      pid_trig_angle_.Reset();
      feeder_braking_ = false;
      motor_feeder_.Relax();
      return;
    }

    const float trig_abs = static_cast<float>(fb_trig.abs_angle);
    if (!trig_unwrap_init_)
    {
      last_trig_abs_ = trig_abs;
      trig_total_rad_ = trig_abs;
      trig_unwrap_init_ = true;
    }
    else
    {
      trig_total_rad_ += WrapPi(trig_abs - last_trig_abs_);
      last_trig_abs_ = trig_abs;
    }

    // 虚拟热量冷却与连续发弹计热（先计入滑行与反转外的新行程，再对齐裁判上限）
    const float cooling =
        (ref_fresh && ref_launch.rs.shooter_cooling_value > 0U)
            ? static_cast<float>(ref_launch.rs.shooter_cooling_value)
            : 10.0f;
    virtual_heat_ = std::max(0.0f, virtual_heat_ - cooling * dt);

    const float step_rad =
        (static_cast<float>(LibXR::TWO_PI) / static_cast<float>(param_.bullets_per_rev)) *
        param_.trig_reduction_ratio;
    if (!has_bullet_baseline_)
    {
      furthest_rad_ = trig_total_rad_;
      has_bullet_baseline_ = true;
    }
    else if (trig_total_rad_ > furthest_rad_)
    {
      if ((jam_state_ != JamState::CONFIRM) && (jam_state_ != JamState::PROCESS))
      {
        partial_bullet_rad_ += (trig_total_rad_ - furthest_rad_);
        if (step_rad > 0.0f)
        {
          const uint32_t done = static_cast<uint32_t>(partial_bullet_rad_ / step_rad);
          if (done > 0U)
          {
            partial_bullet_rad_ -= static_cast<float>(done) * step_rad;
            bullet_count_ = static_cast<uint16_t>(bullet_count_ + done);
            virtual_heat_ += static_cast<float>(done) * param_.heat_per_shot;
          }
        }
      }
      furthest_rad_ = trig_total_rad_;
    }

    if (ref_fresh && (ref_launch.rs.shooter_heat_limit > 0U))
    {
      const float ref_heat = static_cast<float>(ref_launch.ph.launcher_id1_17_heat);
      if (ref_heat > virtual_heat_)
      {
        virtual_heat_ = ref_heat;
      }
      heat_limit_ = static_cast<float>(ref_launch.rs.shooter_heat_limit);
    }

    const float reserve = (heat_limit_ - param_.heat_margin) - virtual_heat_;
    heat_reserve_ = reserve;
    const bool heat_allow = (reserve >= param_.heat_per_shot);
    overheated_ = !heat_allow;

    const auto shoot_cmd = static_cast<HelmInfantry::ShootCmd>(sync.shoot_cmd);
    const bool cmd_is_fire = (shoot_cmd == HelmInfantry::ShootCmd::FIRE);
    const bool raw_fire_req =
        ((sync.flags2 & HelmInfantry::HelmCtrlSync::FLAG2_RAW_FIRE_REQ) != 0U);

    if (waiting_release_)
    {
      if (sync_fresh && !raw_fire_req)
      {
        waiting_release_ = false;
        jam_retries_ = 0U;
        if (jam_state_ == JamState::FAULT_LATCHED)
        {
          jam_state_ = JamState::NORMAL;
        }
      }
    }

    // 断链 / 重授权不匹配 / 摩擦轮、Yaw 与机构门控未过 -> 默认拒绝
    const bool gate_open =
        sync_fresh && (sync.auth_ack == auth_epoch_) && !waiting_release_ &&
        cmd_is_fire && yaw_healthy &&
        ((sync.flags & HelmInfantry::HelmCtrlSync::FLAG_ENABLED) != 0U) &&
        ((sync.flags & HelmInfantry::HelmCtrlSync::FLAG_FRIC_READY) != 0U) &&
        ((sync.flags & HelmInfantry::HelmCtrlSync::FLAG_NECK_FIRE_SAFE) != 0U) &&
        (ref_fresh || param_.allow_ref_offline_bench_test) && heat_allow &&
        (jam_state_ != JamState::FAULT_LATCHED);

    if (!gate_open)
    {
      if (!raw_fire_req)
      {
        jam_retries_ = 0U;
        if (jam_state_ == JamState::FAULT_LATCHED)
        {
          jam_state_ = JamState::NORMAL;
        }
      }
      if (jam_state_ != JamState::FAULT_LATCHED)
      {
        jam_state_ = JamState::NORMAL;
      }
      jam_timer_ms_ = 0U;
      fire_rate_ramp_ = 0.0f;

      const float rotor_rpm =
          std::fabs(fb_trig.omega) * 60.0f / static_cast<float>(LibXR::TWO_PI);
      if (rotor_rpm > param_.stop_release_rotor_rpm)
      {
        if (!feeder_braking_)
        {
          pid_trig_speed_.Reset();
          feeder_braking_ = true;
        }
        const float brake =
            std::clamp(pid_trig_speed_.Calculate(0.0f, fb_trig.omega, dt),
                       -param_.stop_brake_curr_norm, param_.stop_brake_curr_norm);
        Motor::MotorCmd cmd{};
        cmd.mode = Motor::ControlMode::MODE_CURRENT;
        cmd.velocity = brake;
        motor_feeder_.Control(cmd);
      }
      else
      {
        pid_trig_speed_.Reset();
        pid_trig_angle_.Reset();
        feeder_braking_ = false;
        motor_feeder_.Relax();
      }
      return;
    }
    if (feeder_braking_)
    {
      pid_trig_speed_.Reset();
      pid_trig_angle_.Reset();
      feeder_braking_ = false;
    }

    // 卡弹判定与有限次反转
    const bool high_load =
        (std::fabs(fb_trig.torque) >= param_.jam_torque_threshold) ||
        (std::fabs(last_trig_curr_norm_) >= param_.jam_curr_norm_threshold);
    switch (jam_state_)
    {
      case JamState::NORMAL:
        if (high_load)
        {
          jam_timer_ms_ = 0U;
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_state_ = JamState::SUSPECT;
        }
        break;
      case JamState::SUSPECT:
        if (!high_load)
        {
          jam_state_ = JamState::NORMAL;
          jam_timer_ms_ = 0U;
        }
        else if (std::fabs(trig_total_rad_ - jam_motion_ref_rad_) >=
                 param_.jam_motion_reset_rad)
        {
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_timer_ms_ = 0U;
        }
        else
        {
          jam_timer_ms_ += dt_ms;
          if (jam_timer_ms_ >= param_.jam_confirm_ms)
          {
            if (jam_retries_ >= param_.max_jam_retries)
            {
              jam_state_ = JamState::FAULT_LATCHED;
              motor_feeder_.Relax();
              return;
            }
            ++jam_retries_;
            jam_backoff_target_rad_ =
                trig_total_rad_ -
                param_.jam_back_angle_rad * param_.trig_reduction_ratio;
            jam_state_ = JamState::CONFIRM;
          }
        }
        break;
      case JamState::CONFIRM:
        jam_timer_ms_ = 0U;
        pid_trig_angle_.Reset();
        pid_trig_speed_.Reset();
        jam_state_ = JamState::PROCESS;
        break;
      case JamState::PROCESS:
        jam_timer_ms_ += dt_ms;
        if ((std::fabs(jam_backoff_target_rad_ - trig_total_rad_) < param_.jam_arrive_rad) ||
            (jam_timer_ms_ >= param_.jam_process_ms))
        {
          jam_state_ = JamState::NORMAL;
          pid_trig_speed_.Reset();
        }
        break;
      case JamState::FAULT_LATCHED:
        motor_feeder_.Relax();
        return;
    }

    float out_curr_norm = 0.0f;
    if ((jam_state_ == JamState::CONFIRM) || (jam_state_ == JamState::PROCESS))
    {
      const float omega_sp =
          pid_trig_angle_.Calculate(jam_backoff_target_rad_, trig_total_rad_, dt);
      out_curr_norm = pid_trig_speed_.Calculate(omega_sp, fb_trig.omega, dt);
      fire_rate_ramp_ = 0.0f;
    }
    else
    {
      const float req_hz = std::clamp(sync.feed_rate_hz, 0.0f, 30.0f);
      const float max_delta = param_.fire_rate_ramp * dt;
      fire_rate_ramp_ += std::clamp(req_hz - fire_rate_ramp_, -max_delta, max_delta);
      const float target_rotor_omega =
          (fire_rate_ramp_ / static_cast<float>(param_.bullets_per_rev)) *
          param_.trig_reduction_ratio * static_cast<float>(LibXR::TWO_PI);
      out_curr_norm = pid_trig_speed_.Calculate(target_rotor_omega, fb_trig.omega, dt);
    }

    last_trig_curr_norm_ = std::clamp(out_curr_norm, -1.0f, 1.0f);
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_CURRENT;
    cmd.velocity = last_trig_curr_norm_;
    motor_feeder_.Control(cmd);
  }

  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<HelmInfantry::HelmCtrlSync> sync_sub(
        param_.ctrl_sync_topic);
    LibXR::Topic::ASyncSubscriber<Referee::ChassisPack> ref_chassis_sub(
        param_.chassis_ref_topic);
    LibXR::Topic::ASyncSubscriber<Referee::LauncherPack> ref_launch_sub(
        param_.launcher_ref_topic);
    LibXR::Topic::ASyncSubscriber<Referee::RobotGameRefereePack> ref_game_sub(
        param_.robot_game_ref_topic);

    sync_sub.StartWaiting();
    ref_chassis_sub.StartWaiting();
    ref_launch_sub.StartWaiting();
    ref_game_sub.StartWaiting();

    const uint8_t base_boot_id = DeriveBootId();
    auth_epoch_ = base_boot_id;

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    auto last_step_us = LibXR::Timebase::GetMicroseconds();
    LibXR::MicrosecondTimestamp last_sync_us = 0U;
    LibXR::MicrosecondTimestamp last_ref_chassis_us = 0U;
    LibXR::MicrosecondTimestamp last_ref_launch_us = 0U;
    LibXR::MicrosecondTimestamp last_ref_game_us = 0U;

    bool has_sync = false;
    bool has_ref_chassis = false;
    bool has_ref_launch = false;
    bool has_ref_game = false;
    uint16_t last_sample_seq = 0U;
    uint8_t last_head_boot_id = 0U;
    bool link_was_fresh = false;
    bool yaw_was_active = false;
    bool yaw_was_lock_rel = false;
    uint16_t status_seq = 0U;
    uint32_t slow_div = 0U;
    uint32_t chassis_div = 0U;
    float chassis_dt_acc = 0.0f;

    HelmInfantry::HelmCtrlSync sync_data{};
    Referee::ChassisPack ref_chassis{};
    Referee::LauncherPack ref_launch{};
    Referee::RobotGameRefereePack ref_game{};

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();

      if (sync_sub.Available())
      {
        const auto incoming = sync_sub.GetData();
        sync_sub.StartWaiting();
        if (ValidSync(incoming))
        {
          if (incoming.head_boot_id != last_head_boot_id)
          {
            last_head_boot_id = incoming.head_boot_id;
            last_sample_seq = incoming.sample_seq;
            sync_data = incoming;
            has_sync = true;
            last_sync_us = now_us;
            // 上板发生重启时强制撤销旧发射授权
            auth_epoch_ = NextEpoch(auth_epoch_);
            waiting_release_ = true;
          }
          else if (incoming.sample_seq != last_sample_seq)
          {
            last_sample_seq = incoming.sample_seq;
            sync_data = incoming;
            has_sync = true;
            last_sync_us = now_us;
          }
        }
      }
      if (ref_chassis_sub.Available())
      {
        ref_chassis = ref_chassis_sub.GetData();
        has_ref_chassis = true;
        last_ref_chassis_us = now_us;
        ref_chassis_sub.StartWaiting();
      }
      if (ref_launch_sub.Available())
      {
        ref_launch = ref_launch_sub.GetData();
        has_ref_launch = true;
        last_ref_launch_us = now_us;
        ref_launch_sub.StartWaiting();
      }
      if (ref_game_sub.Available())
      {
        ref_game = ref_game_sub.GetData();
        has_ref_game = true;
        last_ref_game_us = now_us;
        ref_game_sub.StartWaiting();
      }

      float dt = (now_us - last_step_us).ToSecondf();
      last_step_us = now_us;
      if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
      {
        dt = 0.001f;
      }
      chassis_dt_acc += dt;

      const bool sync_fresh =
          has_sync &&
          ((now_us - last_sync_us).ToMillisecond() <= param_.ctrl_sync_timeout_ms);
      const bool ref_chassis_fresh =
          has_ref_chassis &&
          ((now_us - last_ref_chassis_us).ToMillisecond() <= param_.ref_timeout_ms);
      const bool ref_launch_fresh =
          has_ref_launch &&
          ((now_us - last_ref_launch_us).ToMillisecond() <= param_.ref_timeout_ms);
      const bool ref_game_fresh =
          has_ref_game &&
          ((now_us - last_ref_game_us).ToMillisecond() <= param_.ref_timeout_ms);

      if (!sync_fresh)
      {
        if (link_was_fresh)
        {
          auth_epoch_ = NextEpoch(auth_epoch_);
          link_was_fresh = false;
        }
        waiting_release_ = true;
      }
      else
      {
        link_was_fresh = true;
      }

      // 更新电机反馈
      bool drive_all_ok = true;
      Motor::Feedback fb_drive[4]{};
      for (size_t i = 0; i < 4U; ++i)
      {
        if (drives_[i]->Update() != LibXR::ErrorCode::OK)
        {
          drive_all_ok = false;
        }
        fb_drive[i] = drives_[i]->GetFeedback();
      }

      bool steer_all_ok = true;
      Motor::Feedback fb_steer[2]{};
      for (size_t i = 0; i < 2U; ++i)
      {
        if (steers_[i]->Update() != LibXR::ErrorCode::OK)
        {
          steer_all_ok = false;
        }
        fb_steer[i] = steers_[i]->GetFeedback();
      }

      const bool yaw_ok = (motor_yaw_.Update() == LibXR::ErrorCode::OK);
      const auto& fb_yaw = motor_yaw_.GetFeedback();
      const bool yaw_healthy = yaw_ok && (fb_yaw.state == 1U) && (fb_yaw.temp <= 90.0f);
      const float yaw_pos = std::isfinite(fb_yaw.position) ? fb_yaw.position : 0.0f;

      const bool head_enabled =
          sync_fresh &&
          ((sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_ENABLED) != 0U);
      const bool imu_valid =
          sync_fresh &&
          ((sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_IMU_VALID) != 0U);

      // 1) DM6006 Yaw 1 kHz IMU 串级控制（缩头锁槽时切至电机相对角保持）
      const bool yaw_lock_rel =
          ((sync_data.flags2 & HelmInfantry::HelmCtrlSync::FLAG2_YAW_LOCK_REL) != 0U);
      const bool yaw_active = head_enabled && yaw_ok && (yaw_lock_rel || imu_valid);
      if (!yaw_active)
      {
        motor_yaw_.Relax();
        pid_yaw_angle_.Reset();
        pid_yaw_omega_.Reset();
        mbc_.Reset(sync_fresh ? sync_data.ins_pit_rad : 0.0f, 0.0f,
                   sync_fresh ? sync_data.ins_yaw_gyro_rads : 0.0f);
        yaw_was_active = false;
        yaw_was_lock_rel = false;
      }
      else
      {
        if (!yaw_was_active || (yaw_lock_rel != yaw_was_lock_rel))
        {
          pid_yaw_angle_.Reset();
          pid_yaw_omega_.Reset();
          mbc_.Reset(sync_data.ins_pit_rad, 0.0f, sync_data.ins_yaw_gyro_rads);
          yaw_was_active = true;
          yaw_was_lock_rel = yaw_lock_rel;
        }
        if (yaw_lock_rel)
        {
          const float omega_sp =
              pid_yaw_angle_.Calculate(param_.yaw_shrink_zero, yaw_pos, dt);
          const float torque = std::clamp(
              pid_yaw_omega_.Calculate(omega_sp, fb_yaw.omega, dt),
              -param_.yaw_torque_max, param_.yaw_torque_max);
          if (mbc_yaw_valid_)
          {
            mbc_.Applied(0.0f, torque);
          }
          DriveYawDM(motor_yaw_, fb_yaw, torque, param_.yaw_mit_kp, param_.yaw_mit_kd,
                     pid_yaw_angle_, pid_yaw_omega_);
        }
        else if (mbc_yaw_valid_)
        {
          GimbalMbc::Reference ref{};
          ref.yaw_dot = static_cast<float>(sync_data.target_yaw_dot_mrad_s) * 0.001f;
          ref.yaw_ddot = static_cast<float>(sync_data.target_yaw_ddot_crad_s2) * 0.01f;
          float out_pit_unused = 0.0f;
          float out_yaw = 0.0f;
          const float yaw_err = WrapPi(sync_data.target_yaw_rad - sync_data.ins_yaw_rad);
          mbc_.Step(dt, 0.0f, yaw_err, sync_data.ins_pit_rad, 0.0f,
                    sync_data.ins_yaw_gyro_rads, 0.0f, fb_yaw.omega, ref, 0.0f,
                    out_pit_unused, out_yaw);
          const float torque =
              std::clamp(out_yaw, -param_.yaw_torque_max, param_.yaw_torque_max);
          DriveYawDM(motor_yaw_, fb_yaw, torque, param_.yaw_mit_kp, param_.yaw_mit_kd,
                     pid_yaw_angle_, pid_yaw_omega_);
        }
        else
        {
          const float omega_sp =
              pid_yaw_angle_.Calculate(sync_data.target_yaw_rad, sync_data.ins_yaw_rad, dt);
          const float torque = std::clamp(
              pid_yaw_omega_.Calculate(omega_sp, sync_data.ins_yaw_gyro_rads, dt),
              -param_.yaw_torque_max, param_.yaw_torque_max);
          DriveYawDM(motor_yaw_, fb_yaw, torque, param_.yaw_mit_kp, param_.yaw_mit_kd,
                     pid_yaw_angle_, pid_yaw_omega_);
        }
      }

      // 2) 半舵底盘 500 Hz 运动学 + PowerControl 唯一出口
      if ((chassis_div++ & 1U) == 0U)
      {
        float ch_dt = chassis_dt_acc;
        chassis_dt_acc = 0.0f;
        if (!std::isfinite(ch_dt) || (ch_dt <= 0.0f) || (ch_dt > 0.05f))
        {
          ch_dt = 0.002f;
        }

        const auto ch_mode = static_cast<HelmInfantry::ChassisMode>(sync_data.chassis_mode);
        const bool chassis_active =
            head_enabled && (ch_mode != HelmInfantry::ChassisMode::RELAX) &&
            drive_all_ok && steer_all_ok && yaw_ok;

        if (!chassis_active)
        {
          ResetChassisPids();
          for (size_t i = 0; i < 4U; ++i)
          {
            drives_[i]->Relax();
          }
          for (size_t i = 0; i < 2U; ++i)
          {
            steers_[i]->Relax();
          }
        }
        else
        {
          // 先算底盘模式角速度（修掉旧工程慢一拍 bug），再投影速度与求逆解
          float vw_c = 0.0f;
          if (ch_mode == HelmInfantry::ChassisMode::FOLLOW)
          {
            if ((sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U)
            {
              const float follow_zero =
                  (static_cast<HelmInfantry::NeckCmd>(sync_data.neck_cmd) ==
                   HelmInfantry::NeckCmd::LAY)
                      ? param_.yaw_shrink_zero
                      : param_.yaw_follow_zero;
              const float follow_err = WrapPi(yaw_pos - follow_zero);
              if (std::fabs(follow_err) > param_.follow_deadband)
              {
                vw_c = param_.follow_sign * pid_follow_.Calculate(0.0f, follow_err, ch_dt);
              }
              else
              {
                pid_follow_.Reset();
              }
            }
            else if (yaw_lock_rel)
            {
              pid_follow_.Reset();
              vw_c = sync_data.vw_rads;
            }
            else
            {
              pid_follow_.Reset();
              vw_c = 0.0f;
            }
          }
          else if (ch_mode == HelmInfantry::ChassisMode::INDEPENDENT)
          {
            vw_c = sync_data.vw_rads;
          }
          else if (ch_mode == HelmInfantry::ChassisMode::ROTOR)
          {
            if (yaw_lock_rel)
            {
              pid_follow_.Reset();
              vw_c = sync_data.vw_rads;
            }
            else if (static_cast<HelmInfantry::NeckCmd>(sync_data.neck_cmd) ==
                     HelmInfantry::NeckCmd::LAY)
            {
              if ((sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U)
              {
                const float follow_err = WrapPi(yaw_pos - param_.yaw_shrink_zero);
                if (std::fabs(follow_err) > param_.follow_deadband)
                {
                  vw_c = param_.follow_sign * pid_follow_.Calculate(0.0f, follow_err, ch_dt);
                }
                else
                {
                  pid_follow_.Reset();
                }
              }
              else
              {
                pid_follow_.Reset();
              }
            }
            else
            {
              pid_follow_.Reset();
              vw_c = param_.rotor_omega_rads;
            }
          }

          // 云台系 (vx, vy) 投影到底盘系 (R(+rel_yaw))
          const float rel_yaw = WrapPi(yaw_pos - param_.yaw_forward_zero);
          const float c_y = std::cosf(rel_yaw);
          const float s_y = std::sinf(rel_yaw);
          const float vx_c = sync_data.vx_mps * c_y - sync_data.vy_mps * s_y;
          const float vy_c = sync_data.vx_mps * s_y + sync_data.vy_mps * c_y;

          // 2 舵轮解算（带 90 度反转滞回）
          const float helm_mount[2] = {param_.helm_mount_0, param_.helm_mount_1};
          const float helm_zero[2] = {param_.helm_zero_0, param_.helm_zero_1};
          float speed_helm[2]{};
          LibXR::CycleValue<float> target_steer_abs[2]{};
          const bool is_moving =
              (std::hypotf(vx_c, vy_c) > param_.low_speed_deadband) ||
              (std::fabs(vw_c) > param_.low_omega_deadband);

          for (size_t i = 0; i < 2U; ++i)
          {
            const float vxi = vx_c - vw_c * param_.chassis_radius * std::sinf(helm_mount[i]);
            const float vyi = vy_c + vw_c * param_.chassis_radius * std::cosf(helm_mount[i]);
            const float mag = std::hypotf(vxi, vyi);
            const float cur_rel =
                WrapPi(static_cast<float>(fb_steer[i].abs_angle) - helm_zero[i]);

            if (!is_moving || (mag <= 0.01f))
            {
              speed_helm[i] = 0.0f;
              target_steer_abs[i] = fb_steer[i].abs_angle;
              if (!is_moving)
              {
                steer_flipped_[i] = false;
              }
            }
            else
            {
              const float desired_rel = -std::atan2f(vyi, vxi);
              const float raw_diff = WrapPi(desired_rel - cur_rel);
              if (!steer_flipped_[i] &&
                  (std::fabs(raw_diff) > (static_cast<float>(M_PI_2) + param_.steer_flip_hyst_rad)))
              {
                steer_flipped_[i] = true;
              }
              else if (steer_flipped_[i] &&
                       (std::fabs(raw_diff) < (static_cast<float>(M_PI_2) - param_.steer_flip_hyst_rad)))
              {
                steer_flipped_[i] = false;
              }

              const float final_rel =
                  steer_flipped_[i] ? WrapPi(desired_rel + static_cast<float>(M_PI))
                                    : desired_rel;
              const float err = WrapPi(final_rel - cur_rel);
              target_steer_abs[i] = LibXR::CycleValue<float>(final_rel + helm_zero[i]);
              const float cos_scale = std::max(0.0f, std::cosf(err));
              speed_helm[i] = (steer_flipped_[i] ? -mag : mag) * cos_scale;
            }
          }

          // 2 全向轮解算
          const float omni_mount[2] = {param_.omni_mount_0, param_.omni_mount_1};
          float speed_omni[2]{};
          for (size_t i = 0; i < 2U; ++i)
          {
            speed_omni[i] = vw_c * param_.chassis_radius -
                            vx_c * std::sinf(omni_mount[i]) +
                            vy_c * std::cosf(omni_mount[i]);
          }

          // 转子目标角速度 (rad/s): [0]=舵0(0x201), [1]=全向0(0x202), [2]=舵1(0x203), [3]=全向1(0x204)
          float target_drive_omega[4]{};
          target_drive_omega[0] =
              speed_helm[0] / param_.helm_wheel_radius * param_.helm_reduction_ratio;
          target_drive_omega[1] =
              speed_omni[0] / param_.omni_wheel_radius * param_.omni_reduction_ratio;
          target_drive_omega[2] =
              speed_helm[1] / param_.helm_wheel_radius * param_.helm_reduction_ratio;
          target_drive_omega[3] =
              speed_omni[1] / param_.omni_wheel_radius * param_.omni_reduction_ratio;

          float drive_curr_norm[4]{};
          float drive_lsb[4]{};
          float drive_rpm[4]{};
          float drive_err_rpm[4]{};
          for (size_t i = 0; i < 4U; ++i)
          {
            drive_curr_norm[i] = std::clamp(
                pid_drive_[i].Calculate(target_drive_omega[i], fb_drive[i].omega, ch_dt),
                -1.0f, 1.0f);
            drive_lsb[i] = drive_curr_norm[i] * RM_MAX_LSB;
            drive_rpm[i] = fb_drive[i].velocity;
            drive_err_rpm[i] =
                target_drive_omega[i] * 60.0f / static_cast<float>(LibXR::TWO_PI) -
                fb_drive[i].velocity;
          }

          float steer_curr_norm[2]{};
          for (size_t i = 0; i < 2U; ++i)
          {
            const float steer_omega_sp =
                pid_steer_angle_[i].Calculate(target_steer_abs[i], fb_steer[i].abs_angle, ch_dt);
            steer_curr_norm[i] = std::clamp(
                pid_steer_omega_[i].Calculate(steer_omega_sp, fb_steer[i].omega, ch_dt),
                -1.0f, 1.0f);
          }

          // 先送入 3508 反馈做 RLS 参数更新，再对 4 颗 3508 做功率限幅出口（舵向不计入功率限制）
          float fb_drive_lsb[4]{};
          for (size_t i = 0; i < 4U; ++i)
          {
            fb_drive_lsb[i] = fb_drive[i].torque * 52437.5f;
          }
          power_control_.SetMotorData3508(fb_drive_lsb, drive_rpm);
          power_control_.CalculatePowerControlParam();

          power_control_.SetMotorData3508(drive_lsb, drive_rpm, drive_err_rpm);

          float max_power = param_.offline_power_limit_w;
          if (ref_chassis_fresh && (ref_chassis.rs.chassis_power_limit > 0U))
          {
            const float base_limit = static_cast<float>(ref_chassis.rs.chassis_power_limit);
            const float buf_adjust =
                (static_cast<float>(ref_chassis.power_buffer) -
                 param_.power_buffer_target_j) *
                param_.power_buffer_gain;
            max_power = std::max(10.0f, base_limit + std::max(-base_limit * 0.5f, buf_adjust));
          }
          if (power_control_.IsOnline() &&
              (power_control_.GetCapEnergy() > param_.cap_boost_min_ratio))
          {
            max_power += param_.cap_boost_power_w;
          }

          power_control_.OutputLimit(max_power);
          const auto pwr_out = power_control_.GetPowerControlData();
          if (pwr_out.is_power_limited)
          {
            for (size_t i = 0; i < 4U; ++i)
            {
              const float limited_norm = pwr_out.new_output_current_3508[i] / RM_MAX_LSB;
              if (std::isfinite(limited_norm))
              {
                drive_curr_norm[i] = std::clamp(limited_norm, -1.0f, 1.0f);
              }
              else
              {
                drive_curr_norm[i] = 0.0f;
              }
            }
          }

          for (size_t i = 0; i < 4U; ++i)
          {
            Motor::MotorCmd cmd{};
            cmd.mode = Motor::ControlMode::MODE_CURRENT;
            cmd.velocity = drive_curr_norm[i];
            drives_[i]->Control(cmd);
          }
          for (size_t i = 0; i < 2U; ++i)
          {
            Motor::MotorCmd cmd{};
            cmd.mode = Motor::ControlMode::MODE_CURRENT;
            cmd.velocity = steer_curr_norm[i];
            steers_[i]->Control(cmd);
          }
        }
      }

      // 3) 5 ms 慢环: 拨弹门控 + 发布下板状态
      if ((slow_div++ % 5U) == 0U)
      {
        UpdateFeederSlow(sync_fresh, sync_data, ref_launch_fresh, ref_launch, yaw_healthy, 5U);

        status_seq = static_cast<uint16_t>((status_seq == 65535U) ? 1U : (status_seq + 1U));
        HelmInfantry::HelmBaseStatus st{};
        st.proto_ver = HelmInfantry::PROTO_VERSION;
        st.base_boot_id = base_boot_id;
        st.status_seq = status_seq;
        st.auth_epoch = auth_epoch_;
        if (yaw_healthy)
        {
          st.flags |= HelmInfantry::HelmBaseStatus::FLAG_YAW_ONLINE;
        }
        if (feeder_online_)
        {
          st.flags |= HelmInfantry::HelmBaseStatus::FLAG_FEEDER_ONLINE;
        }
        if (ref_launch_fresh || ref_game_fresh)
        {
          st.flags |= HelmInfantry::HelmBaseStatus::FLAG_REF_ONLINE;
        }
        if (overheated_)
        {
          st.flags |= HelmInfantry::HelmBaseStatus::FLAG_OVERHEATED;
        }
        if (waiting_release_)
        {
          st.flags |= HelmInfantry::HelmBaseStatus::FLAG_WAITING_RELEASE;
        }
        if (jam_state_ == JamState::FAULT_LATCHED)
        {
          st.flags |= HelmInfantry::HelmBaseStatus::FLAG_JAM_FAULT;
        }
        st.bullet_count = bullet_count_;
        st.yaw_motor_pos_rad = yaw_pos;
        st.heat_reserve = heat_reserve_;
        if (ref_game_fresh)
        {
          st.robot_id = ref_game.robot_status.robot_id;
          st.game_progress = ref_game.game_status.game_progress;
          st.shot_seq = ref_game.shot_seq;
          st.bullet_speed = std::isfinite(ref_game.launcher_data.bullet_speed)
                                ? ref_game.launcher_data.bullet_speed
                                : 0.0f;
        }
        else if (ref_launch_fresh)
        {
          st.robot_id = ref_launch.rs.robot_id;
        }
        topic_base_status_.Publish(st, now_us);
      }

      thread_.SleepUntil(last_wake, 1);
    }
  }

  Motor* drives_[4];
  Motor* steers_[2];
  Motor& motor_yaw_;
  Motor& motor_feeder_;
  PowerControl& power_control_;
  Param param_;

  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_follow_;
  LibXR::PID<float> pid_drive_[4];
  LibXR::PID<float> pid_steer_angle_[2];
  LibXR::PID<float> pid_steer_omega_[2];
  LibXR::PID<float> pid_trig_speed_;
  LibXR::PID<float> pid_trig_angle_;
  GimbalMbc mbc_;
  bool mbc_yaw_valid_ = false;

  LibXR::Topic topic_ctrl_sync_;
  LibXR::Topic topic_base_status_;
  LibXR::Thread thread_;

  bool steer_flipped_[2]{false, false};

  // 拨弹与授权状态
  bool trig_unwrap_init_ = false;
  float last_trig_abs_ = 0.0f;
  float trig_total_rad_ = 0.0f;
  bool has_bullet_baseline_ = false;
  float furthest_rad_ = 0.0f;
  float partial_bullet_rad_ = 0.0f;
  uint16_t bullet_count_ = 0U;
  float virtual_heat_ = 0.0f;
  float heat_limit_ = 200.0f;
  float heat_reserve_ = 200.0f;
  bool overheated_ = false;
  bool feeder_online_ = false;
  bool feeder_braking_ = false;
  uint8_t auth_epoch_ = 1U;
  bool waiting_release_ = true;

  JamState jam_state_ = JamState::NORMAL;
  uint32_t jam_timer_ms_ = 0U;
  uint8_t jam_retries_ = 0U;
  float jam_motion_ref_rad_ = 0.0f;
  float jam_backoff_target_rad_ = 0.0f;
  float fire_rate_ramp_ = 0.0f;
  float last_trig_curr_norm_ = 0.0f;
};
