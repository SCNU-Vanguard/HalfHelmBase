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
#include <cstddef>
#include <cstdint>
#include <cstring>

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

/**
 * @brief 2026 半舵缩头步兵下板参数配置结构体。
 *        Lower-board configuration parameters for the 2026 Half-Helm infantry.
 */
struct HalfHelmBaseParam
{
  // DM6006 Yaw 串级 PID 与零点 / DM6006 Yaw PID & reference zeros
  LibXR::PID<float>::Param pid_yaw_angle = {
      1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 14.0f, true};  ///< Yaw 角度环 PID Yaw angle PID
  LibXR::PID<float>::Param pid_yaw_omega = {
      1.0f, 0.6f, 0.01f, 0.0f, 2.0f, 5.0f, false};  ///< Yaw 角速度内环 PID Yaw rate PID
  float yaw_mit_kp = 0.0f;                          ///< Yaw MIT 刚度 Yaw MIT kp
  float yaw_mit_kd = 0.0f;                          ///< Yaw MIT 阻尼 Yaw MIT kd
  float yaw_torque_max = 5.0f;  ///< Yaw 最大允许力矩 (N·m) Yaw max torque clamp
  float yaw_forward_zero =
      1.98917198f;  ///< 底盘正前方 Yaw 电机零点 (rad) Forward yaw zero
  float yaw_follow_zero =
      -0.417201281f;  ///< 抬头随动对齐参考角 (rad) Stand follow target zero
  float yaw_shrink_zero =
      0.391506672f;  ///< 缩头锁槽对齐参考角 (rad) Stowed alignment target zero

  // 半舵底盘几何与零点 (m, rad) / Half-helm chassis geometry & steering zeros
  float chassis_radius = 0.280f;  ///< 轮距半径 (m) Wheel mounting radius (m)
  float helm_wheel_radius =
      0.058f;  ///< 舵轮驱动轮半径 (m) Steering drive wheel radius (m)
  float omni_wheel_radius = 0.065f;  ///< 全向轮半径 (m) Omni wheel radius (m)
  float helm_reduction_ratio =
      15.7647f;  ///< 舵轮 3508 减速比 Steering drive reduction ratio
  float omni_reduction_ratio =
      19.20321f;                      ///< 全向轮 3508 减速比 Omni drive reduction ratio
  float helm_zero_0 = 2.3469908f;     ///< 舵向 0 机械零点 (3060/8192*2pi) Steer 0 zero
  float helm_zero_1 = 5.4890432f;     ///< 舵向 1 机械零点 (7157/8192*2pi) Steer 1 zero
  float helm_mount_0 = -0.78539816f;  ///< 舵轮 0 安装角 (-pi/4) Steer 0 mount angle
  float helm_mount_1 = 2.35619449f;   ///< 舵轮 1 安装角 (3*pi/4) Steer 1 mount angle
  float omni_mount_0 = -2.35619449f;  ///< 全向轮 0 安装角 (-3*pi/4) Omni 0 mount angle
  float omni_mount_1 = 0.78539816f;   ///< 全向轮 1 安装角 (pi/4) Omni 1 mount angle
  float steer_flip_hyst_rad =
      0.08f;  ///< 90 度就近反转滞回窗口 (rad) 90-deg flip hysteresis window
  float low_speed_deadband = 0.03f;  ///< 静止判定平动死区 (m/s) Low speed deadband
  float low_omega_deadband = 0.05f;  ///< 旋转判定中心角速度 (rad/s)
  float low_omega_hyst = 0.005f;     ///< 旋转启停滞回半宽 (rad/s)
  float follow_deadband = 0.03f;     ///< 跟随角度死区 (rad) Follow error deadband
  float follow_sign = 1.0f;          ///< 底盘随动方向符号 Follow sign
  float rotor_omega_rads = 5.0f;     ///< 小陀螺自旋角速度 (rad/s) Gyro spin angular rate

  // 底盘随动 & 轮速 & 舵向 PID (输出为归一化电流 [-1, 1]) / Chassis follow, drive, and
  // steer PIDs
  LibXR::PID<float>::Param pid_chassis_follow = {
      1.0f, 4.5f, 0.0f, 0.0f, 0.0f, 5.0f, true};  ///< 底盘随动 PID Follow PID
  LibXR::PID<float>::Param pid_drive_speed = {
      1.0f, 0.015f, 0.002f, 0.0f, 0.2f, 1.0f, false};  ///< 3508 轮速 PID Drive wheel PID
  LibXR::PID<float>::Param pid_steer_angle = {
      1.0f, 10.0f, 0.0f, 0.0f,
      0.0f, 15.0f, false};  ///< GM6020 舵向角度 PID Steer angle PID
  LibXR::PID<float>::Param pid_steer_omega = {
      1.0f, 0.12f, 0.01f, 0.0f,
      0.1f, 1.0f,  false};  ///< GM6020 舵向速度 PID Steer rate PID

  // 功率限制回退与超电增益 / Power limit fallback & supercap boost
  float offline_power_limit_w =
      45.0f;  ///< 裁判掉线兜底功率上限 (W) Offline power cap (W)
  float power_buffer_target_j = 35.0f;  ///< 目标保留缓冲能量 (J) Target energy buffer (J)
  float power_buffer_gain = 1.0f;       ///< 缓冲能量误差补偿增益 Buffer energy P gain
  float cap_boost_power_w = 25.0f;      ///< 超电在线补偿功率 (W) Supercap boost power (W)
  float cap_boost_min_ratio =
      0.15f;  ///< 允许超电加成的最低剩余能量比 Min cap energy ratio

  // M2006 拨弹 (5 ms 慢环) / M2006 feeder parameters (5 ms loop)
  LibXR::PID<float>::Param pid_trig_speed = {
      1.0f,    0.008f, 0.0128f, 0.0f,
      4.6875f, 0.9f,   false};  ///< 拨弹速度 PID Feeder speed PID
  LibXR::PID<float>::Param pid_trig_angle = {
      1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 12.0f, false};  ///< 退弹角度 PID Jam backoff PID
  float trig_reduction_ratio = 36.0f;  ///< M2006 减速比 Feeder reduction ratio
  uint8_t bullets_per_rev = 8U;        ///< 拨盘每转弹丸数 Bullets per revolution
  float fire_rate_ramp = 20.0f;        ///< 射频斜坡 (Hz/s) Fire rate ramp (Hz/s)
  float stop_brake_curr_norm = 0.3f;   ///< 停火主动刹车电流上限 Stop brake current clamp
  float stop_release_rotor_rpm =
      36.0f;  ///< 释放刹车转子转速阈值 (RPM) Brake release rotor RPM threshold
  float jam_curr_norm_threshold = 0.88f;  ///< 卡弹归一化电流阈值 Jam current threshold
  float jam_torque_threshold = 0.027f;    ///< 卡弹转矩阈值 (N·m) Jam torque threshold
  uint32_t jam_confirm_ms = 300U;         ///< 卡弹确认耗时 (ms) Jam confirm dwell (ms)
  uint32_t jam_process_ms = 1000U;        ///< 退弹恢复超时 (ms) Jam backoff timeout (ms)
  float jam_motion_reset_rad =
      0.314159f;  ///< 有效前进清零计时角 (rad) Progress reset angle
  float jam_back_angle_rad = 0.261799f;  ///< 退弹角度 (输出轴 rad) Backoff output angle
  float jam_arrive_rad = 0.5f;  ///< 退弹到位判据 (转子 rad) Backoff arrival tolerance
  uint8_t max_jam_retries =
      3U;  ///< 最大连续退弹重试次数 Max jam retries before fault latch
  float heat_per_shot = 10.0f;  ///< 单发估算热量增量 Virtual heat per shot
  float heat_margin = 20.0f;    ///< 枪口热量保护余量 Heat safety margin
  bool disable_heat_limit = false;  ///< 调试开关：跳过热量门控（测试用，正式配置保持 false）
  bool allow_ref_offline_bench_test =
      false;  ///< 台架无裁判测试允许击发 Bench-test referee-offline bypass flag

  // 超时参数 / Link & referee timeouts
  uint32_t ctrl_sync_timeout_ms = 20U;  ///< 上下板同步超时 (ms) Sync link timeout (ms)
  uint32_t ref_timeout_ms = 500U;       ///< 裁判系统消息超时 (ms) Referee timeout (ms)

  // Topic 名称 / Topic names
  const char* ctrl_sync_topic = "helm_ctrl_sync";  ///< 上板同步输入话题 Sync input topic
  const char* base_status_topic =
      "helm_base_status";  ///< 下板状态输出话题 Status output topic
  const char* chassis_ref_topic =
      "chassis_ref";  ///< 裁判底盘功率包话题 Referee chassis topic
  const char* launcher_ref_topic =
      "launcher_ref";  ///< 裁判发射热量包话题 Referee launcher topic
  const char* robot_game_ref_topic =
      "robot_game_ref";  ///< 裁判比赛信息包话题 Referee game topic

  uint32_t task_stack_depth = 2048U;  ///< 主环线程栈深度 Thread stack depth
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 主环线程优先级 Thread priority

  GimbalMbc::Param mbc{};  ///< Yaw 轴动量观察器补偿参数 MBC Yaw parameters
};

/**
 * @brief 2026 半舵缩头步兵下板控制器：负责 1 kHz DM6006 Yaw 控制、500 Hz 半舵底盘
 *        逆解与功率控制，以及 200 Hz M2006 拨弹门控与防卡弹状态机。
 *        Lower-board controller for the 2026 Half-Helm infantry:
 *        - 1 kHz DM6006 Yaw closed-loop / MBC control
 *        - 500 Hz 2-steer 2-omni half-helm inverse kinematics & PowerControl limiting
 *        - 200 Hz (5 ms) M2006 feeder gating, virtual heat & jam recovery
 */
class HalfHelmBase
{
 public:
  /**
   * @brief 拨弹盘卡弹与故障锁存状态机枚举。
   *        Feeder jam detection and fault-latch state machine enumeration.
   */
  enum class JamState : uint8_t
  {
    NORMAL = 0U,         ///< 正常供弹 Normal feeding
    SUSPECT = 1U,        ///< 疑似堵转计数中 Suspected high load
    CONFIRM = 2U,        ///< 确认卡弹并触发退弹 Jam confirmed
    PROCESS = 3U,        ///< 正在反转退弹 Reversing backoff
    FAULT_LATCHED = 4U,  ///< 重试超限故障锁存（需松扳机复位）Retry fault latched
                         ///< (requires trigger release)
  };

  using Param = HalfHelmBaseParam;  ///< 参数结构体类型别名 Parameter struct type alias

  /**
   * @brief 构造 HalfHelmBase，初始化 PID 控制器与跨板 Topic 并启动主控制线程。
   *        Construct HalfHelmBase, initialize PID controllers and cross-board Topics,
   *        and start the main control loop thread.
   *
   * @param motor_drive_0 0 号驱动轮 3508 电机（舵轮 0 驱动，0x201）。
   *                      Drive motor 0 (steer 0 drive, 0x201).
   * @param motor_drive_1 1 号驱动轮 3508 电机（全向轮 0 驱动，0x202）。
   *                      Drive motor 1 (omni 0 drive, 0x202).
   * @param motor_drive_2 2 号驱动轮 3508 电机（舵轮 1 驱动，0x203）。
   *                      Drive motor 2 (steer 1 drive, 0x203).
   * @param motor_drive_3 3 号驱动轮 3508 电机（全向轮 1 驱动，0x204）。
   *                      Drive motor 3 (omni 1 drive, 0x204).
   * @param motor_steer_0 0 号舵向 GM6020 电机。
   *                      Steering motor 0 (GM6020).
   * @param motor_steer_1 1 号舵向 GM6020 电机。
   *                      Steering motor 1 (GM6020).
   * @param motor_yaw 大 Yaw 轴 DM6006 电机。
   *                  Yaw-axis DM6006 motor.
   * @param motor_feeder 拨弹盘 M2006 电机。
   *                     Feeder M2006 motor.
   * @param power_control 底盘功率控制与超电管理模块引用。
   *                      Reference to the PowerControl module.
   * @param param 下板配置参数，默认使用 HalfHelmBaseParam 默认值。
   *              Lower-board configuration parameters; defaults to HalfHelmBaseParam{}.
   */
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
        topic_base_status_(LibXR::Topic::CreateTopic<HelmInfantry::HelmBaseStatus>(
            param.base_status_topic))
  {
    thread_.Create(this, ThreadFunc, "half_helm_base", param_.task_stack_depth,
                   param_.thread_priority);
  }

  /**
   * @brief 禁止拷贝构造。
   *        Disable copy construction.
   */
  HalfHelmBase(const HalfHelmBase&) = delete;

  /**
   * @brief 禁止拷贝赋值。
   *        Disable copy assignment.
   */
  HalfHelmBase& operator=(const HalfHelmBase&) = delete;

  /**
   * @brief 监控周期空钩子，满足通用模块生命周期接口。
   *        Periodic monitor hook (no-op) satisfying the common module lifecycle
   *        interface.
   */
  void OnMonitor() {}

 private:
  static constexpr float RM_MAX_LSB =
      16384.0f;  ///< 大疆电机满量程控制电流 LSB Full-scale DJI motor current command LSB

  /**
   * @brief 主控制循环内部运行状态结构体。
   *        Internal runtime state of the main control loop.
   */
  struct LoopState
  {
    uint8_t base_boot_id = 1U;  ///< 本次上电会话随机 ID Base boot session ID
    LibXR::MicrosecondTimestamp last_step_us =
        0U;  ///< 上次步进时间戳 (us) Last step timestamp (us)
    LibXR::MicrosecondTimestamp last_sync_us =
        0U;  ///< 上次收到上板同步时间戳 (us) Last sync timestamp (us)
    LibXR::MicrosecondTimestamp last_ref_chassis_us =
        0U;  ///< 上次底盘裁判数据时间戳 (us) Last chassis referee timestamp (us)
    LibXR::MicrosecondTimestamp last_ref_launch_us =
        0U;  ///< 上次发射裁判数据时间戳 (us) Last launcher referee timestamp (us)
    LibXR::MicrosecondTimestamp last_ref_game_us =
        0U;  ///< 上次比赛裁判数据时间戳 (us) Last game referee timestamp (us)

    bool has_sync = false;  ///< 是否已收到有效上板同步 Whether valid sync was received
    bool has_ref_chassis =
        false;  ///< 是否已收到有效底盘裁判包 Whether chassis referee packet was received
    bool has_ref_launch =
        false;  ///< 是否已收到有效发射裁判包 Whether launcher referee packet was received
    bool has_ref_game =
        false;  ///< 是否已收到有效比赛裁判包 Whether game referee packet was received
    uint16_t last_sample_seq =
        0U;  ///< 上次接收的上板采样序号 Last received sync sample sequence
    uint8_t last_head_boot_id =
        0U;  ///< 上次接收的上板启动 ID Last received upper boot ID
    bool link_was_fresh =
        false;  ///< 上一周期同步链路是否保鲜 Whether sync link was fresh previously
    bool yaw_was_active =
        false;  ///< 上一周期 Yaw 控制是否激活 Whether Yaw control was active previously
    bool yaw_was_lock_rel = false;  ///< 上一周期是否处于 Yaw 相对锁零态 Whether Yaw
                                    ///< relative lock was active previously
    uint16_t status_seq = 0U;  ///< 下板状态帧单调发送序号 Outgoing status sequence number
    uint32_t slow_div = 0U;    ///< 200 Hz 慢环分频计数器 200 Hz slow-loop divider counter
    uint32_t chassis_div = 0U;  ///< 500 Hz 底盘分频计数器 500 Hz chassis divider counter
    float chassis_dt_acc =
        0.0f;  ///< 500 Hz 底盘累积步长 (s) Accumulated dt for 500 Hz chassis loop

    HelmInfantry::HelmCtrlSync
        sync_data{};  ///< 最新上板同步快照 Latest upper-board sync snapshot
    Referee::ChassisPack
        ref_chassis{};  ///< 最新裁判底盘功率数据包 Latest referee chassis pack
    Referee::LauncherPack
        ref_launch{};  ///< 最新裁判发射热量数据包 Latest referee launcher pack
    Referee::RobotGameRefereePack
        ref_game{};  ///< 最新裁判比赛信息数据包 Latest referee game pack
  };

  /**
   * @brief 将角度规范化到 [-pi, pi] 区间。
   *        Wrap an angle into the [-pi, pi] range.
   *
   * @param angle 输入角度 (rad)。
   *              Input angle (rad).
   * @return 规范化后的角度 (rad)。
   *         Wrapped angle in [-pi, pi] (rad).
   */
  static float WrapPi(float angle) { return HelmInfantry::WrapPi(angle); }

  /**
   * @brief 计算本周期步长并更新上一周期时间戳，异常步长时回退为 1 ms。
   *        Compute the current control time step and update the previous timestamp,
   *        falling back to 1 ms on invalid intervals.
   *
   * @param now_us 当前微秒时间戳。
   *               Current timestamp in microseconds.
   * @param last_step_us 上次步进时间戳引用，将被更新为 now_us。
   *                     Reference to the previous step timestamp, updated to now_us.
   * @return 有效控制步长 (s)。
   *         Valid control time step (s).
   */
  static float ComputeDt(LibXR::MicrosecondTimestamp now_us,
                         LibXR::MicrosecondTimestamp& last_step_us)
  {
    float dt = (now_us - last_step_us).ToSecondf();
    last_step_us = now_us;
    if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
    {
      return 0.001f;
    }
    return dt;
  }

  /**
   * @brief 静态线程入口函数，转发执行实例主循环 RunLoop()。
   *        Static thread entry point that invokes the instance RunLoop().
   *
   * @param self HalfHelmBase 实例指针。
   *             Pointer to the HalfHelmBase instance.
   */
  static void ThreadFunc(HalfHelmBase* self) { self->RunLoop(); }

  /**
   * @brief 基于当前微秒时间戳派生非零 8 位下板启动会话 ID。
   *        Derive a non-zero 8-bit base boot session ID from the current microsecond
   *        clock.
   *
   * @return 非零启动会话 ID（1..255）。
   *         Non-zero boot session ID (1..255).
   */
  static uint8_t DeriveBootId()
  {
    const uint32_t us = static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds());
    const uint8_t id = static_cast<uint8_t>((us ^ (us >> 8) ^ 0xA5U) & 0xFFU);
    return (id == 0U) ? 1U : id;
  }

  /**
   * @brief 递增并返回下一个非零授权纪元号（1..255 回绕）。
   *        Increment and wrap the non-zero re-authorization epoch (1..255).
   *
   * @param cur 当前授权纪元号。
   *            Current authorization epoch.
   * @return 下一个非零授权纪元号。
   *         Next non-zero authorization epoch.
   */
  static uint8_t NextEpoch(uint8_t cur)
  {
    return static_cast<uint8_t>((cur == 255U) ? 1U : (cur + 1U));
  }

  /**
   * @brief 校验接收到的跨板同步包协议版本、会话 ID 与浮点字段有效性。
   *        Validate protocol version, session ID, and finiteness of float fields in an
   *        incoming HelmCtrlSync packet.
   *
   * @param s 待校验的同步快照引用。
   *          Reference to the HelmCtrlSync snapshot to validate.
   * @return 校验通过返回 true，否则返回 false。
   *         True if valid; false otherwise.
   */
  static bool ValidSync(const HelmInfantry::HelmCtrlSync& s)
  {
    // 校验协议版本、非零上板会话 ID 及全部控制浮点量有限性，拒绝损坏或未初始化帧
    return (s.proto_ver == HelmInfantry::PROTO_VERSION) && (s.head_boot_id != 0U) &&
           std::isfinite(s.vx_mps) && std::isfinite(s.vy_mps) &&
           std::isfinite(s.vw_rads) && std::isfinite(s.target_yaw_rad) &&
           std::isfinite(s.ins_yaw_rad) && std::isfinite(s.ins_yaw_gyro_rads) &&
           std::isfinite(s.feed_rate_hz) && std::isfinite(s.ins_pit_rad);
  }

  /**
   * @brief 以 MIT 纯力矩模式驱动 Yaw 轴达妙电机，并托管过温与故障恢复状态机。
   *        Drive the Yaw DM motor in MIT torque mode via DriveDMMotorCmd.
   *
   * @param motor Yaw 电机实例引用。
   *              Reference to the Yaw DM motor.
   * @param fb 电机当前反馈。
   *           Current motor feedback.
   * @param torque 目标前馈力矩 (N·m)。
   *               Commanded torque (N·m).
   * @param mit_kp MIT 位置刚度系数。
   *               MIT position stiffness gain.
   * @param mit_kd MIT 速度阻尼系数。
   *               MIT velocity damping gain.
   * @param pid_ang 角度环 PID 引用（异常时复位）。
   *                Angle-loop PID reference (reset on fault/disable).
   * @param pid_vel 速度环 PID 引用（异常时复位）。
   *                Velocity-loop PID reference (reset on fault/disable).
   */
  static void DriveYawDM(Motor& motor, const Motor::Feedback& fb, float torque,
                         float mit_kp, float mit_kd, LibXR::PID<float>& pid_ang,
                         LibXR::PID<float>& pid_vel)
  {
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_MIT;
    cmd.kp = mit_kp;
    cmd.kd = mit_kd;
    cmd.torque = torque;
    HelmInfantry::DriveDMMotorCmd(motor, fb, cmd, pid_ang, pid_vel);
  }

  /**
   * @brief 复位底盘随动、4 路驱动轮及 2 路舵向电机的 PID 控制器状态。
   *        Reset internal states of the chassis follow, 4x drive, and 2x steer PID
   *        controllers.
   */
  void ResetChassisPids()
  {
    rotating_ = false;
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

  /**
   * @brief 更新拨弹盘单圈角度解缠绕、虚拟发弹计数及热量余量门控判定。
   *        Update feeder angle unwrapping, virtual bullet counting, and barrel heat
   *        margin gating.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step period (s).
   * @param ref_fresh 发射裁判数据是否保鲜。
   *                  Whether the launcher referee link is fresh.
   * @param ref_launch 发射裁判数据包引用。
   *                   Reference to the launcher referee packet.
   * @param heat_allow 输出当前热量是否允许继续击发。
   *                   Output flag indicating whether heat allows firing.
   */
  void UpdateFeederUnwrapAndHeat(float dt, bool ref_fresh,
                                 const Referee::LauncherPack& ref_launch,
                                 bool& heat_allow)
  {
    // 先于发射门控执行编码器单圈解缠绕，确保停火后惯性滑行行程也被计入发弹与热量
    const float trig_abs = static_cast<float>(motor_feeder_.GetFeedback().abs_angle);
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

    // 虚拟热量按裁判冷却速率（掉线时按 10/s 兜底）连续衰减，再计入有效正向发弹热量
    const float cooling = (ref_fresh && ref_launch.rs.shooter_cooling_value > 0U)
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
      // 仅在非退弹阶段（排除 CONFIRM/PROCESS）推进最远角并累加发弹与虚拟热量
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

    // 裁判系统发射数据有效时取两者较大值上对齐虚拟热量，并刷新热量上限
    if (ref_fresh && (ref_launch.rs.shooter_heat_limit > 0U))
    {
      const float ref_heat = static_cast<float>(ref_launch.ph.launcher_id1_17_heat);
      if (ref_heat > virtual_heat_)
      {
        virtual_heat_ = ref_heat;
      }
      heat_limit_ = static_cast<float>(ref_launch.rs.shooter_heat_limit);
    }

    // 扣除安全余量 heat_margin 后仍够一发热量才允许击发
    const float reserve = (heat_limit_ - param_.heat_margin) - virtual_heat_;
    heat_reserve_ = reserve;
    // 调试用旁路：仍计算并记录热量，但临时跳过热量击发门控
    heat_allow = param_.disable_heat_limit || (reserve >= param_.heat_per_shot);
    overheated_ = !heat_allow;
  }

  /**
   * @brief 停火期间对拨弹电机执行主动刹车或低速后释放失能。
   *        Actively brake the feeder motor while spinning down, or relax it once below
   *        the rotor speed threshold.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step period (s).
   * @param fb_trig 拨弹电机当前反馈。
   *                Current feeder motor feedback.
   */
  void BrakeOrRelaxFeeder(float dt, const Motor::Feedback& fb_trig)
  {
    const float rotor_rpm =
        std::fabs(fb_trig.omega) * 60.0f / static_cast<float>(LibXR::TWO_PI);
    if (rotor_rpm > param_.stop_release_rotor_rpm)
    {
      // 停火初期转子仍高于释放阈值时闭环零速主动刹车，抑制多余滑行发弹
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
      // 转速降至阈值以下后复位 PID 并失能释放，避免堵转持流发热
      pid_trig_speed_.Reset();
      pid_trig_angle_.Reset();
      feeder_braking_ = false;
      motor_feeder_.Relax();
    }
  }

  /**
   * @brief 步进拨弹盘卡弹检测、退弹反转与故障锁存状态机。
   *        Step the feeder jam-detection, reverse-backoff, and fault-latch state machine.
   *
   * @param dt_ms 调用周期 (ms)。
   *              Step period in milliseconds.
   * @param fb_trig 拨弹电机当前反馈。
   *                Current feeder motor feedback.
   * @return 未发生故障锁存时返回 true；锁存后返回 false。
   *         True if not fault-latched; false when FAULT_LATCHED.
   */
  bool StepFeederJamMachine(uint32_t dt_ms, const Motor::Feedback& fb_trig)
  {
    // 转矩反馈或上一拍下发电流任一达到阈值即判定高负载
    const bool high_load =
        (std::fabs(fb_trig.torque) >= param_.jam_torque_threshold) ||
        (std::fabs(last_trig_curr_norm_) >= param_.jam_curr_norm_threshold);
    switch (jam_state_)
    {
      case JamState::NORMAL:
        if (high_load)
        {
          // NORMAL -> SUSPECT：锁存起始累计角并开始计时
          jam_timer_ms_ = 0U;
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_state_ = JamState::SUSPECT;
        }
        break;
      case JamState::SUSPECT:
        if (!high_load)
        {
          // 负载回落则回到 NORMAL
          jam_state_ = JamState::NORMAL;
          jam_timer_ms_ = 0U;
        }
        else if (std::fabs(trig_total_rad_ - jam_motion_ref_rad_) >=
                 param_.jam_motion_reset_rad)
        {
          // 高负载下仍有有效转角推进，刷新参考角并清零堵转计时
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_timer_ms_ = 0U;
        }
        else
        {
          jam_timer_ms_ += dt_ms;
          if (jam_timer_ms_ >= param_.jam_confirm_ms)
          {
            // 连续堵转超限：重试次数耗尽则进入 FAULT_LATCHED，否则进入 CONFIRM 准备退弹
            if (jam_retries_ >= param_.max_jam_retries)
            {
              jam_state_ = JamState::FAULT_LATCHED;
              motor_feeder_.Relax();
              return false;
            }
            ++jam_retries_;
            jam_backoff_target_rad_ =
                trig_total_rad_ - param_.jam_back_angle_rad * param_.trig_reduction_ratio;
            jam_state_ = JamState::CONFIRM;
          }
        }
        break;
      case JamState::CONFIRM:
        // CONFIRM -> PROCESS：清空退弹计时并复位角度/速度环，准备反转退弹
        jam_timer_ms_ = 0U;
        pid_trig_angle_.Reset();
        pid_trig_speed_.Reset();
        jam_state_ = JamState::PROCESS;
        break;
      case JamState::PROCESS:
        jam_timer_ms_ += dt_ms;
        // 到达目标退弹角或退弹超时均切回 NORMAL 继续供弹
        if ((std::fabs(jam_backoff_target_rad_ - trig_total_rad_) <
             param_.jam_arrive_rad) ||
            (jam_timer_ms_ >= param_.jam_process_ms))
        {
          jam_state_ = JamState::NORMAL;
          pid_trig_speed_.Reset();
        }
        break;
      case JamState::FAULT_LATCHED:
        motor_feeder_.Relax();
        return false;
    }
    return true;
  }

  /**
   * @brief 200 Hz 拨弹慢环更新：检查电机在线性、重授权纪元、安全门控并驱动拨弹电机。
   *        Update the 200 Hz feeder slow loop: check motor health, re-authorization
   *        epoch, and safety gates, then drive the feeder motor.
   *
   * @param sync_fresh 上板同步链路是否保鲜。
   *                   Whether the upper-board sync link is fresh.
   * @param sync 最新上板控制同步快照。
   *             Latest upper-board control sync snapshot.
   * @param ref_fresh 发射裁判数据是否保鲜。
   *                  Whether the launcher referee link is fresh.
   * @param ref_launch 发射裁判数据包引用。
   *                   Reference to the launcher referee packet.
   * @param yaw_healthy 大 Yaw 电机是否健康在线。
   *                    Whether the Yaw motor is healthy and online.
   * @param dt_ms 慢环调用周期 (ms)。
   *              Slow-loop period in milliseconds.
   */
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
      // 拨弹电机掉线或反馈异常时递增 auth_epoch_ 并要求重新松开扳机后才能再次授权击发
      auth_epoch_ = NextEpoch(auth_epoch_);
      waiting_release_ = true;
      jam_state_ = JamState::NORMAL;
      jam_timer_ms_ = 0U;
      jam_retries_ = 0U;
      fire_rate_ramp_ = 0.0f;
      prev_gate_open_ = false;
      single_step_active_ = false;
      single_step_elapsed_ms_ = 0U;
      step_holdoff_ms_ = 0U;
      pid_trig_speed_.Reset();
      pid_trig_angle_.Reset();
      feeder_braking_ = false;
      motor_feeder_.Relax();
      return;
    }

    bool heat_allow = false;
    UpdateFeederUnwrapAndHeat(dt, ref_fresh, ref_launch, heat_allow);

    const auto shoot_cmd = static_cast<HelmInfantry::ShootCmd>(sync.shoot_cmd);
    const bool cmd_is_fire = (shoot_cmd == HelmInfantry::ShootCmd::FIRE);
    const bool raw_fire_req =
        ((sync.flags2 & HelmInfantry::HelmCtrlSync::FLAG2_RAW_FIRE_REQ) != 0U);

    if (waiting_release_)
    {
      // 上电、断链或异常后仅在同步在线且观测到扳机释放 (!FLAG2_RAW_FIRE_REQ) 后才解除重锁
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

    // 发射总门控：链路保鲜、纪元回显匹配、已完成松扳机上升沿重武装、指令/机构/Yaw/热量与非锁存故障全部满足
    const bool safe_to_step =
        sync_fresh && (sync.auth_ack == auth_epoch_) && !waiting_release_ &&
        yaw_healthy &&
        ((sync.flags & HelmInfantry::HelmCtrlSync::FLAG_ENABLED) != 0U) &&
        ((sync.flags & HelmInfantry::HelmCtrlSync::FLAG_FRIC_READY) != 0U) &&
        ((sync.flags & HelmInfantry::HelmCtrlSync::FLAG_NECK_FIRE_SAFE) != 0U) &&
        (ref_fresh || param_.allow_ref_offline_bench_test) && heat_allow &&
        (jam_state_ != JamState::FAULT_LATCHED);
    const bool gate_open = safe_to_step && cmd_is_fire;

    float req_hz = 0.0f;
    if (!safe_to_step)
    {
      prev_gate_open_ = false;
      single_step_active_ = false;
      single_step_elapsed_ms_ = 0U;
      step_holdoff_ms_ = 0U;
    }
    else
    {
      step_holdoff_ms_ = (step_holdoff_ms_ > dt_ms) ? (step_holdoff_ms_ - dt_ms) : 0U;
      // Packed wire data may be unaligned; never bind it to clamp's const float&.
      float feed_rate_hz;
      std::memcpy(&feed_rate_hz,
                  reinterpret_cast<const unsigned char*>(&sync) +
                      offsetof(HelmInfantry::HelmCtrlSync, feed_rate_hz),
                  sizeof(feed_rate_hz));
      req_hz = std::clamp(feed_rate_hz, 0.0f, 30.0f);
      const float step_rad =
          (param_.bullets_per_rev > 0U)
              ? ((static_cast<float>(LibXR::TWO_PI) /
                  static_cast<float>(param_.bullets_per_rev)) *
                 param_.trig_reduction_ratio)
              : 0.0f;
      if (gate_open && !prev_gate_open_ && !single_step_active_ &&
          (step_holdoff_ms_ == 0U) && (step_rad > 0.0f) && (req_hz > 0.0f))
      {
        single_step_active_ = true;
        single_step_target_rad_ = trig_total_rad_ + step_rad;
        single_step_elapsed_ms_ = 0U;
      }
      prev_gate_open_ = gate_open;
    }

    const bool step_running = safe_to_step && single_step_active_;
    const bool cont_running =
        gate_open && !single_step_active_ && (step_holdoff_ms_ == 0U);

    if (!step_running && !cont_running)
    {
      // 门控关闭时若已松开扳机，复位重试计数与 FAULT_LATCHED 锁存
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
      BrakeOrRelaxFeeder(dt, fb_trig);
      return;
    }
    if (feeder_braking_)
    {
      pid_trig_speed_.Reset();
      pid_trig_angle_.Reset();
      feeder_braking_ = false;
    }

    if (!StepFeederJamMachine(dt_ms, fb_trig))
    {
      single_step_active_ = false;
      return;
    }

    float out_curr_norm = 0.0f;
    if ((jam_state_ == JamState::CONFIRM) || (jam_state_ == JamState::PROCESS))
    {
      // 退弹阶段采用位置-速度串级 PID 追踪退弹目标角，并清零射频斜坡
      single_step_active_ = false;
      const float omega_sp =
          pid_trig_angle_.Calculate(jam_backoff_target_rad_, trig_total_rad_, dt);
      out_curr_norm = pid_trig_speed_.Calculate(omega_sp, fb_trig.omega, dt);
      fire_rate_ramp_ = 0.0f;
    }
    else if (step_running)
    {
      // 脉冲锁存定角单发步进：窄窗口上升沿触发后完整走完 1 格再刹停，避免被短 fire=OFF 截断
      single_step_elapsed_ms_ += dt_ms;
      const float rem = single_step_target_rad_ - trig_total_rad_;
      if ((rem <= 2.5f) || (single_step_elapsed_ms_ >= 220U))
      {
        single_step_active_ = false;
        // 单发步进完成后等待 350ms 才允许同一触发转入连发；连发速度参数不变
        // Wait 350ms after the single-step completes before the same trigger can enter continuous feeding.
        step_holdoff_ms_ = 350U;
        fire_rate_ramp_ = 0.0f;
        BrakeOrRelaxFeeder(dt, fb_trig);
        return;
      }
      // 上限 450 rad/s 安全低于 200 Hz 解缠绕奈奎斯特极限 (pi / 5ms = 628.3 rad/s)
      const float omega_sp = std::clamp(45.0f * rem, 100.0f, 450.0f);
      fire_rate_ramp_ = 0.0f;
      out_curr_norm = pid_trig_speed_.Calculate(omega_sp, fb_trig.omega, dt);
    }
    else
    {
      // 正常连续供弹阶段对请求射频做斜坡限幅并换算为 M2006 转子目标角速度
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

  /**
   * @brief 轮询上板同步快照与三路裁判系统异步订阅 Topic。
   *        Poll incoming upper-board sync and referee Topic subscribers.
   *
   * @param now_us 当前微秒时间戳。
   *               Current timestamp in microseconds.
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   * @param sync_sub 上板同步异步订阅器。
   *                 Asynchronous subscriber for HelmCtrlSync.
   * @param ref_chassis_sub 裁判底盘功率包异步订阅器。
   *                        Asynchronous subscriber for referee chassis pack.
   * @param ref_launch_sub 裁判发射热量包异步订阅器。
   *                       Asynchronous subscriber for referee launcher pack.
   * @param ref_game_sub 裁判比赛信息包异步订阅器。
   *                     Asynchronous subscriber for referee game pack.
   */
  void PollInputs(
      LibXR::MicrosecondTimestamp now_us, LoopState& state,
      LibXR::Topic::ASyncSubscriber<HelmInfantry::HelmCtrlSync>& sync_sub,
      LibXR::Topic::ASyncSubscriber<Referee::ChassisPack>& ref_chassis_sub,
      LibXR::Topic::ASyncSubscriber<Referee::LauncherPack>& ref_launch_sub,
      LibXR::Topic::ASyncSubscriber<Referee::RobotGameRefereePack>& ref_game_sub)
  {
    if (sync_sub.Available())
    {
      const auto incoming = sync_sub.GetData();
      sync_sub.StartWaiting();
      if (ValidSync(incoming))
      {
        if (incoming.head_boot_id != state.last_head_boot_id)
        {
          // head_boot_id 变化表示上板重启：刷新采样序列并递增
          // auth_epoch_，强制等松扳机重武装
          state.last_head_boot_id = incoming.head_boot_id;
          state.last_sample_seq = incoming.sample_seq;
          state.sync_data = incoming;
          state.has_sync = true;
          state.last_sync_us = now_us;
          auth_epoch_ = NextEpoch(auth_epoch_);
          waiting_release_ = true;
        }
        else if (incoming.sample_seq != state.last_sample_seq)
        {
          // 同一次上板会话内仅按新 sample_seq 更新同步快照与保鲜时间戳
          state.last_sample_seq = incoming.sample_seq;
          state.sync_data = incoming;
          state.has_sync = true;
          state.last_sync_us = now_us;
        }
      }
    }
    if (ref_chassis_sub.Available())
    {
      state.ref_chassis = ref_chassis_sub.GetData();
      state.has_ref_chassis = true;
      state.last_ref_chassis_us = now_us;
      ref_chassis_sub.StartWaiting();
    }
    if (ref_launch_sub.Available())
    {
      state.ref_launch = ref_launch_sub.GetData();
      state.has_ref_launch = true;
      state.last_ref_launch_us = now_us;
      ref_launch_sub.StartWaiting();
    }
    if (ref_game_sub.Available())
    {
      state.ref_game = ref_game_sub.GetData();
      state.has_ref_game = true;
      state.last_ref_game_us = now_us;
      ref_game_sub.StartWaiting();
    }
  }

  /**
   * @brief 执行 1 kHz DM6006 Yaw 轴闭环控制（支持缩头相对锁零、MBC 补偿与 IMU 串级
   * PID）。 Execute 1 kHz DM6006 Yaw closed-loop control (supporting relative-zero stow
   *        lock, MBC compensation, and IMU cascade PID).
   *
   * @param dt 控制周期步长 (s)。
   *           Control step period (s).
   * @param sync_fresh 上板同步链路是否保鲜。
   *                   Whether the upper-board sync link is fresh.
   * @param yaw_active Yaw 轴是否允许激活控制。
   *                   Whether Yaw control is active.
   * @param yaw_lock_rel 是否锁存到缩头相对零位。
   *                     Whether Yaw is locked to the relative stow zero.
   * @param fb_yaw Yaw 电机当前反馈。
   *               Current Yaw motor feedback.
   * @param yaw_pos 当前 Yaw 电机位置 (rad)。
   *                Current Yaw motor position (rad).
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   */
  void StepYawControl(float dt, bool sync_fresh, bool yaw_active, bool yaw_lock_rel,
                      const Motor::Feedback& fb_yaw, float yaw_pos, LoopState& state)
  {
#ifdef ENABLE_CHASSIS_DEBUG
    if (!yaw_active || yaw_lock_rel || !mbc_yaw_valid_)
    {
      ChassisDebug::InvalidateYawEso();
    }
    const float dbg_ref_yaw_dot =
        sync_fresh ? static_cast<float>(state.sync_data.target_yaw_dot_mrad_s) * 0.001f
                   : 0.0f;
    const float dbg_ref_yaw_ddot =
        sync_fresh ? static_cast<float>(state.sync_data.target_yaw_ddot_crad_s2) * 0.01f
                   : 0.0f;
    ChassisDebug::CaptureYawFlags(
        yaw_active, yaw_lock_rel, mbc_yaw_valid_, sync_fresh,
        sync_fresh ? state.sync_data.ins_yaw_gyro_rads : 0.0f, dbg_ref_yaw_dot,
        dbg_ref_yaw_ddot);
#endif
    if (!yaw_active)
    {
      // 分支 1（RELAX）：上板失能、电机掉线或 IMU/锁槽条件均不满足时释放电机并复位控制器
      motor_yaw_.Relax();
      pid_yaw_angle_.Reset();
      pid_yaw_omega_.Reset();
      mbc_.Reset(sync_fresh ? state.sync_data.ins_pit_rad : 0.0f, 0.0f,
                 sync_fresh ? state.sync_data.ins_yaw_gyro_rads : 0.0f);
#ifdef ENABLE_CHASSIS_DEBUG
      ChassisDebug::CaptureYawDrive(fb_yaw.omega, 0.0f, 0.0f, 0.0f, 0U);
#endif
      state.yaw_was_active = false;
      state.yaw_was_lock_rel = false;
      return;
    }

    if (!state.yaw_was_active || (yaw_lock_rel != state.yaw_was_lock_rel))
    {
      // 由失能激活或 IMU/相对锁槽模式互切时清零积分与 ESO 状态，防止跳变冲击
      pid_yaw_angle_.Reset();
      pid_yaw_omega_.Reset();
      mbc_.Reset(state.sync_data.ins_pit_rad, 0.0f, state.sync_data.ins_yaw_gyro_rads);
      state.yaw_was_active = true;
      state.yaw_was_lock_rel = yaw_lock_rel;
    }

    if (yaw_lock_rel)
    {
      // 分支 2（FLAG2_YAW_LOCK_REL 缩头相对锁槽）：按 DM6006 编码器位置锁至
      // yaw_shrink_zero
      const float omega_sp =
          pid_yaw_angle_.Calculate(param_.yaw_shrink_zero, yaw_pos, dt);
      const float torque =
          std::clamp(pid_yaw_omega_.Calculate(omega_sp, fb_yaw.omega, dt),
                     -param_.yaw_torque_max, param_.yaw_torque_max);
#ifdef ENABLE_CHASSIS_DEBUG
      ChassisDebug::CaptureYawDrive(fb_yaw.omega, torque, 0.0f, 0.0f, 1U);
#endif
      if (mbc_yaw_valid_)
      {
        // 同步向 MBC 注入本拍限幅力矩，保持观察器状态与电机实际输出一致
        mbc_.Applied(0.0f, torque);
      }
      DriveYawDM(motor_yaw_, fb_yaw, torque, param_.yaw_mit_kp, param_.yaw_mit_kd,
                 pid_yaw_angle_, pid_yaw_omega_);
    }
    else if (mbc_yaw_valid_)
    {
      // 分支 3a（正常 IMU 闭环 -
      // GimbalMbc/ESO）：解码速度/加速度前馈并做刚体模型补偿与扰动观测
      GimbalMbc::Reference ref{};
      ref.yaw_dot = static_cast<float>(state.sync_data.target_yaw_dot_mrad_s) * 0.001f;
      ref.yaw_ddot = static_cast<float>(state.sync_data.target_yaw_ddot_crad_s2) * 0.01f;
      float out_pit_unused = 0.0f;
      float out_yaw = 0.0f;
      const float yaw_err =
          WrapPi(state.sync_data.target_yaw_rad - state.sync_data.ins_yaw_rad);
      mbc_.Step(dt, 0.0f, yaw_err, state.sync_data.ins_pit_rad, 0.0f,
                state.sync_data.ins_yaw_gyro_rads, 0.0f, fb_yaw.omega, ref, 0.0f,
                out_pit_unused, out_yaw);
      const float torque =
          std::clamp(out_yaw, -param_.yaw_torque_max, param_.yaw_torque_max);
#ifdef ENABLE_CHASSIS_DEBUG
      const auto& terms = mbc_.GetTerms();
      ChassisDebug::CaptureYawDrive(fb_yaw.omega, torque, terms.ff_yaw, terms.fb_yaw, 2U);
#endif
      DriveYawDM(motor_yaw_, fb_yaw, torque, param_.yaw_mit_kp, param_.yaw_mit_kd,
                 pid_yaw_angle_, pid_yaw_omega_);
    }
    else
    {
      // 分支 3b（正常 IMU 闭环 - 串级 PID 回退）：未启用 MBC 时使用 IMU 角度环 +
      // 陀螺速度环串级控制
      const float omega_sp = pid_yaw_angle_.Calculate(state.sync_data.target_yaw_rad,
                                                      state.sync_data.ins_yaw_rad, dt);
      const float torque = std::clamp(
          pid_yaw_omega_.Calculate(omega_sp, state.sync_data.ins_yaw_gyro_rads, dt),
          -param_.yaw_torque_max, param_.yaw_torque_max);
#ifdef ENABLE_CHASSIS_DEBUG
      ChassisDebug::CaptureYawDrive(fb_yaw.omega, torque, 0.0f, 0.0f, 3U);
#endif
      DriveYawDM(motor_yaw_, fb_yaw, torque, param_.yaw_mit_kp, param_.yaw_mit_kd,
                 pid_yaw_angle_, pid_yaw_omega_);
    }
  }

  /**
   * @brief 根据底盘模式与机构姿态计算底盘目标旋转角速度。
   *        Compute the desired chassis angular velocity based on chassis mode and neck
   *        pose.
   *
   * @param ch_dt 底盘控制周期步长 (s)。
   *              Chassis loop step period (s).
   * @param ch_mode 请求的底盘控制模式。
   *                Requested chassis control mode.
   * @param yaw_lock_rel 是否处于大 Yaw 相对锁零模式。
   *                     Whether Yaw relative-zero lock mode is active.
   * @param yaw_pos 当前 Yaw 电机位置 (rad)。
   *                Current Yaw motor position (rad).
   * @param sync_data 最新上板控制同步快照。
   *                  Latest upper-board control sync snapshot.
   * @return 底盘期望角速度 (rad/s)。
   *         Commanded chassis angular velocity (rad/s).
   */
  float ComputeChassisFollowOmega(float ch_dt, HelmInfantry::ChassisMode ch_mode,
                                  bool yaw_lock_rel, float yaw_pos,
                                  const HelmInfantry::HelmCtrlSync& sync_data)
  {
    float vw_c = 0.0f;
    if (ch_mode == HelmInfantry::ChassisMode::FOLLOW)
    {
      if ((sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U)
      {
        // 正常随动：按缩头 (LAY) / 抬头 (STAND) 选择对应 Yaw 零点做死区外 PID 随动
        const float follow_zero = (static_cast<HelmInfantry::NeckCmd>(
                                       sync_data.neck_cmd) == HelmInfantry::NeckCmd::LAY)
                                      ? param_.yaw_shrink_zero
                                      : param_.yaw_follow_zero;
        const float follow_err = WrapPi(yaw_pos - follow_zero);
        const float abs_err = std::fabs(follow_err);
        if (abs_err > param_.follow_deadband)
        {
          // Subtract the deadband magnitude before applying proportional control.
          // This makes the command continuous when the error exits the deadband.
          const float effective_err =
              std::copysign(abs_err - param_.follow_deadband, follow_err);
          vw_c = param_.follow_sign * pid_follow_.Calculate(0.0f, effective_err, ch_dt);
        }
        else
        {
          pid_follow_.Reset();
        }
      }
      else if (yaw_lock_rel)
      {
        // 缩头锁槽且暂未允许随动时，透传上板 vw_rads 直接转向
        pid_follow_.Reset();
        vw_c = sync_data.vw_rads;
      }
      else
      {
        pid_follow_.Reset();
      }
    }
    else if (ch_mode == HelmInfantry::ChassisMode::INDEPENDENT)
    {
      // 独立模式：不运行随动环，直接透传上板角速度指令
      vw_c = sync_data.vw_rads;
    }
    else if (ch_mode == HelmInfantry::ChassisMode::ROTOR)
    {
      if (yaw_lock_rel)
      {
        // 缩头相对锁槽期间禁止小陀螺自旋，透传上板 vw_rads 转向
        pid_follow_.Reset();
        vw_c = sync_data.vw_rads;
      }
      else if (static_cast<HelmInfantry::NeckCmd>(sync_data.neck_cmd) ==
               HelmInfantry::NeckCmd::LAY)
      {
        // 缩头姿态下抑制小陀螺自旋；若允许随动则收敛到缩头锁槽零点，否则保持零角速度
        if ((sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U)
        {
          const float follow_err = WrapPi(yaw_pos - param_.yaw_shrink_zero);
          const float abs_err = std::fabs(follow_err);
          if (abs_err > param_.follow_deadband)
          {
            // Keep the follow command continuous at the deadband boundary.
            const float effective_err =
                std::copysign(abs_err - param_.follow_deadband, follow_err);
            vw_c = param_.follow_sign * pid_follow_.Calculate(0.0f, effective_err, ch_dt);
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
        // 抬头正常小陀螺：按固定参数角速度持续旋转
        pid_follow_.Reset();
        vw_c = param_.rotor_omega_rads;
      }
    }
    return vw_c;
  }

  /**
   * @brief 执行 500 Hz 半舵底盘逆运动学解算、轮速/舵向 PID 闭环及功率控制限幅下发。
   *        Execute 500 Hz half-helm inverse kinematics, drive/steer PID control, and
   *        PowerControl output limiting.
   *
   * @param ch_dt 底盘控制周期步长 (s)。
   *              Chassis loop step period (s).
   * @param head_enabled 上板是否处于使能态。
   *                     Whether the upper board is enabled.
   * @param drive_all_ok 4 路驱动轮电机是否全部在线正常。
   *                     Whether all 4 drive motors updated successfully.
   * @param steer_all_ok 2 路舵向电机是否全部在线正常。
   *                     Whether both steer motors updated successfully.
   * @param yaw_ok Yaw 电机是否在线正常。
   *               Whether the Yaw motor updated successfully.
   * @param yaw_lock_rel 是否处于大 Yaw 相对锁零模式。
   *                     Whether Yaw relative-zero lock mode is active.
   * @param ref_chassis_fresh 底盘裁判功率包是否保鲜。
   *                          Whether the chassis referee link is fresh.
   * @param yaw_pos 当前 Yaw 电机位置 (rad)。
   *                Current Yaw motor position (rad).
   * @param fb_drive 4 路驱动轮电机反馈数组。
   *                 Array of 4 drive motor feedbacks.
   * @param fb_steer 2 路舵向电机反馈数组。
   *                 Array of 2 steer motor feedbacks.
   * @param state 主循环状态只读引用。
   *              Const reference to the main loop state.
   */
  void StepChassis500Hz(float ch_dt, bool head_enabled, bool drive_all_ok,
                        bool steer_all_ok, bool yaw_ok, bool yaw_lock_rel,
                        bool ref_chassis_fresh, float yaw_pos,
                        const Motor::Feedback fb_drive[4],
                        const Motor::Feedback fb_steer[2], const LoopState& state)
  {
    const auto ch_mode =
        static_cast<HelmInfantry::ChassisMode>(state.sync_data.chassis_mode);
    // 需上板使能、非 RELAX 模式，且 4 路驱动 + 2 路舵向 + Yaw 电机全部在线
    const bool chassis_active = head_enabled &&
                                (ch_mode != HelmInfantry::ChassisMode::RELAX) &&
                                drive_all_ok && steer_all_ok && yaw_ok;

    if (!chassis_active)
    {
#ifdef ENABLE_CHASSIS_DEBUG
      const float zero_targets[4]{};
      ChassisDebug::CaptureDrive(false, false, 0.0f, zero_targets);
      ChassisDebug::CaptureChassisMode(static_cast<uint32_t>(ch_mode), false, 0.0f);
#endif
      ResetChassisPids();
      for (size_t i = 0; i < 4U; ++i)
      {
        drives_[i]->Relax();
      }
      for (size_t i = 0; i < 2U; ++i)
      {
        steers_[i]->Relax();
      }
      return;
    }

    // 先算底盘模式角速度（修掉旧工程慢一拍 bug），再投影速度与求逆解
    const float vw_c =
        ComputeChassisFollowOmega(ch_dt, ch_mode, yaw_lock_rel, yaw_pos, state.sync_data);

#ifdef ENABLE_CHASSIS_DEBUG
    bool follow_allow = false;
    float follow_error = 0.0f;
    if (ch_mode == HelmInfantry::ChassisMode::FOLLOW)
    {
      follow_allow =
          (state.sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW) != 0U;
      const auto neck_cmd = static_cast<HelmInfantry::NeckCmd>(state.sync_data.neck_cmd);
      const float follow_zero = neck_cmd == HelmInfantry::NeckCmd::LAY
                                    ? param_.yaw_shrink_zero
                                    : param_.yaw_follow_zero;
      follow_error = WrapPi(yaw_pos - follow_zero);
    }
    ChassisDebug::CaptureChassisMode(static_cast<uint32_t>(ch_mode), follow_allow,
                                     follow_error);
#endif

    // 云台系 (vx, vy) 投影到底盘系 (R(+rel_yaw))
    const float rel_yaw = WrapPi(yaw_pos - param_.yaw_forward_zero);
    const float c_y = std::cos(rel_yaw);
    const float s_y = std::sin(rel_yaw);
    const float vx_c = state.sync_data.vx_mps * c_y - state.sync_data.vy_mps * s_y;
    const float vy_c = state.sync_data.vx_mps * s_y + state.sync_data.vy_mps * c_y;

    // 2 舵轮逆解（含静止保持当前舵角、90 度就近反转滞回与余弦速度投影）
    const float helm_mount[2] = {param_.helm_mount_0, param_.helm_mount_1};
    const float helm_zero[2] = {param_.helm_zero_0, param_.helm_zero_1};
    float speed_helm[2]{};
    LibXR::CycleValue<float> target_steer_abs[2]{};
    // 仅旋转指令参与滞回，平移不会锁存旋转状态。
    const float omega = std::fabs(vw_c);
    const float center = param_.low_omega_deadband;
    const float half_width = std::clamp(param_.low_omega_hyst, 0.0f, center);
    rotating_ = rotating_ ? (omega > 0.0f && omega >= center - half_width)
                          : (omega > center + half_width);
    const bool is_moving = (std::hypot(vx_c, vy_c) > param_.low_speed_deadband) || rotating_;

    for (size_t i = 0; i < 2U; ++i)
    {
      const float vxi = vx_c - vw_c * param_.chassis_radius * std::sin(helm_mount[i]);
      const float vyi = vy_c + vw_c * param_.chassis_radius * std::cos(helm_mount[i]);
      const float mag = std::hypot(vxi, vyi);
      const float cur_rel =
          WrapPi(static_cast<float>(fb_steer[i].abs_angle) - helm_zero[i]);

      if (!is_moving || (mag <= 0.01f))
      {
        // 静止时保持当前舵角和反转滞回状态，避免重新起步时重复换向。
        speed_helm[i] = 0.0f;
        target_steer_abs[i] = fb_steer[i].abs_angle;
      }
      else
      {
        const float desired_rel = -std::atan2(vyi, vxi);
        const float raw_diff = WrapPi(desired_rel - cur_rel);
        // 超过 90° + 滞回窗口时切换轮速反号并转角取反方向，低于 90° - 滞回窗口恢复正向
        if (!steer_flipped_[i] && (std::fabs(raw_diff) > (static_cast<float>(M_PI_2) +
                                                          param_.steer_flip_hyst_rad)))
        {
          steer_flipped_[i] = true;
        }
        else if (steer_flipped_[i] &&
                 (std::fabs(raw_diff) <
                  (static_cast<float>(M_PI_2) - param_.steer_flip_hyst_rad)))
        {
          steer_flipped_[i] = false;
        }

        const float final_rel = steer_flipped_[i]
                                    ? WrapPi(desired_rel + static_cast<float>(M_PI))
                                    : desired_rel;
        const float err = WrapPi(final_rel - cur_rel);
        // 通过 LibXR::CycleValue<float> 归一到 [0, 2π)，配合周期角度 PID 走最短弧跟踪
        target_steer_abs[i] = LibXR::CycleValue<float>(final_rel + helm_zero[i]);
        // 舵向尚未对准期间按 cos(err) >= 0 衰减轮速投影，防止横向拖胎
        const float cos_scale = std::max(0.0f, std::cos(err));
        speed_helm[i] = (steer_flipped_[i] ? -mag : mag) * cos_scale;
      }
    }

    // 2 全向轮逆解（取轮面切向滚动分量）
    const float omni_mount[2] = {param_.omni_mount_0, param_.omni_mount_1};
    float speed_omni[2]{};
    // 与舵轮共用静止判定，死区内两路全向轮目标速度也保持为零。
    if (is_moving)
    {
      for (size_t i = 0; i < 2U; ++i)
      {
        speed_omni[i] = vw_c * param_.chassis_radius - vx_c * std::sin(omni_mount[i]) +
                        vy_c * std::cos(omni_mount[i]);
      }
    }

    // 转子目标角速度 (rad/s): [0]=舵0(0x201), [1]=全向0(0x202), [2]=舵1(0x203),
    // [3]=全向1(0x204)
    float target_drive_omega[4]{};
    target_drive_omega[0] =
        speed_helm[0] / param_.helm_wheel_radius * param_.helm_reduction_ratio;
    target_drive_omega[1] =
        speed_omni[0] / param_.omni_wheel_radius * param_.omni_reduction_ratio;
    target_drive_omega[2] =
        speed_helm[1] / param_.helm_wheel_radius * param_.helm_reduction_ratio;
    target_drive_omega[3] =
        speed_omni[1] / param_.omni_wheel_radius * param_.omni_reduction_ratio;

#ifdef ENABLE_CHASSIS_DEBUG
    ChassisDebug::CaptureDrive(true, is_moving, vw_c, target_drive_omega);
#endif

    float drive_curr_norm[4]{};
    float drive_lsb[4]{};
    float drive_rpm[4]{};
    float drive_err_rpm[4]{};
    for (size_t i = 0; i < 4U; ++i)
    {
      drive_curr_norm[i] = std::clamp(
          pid_drive_[i].Calculate(target_drive_omega[i], fb_drive[i].omega, ch_dt), -1.0f,
          1.0f);
      drive_lsb[i] = drive_curr_norm[i] * RM_MAX_LSB;
      drive_rpm[i] = fb_drive[i].velocity;
      drive_err_rpm[i] =
          target_drive_omega[i] * 60.0f / static_cast<float>(LibXR::TWO_PI) -
          fb_drive[i].velocity;
    }

    float steer_curr_norm[2]{};
    for (size_t i = 0; i < 2U; ++i)
    {
      const float steer_omega_sp = pid_steer_angle_[i].Calculate(
          target_steer_abs[i], fb_steer[i].abs_angle, ch_dt);
      steer_curr_norm[i] = std::clamp(
          pid_steer_omega_[i].Calculate(steer_omega_sp, fb_steer[i].omega, ch_dt), -1.0f,
          1.0f);
    }

    // 先送入 3508 反馈做 RLS 参数更新，再对 4 颗 3508
    // 做功率限幅出口（舵向不计入功率限制）
    float fb_drive_lsb[4]{};
    for (size_t i = 0; i < 4U; ++i)
    {
      fb_drive_lsb[i] = fb_drive[i].torque * 52437.5f;
    }
    power_control_.SetMotorData3508(fb_drive_lsb, drive_rpm);
    power_control_.CalculatePowerControlParam();
    power_control_.SetMotorData3508(drive_lsb, drive_rpm, drive_err_rpm);

    // 裁判底盘包保鲜时按功率上限与缓冲能量误差调节可用功率，超电在线且余量充足时追加加成
    float max_power = param_.offline_power_limit_w;
    if (ref_chassis_fresh && (state.ref_chassis.rs.chassis_power_limit > 0U))
    {
      const float base_limit =
          static_cast<float>(state.ref_chassis.rs.chassis_power_limit);
      const float buf_adjust = (static_cast<float>(state.ref_chassis.power_buffer) -
                                param_.power_buffer_target_j) *
                               param_.power_buffer_gain;
      max_power = std::max(10.0f, base_limit + std::max(-base_limit * 0.5f, buf_adjust));
    }
    if (power_control_.IsOnline() &&
        (power_control_.GetCapEnergy() > param_.cap_boost_min_ratio))
    {
      max_power += param_.cap_boost_power_w;
    }

    // 触发限功率时将 PowerControl 返回的 LSB 电流按 RM_MAX_LSB 归一化并限幅至 [-1, 1]
    power_control_.OutputLimit(max_power);
    const auto pwr_out = power_control_.GetPowerControlData();
    if (pwr_out.is_power_limited)
    {
      for (size_t i = 0; i < 4U; ++i)
      {
        const float limited_norm = pwr_out.new_output_current_3508[i] / RM_MAX_LSB;
        drive_curr_norm[i] =
            std::isfinite(limited_norm) ? std::clamp(limited_norm, -1.0f, 1.0f) : 0.0f;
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

  /**
   * @brief 打包并发布 200 Hz 下板状态与裁判转发快照 HelmBaseStatus 至上板。
   *        Pack and publish the 200 Hz HelmBaseStatus snapshot and referee relay fields
   *        to the upper board.
   *
   * @param now_us 当前微秒时间戳。
   *               Current timestamp in microseconds.
   * @param yaw_healthy 大 Yaw 电机是否健康在线。
   *                    Whether the Yaw motor is healthy and online.
   * @param ref_launch_fresh 发射裁判包是否保鲜。
   *                         Whether the launcher referee link is fresh.
   * @param ref_game_fresh 比赛裁判包是否保鲜。
   *                       Whether the game referee link is fresh.
   * @param yaw_pos 当前 Yaw 电机相对位置 (rad)。
   *                Current Yaw motor position (rad).
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   */
  void PublishBaseStatus(LibXR::MicrosecondTimestamp now_us, bool yaw_healthy,
                         bool ref_launch_fresh, bool ref_game_fresh, float yaw_pos,
                         LoopState& state)
  {
    state.status_seq = static_cast<uint16_t>(
        (state.status_seq == 65535U) ? 1U : (state.status_seq + 1U));
    HelmInfantry::HelmBaseStatus st{};
    st.proto_ver = HelmInfantry::PROTO_VERSION;
    st.base_boot_id = state.base_boot_id;
    st.status_seq = state.status_seq;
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
      st.robot_id = state.ref_game.robot_status.robot_id;
      st.game_progress = state.ref_game.game_status.game_progress;
      st.shot_seq = state.ref_game.shot_seq;
      st.bullet_speed = std::isfinite(state.ref_game.launcher_data.bullet_speed)
                            ? state.ref_game.launcher_data.bullet_speed
                            : 0.0f;
    }
    else if (ref_launch_fresh)
    {
      st.robot_id = state.ref_launch.rs.robot_id;
    }
    topic_base_status_.Publish(st, now_us);
  }

  /**
   * @brief 下板 1 kHz 主控制循环线程体，统一调度输入轮询、1 kHz Yaw、500 Hz 底盘及 200 Hz
   * 拨弹与状态反馈。 Main 1 kHz lower-board thread scheduling input polling, 1 kHz Yaw
   * control, 500 Hz chassis kinematics/power limiting, and 200 Hz feeder/status loop.
   */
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

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    LoopState state{};
    state.base_boot_id = DeriveBootId();
    state.last_step_us = LibXR::Timebase::GetMicroseconds();
    auth_epoch_ = state.base_boot_id;

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      PollInputs(now_us, state, sync_sub, ref_chassis_sub, ref_launch_sub, ref_game_sub);
      const float dt = ComputeDt(now_us, state.last_step_us);
      state.chassis_dt_acc += dt;

      // 判定上下板同步快照与三路裁判数据是否仍在各自超时窗口内
      const bool sync_fresh =
          state.has_sync &&
          ((now_us - state.last_sync_us).ToMillisecond() <= param_.ctrl_sync_timeout_ms);
      const bool ref_chassis_fresh =
          state.has_ref_chassis &&
          ((now_us - state.last_ref_chassis_us).ToMillisecond() <= param_.ref_timeout_ms);
      const bool ref_launch_fresh =
          state.has_ref_launch &&
          ((now_us - state.last_ref_launch_us).ToMillisecond() <= param_.ref_timeout_ms);
      const bool ref_game_fresh =
          state.has_ref_game &&
          ((now_us - state.last_ref_game_us).ToMillisecond() <= param_.ref_timeout_ms);

      if (!sync_fresh)
      {
        // 超时沿递增 auth_epoch_ 并置位 waiting_release_；下文 head_enabled 置 false
        // 触发安全释放
        if (state.link_was_fresh)
        {
          auth_epoch_ = NextEpoch(auth_epoch_);
          state.link_was_fresh = false;
        }
        waiting_release_ = true;
      }
      else
      {
        state.link_was_fresh = true;
      }

      // 更新电机反馈
      bool drive_all_ok = true;
      bool drive_ok[4]{};
      Motor::Feedback fb_drive[4]{};
      for (size_t i = 0; i < 4U; ++i)
      {
        drive_ok[i] = (drives_[i]->Update() == LibXR::ErrorCode::OK);
        if (!drive_ok[i])
        {
          drive_all_ok = false;
        }
        fb_drive[i] = drives_[i]->GetFeedback();
      }

      bool steer_all_ok = true;
      bool steer_ok[2]{};
      Motor::Feedback fb_steer[2]{};
      for (size_t i = 0; i < 2U; ++i)
      {
        steer_ok[i] = (steers_[i]->Update() == LibXR::ErrorCode::OK);
        if (!steer_ok[i])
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
          ((state.sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_ENABLED) != 0U);
      const bool imu_valid =
          sync_fresh &&
          ((state.sync_data.flags & HelmInfantry::HelmCtrlSync::FLAG_IMU_VALID) != 0U);
      const bool yaw_lock_rel = ((state.sync_data.flags2 &
                                  HelmInfantry::HelmCtrlSync::FLAG2_YAW_LOCK_REL) != 0U);
      // 缩头相对锁槽模式使用 DM6006 编码器反馈，不依赖上板 IMU 数据有效
      const bool yaw_active = head_enabled && yaw_ok && (yaw_lock_rel || imu_valid);

#ifdef ENABLE_CHASSIS_DEBUG
      const float target = sync_fresh ? state.sync_data.target_yaw_rad : 0.0f;
      const float imu = imu_valid ? state.sync_data.ins_yaw_rad : 0.0f;
      ChassisDebug::CaptureYawAngles(target, imu, imu_valid ? WrapPi(target - imu) : 0.0f,
                                     yaw_ok ? yaw_pos : 0.0f);
      ChassisDebug::CaptureMotorOnline(drive_ok, steer_ok, yaw_ok, yaw_healthy,
                                       feeder_online_);
      const auto& fb_feeder = motor_feeder_.GetFeedback();
      ChassisDebug::CaptureFeeder(
          pid_trig_speed_.LastFeedback() + pid_trig_speed_.LastError(), fb_feeder.omega,
          last_trig_curr_norm_, fb_feeder.torque, fb_feeder.temp, trig_total_rad_,
          virtual_heat_, heat_limit_, heat_reserve_, fire_rate_ramp_, bullet_count_,
          static_cast<uint32_t>(jam_state_), jam_retries_, overheated_, feeder_braking_,
          single_step_active_, waiting_release_, fb_feeder.state, fb_feeder.error_id);
#endif
      StepYawControl(dt, sync_fresh, yaw_active, yaw_lock_rel, fb_yaw, yaw_pos, state);

      if ((state.chassis_div++ & 1U) == 0U)
      {
        float ch_dt = state.chassis_dt_acc;
        state.chassis_dt_acc = 0.0f;
        if (!std::isfinite(ch_dt) || (ch_dt <= 0.0f) || (ch_dt > 0.05f))
        {
          ch_dt = 0.002f;
        }
        StepChassis500Hz(ch_dt, head_enabled, drive_all_ok, steer_all_ok, yaw_ok,
                         yaw_lock_rel, ref_chassis_fresh, yaw_pos, fb_drive, fb_steer,
                         state);
      }

      if ((state.slow_div++ % 5U) == 0U)
      {
        UpdateFeederSlow(sync_fresh, state.sync_data, ref_launch_fresh, state.ref_launch,
                         yaw_healthy, 5U);
        PublishBaseStatus(now_us, yaw_healthy, ref_launch_fresh, ref_game_fresh, yaw_pos,
                          state);
      }

      thread_.SleepUntil(last_wake, 1);
    }
  }

  Motor*
      drives_[4];  ///< 4 路 3508 驱动轮电机指针数组 Array of 4x 3508 drive motor pointers
  Motor* steers_[2];     ///< 2 路 GM6020 舵向电机指针数组 Array of 2x GM6020 steer motor
                         ///< pointers
  Motor& motor_yaw_;     ///< Yaw 轴 DM6006 电机引用 Yaw DM6006 motor reference
  Motor& motor_feeder_;  ///< 拨弹 M2006 电机引用 Feeder M2006 motor reference
  PowerControl&
      power_control_;  ///< 功率控制与超电管理模块引用 PowerControl module reference
  Param param_;        ///< 下板参数配置副本 Copy of lower-board configuration parameters

 public:
  LibXR::PID<float> pid_yaw_angle_;  ///< Yaw 角度环 PID Yaw angle PID controller
  LibXR::PID<float> pid_yaw_omega_;  ///< Yaw 角速度环 PID Yaw rate PID controller
  LibXR::PID<float> pid_follow_;     ///< 底盘随动环 PID Chassis follow PID controller
  LibXR::PID<float>
      pid_drive_[4];  ///< 4 路驱动轮速度 PID 数组 Array of 4x drive speed PIDs
  LibXR::PID<float>
      pid_steer_angle_[2];  ///< 2 路舵向角度 PID 数组 Array of 2x steer angle PIDs
  LibXR::PID<float>
      pid_steer_omega_[2];  ///< 2 路舵向速度 PID 数组 Array of 2x steer rate PIDs
  LibXR::PID<float> pid_trig_speed_;  ///< 拨弹速度 PID Feeder speed PID controller
  LibXR::PID<float> pid_trig_angle_;  ///< 退弹角度 PID Feeder jam-backoff PID controller

 private:
  GimbalMbc mbc_;  ///< Yaw 轴动量观察器补偿器 Momentum-based disturbance compensator
  bool mbc_yaw_valid_ =
      false;  ///< Yaw 轴 MBC 参数有效性标志 Whether Yaw MBC parameters are valid

  LibXR::Topic
      topic_ctrl_sync_;  ///< 上下板控制同步接收 Topic Cross-board ctrl sync Topic
  LibXR::Topic topic_base_status_;  ///< 下板状态发布 Topic Base status publish Topic
  LibXR::Thread thread_;  ///< 下板 1 kHz 主控制线程 Main 1 kHz lower-board control thread

  bool rotating_ = false;  ///< 旋转启停滞回状态
  bool steer_flipped_[2]{
      false,
      false};  ///< 2 路舵轮 90 度反转滞回状态标志 90-deg flip states for 2x steer wheels

  // 拨弹与授权状态 / Feeder & authorization states
  bool trig_unwrap_init_ =
      false;  ///< 拨弹编码器解缠绕初始化标志 Feeder unwrap initialized flag
  float last_trig_abs_ =
      0.0f;  ///< 上次拨弹电机绝对编码器角度 (rad) Previous feeder abs angle (rad)
  float trig_total_rad_ =
      0.0f;  ///< 拨弹电机累计连续角度 (rad) Unwrapped total feeder angle (rad)
  bool has_bullet_baseline_ =
      false;  ///< 计弹基准角度已建立标志 Bullet counting baseline flag
  float furthest_rad_ =
      0.0f;  ///< 拨弹正向到达的最远累计角 (rad) Furthest forward feeder angle (rad)
  float partial_bullet_rad_ =
      0.0f;  ///< 不足一发弹丸的剩余行程 (rad) Accumulated partial bullet angle (rad)
  uint16_t bullet_count_ = 0U;   ///< 累计估算发弹数 Estimated fired bullet count
  float virtual_heat_ = 0.0f;    ///< 本地估算枪口虚拟热量 Virtual muzzle heat estimate
  float heat_limit_ = 200.0f;    ///< 当前枪口热量上限 Current muzzle heat limit
  float heat_reserve_ = 200.0f;  ///< 当前剩余热量余量 Current remaining heat margin
  bool overheated_ = false;      ///< 热量超限禁发标志 Overheat firing lockout flag
  bool feeder_online_ = false;   ///< 拨弹电机在线标志 Feeder motor online flag
  bool feeder_braking_ = false;  ///< 停火主动刹车激活标志 Feeder active-braking flag
  uint8_t auth_epoch_ = 1U;  ///< 当前发射授权纪元号 Current firing re-authorization epoch
  bool waiting_release_ = true;  ///< 等待松扳机重锁标志 Waiting for trigger release flag

  JamState jam_state_ = JamState::NORMAL;  ///< 当前卡弹处理状态 Current feeder jam state
  uint32_t jam_timer_ms_ = 0U;  ///< 卡弹/退弹阶段计时器 (ms) Jam/backoff phase timer (ms)
  uint8_t jam_retries_ = 0U;    ///< 连续退弹重试计数 Consecutive jam retry count
  float jam_motion_ref_rad_ =
      0.0f;  ///< 堵转监控参考角度 (rad) Reference angle for motion progress check (rad)
  float jam_backoff_target_rad_ =
      0.0f;  ///< 退弹反转目标累计角 (rad) Target unwrapped angle for jam backoff (rad)
  float fire_rate_ramp_ = 0.0f;  ///< 斜坡限速后的射频 (Hz) Ramped firing frequency (Hz)
  bool prev_gate_open_ = false;  ///< 上一慢环周期的开火门控状态 Previous gate_open flag
  bool single_step_active_ = false;  ///< 定角单发步进激活标志 Single-step active flag
  float single_step_target_rad_ = 0.0f;  ///< 单发步进目标累计角 (rad) Single-step target angle
  uint32_t single_step_elapsed_ms_ = 0U;  ///< 单发步进已耗时 (ms) Single-step elapsed time
  uint32_t step_holdoff_ms_ = 0U;  ///< 单发防双发冷却倒计时 (ms) Single-step holdoff timer
  float last_trig_curr_norm_ = 0.0f;  ///< 上次下发的拨弹归一化电流 [-1, 1] Last commanded
                                      ///< normalized feeder current
};
