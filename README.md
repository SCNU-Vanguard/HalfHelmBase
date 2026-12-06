# HalfHelmBase

## 1. 模块作用 / Purpose

`HalfHelmBase` 是 2026 半舵缩头步兵的下板控制模块。它在构造时创建主控制线程 `half_helm_base`（默认栈深 `2048`，优先级 `LibXR::Thread::Priority::HIGH`），以 1 kHz 周期轮询跨板同步快照与裁判系统 Topic，执行 1 kHz DM6006 大 Yaw 轴闭环控制、500 Hz（2 分频）两舵轮加两全向轮半舵底盘逆解算与 `PowerControl` 功率限制，以及 200 Hz（5 分频）M2006 拨弹安全门控、虚拟热量估计、卡弹退弹保护与 `HelmBaseStatus` 状态发布。

`HalfHelmBase` is the lower-board controller Module for the 2026 half-helm infantry robot. On construction, it creates the main control thread `half_helm_base` (default stack depth `2048`, priority `LibXR::Thread::Priority::HIGH`), polling the cross-board synchronization snapshot and referee Topics at 1 kHz while running a 1 kHz DM6006 Yaw loop, a 500 Hz (2-tick divider) 2-steer plus 2-omni half-helm inverse kinematics and `PowerControl` power-limiting loop, and a 200 Hz (5-tick divider) M2006 feeder gating, virtual heat estimation, jam recovery, and `HelmBaseStatus` publishing loop.

## 2. 控制路径与约定 / Control Paths and Conventions

跨板同步校验与超时回退：`ValidSync` 检查 `proto_ver == HelmInfantry::PROTO_VERSION`（`1`）、`head_boot_id != 0` 以及全部浮点控制量的有限性。`PollInputs` 在检测到 `head_boot_id` 变化（上板重启）或同一会话内 `sample_seq` 更新时刷新 `sync_data` 与接收时间戳；当 `head_boot_id` 变化或跨板同步超过 `ctrl_sync_timeout_ms`（默认 `20` ms）由保鲜转为超时时，模块递增授权纪元 `auth_epoch_`（在 `1..255` 间回绕）并置位 `waiting_release_`。一旦链路超时，`head_enabled` 转为 `false`，DM6006 Yaw 与底盘 4 路驱动加 2 路舵向电机执行 `Relax()`，M2006 拨弹电机经主动刹车后释放失能。

DM6006 Yaw 三分支控制：`yaw_active` 要求 `head_enabled`、`motor_yaw_` 更新正常，且满足相对锁槽标志 `FLAG2_YAW_LOCK_REL` 或头部 IMU 有效标志 `FLAG_IMU_VALID`。`StepYawControl` 在失能与使能切换或 IMU 与相对锁槽模式互切时复位角度与角速度 PID 及 `GimbalMbc` 状态，并通过 `HelmInfantry::DriveDMMotorCmd` 按达妙电机状态机下发 `MODE_MIT` 力矩指令（温度高于 90 °C 失能，状态为 `0` 使能，非 `1` 清错）。未激活时走释放分支，调用 `motor_yaw_.Relax()` 并复位控制器；`FLAG2_YAW_LOCK_REL` 置位时走缩头相对锁槽分支，在电机编码器坐标系下用 `pid_yaw_angle_` 与 `pid_yaw_omega_` 将 `yaw_pos` 闭环锁定至 `yaw_shrink_zero`，若启用 `GimbalMbc` 则同步调用 `mbc_.Applied(0.0f, torque)`；其余激活情况走正常 IMU 闭环分支，当 `param.mbc.enable_yaw` 为 `true` 且 `GimbalMbc::Valid(param.mbc)` 成立时，将 `target_yaw_dot_mrad_s`（单位 `0.001 rad/s`）与 `target_yaw_ddot_crad_s2`（单位 `0.01 rad/s^2`）解码为前馈并运行刚体模型补偿与扩张状态观测器（ESO），否则回退为追踪 `target_yaw_rad`、`ins_yaw_rad` 与 `ins_yaw_gyro_rads` 的串级 PID，力矩输出均限幅至 `±yaw_torque_max`。

底盘随动角速度计算：`ComputeChassisFollowOmega` 根据 `chassis_mode`、`neck_cmd` 与 `FLAG2_YAW_LOCK_REL` 计算底盘期望角速度 `vw_c`。在 `FOLLOW` 模式下，若 `FLAG_FOLLOW_ALLOW` 置位，则在缩头命令 `NeckCmd::LAY` 时以 `yaw_shrink_zero`、抬头命令 `NeckCmd::STAND` 时以 `yaw_follow_zero` 为目标，在 `follow_deadband` 之外输出 `follow_sign * pid_follow_`；若未允许随动且处于 `yaw_lock_rel`，则透传 `sync_data.vw_rads`。在 `INDEPENDENT` 模式下直接透传 `sync_data.vw_rads`。在 `ROTOR` 模式下，若处于 `yaw_lock_rel` 则禁止小陀螺自旋并透传 `sync_data.vw_rads`；若 `neck_cmd` 为 `NeckCmd::LAY` 则抑制自旋，并在 `FLAG_FOLLOW_ALLOW` 置位时对齐 `yaw_shrink_zero`，否则输出 `0`；仅在非锁槽且非缩头姿态时输出 `rotor_omega_rads`。

500 Hz 半舵底盘逆解与功率控制：`StepChassis500Hz` 在 `head_enabled`、非 `RELAX` 模式且 4 路驱动轮、2 路舵向电机与 Yaw 电机全部在线时激活，否则复位底盘 PID 并释放全部轮驱与舵向电机。激活时先通过 `ComputeChassisFollowOmega` 求取 `vw_c`，再以 `rel_yaw = WrapPi(yaw_pos - yaw_forward_zero)` 通过 `R(+rel_yaw)` 将云台系速度 `(vx_mps, vy_mps)` 投影至底盘系 `(vx_c, vy_c)`。2 路舵轮分别合成轮心速度向量 `(vxi, vyi)`，当平动与旋转均在死区内或轮速幅值不大于 `0.01` m/s 时保持当前反馈舵角 `fb_steer[i].abs_angle`、输出零轮速并在整车静止时清零反转标志；运动时由 `-atan2(vyi, vxi)` 计算目标舵角，配合 `π/2 ± steer_flip_hyst_rad` 滞回窗口判定 90 度就近反转，经 `LibXR::CycleValue<float>(final_rel + helm_zero[i])` 归一至 `[0, 2π)` 后送入舵向角度-速度串级 PID，同时轮速乘以 `max(0.0f, cos(err))` 做方向对准衰减。2 路全向轮直接取切向速度投影 `vw_c * chassis_radius - vx_c * sin(mount) + vy_c * cos(mount)`。四路驱动轮依次映射为舵 0（`0x201`）、全向 0（`0x202`）、舵 1（`0x203`）、全向 1（`0x204`）。功控阶段先将实测 3508 转矩换算为电流 LSB（`torque * 52437.5f`）与转速送入 `power_control_` 运行 RLS 模型更新，再送入期望电流 `drive_curr_norm * 16384.0f`、转速与转速误差调用 `OutputLimit(max_power)`；其中 `max_power` 在底盘裁判包有效时取 `chassis_power_limit + (power_buffer - power_buffer_target_j) * power_buffer_gain`（下限为 `10` W 且调整量不低于基础限值的 `-50%`），掉线时取 `offline_power_limit_w`，超级电容在线且剩余能量比高于 `cap_boost_min_ratio` 时再叠加 `cap_boost_power_w`。若触发限幅，将 `new_output_current_3508[i] / 16384.0f` 限幅至 `[-1, 1]` 后以 `MODE_CURRENT` 下发，舵向 GM6020 不参与功率限幅。

200 Hz M2006 拨弹门控、热量与卡弹恢复：`UpdateFeederSlow` 首先检查 `motor_feeder_` 在线状态与反馈有限性，异常时递增 `auth_epoch_` 并重新要求松扳机。在进入发射门控前，`UpdateFeederUnwrapAndHeat` 先对 `abs_angle` 做 `WrapPi` 增量解缠绕，使停火滑行阶段的转角也计入 `bullet_count_` 与 `virtual_heat_`（排除 `CONFIRM` 与 `PROCESS` 退弹阶段），并按裁判冷却值（掉线兜底 `10/s`）持续冷却，在发射裁判包保鲜时取裁判热量与虚拟热量较大值上对齐，按 `(heat_limit_ - heat_margin) - virtual_heat_ >= heat_per_shot` 输出热量许可 `heat_allow`。`waiting_release_` 仅在 `sync_fresh` 且扳机未按下（`!FLAG2_RAW_FIRE_REQ`）时清除。`gate_open` 要求同步保鲜、`auth_ack == auth_epoch_`、`!waiting_release_`、`shoot_cmd == FIRE`、`yaw_healthy`（在线、使能且温度不超过 90 °C）、`FLAG_ENABLED`、`FLAG_FRIC_READY`、`FLAG_NECK_FIRE_SAFE`、裁判在线或开启 `allow_ref_offline_bench_test`、`heat_allow` 且未处于 `FAULT_LATCHED`。门控关闭时由 `BrakeOrRelaxFeeder` 在转速高于 `stop_release_rotor_rpm` 时闭环零速刹车，降至阈值以下后释放电机；门控开启时 `StepFeederJamMachine` 以转矩阈值 `jam_torque_threshold` 或电流阈值 `jam_curr_norm_threshold` 触发 `NORMAL -> SUSPECT -> CONFIRM -> PROCESS -> NORMAL` 状态机，连续重试达 `max_jam_retries` 则进入 `FAULT_LATCHED` 直至松开扳机清除，正常供弹阶段按 `fire_rate_ramp` 对限制在 `[0, 30]` Hz 的请求射频做斜坡规划。

Cross-board synchronization validation and timeout fallback: `ValidSync` checks `proto_ver == HelmInfantry::PROTO_VERSION` (`1`), non-zero `head_boot_id`, and finiteness of all floating-point control fields. `PollInputs` refreshes `sync_data` and the receive timestamp when `head_boot_id` changes (upper-board reboot) or `sample_seq` advances within a session; on an upper-board reboot or a fresh-to-timeout link drop exceeding `ctrl_sync_timeout_ms` (default `20` ms), the Module increments `auth_epoch_` (wrapping within `1..255`) and latches `waiting_release_`. Once the link times out, `head_enabled` becomes `false`, commanding `Relax()` on DM6006 Yaw and all four drive plus two steer motors, while braking and relaxing the M2006 feeder.

DM6006 Yaw three-branch control: `yaw_active` requires `head_enabled`, healthy `motor_yaw_` updates, and either `FLAG2_YAW_LOCK_REL` or `FLAG_IMU_VALID`. `StepYawControl` resets the angle/omega PIDs and `GimbalMbc` on relax-to-active or IMU-versus-relative-lock transitions, and drives `MODE_MIT` torque via `HelmInfantry::DriveDMMotorCmd` (disabling above 90 °C, enabling at `state == 0`, clearing errors when `state != 1`, and sending torque at `state == 1`). When inactive, it relaxes `motor_yaw_` and resets the controllers. When `FLAG2_YAW_LOCK_REL` is set (retracted posture), it runs cascade PID (`pid_yaw_angle_`, `pid_yaw_omega_`) in encoder coordinates toward `yaw_shrink_zero`, calling `mbc_.Applied(0.0f, torque)` if `GimbalMbc` is enabled. Otherwise, when `param.mbc.enable_yaw` and `GimbalMbc::Valid(param.mbc)` hold, it decodes `target_yaw_dot_mrad_s` (`0.001 rad/s` units) and `target_yaw_ddot_crad_s2` (`0.01 rad/s^2` units) into `GimbalMbc::Reference` and runs rigid-body compensation plus ESO using `WrapPi(target_yaw_rad - ins_yaw_rad)`; otherwise it falls back to IMU cascade PID over `target_yaw_rad`, `ins_yaw_rad`, and `ins_yaw_gyro_rads`, clamping output torque to `±yaw_torque_max`.

Chassis follow angular-velocity computation: `ComputeChassisFollowOmega` derives `vw_c` from `chassis_mode`, `neck_cmd`, and `FLAG2_YAW_LOCK_REL`. In `FOLLOW`, when `FLAG_FOLLOW_ALLOW` is set, it selects `yaw_shrink_zero` for `NeckCmd::LAY` or `yaw_follow_zero` for `NeckCmd::STAND` and outputs `follow_sign * pid_follow_` outside `follow_deadband`; when follow is disallowed and `yaw_lock_rel` is active, it passes through `sync_data.vw_rads`. In `INDEPENDENT`, it passes through `sync_data.vw_rads`. In `ROTOR`, `yaw_lock_rel` inhibits spinning and passes through `sync_data.vw_rads`; `NeckCmd::LAY` also inhibits spinning (aligning to `yaw_shrink_zero` when `FLAG_FOLLOW_ALLOW` is set, or outputting `0` otherwise); only non-locked standing posture outputs `rotor_omega_rads`.

500 Hz half-helm inverse kinematics and power limiting: `StepChassis500Hz` runs when `head_enabled`, `ch_mode != RELAX`, and all four drive, two steer, and Yaw motors update cleanly; otherwise it resets chassis PIDs and relaxes all drive and steer motors. It computes `vw_c` first, then rotates gimbal-frame `(vx_mps, vy_mps)` into chassis-frame `(vx_c, vy_c)` by `rel_yaw = WrapPi(yaw_pos - yaw_forward_zero)` via `R(+rel_yaw)`. For each of the two steering pods, it computes `(vxi, vyi)`; when both translation and rotation are within deadbands or speed magnitude is `<= 0.01` m/s, it holds `target_steer_abs[i] = fb_steer[i].abs_angle`, zeros `speed_helm[i]`, and clears `steer_flipped_[i]` when stopped. When moving, it computes `-atan2(vyi, vxi)`, applies 90-degree flip hysteresis (`π/2 ± steer_flip_hyst_rad`), normalizes `target_steer_abs[i]` via `LibXR::CycleValue<float>(final_rel + helm_zero[i])` into `[0, 2π)` for the steer cascade PID, and scales wheel speed by `max(0.0f, cos(err))`. The two omni wheels use tangential projections `vw_c * chassis_radius - vx_c * sin(mount) + vy_c * cos(mount)`. Drive indices map to steer 0 (`0x201`), omni 0 (`0x202`), steer 1 (`0x203`), and omni 1 (`0x204`). For power limiting, measured 3508 torques (`torque * 52437.5f` LSB) and RPMs update the RLS model in `power_control_`, after which desired currents (`drive_curr_norm * 16384.0f`), RPMs, and RPM errors pass through `OutputLimit(max_power)`. `max_power` takes `chassis_power_limit + (power_buffer - power_buffer_target_j) * power_buffer_gain` (floored at `10` W and `-50%` adjustment) when `chassis_ref` is fresh, or `offline_power_limit_w` otherwise, adding `cap_boost_power_w` when the supercapacitor is online above `cap_boost_min_ratio`. When limited, `new_output_current_3508[i] / 16384.0f` is clamped to `[-1, 1]`; steering GM6020 motors are excluded from `PowerControl` limiting.

200 Hz M2006 feeder gating, virtual heat, and jam recovery: `UpdateFeederSlow` first verifies `motor_feeder_` health and feedback finiteness, bumping `auth_epoch_` and latching `waiting_release_` on fault. Before evaluating the firing gate, `UpdateFeederUnwrapAndHeat` unwraps `abs_angle` via `WrapPi` deltas so post-stop coasting still contributes to `bullet_count_` and `virtual_heat_` (excluding `CONFIRM` and `PROCESS` backoff), applies continuous cooling (defaulting to `10/s` when referee data is stale), takes `max(virtual_heat_, launcher_id1_17_heat)` when referee data is fresh, and computes `heat_allow` from `(heat_limit_ - heat_margin) - virtual_heat_ >= heat_per_shot`. `waiting_release_` clears only when `sync_fresh && !FLAG2_RAW_FIRE_REQ`. `gate_open` requires `sync_fresh`, `auth_ack == auth_epoch_`, `!waiting_release_`, `shoot_cmd == FIRE`, `yaw_healthy` (online, enabled, and `<= 90` °C), `FLAG_ENABLED`, `FLAG_FRIC_READY`, `FLAG_NECK_FIRE_SAFE`, fresh referee data or `allow_ref_offline_bench_test`, `heat_allow`, and `jam_state_ != FAULT_LATCHED`. When `gate_open` is false, `BrakeOrRelaxFeeder` actively brakes above `stop_release_rotor_rpm` and calls `Relax()` below it. When `gate_open` is true, `StepFeederJamMachine` detects high load via `jam_torque_threshold` or `jam_curr_norm_threshold` through `NORMAL -> SUSPECT -> CONFIRM -> PROCESS -> NORMAL` (latching `FAULT_LATCHED` at `max_jam_retries` until trigger release), backing off by `jam_back_angle_rad * trig_reduction_ratio`; normal feeding slews `feed_rate_hz` (clamped to `[0, 30]`) at `fire_rate_ramp`.

## 3. 构造接口 / Constructor

```cpp
HalfHelmBase(Motor& motor_drive_0, Motor& motor_drive_1, Motor& motor_drive_2,
             Motor& motor_drive_3, Motor& motor_steer_0, Motor& motor_steer_1,
             Motor& motor_yaw, Motor& motor_feeder, PowerControl& power_control,
             const Param& param = {})
```

依赖：

- `motor_drive_0` (`Motor&`)：0 号驱动轮 3508 电机（舵轮 0 驱动，反馈 ID `0x201`）。
- `motor_drive_1` (`Motor&`)：1 号驱动轮 3508 电机（全向轮 0 驱动，反馈 ID `0x202`）。
- `motor_drive_2` (`Motor&`)：2 号驱动轮 3508 电机（舵轮 1 驱动，反馈 ID `0x203`）。
- `motor_drive_3` (`Motor&`)：3 号驱动轮 3508 电机（全向轮 1 驱动，反馈 ID `0x204`）。
- `motor_steer_0`、`motor_steer_1` (`Motor&`)：0 号与 1 号舵向 GM6020 电机。
- `motor_yaw` (`Motor&`)：大 Yaw 轴 DM6006 电机。
- `motor_feeder` (`Motor&`)：拨弹盘 M2006 电机。
- `power_control` (`PowerControl&`)：底盘功率控制与超级电容状态管理实例。

配置参数（`Param = HalfHelmBaseParam`）：

- Yaw 控制与零点：`pid_yaw_angle`（默认 `{1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 14.0f, true}`）、`pid_yaw_omega`（默认 `{1.0f, 0.6f, 0.01f, 0.0f, 2.0f, 5.0f, false}`）、`yaw_mit_kp`（`0.0f`）、`yaw_mit_kd`（`0.0f`）、`yaw_torque_max`（`5.0f` N·m）、`yaw_forward_zero`（`1.98917198f` rad）、`yaw_follow_zero`（`-0.417201281f` rad）、`yaw_shrink_zero`（`0.391506672f` rad）、`mbc`（`GimbalMbc::Param{}`）。
- 半舵底盘几何与零点：`chassis_radius`（`0.280f` m）、`helm_wheel_radius`（`0.058f` m）、`omni_wheel_radius`（`0.065f` m）、`helm_reduction_ratio`（`15.7647f`）、`omni_reduction_ratio`（`19.20321f`）、`helm_zero_0`（`2.3469908f` rad）、`helm_zero_1`（`5.4890432f` rad）、`helm_mount_0`（`-0.78539816f` rad）、`helm_mount_1`（`2.35619449f` rad）、`omni_mount_0`（`-2.35619449f` rad）、`omni_mount_1`（`0.78539816f` rad）、`steer_flip_hyst_rad`（`0.08f` rad）、`low_speed_deadband`（`0.03f` m/s）、`low_omega_deadband`（`0.05f` rad/s）、`follow_deadband`（`0.03f` rad）、`follow_sign`（`1.0f`）、`rotor_omega_rads`（`5.0f` rad/s）。
- 底盘闭环 PID：`pid_chassis_follow`（默认 `{1.0f, 4.5f, 0.0f, 0.0f, 0.0f, 5.0f, true}`）、`pid_drive_speed`（`{1.0f, 0.015f, 0.002f, 0.0f, 0.2f, 1.0f, false}`）、`pid_steer_angle`（`{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 15.0f, false}`）、`pid_steer_omega`（`{1.0f, 0.12f, 0.01f, 0.0f, 0.1f, 1.0f, false}`）。
- 功率限制与超电加成：`offline_power_limit_w`（`45.0f` W）、`power_buffer_target_j`（`35.0f` J）、`power_buffer_gain`（`1.0f`）、`cap_boost_power_w`（`25.0f` W）、`cap_boost_min_ratio`（`0.15f`）。
- 拨弹、热量与防卡弹：`pid_trig_speed`（`{1.0f, 0.008f, 0.0128f, 0.0f, 4.6875f, 0.9f, false}`）、`pid_trig_angle`（`{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 12.0f, false}`）、`trig_reduction_ratio`（`36.0f`）、`bullets_per_rev`（`8U`）、`fire_rate_ramp`（`20.0f` Hz/s）、`stop_brake_curr_norm`（`0.3f`）、`stop_release_rotor_rpm`（`36.0f` RPM）、`jam_curr_norm_threshold`（`0.88f`）、`jam_torque_threshold`（`0.027f` N·m）、`jam_confirm_ms`（`300U` ms）、`jam_process_ms`（`1000U` ms）、`jam_motion_reset_rad`（`0.314159f` rad）、`jam_back_angle_rad`（`0.261799f` rad）、`jam_arrive_rad`（`0.5f` rad）、`max_jam_retries`（`3U`）、`heat_per_shot`（`10.0f`）、`heat_margin`（`20.0f`）、`allow_ref_offline_bench_test`（`false`）。
- 超时、Topic 与线程：`ctrl_sync_timeout_ms`（`20U` ms）、`ref_timeout_ms`（`500U` ms）、`ctrl_sync_topic`（`"helm_ctrl_sync"`）、`base_status_topic`（`"helm_base_status"`）、`chassis_ref_topic`（`"chassis_ref"`）、`launcher_ref_topic`（`"launcher_ref"`）、`robot_game_ref_topic`（`"robot_game_ref"`）、`task_stack_depth`（`2048U`）、`thread_priority`（`LibXR::Thread::Priority::HIGH`）。

Dependencies:

- `motor_drive_0` (`Motor&`): 3508 drive motor 0 (steering pod 0 drive, feedback ID `0x201`).
- `motor_drive_1` (`Motor&`): 3508 drive motor 1 (omni wheel 0 drive, feedback ID `0x202`).
- `motor_drive_2` (`Motor&`): 3508 drive motor 2 (steering pod 1 drive, feedback ID `0x203`).
- `motor_drive_3` (`Motor&`): 3508 drive motor 3 (omni wheel 1 drive, feedback ID `0x204`).
- `motor_steer_0`, `motor_steer_1` (`Motor&`): GM6020 steering motors 0 and 1.
- `motor_yaw` (`Motor&`): DM6006 Yaw-axis motor.
- `motor_feeder` (`Motor&`): M2006 feeder motor.
- `power_control` (`PowerControl&`): `PowerControl` instance for chassis power limiting and supercapacitor status.

Configuration parameters (`Param = HalfHelmBaseParam`):

- Yaw control and zero offsets: `pid_yaw_angle` (default `{1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 14.0f, true}`), `pid_yaw_omega` (`{1.0f, 0.6f, 0.01f, 0.0f, 2.0f, 5.0f, false}`), `yaw_mit_kp` (`0.0f`), `yaw_mit_kd` (`0.0f`), `yaw_torque_max` (`5.0f` N·m), `yaw_forward_zero` (`1.98917198f` rad), `yaw_follow_zero` (`-0.417201281f` rad), `yaw_shrink_zero` (`0.391506672f` rad), `mbc` (`GimbalMbc::Param{}`).
- Half-helm chassis geometry and steering zeros: `chassis_radius` (`0.280f` m), `helm_wheel_radius` (`0.058f` m), `omni_wheel_radius` (`0.065f` m), `helm_reduction_ratio` (`15.7647f`), `omni_reduction_ratio` (`19.20321f`), `helm_zero_0` (`2.3469908f` rad), `helm_zero_1` (`5.4890432f` rad), `helm_mount_0` (`-0.78539816f` rad), `helm_mount_1` (`2.35619449f` rad), `omni_mount_0` (`-2.35619449f` rad), `omni_mount_1` (`0.78539816f` rad), `steer_flip_hyst_rad` (`0.08f` rad), `low_speed_deadband` (`0.03f` m/s), `low_omega_deadband` (`0.05f` rad/s), `follow_deadband` (`0.03f` rad), `follow_sign` (`1.0f`), `rotor_omega_rads` (`5.0f` rad/s).
- Chassis PIDs: `pid_chassis_follow` (`{1.0f, 4.5f, 0.0f, 0.0f, 0.0f, 5.0f, true}`), `pid_drive_speed` (`{1.0f, 0.015f, 0.002f, 0.0f, 0.2f, 1.0f, false}`), `pid_steer_angle` (`{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 15.0f, false}`), `pid_steer_omega` (`{1.0f, 0.12f, 0.01f, 0.0f, 0.1f, 1.0f, false}`).
- Power limiting and supercapacitor boost: `offline_power_limit_w` (`45.0f` W), `power_buffer_target_j` (`35.0f` J), `power_buffer_gain` (`1.0f`), `cap_boost_power_w` (`25.0f` W), `cap_boost_min_ratio` (`0.15f`).
- Feeder, heat, and jam recovery: `pid_trig_speed` (`{1.0f, 0.008f, 0.0128f, 0.0f, 4.6875f, 0.9f, false}`), `pid_trig_angle` (`{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 12.0f, false}`), `trig_reduction_ratio` (`36.0f`), `bullets_per_rev` (`8U`), `fire_rate_ramp` (`20.0f` Hz/s), `stop_brake_curr_norm` (`0.3f`), `stop_release_rotor_rpm` (`36.0f` RPM), `jam_curr_norm_threshold` (`0.88f`), `jam_torque_threshold` (`0.027f` N·m), `jam_confirm_ms` (`300U` ms), `jam_process_ms` (`1000U` ms), `jam_motion_reset_rad` (`0.314159f` rad), `jam_back_angle_rad` (`0.261799f` rad), `jam_arrive_rad` (`0.5f` rad), `max_jam_retries` (`3U`), `heat_per_shot` (`10.0f`), `heat_margin` (`20.0f`), `allow_ref_offline_bench_test` (`false`).
- Timeouts, Topics, and thread settings: `ctrl_sync_timeout_ms` (`20U` ms), `ref_timeout_ms` (`500U` ms), `ctrl_sync_topic` (`"helm_ctrl_sync"`), `base_status_topic` (`"helm_base_status"`), `chassis_ref_topic` (`"chassis_ref"`), `launcher_ref_topic` (`"launcher_ref"`), `robot_game_ref_topic` (`"robot_game_ref"`), `task_stack_depth` (`2048U`), `thread_priority` (`LibXR::Thread::Priority::HIGH`).

## 4. Topic

| Topic | 方向 | 类型 | 用途 |
| --- | --- | --- | --- |
| `param.ctrl_sync_topic`（默认 `helm_ctrl_sync`） | 订阅 | `HelmInfantry::HelmCtrlSync` | 接收上板下发的 1 kHz 控制同步快照 |
| `param.chassis_ref_topic`（默认 `chassis_ref`） | 订阅 | `Referee::ChassisPack` | 接收裁判系统底盘功率上限与缓冲能量 |
| `param.launcher_ref_topic`（默认 `launcher_ref`） | 订阅 | `Referee::LauncherPack` | 接收裁判系统枪口冷却速率、热量与热量上限 |
| `param.robot_game_ref_topic`（默认 `robot_game_ref`） | 订阅 | `Referee::RobotGameRefereePack` | 接收裁判系统机器人 ID、比赛阶段、击发序号与弹速 |
| `param.base_status_topic`（默认 `helm_base_status`） | 发布 | `HelmInfantry::HelmBaseStatus` | 以 200 Hz 发布下板状态标志、发弹计数、热量余量及裁判转发字段 |

`helm_ctrl_sync` 与 `helm_base_status` 由 `SharedTopicFDCAN` 在上下板间桥接，三路裁判 Topic 由 `QDU-Robomaster/Referee` 实例发布。

| Topic | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `param.ctrl_sync_topic` (default `helm_ctrl_sync`) | Subscribe | `HelmInfantry::HelmCtrlSync` | 1 kHz control synchronization snapshot from the upper board |
| `param.chassis_ref_topic` (default `chassis_ref`) | Subscribe | `Referee::ChassisPack` | Chassis power limit and energy buffer from the referee system |
| `param.launcher_ref_topic` (default `launcher_ref`) | Subscribe | `Referee::LauncherPack` | Shooter cooling rate, measured barrel heat, and heat limit |
| `param.robot_game_ref_topic` (default `robot_game_ref`) | Subscribe | `Referee::RobotGameRefereePack` | Robot ID, game progress, shot sequence, and bullet speed |
| `param.base_status_topic` (default `helm_base_status`) | Publish | `HelmInfantry::HelmBaseStatus` | 200 Hz lower-board flags, bullet count, heat reserve, and relayed referee fields |

`helm_ctrl_sync` and `helm_base_status` are bridged between the upper and lower boards via `SharedTopicFDCAN`, while the three referee Topics are published by `QDU-Robomaster/Referee`.

## 5. 配置示例 / Configuration Example

`xrobot instance add SCNU-Vanguard/HalfHelmBase` 写入的实例在配置中按实车参数填写，`motor_drive_0..3`、`motor_steer_0..1`、`motor_yaw`、`motor_feeder` 与 `power_control` 须在 `modules:` 中排在本实例之前：

An instance added by `xrobot instance add SCNU-Vanguard/HalfHelmBase` is filled with robot-specific parameters; `motor_drive_0..3`, `motor_steer_0..1`, `motor_yaw`, `motor_feeder`, and `power_control` must appear before this instance under `modules:`:

```yaml
modules:
  - module: SCNU-Vanguard/HalfHelmBase
    id: helm_base
    args:
      - motor_drive_0: motor_drive_0
      - motor_drive_1: motor_drive_1
      - motor_drive_2: motor_drive_2
      - motor_drive_3: motor_drive_3
      - motor_steer_0: motor_steer_0
      - motor_steer_1: motor_steer_1
      - motor_yaw: motor_yaw
      - motor_feeder: motor_feeder
      - power_control: power_control
      - param:
          pid_yaw_angle: '{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 16.0f, true}'
          pid_yaw_omega: '{1.0f, 0.55f, 0.30f, 0.0f, 2.5f, 5.0f, false}'
          yaw_mit_kp: 0.0f
          yaw_mit_kd: 0.0f
          yaw_torque_max: 5.0f
          yaw_forward_zero: 1.8708f
          yaw_follow_zero: -0.3857f
          yaw_shrink_zero: 1.164f
          chassis_radius: 0.280f
          helm_wheel_radius: 0.058f
          omni_wheel_radius: 0.065f
          helm_reduction_ratio: 15.7647f
          omni_reduction_ratio: 19.20321f
          helm_zero_0: 2.3469908f
          helm_zero_1: 5.4890432f
          helm_mount_0: -0.78539816f
          helm_mount_1: 2.35619449f
          omni_mount_0: -2.35619449f
          omni_mount_1: 0.78539816f
          steer_flip_hyst_rad: 0.08f
          low_speed_deadband: 0.03f
          low_omega_deadband: 0.05f
          follow_deadband: 0.03f
          follow_sign: 1.0f
          rotor_omega_rads: 5.0f
          pid_chassis_follow: '{1.0f, 4.5f, 0.0f, 0.0f, 0.0f, 5.0f, true}'
          pid_drive_speed: '{1.0f, 0.005f, 0.001f, 0.0f, 0.2f, 1.0f, false}'
          pid_steer_angle: '{1.0f, 12.0f, 0.0f, 0.0f, 0.0f, 20.0f, true}'
          pid_steer_omega: '{1.0f, 0.045f, 0.0f, 0.0f, 0.0f, 1.0f, false}'
          offline_power_limit_w: 80.0f
          power_buffer_target_j: 35.0f
          power_buffer_gain: 1.0f
          cap_boost_power_w: 25.0f
          cap_boost_min_ratio: 0.15f
          pid_trig_speed: '{1.0f, 0.008f, 0.0128f, 0.0f, 4.6875f, 0.9f, false}'
          pid_trig_angle: '{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 12.0f, false}'
          trig_reduction_ratio: 36.0f
          bullets_per_rev: 8U
          fire_rate_ramp: 20.0f
          stop_brake_curr_norm: 0.3f
          stop_release_rotor_rpm: 36.0f
          jam_curr_norm_threshold: 0.88f
          jam_torque_threshold: 0.027f
          jam_confirm_ms: 300U
          jam_process_ms: 1000U
          jam_motion_reset_rad: 0.314159f
          jam_back_angle_rad: 0.261799f
          jam_arrive_rad: 0.5f
          max_jam_retries: 3U
          heat_per_shot: 10.0f
          heat_margin: 20.0f
          allow_ref_offline_bench_test: false
          ctrl_sync_timeout_ms: 20U
          ref_timeout_ms: 500U
          ctrl_sync_topic: "helm_ctrl_sync"
          base_status_topic: "helm_base_status"
```

无裁判系统的台架调试可将 `allow_ref_offline_bench_test` 设为 `true` 以放开拨弹的裁判在线门控，正式上场配置保持 `false`。若启用 Yaw 轴模型补偿，在 `param:` 中展开 `mbc` 字段。

For bench testing without a referee system, set `allow_ref_offline_bench_test` to `true` to bypass the referee-online feeder gate; keep `false` for match configurations. To enable Yaw model-based compensation, populate `mbc` inside `param:`.

## 6. 依赖与硬件 / Dependencies and Hardware

依赖：

- `QDU-Robomaster/Motor`：驱动轮、舵向、大 Yaw 与拨弹电机的统一接口。
- `QDU-Robomaster/PowerControl`：底盘 3508 功率模型在线辨识与电流分配限幅。
- `QDU-Robomaster/Referee`：裁判系统底盘、发射与比赛状态数据包定义。
- `SCNU-Vanguard/HalfHelmHead`：跨板协议 `HelmProtocol.hpp`（`HelmCtrlSync` 与 `HelmBaseStatus`）。
- `SCNU-Vanguard/NeckGimbal`：Yaw 轴刚体模型补偿与扩张状态观测器 `GimbalMbc.hpp`。
- LibXR。

硬件：下板 MC02 控制器连接 4 颗 M3508 驱动轮电机（2 舵驱动 + 2 全向驱动）、2 颗 GM6020 舵向电机、1 颗 DM6006 大 Yaw 电机、1 颗 M2006 拨弹电机、超级电容（经 `PowerControl` 读取）与裁判系统串口，并通过 `SharedTopicFDCAN` 与上板交换跨板 Topic。

Dependencies:

- `QDU-Robomaster/Motor`: unified interface for drive, steering, Yaw, and feeder motors.
- `QDU-Robomaster/PowerControl`: online 3508 power-model identification and current limiting.
- `QDU-Robomaster/Referee`: referee chassis, launcher, and robot-game packet definitions.
- `SCNU-Vanguard/HalfHelmHead`: cross-board protocol `HelmProtocol.hpp` (`HelmCtrlSync` and `HelmBaseStatus`).
- `SCNU-Vanguard/NeckGimbal`: Yaw rigid-body model compensation and ESO `GimbalMbc.hpp`.
- LibXR.

Hardware: lower-board MC02 controller connected to four M3508 drive motors (2 steer-drive + 2 omni-drive), two GM6020 steering motors, one DM6006 Yaw motor, one M2006 feeder motor, a supercapacitor (read via `PowerControl`), and a referee UART, exchanging cross-board Topics with the upper board over `SharedTopicFDCAN`.
