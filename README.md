# HalfHelmBase

## 1. 模块作用 / Purpose

`HalfHelmBase` 是 2026 半舵缩头步兵下板控制模块，集成 1 kHz DM6006 Yaw 轴 IMU/相对零槽切换控制（支持 `GimbalMbc`）、500 Hz（2 ms）两舵轮加两全向轮混联逆解（含 90° 就近反转滞回与 `QDU-Robomaster/PowerControl` 功率闭环出口），以及 200 Hz（5 ms）M2006 拨弹安全门控（支持虚拟热量、重启防重放 `auth_epoch` 与有限次卡弹反转保护）。

`HalfHelmBase` is the lower-board controller for the 2026 Half-Helm infantry. It performs 1 kHz DM6006 Yaw control, 500 Hz 2-steer + 2-omni hybrid kinematics with `PowerControl` power limiting, and a 200 Hz gated M2006 feeder loop with thermal protection and bounded jam retries.

## 2. 构造接口 / Constructor

```cpp
HalfHelmBase(Motor& motor_drive_0,
             Motor& motor_drive_1,
             Motor& motor_drive_2,
             Motor& motor_drive_3,
             Motor& motor_steer_0,
             Motor& motor_steer_1,
             Motor& motor_yaw,
             Motor& motor_feeder,
             PowerControl& power_control,
             const Param& param = {})
```

### 依赖参数 / Dependencies

- `motor_drive_0..3` (`Motor&`)：`[0]=舵0(0x201)`、`[1]=全向0(0x202)`、`[2]=舵1(0x203)`、`[3]=全向1(0x204)` 四路 3508 轮驱电机。
- `motor_steer_0..1` (`Motor&`)：两路 GM6020 舵向电机。
- `motor_yaw` / `motor_feeder` (`Motor&`)：大 Yaw DM6006 与拨弹 M2006 电机。
- `power_control` (`PowerControl&`)：底盘功控与超电状态管理器（唯一功控出口）。

## 3. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 说明 / Description |
| --- | --- | --- | --- |
| Subscribe | `helm_ctrl_sync` | `HelmInfantry::HelmCtrlSync` | 上板下发的 1 kHz 控制同步快照 |
| Subscribe | `chassis_ref` / `launcher_ref` / `robot_game_ref` | `Referee::*` | 裁判系统底盘功率、热量及比赛状态 |
| Publish | `helm_base_status` | `HelmInfantry::HelmBaseStatus` | 200 Hz 下板在线/热量/发弹/裁判转发状态 |

## 4. 配置示例 / Configuration Example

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
```

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/Motor`、`PowerControl`、`Referee`、`SCNU-Vanguard/HalfHelmHead`、`SCNU-Vanguard/NeckGimbal`。
- **BSP 硬件要求 / BSP requirements**：下板 MC02 连接 4x 3508、2x GM6020、DM6006、M2006 及裁判系统串口，并通过 `SharedTopicFDCAN` 与上板通信。
