# TurtleHead

## 1. 模块作用 / Purpose

`TurtleHead` 是 2027 双板架构新龟哨兵的上板主控模块，以 1 kHz 周期驱动小 Yaw（GM6020）、头部 Pitch（DM4310 + `GimbalMbc` 动力学与重力补偿）与颈部关节（J4310 MIT/位置斜坡与堵转保护），在 `NORMAL` / `STRETCH` / `SHRINK` 之间执行机械缩伸联锁，并以 200 Hz（5 ms）监督双路 `G4FricMotor` 摩擦轮与 M2006 拨弹盘（含虚拟热量保护与卡弹反转恢复），同时向下板发送 `SentryCtrlSync` 跨板原子同步帧。

`TurtleHead` is the upper-board controller for the 2027 Turtle Sentry. It runs a 1 kHz head control loop (GM6020 small yaw, DM4310 pitch with `GimbalMbc`, J4310 neck retract interlock), a 200 Hz `G4FricMotor` + M2006 feeder loop (heat limit + jam backoff), and publishes `SentryCtrlSync` over `SharedTopicFDCAN`.

## 2. 构造接口 / Constructor

```cpp
TurtleHead(Motor& motor_small_yaw,
           Motor& motor_pit,
           Motor& motor_neck,
           G4FricMotor& fric,
           Motor& motor_feeder,
           CMD& cmd,
           const Param& param = {})
```

### 依赖参数 / Dependencies

- `motor_small_yaw` / `motor_pit` / `motor_neck` (`Motor&`)：小 Yaw GM6020、Pitch DM4310、Neck J4310 电机。 / Small-yaw, pitch, and neck motors.
- `fric` (`G4FricMotor&`)：G4 双路/三路摩擦轮电调驱动。 / Friction-wheel CAN driver.
- `motor_feeder` (`Motor&`)：M2006 拨弹盘电机。 / Feeder M2006 motor.
- `cmd` (`CMD&`)：遥控/自瞄模式源（监听 `CMD_EVENT_LOST_CTRL` 与 `CMD_EVENT_START_CTRL`）。 / Command source.

### 事件路由 / EventBinder Mode IDs

| 模式类别 | 枚举值 | 数值 | 说明 / Description |
| --- | --- | --- | --- |
| 头部状态 | `RELAX` / `NORMAL` / `STRETCH` / `SHRINK` / `ENABLE` | `0..4` | 失能释放 / 伸头 / 过渡 / 缩头 / 恢复 |
| 底盘中继 | `CHASSIS_RELAX` / `INDEPENDENT` / `ROTOR` / `FOLLOW` | `0x10..0x13` | 经 `SentryCtrlSync` 转发至下板 |
| 供弹中继 | `FEEDER_RELAX` / `FEEDER_CONTINUOUS` | `0x20..0x21` | 停转 / 允许摩擦轮就绪后连发 |

## 3. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 说明 / Description |
| --- | --- | --- | --- |
| Subscribe | `gimbal_cmd` / `launcher_cmd` | `CMD::GimbalCMD` / `CMD::LauncherCMD` | 云台速率/自瞄与扳机信号 |
| Subscribe | `gimbal_euler` / `gimbal_gyro` | `LibXR::EulerAngle<float>` / `Eigen::Vector3f` | 头部 IMU 姿态与角速度 |
| Subscribe | `big_yaw_euler` / `big_yaw_gyro` | `LibXR::EulerAngle<float>` / `Eigen::Vector3f` | AtomF3 大 Yaw INS 反馈 |
| Subscribe | `turtle_base_status` / `launcher_ref` | `TurtleSentry::TurtleBaseStatus` / `Referee::LauncherPack` | 下板状态回传与裁判热量 |
| Publish | `small_yaw_angle` / `pitchmotor_angle` | `float` | 小 Yaw 相对大 Yaw 角度与 Pitch 相对角 |
| Publish | `neck_extended` | `bool` | 伸头到位就绪标志 |
| Publish | `sentry_ctrl_sync` | `TurtleSentry::SentryCtrlSync` | 跨板同步快照（边沿 + 100 Hz 心跳） |
| Publish | `launcher_bullet_count` | `uint16_t` | 拨盘估算累计发弹数 |

## 4. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/TurtleHead
    id: turtle_head
    args:
      - motor_small_yaw: motor_small_yaw
      - motor_pit: motor_pit
      - motor_neck: motor_neck
      - fric: g4_fric
      - motor_feeder: motor_feeder
      - cmd: cmd
      - param:
          small_yaw_zero: 3.6862f
          small_yaw_shrink_rel: -1.5639f
          pit_lc: 0.8748f
          pit_theta: 2.1289f
```

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/Motor`、`CMD`、`Referee`、`SCNU-Vanguard/G4FricMotor`、`SCNU-Vanguard/NeckGimbal`。
- **协议头文件 / Protocol header**：同目录下的 `TurtleProtocol.hpp` 提供 `SentryCtrlSync`、`TurtleBaseStatus`、`WrapPi` 与 `DriveDMMotorCmd`。
