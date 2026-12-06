# TurtleHead

## 1. 模块作用 / Purpose

`TurtleHead` 是 2027 双板架构新龟哨兵的上板主控模块，运行 1 kHz 云台与缩伸联锁主环及 200 Hz（5 ms）发射慢环。模块协调小 Yaw（GM6020）、头部 Pitch（DM4310）和颈部（J4310）在 `RELAX`、`NORMAL`、`STRETCH` 与 `SHRINK` 之间的状态切换，监督三路 `G4FricMotor` 摩擦轮与 M2006 拨弹盘，并按边沿触发加 10 ms 周期向 `TurtleBase` 发布跨板同步快照 `SentryCtrlSync`。

`TurtleHead` is the upper-board controller for the 2027 dual-board Turtle Sentry. It runs a 1 kHz head and neck-interlock loop alongside a 200 Hz (5 ms) launcher loop, coordinating the GM6020 small-yaw motor, DM4310 pitch motor, J4310 neck actuator, tri-channel `G4FricMotor` ESCs, and M2006 feeder while publishing `SentryCtrlSync` snapshots to `TurtleBase` on state edges and every 10 ms.

## 2. 控制路径与约定 / Control Paths and Conventions

### 姿态模式与安全联锁

`SetMode` 接收 `EventBinder` 或 `CMD` 离线事件：收到 `RELAX` 时置位急停锁存并释放小 Yaw、Pitch 与颈部三轴电机，复位所有 PID 与 `GimbalMbc` 状态，直至收到 `ENABLE` 才恢复活动模式。进入 `NORMAL` 时颈部伸向 `neck_stretch_pos`，仅在 `neck_ext_now` 为真时响应手操角速率或自瞄目标（自瞄路径校验 `ai_yaw_safe_gate` 偏差门限，并限幅 `yaw_dot`、`pit_dot`、`yaw_ddot` 与 `pit_ddot` 前馈），同时将小 Yaw 相对大 Yaw 的目标钳位在 `small_yaw_min_rel` 至 `small_yaw_max_rel` 机械工作区内。

`STRETCH` 与 `SHRINK` 阶段均请求下板执行 `BigYawMode::LOCK_ZERO` 锁定大 Yaw 零位，同时将 Pitch 调平至 `level_pitch`。在 `SHRINK` 中，模块先等待下板在 `TurtleBaseStatus` 中置位 `FLAG_LOCK_VALID` 且回显本次 `hold_seq`，再将小 Yaw 斜坡归中至 `small_yaw_shrink_rel`；满足大 Yaw 锁稳、小 Yaw 归中静止及 Pitch 调平持续 `shrink_dwell_ms` 后，颈部才斜坡缩回 `neck_shrink_pos`。联锁超时由 `interlock_timeout_ms` 冻结颈部斜坡，颈部连续堵转 2500 ms 触发 `neck_stall_latch` 释放。

### Pitch、小 Yaw 与颈部执行器控制

头部 Pitch 轴采用标准 FLU 约定计算重力偏置前馈 `-pit_lc * sin(ins_pit + pit_theta)`。当 `neck_pit_yield_pos` 表明颈部尚未越过让位门限时，`pit_yield` 生效并暂停 Pitch 位置环与 `GimbalMbc` 更新（伸出经过气弹簧死点 `neck_deadpoint_pos` 时可叠加 `pit_stretch_assist_torque`，缩回未到位前可按 `pit_shrink_target_pos` 叠加 `pit_shrink_assist_torque`），防止折叠状态下 `GimbalMbc` ESO 饱和将机构压死在限位上。颈部伸出到位后，若 `mbc.enable_pit` 为真则由 `GimbalMbc` 输出力矩，否则由串级 PID 加前馈驱动 DM4310（经 `DriveDMMotorCmd` 包含 90 ℃ 过温停机与清错状态机）。

小 Yaw GM6020 在常规姿态下运行惯性系稳像控制（串级 PID 或 `mbc.enable_yaw` 启用 `GimbalMbc`），并在 `big_ins_valid` 且 `non_coaxial_kc` 或 `non_coaxial_brel` 非零时叠加非同轴耦合及相对阻尼前馈。当处于 `pit_yield` 让位区间或 `SHRINK` 已开始缩回至 `shrink_complete` 时，小 Yaw 切换至 `shrink_lock` 相对编码器 PD 泊车控制，将其锁止在 `small_yaw_shrink_rel`，避免大角度俯仰折叠下的航向万向锁振荡。颈部 J4310 在 `neck_mit_kp > 0` 时使用 `MODE_MIT`（死点区间叠加 `neck_stretch_assist_torque`），否则使用串级 PID `MODE_TORQUE`；启用 `neck_idle_relax` 时，颈部在目标误差 `neck_idle_pos_tol` 内稳定保持 `neck_idle_dwell_ms` 后自动失能，依托气弹簧双稳态保位。

### 发射机构与跨板同步

200 Hz 慢环中，`ComputeFricReady` 轮询 `G4FricMotor` 的 `0x011..0x013` 反馈，仅在使能、伸头就绪且 `feeder_mode_req` 为 `CONTINUOUS` 时下发 `fric_target_rpm`，连续运转满 `fric_ready_ms` 后置位 `fric_ready`。`RunFeederSlowStep` 结合使能、伸头、摩擦轮就绪、裁判发射供电与本地冷却虚拟热量门控决定是否允许供弹；门控断开后置位 `waiting_release_` 等待扳机松开沿。击发指令 `launcher_cmd_.isfire` 来自上游 `CMD`（已在 `CMD` 内依据 `CMD::FireMode::MANUAL`、`AI` 与 `DEFAULT` 完成仲裁），供弹路径包含多圈展开计弹与 4 状态卡弹反转恢复（退弹 `jam_back_angle_rad`）。

1 kHz 主环在 `PublishCtrlSync` 中向 `TurtleBase` 发送 `SentryCtrlSync`：回显下板 `auth_epoch`，在未伸头就绪或处于 `SHRINK` 时将底盘 `ROTOR` 请求降级为 `FOLLOW`，在 `SHRINK` 完成且失去 `FLAG_LOCK_VALID` 时强制底盘失能，并随 `FLAG_NECK_EXTENDED`、`FLAG_FRIC_READY`、`FLAG_IS_FIRE` 与 `hold_seq` 一并打包发布。

### Posture Modes and Interlock

`SetMode` handles `EventBinder` and `CMD` link events. Entering `RELAX` latches the kill flag, relaxes the small-yaw, pitch, and neck motors, and resets all PID and `GimbalMbc` states until `ENABLE` clears the latch. In `NORMAL`, the neck extends toward `neck_stretch_pos`; manual rates or AI targets update only when `neck_ext_now` is true (with AI path checking `ai_yaw_safe_gate` and clamping `yaw_dot`, `pit_dot`, `yaw_ddot`, and `pit_ddot` feedforward), and small-yaw targets are clamped within `[small_yaw_min_rel, small_yaw_max_rel]` relative to big yaw.

Both `STRETCH` and `SHRINK` command `BigYawMode::LOCK_ZERO` on `TurtleBase` and level pitch to `level_pitch`. During `SHRINK`, the upper board waits for `FLAG_LOCK_VALID` and a matching `hold_seq` echo in `TurtleBaseStatus`, slews small yaw to `small_yaw_shrink_rel`, confirms big-yaw lock, small-yaw centering, and leveled pitch for `shrink_dwell_ms`, and then retracts the neck to `neck_shrink_pos`. `interlock_timeout_ms` freezes the neck ramp on timeout, and a 2500 ms stall detector latches `neck_stall_latch` to relax the neck motor.

### Pitch, Small-Yaw, and Neck Control

Pitch compensation computes the FLU gravity bias `-pit_lc * sin(ins_pit + pit_theta)`. While the neck position has not cleared `neck_pit_yield_pos`, `pit_yield` resets the pitch PIDs and `GimbalMbc` observer (applying optional `pit_stretch_assist_torque` inside the `neck_deadpoint_pos` window during extension or `pit_shrink_assist_torque` until reaching `pit_shrink_target_pos` during retraction) so folded stops cannot saturate the ESO against the gas spring. Once cleared, `GimbalMbc` drives the DM4310 when `mbc.enable_pit` is true; otherwise cascade PIDs plus acceleration and gravity feedforward run through `DriveDMMotorCmd` with enable supervision, fault clearing, and 90 deg C over-temperature shutdown.

In normal operation, the GM6020 small-yaw motor runs world-frame stabilization (cascade PID or `GimbalMbc` when `mbc.enable_yaw` is true) plus optional non-coaxial big-yaw acceleration and relative-rate damping feedforward (`non_coaxial_kc`, `non_coaxial_brel`). While `pit_yield` is active or `SHRINK` has commanded retraction through `shrink_complete`, small yaw transitions to `shrink_lock` relative-angle PD parking around `small_yaw_shrink_rel`, avoiding Euler gimbal-lock oscillation at steep folded pitch angles. The J4310 neck uses `MODE_MIT` when `neck_mit_kp > 0` (with optional `neck_stretch_assist_torque` inside the deadpoint band), or cascade PID `MODE_TORQUE` otherwise; when `neck_idle_relax` is enabled, it relaxes automatically after dwelling within `neck_idle_pos_tol` for `neck_idle_dwell_ms` so the bistable gas spring holds position without motor heating.

### Launcher and Cross-Board Sync

Every 5 ms (200 Hz), `ComputeFricReady` polls `G4FricMotor` feedback (`0x011..0x013`), commands `fric_target_rpm` only when enabled, extended, and in `CONTINUOUS` feeder mode, and sets `fric_ready` after `fric_ready_ms` of continuous spin. `RunFeederSlowStep` gates M2006 feeding on enable state, `neck_ext_now`, `fric_ready`, referee power output, and virtual barrel heat, latching `waiting_release_` until the trigger releases after any gate interruption. Trigger state arrives via `launcher_cmd_.isfire` from `CMD` (which resolves `CMD::FireMode::MANUAL`, `AI`, and `DEFAULT` upstream), and the feeder executes unwrapped bullet counting plus a 4-state jam-reversal recovery (`jam_back_angle_rad`).

At 1 kHz, `PublishCtrlSync` echoes `auth_epoch`, downgrades `CHASSIS_ROTOR` to `CHASSIS_FOLLOW` while the neck is not extended or during `SHRINK`, forces chassis relax if `FLAG_LOCK_VALID` drops after `shrink_complete`, and packs `FLAG_NECK_EXTENDED`, `FLAG_FRIC_READY`, `FLAG_IS_FIRE`, and `hold_seq` into `SentryCtrlSync`.

## 3. 构造接口 / Constructor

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

- `motor_small_yaw` (`Motor&`): 小 Yaw 电机（GM6020）引用
- `motor_pit` (`Motor&`): 头部 Pitch 电机（DM4310）引用
- `motor_neck` (`Motor&`): 颈部伸缩电机（J4310）引用
- `fric` (`G4FricMotor&`): 三路 G4 摩擦轮电调驱动引用
- `motor_feeder` (`Motor&`): 拨弹盘电机（M2006）引用
- `cmd` (`CMD&`): 控制命令中枢引用，订阅 `CMD_EVENT_LOST_CTRL` 与 `CMD_EVENT_START_CTRL` 事件

In order, the constructor takes `motor_small_yaw` (GM6020), `motor_pit` (DM4310), `motor_neck` (J4310), `fric` (`G4FricMotor` tri-channel ESC driver), `motor_feeder` (M2006), `cmd` (`CMD` command hub for lost/start control events), and `param` (`TurtleHeadParam`).

### 配置参数 / Configuration Parameters (`Param`)

- `pid_yaw_angle`、`pid_yaw_omega`、`pid_pit_angle`、`pid_pit_omega`、`pid_neck_angle`、`pid_neck_omega`、`pid_trig_speed`、`pid_trig_angle` (`LibXR::PID<float>::Param`): 云台三轴与拨弹盘串级 PID 参数
- `neck_mit_kp`、`neck_mit_kd` (`float`, 默认 `0.0f` / `0.0f`): 颈部 MIT 模式刚度与阻尼；`neck_mit_kp > 0` 时启用 `MODE_MIT`
- `small_yaw_zero`、`small_yaw_min_rel`、`small_yaw_max_rel`、`small_yaw_shrink_rel` (`float`, 默认 `0.0f` / `-1.2f` / `1.2f` / `0.0f`): 小 Yaw 编码器零偏、相对大 Yaw 软限位及缩头泊车相对角 (rad)
- `small_yaw_center_tol`、`shrink_yaw_omega_tol`、`shrink_dwell_ms` (`float` / `float` / `uint32_t`, 默认 `0.08f` / `0.15f` / `30U`): 缩头归中角度容差、速度容差与稳态确认时长 (ms)
- `pit_zero`、`pit_min_angle`、`pit_max_angle`、`level_pitch` (`float`, 默认 `0.0f` / `-0.35f` / `0.11f` / `-0.058f`): Pitch 编码器零偏、惯性系下俯/上仰限位及伸缩调平目标角 (rad)
- `neck_stretch_pos`、`neck_shrink_pos`、`neck_angle_lower`、`neck_angle_upper`、`neck_shrink_done_tol`、`neck_pit_tolerance` (`float`): 颈部伸出/缩回位置目标、有效伸出判定窗与联锁容差 (rad)
- `neck_pit_yield_pos`、`neck_deadpoint_pos`、`neck_stretch_assist_torque`、`pit_stretch_assist_torque`、`neck_stretch_assist_err` (`float`): 颈部 Pitch 让位门限、气弹簧死点助力区间、双轴协同前馈力矩及最小超前判定阈值
- `neck_idle_relax`、`neck_idle_pos_tol`、`neck_idle_dwell_ms`、`pit_shrink_target_pos`、`pit_shrink_assist_torque` (`bool` / `float` / `uint32_t`): 颈部双稳态到位失能开关/容差/驻留时长 (ms) 及缩头折叠辅助目标与轻推力矩
- `yaw_center_rate`、`neck_ramp_rate`、`manual_yaw_rate`、`manual_pit_rate`、`ai_yaw_rate`、`ai_pit_rate`、`ai_yaw_safe_gate`、`ai_ff_omega_limit`、`ai_ff_accel_limit` (`float`): 归中与颈部斜坡速率、手/自瞄灵敏度及自瞄门限与前馈限幅
- `pit_imu_reverse`、`yaw_imu_reverse`、`big_yaw_imu_reverse` (`bool`, 默认 `false`): 头部与大 Yaw IMU 极性取反标志
- `imu_timeout_ms`、`base_status_timeout_ms`、`interlock_timeout_ms`、`ref_timeout_ms` (`uint32_t`, 默认 `50U` / `120U` / `5000U` / `500U`): IMU、下板状态、联锁与裁判系统超时阈值 (ms)
- `big_yaw_hold_only`、`non_coaxial_kc`、`non_coaxial_brel` (`bool` / `float` / `float`, 默认 `false` / `0.0f` / `0.0f`): 伸头保持大 Yaw `HOLD` 调试开关及非同轴前偏惯性/阻尼前馈系数
- `pit_lc`、`pit_theta`、`mbc` (`float` / `float` / `GimbalMbc::Param`, 默认 `0.66709f` / `2.7891f` / `{}`): Pitch 重力补偿系数、相位角与 `GimbalMbc` 动力学补偿参数
- `fric_target_rpm`、`fric_rpm_tol`、`fric_ready_ms` (`float` / `float` / `uint32_t`, 默认 `8000.0f` / `1200.0f` / `2500U`): G4 三路摩擦轮目标转速、保留容差与启转稳定等待时间 (ms)
- `trig_reduction_ratio`、`bullets_per_rev`、`manual_shots_per_sec`、`fire_rate_ramp`、`stop_brake_curr_norm`、`stop_release_rotor_rpm` (`float` / `uint8_t`): 拨弹盘减速比 (`36.0f`)、每转弹数 (`8U`)、连发射频 (`8.0f` Hz) 与停火主动刹车参数
- `jam_curr_norm_threshold`、`jam_torque_threshold`、`jam_confirm_ms`、`jam_process_ms`、`jam_motion_reset_rad`、`jam_back_angle_rad`、`jam_arrive_rad`、`heat_per_shot`、`heat_margin`、`allow_ref_offline_bench_test`: 卡弹检测与反转参数、虚拟热量参数及台架无裁判调试开关
- `task_stack_depth`、`thread_priority` (`uint32_t` / `LibXR::Thread::Priority`, 默认 `2048U` / `HIGH`): 控制线程栈深度与优先级，以及各订阅/发布 Topic 名称字段

`Param` (`TurtleHeadParam`) holds cascade PID parameters (`pid_yaw_*`, `pid_pit_*`, `pid_neck_*`, `pid_trig_*`), neck MIT gains (`neck_mit_kp`, `neck_mit_kd`), small-yaw and pitch offsets/limits (`small_yaw_*`, `pit_*`, `level_pitch`), neck interlock, deadpoint assist, and idle-relax settings (`neck_*`, `pit_stretch_assist_torque`, `pit_shrink_*`, `yaw_center_rate`), manual/AI rates and feedforward clamps (`manual_*`, `ai_*`), IMU polarity and link timeouts (`*_imu_reverse`, `*_timeout_ms`), gravity and `GimbalMbc` parameters (`pit_lc`, `pit_theta`, `mbc`, `non_coaxial_*`, `big_yaw_hold_only`), G4 friction settings (`fric_*`), M2006 feeder/jam/heat settings (`trig_*`, `jam_*`, `heat_*`, `allow_ref_offline_bench_test`), topic names, and thread settings (`task_stack_depth`, `thread_priority`).

### 事件路由 / EventBinder Mode IDs

| 模式类别 | 枚举值 | 数值 | 中文说明 | Description |
| --- | --- | --- | --- | --- |
| 头部状态 | `RELAX` | `0` | 急停锁存并释放头部电机 | Latch kill and relax head motors |
| 头部状态 | `NORMAL` | `1` | 伸头作战模式 | Extended combat mode |
| 头部状态 | `STRETCH` | `2` | 缩头到伸头联锁过渡 | Transition from retracted to extended |
| 头部状态 | `SHRINK` | `3` | 缩头安全泊车与大 Yaw 锁零 | Retracted safe parking with big-yaw zero-lock |
| 头部状态 | `ENABLE` | `4` | 解除急停锁存并恢复活动模式 | Clear kill latch and resume active mode |
| 底盘中继 | `CHASSIS_RELAX` | `0x10` | 经 `SentryCtrlSync` 请求底盘失能 | Relay chassis relax via `SentryCtrlSync` |
| 底盘中继 | `CHASSIS_INDEPENDENT` | `0x11` | 请求底盘独立控制 | Relay chassis independent mode |
| 底盘中继 | `CHASSIS_ROTOR` | `0x12` | 请求底盘小陀螺（缩头时降级为跟随） | Relay chassis rotor (downgraded while retracted) |
| 底盘中继 | `CHASSIS_FOLLOW` | `0x13` | 请求底盘跟随 | Relay chassis follow mode |
| 供弹中继 | `FEEDER_RELAX` | `0x20` | 停转摩擦轮并禁止供弹 | Stop friction wheels and feeder |
| 供弹中继 | `FEEDER_CONTINUOUS` | `0x21` | 允许摩擦轮就绪后连发 | Permit continuous feed once friction ready |

## 4. Topic

| 默认名称 | 方向 / Direction | 类型 / Type | 中文说明 | Description |
| --- | --- | --- | --- | --- |
| `gimbal_cmd` | Subscribe | `CMD::GimbalCMD` | 手操速率或自瞄绝对角及角速度/角加速度前馈 | Manual rates or AI setpoints and feedforward |
| `launcher_cmd` | Subscribe | `CMD::LauncherCMD` | 经 `CMD` 仲裁后的开火信号 `isfire` | Arbitrated fire request `isfire` from `CMD` |
| `gimbal_euler` | Subscribe | `LibXR::EulerAngle<float>` | 头部 IMU 欧拉角 | Head IMU Euler angles |
| `gimbal_gyro` | Subscribe | `Eigen::Matrix<float, 3, 1>` | 头部 IMU 角速度 (rad/s) | Head IMU angular velocity (rad/s) |
| `big_yaw_euler` | Subscribe | `LibXR::EulerAngle<float>` | 大 Yaw INS 欧拉角 | Big-yaw INS Euler angles |
| `big_yaw_gyro` | Subscribe | `Eigen::Matrix<float, 3, 1>` | 大 Yaw INS 角速度 (rad/s) | Big-yaw INS angular velocity (rad/s) |
| `turtle_base_status` | Subscribe | `TurtleSentry::TurtleBaseStatus` | 下板重授权纪元、锁定状态与 `hold_ack_seq` | Lower-board re-auth epoch, lock valid flag, and `hold_ack_seq` |
| `launcher_ref` | Subscribe | `Referee::LauncherPack` | 裁判系统冷却、热量上限与发射供电状态 | Referee cooling rate, heat limit, and launcher power |
| `small_yaw_angle` | Publish | `float` | 小 Yaw 相对大 Yaw 编码器角 (rad) | Small-yaw angle relative to big yaw (rad) |
| `pitchmotor_angle` | Publish | `float` | Pitch 相对零点角 (rad) | Pitch angle relative to zero offset (rad) |
| `neck_extended` | Publish | `bool` | 颈部伸出就绪标志 | Neck extended readiness flag |
| `sentry_ctrl_sync` | Publish | `TurtleSentry::SentryCtrlSync` | 1 kHz 跨板控制同步快照 | Cross-board control sync snapshot |
| `launcher_bullet_count` | Publish | `uint16_t` | 拨盘估算累计发弹数 | Estimated fired bullet count |

构造函数同时创建 `robot_game_ref`（类型 `RefereeTypes::RobotGameRefereePack`，字段 `robot_game_ref_topic`）以与整车通信命名保持一致。

The constructor also creates `robot_game_ref` (`RefereeTypes::RobotGameRefereePack`, configured by `robot_game_ref_topic`) to keep the shared topic registry consistent across the vehicle.

## 5. 配置示例 / Configuration Example

以下摘自上板 BSP 的 `User/sentry_gimbal.yaml` 配置（经 `xrobot instance add` 生成后填入标定值）：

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
          neck_mit_kp: 28.0f
          neck_mit_kd: 1.8f
          small_yaw_zero: 3.6862f
          small_yaw_min_rel: -1.68f
          small_yaw_max_rel: 1.12f
          small_yaw_shrink_rel: -1.5639f
          pit_max_angle: 0.48f
          pit_min_angle: -0.48f
          neck_pit_yield_pos: -0.6f
          neck_deadpoint_pos: -0.35f
          neck_stretch_assist_torque: -6.0f
          pit_stretch_assist_torque: -0.8f
          neck_idle_relax: true
          pit_shrink_target_pos: 1.33f
          pit_shrink_assist_torque: 0.35f
          pit_lc: 0.8748f
          pit_theta: 2.1289f
          mbc:
            enable_pit: true
            enable_yaw: false
            coupling: false
          fric_target_rpm: 8000.0f
          fric_ready_ms: 2500U
          # ...
```

The excerpt above comes from the upper-board BSP `User/sentry_gimbal.yaml` configuration generated by `xrobot instance add` and populated with robot-specific calibration values.

## 6. 依赖与硬件 / Dependencies and Hardware

- 模块依赖：`QDU-Robomaster/Motor@same-or-dev`、`QDU-Robomaster/CMD@same-or-dev`、`QDU-Robomaster/Referee@same-or-dev`、`SCNU-Vanguard/G4FricMotor@same-or-dev`、`SCNU-Vanguard/NeckGimbal@same-or-dev`
- 协议头文件：同目录 `TurtleProtocol.hpp` 定义 `SentryCtrlSync`（16 B）、`TurtleBaseStatus`（8 B）、`BigYawMode`、`FeederMode`、`WrapPi` 与 `DriveDMMotorCmd`
- 硬件要求：上板连接小 Yaw GM6020、Pitch DM4310、颈部 J4310、三路 `G4FricMotor` 摩擦轮电调（CAN ID `0x010` / `0x011..0x013`）与 M2006 拨弹电机，提供头部与大 Yaw IMU Topic，并通过 `SCNU-Vanguard/SharedTopicFDCAN` 与下板通信

Module dependencies are `QDU-Robomaster/Motor@same-or-dev`, `QDU-Robomaster/CMD@same-or-dev`, `QDU-Robomaster/Referee@same-or-dev`, `SCNU-Vanguard/G4FricMotor@same-or-dev`, and `SCNU-Vanguard/NeckGimbal@same-or-dev`. The local `TurtleProtocol.hpp` header defines `SentryCtrlSync` (16 B), `TurtleBaseStatus` (8 B), `BigYawMode`, `FeederMode`, `WrapPi`, and `DriveDMMotorCmd`. Hardware setup requires the GM6020 small-yaw motor, DM4310 pitch motor, J4310 neck motor, tri-channel `G4FricMotor` ESCs (CAN `0x010` / `0x011..0x013`), M2006 feeder motor, head and big-yaw IMU topics, and a `SCNU-Vanguard/SharedTopicFDCAN` cross-board bridge.
