#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 2027 新龟哨上板一体化控制模块：小 Yaw GM6020 + Head Pitch DM4310 + Neck J4310 缩头联锁 + 双路 G4 摩擦轮 + M2006 拨弹与跨板原子同步 / Upper sentry head controller
depends:
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/CMD@same-or-dev
- QDU-Robomaster/Referee@same-or-dev
- SCNU-Vanguard/G4FricMotor@same-or-dev
- SCNU-Vanguard/NeckGimbal@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "CMD.hpp"
#include "G4FricMotor.hpp"
#include "GimbalMbc.hpp"
#include "Motor.hpp"
#include "Referee.hpp"
#include "TurtleProtocol.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/**
 * @brief 2027 哨兵上板云台、伸头联锁与发射机构配置参数。
 *        Configuration parameters for the 2027 upper sentry head, neck interlock, and
 * launcher.
 */
struct TurtleHeadParam
{
  LibXR::PID<float>::Param pid_yaw_angle = {
      1.0f, 12.0f, 0.0f, 0.004f,
      0.0f, 10.0f, true};  ///< 小 Yaw 角度环 PID / Small-yaw angle PID
  LibXR::PID<float>::Param pid_yaw_omega = {
      1.0f,   0.71f, 4.5f, 0.0f,
      0.333f, 2.2f,  false};  ///< 小 Yaw 角速度内环 PID / Small-yaw rate PID
  LibXR::PID<float>::Param pid_pit_angle = {
      1.0f, 8.0f,  0.0f, 0.0f,
      0.0f, 10.0f, false};  ///< Pitch 角度环 PID（MBC 禁用时生效）/ Pitch angle PID
  LibXR::PID<float>::Param pid_pit_omega = {
      1.0f,   0.35f, 1.5f, 0.0f,
      0.357f, 2.5f,  false};  ///< Pitch 角速度内环 PID（MBC 禁用时生效）/ Pitch rate PID
  LibXR::PID<float>::Param pid_neck_angle = {
      1.0f, 13.5f, 0.0f, 0.0f,
      0.0f, 10.0f, false};  ///< 颈部电机位置环 PID / Neck position PID
  LibXR::PID<float>::Param pid_neck_omega = {
      1.0f, 3.6f, 30.0f, 0.0f,
      0.1f, 4.0f, false};  ///< 颈部电机速度内环 PID / Neck rate PID

  float neck_mit_kp =
      0.0f;  ///< 颈部 MIT 刚度 (>0 时启用 MIT 模式)/ Neck MIT kp (>0 enables MIT)
  float neck_mit_kd = 0.0f;  ///< 颈部 MIT 阻尼 / Neck MIT kd

  float small_yaw_zero = 0.0f;  ///< 小 Yaw 相对零点编码器角 (rad) / Small-yaw zero offset
  float small_yaw_min_rel =
      -1.2f;  ///< 相对大 Yaw 机械限位下界 (rad) / Relative yaw lower bound
  float small_yaw_max_rel =
      1.2f;  ///< 相对大 Yaw 机械限位上界 (rad) / Relative yaw upper bound
  float small_yaw_shrink_rel =
      0.0f;  ///< 缩头对齐目标相对角 (rad) / Small-yaw shrink park angle
  float small_yaw_center_tol =
      0.08f;  ///< 缩头归中角误差容差 (rad) / Shrink centering tolerance
  float shrink_yaw_omega_tol =
      0.15f;  ///< 缩头归中速度容差 (rad/s) / Shrink rate tolerance
  uint32_t shrink_dwell_ms =
      30U;  ///< 归中保持确认时间 (ms) / Shrink center dwell time (ms)

  float pit_zero = 0.0f;  ///< Pitch 电机编码器零点 (rad) / Pitch encoder zero offset
  float pit_max_angle = 0.11f;   ///< Pitch 惯性系上仰限位 (rad) / Pitch upper limit (rad)
  float pit_min_angle = -0.35f;  ///< Pitch 惯性系下俯限位 (rad) / Pitch lower limit (rad)
  float level_pitch =
      -0.058f;  ///< 伸缩联锁调平目标 Pitch 角 (rad) / Level pitch for interlock

  float neck_stretch_pos = 0.0f;    ///< 伸头到位目标位置 (rad) / Neck stretched position
  float neck_shrink_pos = 0.8f;     ///< 缩头到位目标位置 (rad) / Neck retracted position
  float neck_angle_upper = 0.20f;   ///< 判定伸头到位上界 (rad) / Neck extended upper gate
  float neck_angle_lower = -0.23f;  ///< 判定伸头到位下界 (rad) / Neck extended lower gate
  float neck_shrink_done_tol =
      0.08f;  ///< 缩头到位位置容差 (rad) / Shrink complete position tol
  float neck_pit_tolerance =
      0.04f;  ///< 联锁 Pitch 误差容差 (rad) / Interlock pitch tolerance
  float neck_pit_yield_pos =
      0.4f;  ///< Pitch 让位颈部位置门限 (rad) / Pitch yield neck threshold
  float neck_deadpoint_pos =
      0.55f;  ///< 伸头死点退出位置门限 (rad) / Stretch deadpoint exit pos
  float neck_stretch_assist_torque =
      0.0f;  ///< 死点颈部伸出前馈 (N·m) / Neck deadpoint stretch FF
  float pit_stretch_assist_torque =
      0.0f;  ///< 死点 Pitch 前拉助力 (N·m) / Pitch deadpoint assist
  float neck_stretch_assist_err =
      0.10f;  ///< 伸头助力最小目标超前量 (rad) / Stretch assist min lead
  bool neck_idle_relax =
      true;  ///< 颈部到位后自动失能保位 / Relax neck motor once settled
  float neck_idle_pos_tol =
      0.08f;  ///< 颈部到位失能位置容差 (rad) / Neck idle-relax pos tol
  uint32_t neck_idle_dwell_ms =
      150U;  ///< 颈部到位失能确认时间 (ms) / Neck idle-relax dwell ms
  float pit_shrink_target_pos =
      1.33f;  ///< 缩头 Pitch 折叠到位角度 (rad) / Pitch tucked pos threshold
  float pit_shrink_assist_torque =
      0.0f;  ///< 缩头 Pitch 轻推折叠力矩 (N·m) / Pitch shrink tuck torque

  float yaw_center_rate =
      3.0f;  ///< 伸缩前小 Yaw 归中斜坡速率 (rad/s) / Centering slew rate
  float neck_ramp_rate = 3.0f;    ///< 颈部电机位置斜坡速率 (rad/s) / Neck ramp rate
  float manual_yaw_rate = 3.96f;  ///< 手动 Yaw 灵敏度 (rad/s) / Manual yaw sensitivity
  float manual_pit_rate =
      1.32f;                 ///< 手动 Pitch 灵敏度 (rad/s) / Manual pitch sensitivity
  float ai_yaw_rate = 8.0f;  ///< 自瞄 Yaw 速率限幅 (rad/s) / AI yaw slew limit
  float ai_pit_rate = 2.5f;  ///< 自瞄 Pitch 速率限幅 (rad/s) / AI pitch slew limit
  float ai_yaw_safe_gate = 1.5708f;  ///< 自瞄相对偏差安全门限 (rad) / AI yaw safety gate
  float ai_ff_omega_limit = 8.0f;    ///< 自瞄前馈角速度上限 (rad/s) / AI omega FF clamp
  float ai_ff_accel_limit =
      80.0f;  ///< 自瞄前馈角加速度上限 (rad/s^2) / AI accel FF clamp

  bool pit_imu_reverse = false;  ///< Pitch IMU 极性取反 / Reverse pitch IMU polarity
  bool yaw_imu_reverse = false;  ///< 小 Yaw IMU 极性取反 / Reverse small-yaw IMU polarity
  bool big_yaw_imu_reverse =
      false;                      ///< 大 Yaw IMU 极性取反 / Reverse big-yaw IMU polarity
  uint32_t imu_timeout_ms = 50U;  ///< IMU 话题超时阈值 (ms) / IMU topic timeout (ms)
  uint32_t base_status_timeout_ms =
      120U;  ///< 下板状态反馈超时 (ms) / Base status timeout (ms)
  uint32_t interlock_timeout_ms =
      5000U;  ///< 缩伸联锁超时保护 (ms) / Interlock timeout (ms)

  bool big_yaw_hold_only =
      false;  ///< 调试开关：强制伸头期间大 Yaw 保持 HOLD / Force HOLD debug flag
  float non_coaxial_kc =
      0.0f;  ///< 非同轴前偏惯性耦合前馈系数 / Non-coaxial coupling FF gain
  float non_coaxial_brel =
      0.0f;  ///< 相对角速度阻尼补偿系数 / Relative speed damping FF gain

  float pit_lc = 0.66709f;    ///< Pitch 重力矩等效臂系数 (N·m) / Gravity torque coeff
  float pit_theta = 2.7891f;  ///< Pitch 重力相位角 (rad) / Gravity phase angle (rad)
  GimbalMbc::Param mbc{};     ///< 动量观察器动力学补偿参数 / MBC dynamics parameters

  float fric_target_rpm = 8000.0f;  ///< G4 三路摩擦轮目标转速 (RPM) / Target friction RPM
  float fric_rpm_tol =
      1200.0f;  ///< 摩擦轮转速容差保留参数 (RPM) / Friction RPM tolerance
  uint32_t fric_ready_ms =
      2500U;  ///< 摩擦轮就绪稳定等待时间 (ms) / Spin-up dwell time (ms)

  // 拨弹盘 M2006 参数 / Feeder M2006 parameters
  LibXR::PID<float>::Param pid_trig_speed = {
      1.0f,    0.008f, 0.0128f, 0.0f,
      4.6875f, 0.9f,   false};  ///< 拨弹速度环 PID / Feeder speed PID
  LibXR::PID<float>::Param pid_trig_angle = {
      1.0f, 10.0f, 0.0f, 0.0f,
      0.0f, 12.0f, false};             ///< 卡弹反转角度环 PID / Jam-recovery angle PID
  float trig_reduction_ratio = 36.0f;  ///< M2006 减速比 / Feeder reduction ratio
  uint8_t bullets_per_rev = 8U;        ///< 拨盘每转弹丸数 / Bullets per feeder rev
  float manual_shots_per_sec = 8.0f;   ///< 手动/自动连发射频 (Hz) / Target fire rate (Hz)
  float fire_rate_ramp = 10.0f;        ///< 射频斜坡加速度 (Hz/s) / Fire rate ramp (Hz/s)
  float stop_brake_curr_norm =
      0.3f;  ///< 停火主动刹车电流归一化上限 / Stop brake current limit
  float stop_release_rotor_rpm =
      36.0f;  ///< 停火释放阈值 (转子 RPM) / Stop release rotor RPM
  float jam_curr_norm_threshold =
      0.88f;  ///< 卡弹判定归一化电流阈值 / Jam current threshold
  float jam_torque_threshold = 0.027f;  ///< 卡弹判定力矩阈值 (N·m) / Jam torque threshold
  uint32_t jam_confirm_ms = 300U;   ///< 卡弹确认持续时间 (ms) / Jam confirm duration (ms)
  uint32_t jam_process_ms = 1000U;  ///< 卡弹反转恢复超时 (ms) / Jam recovery timeout (ms)
  float jam_motion_reset_rad =
      0.314159f;  ///< 有效转动清零卡弹计时阈值 (rad) / Motion reset angle
  float jam_back_angle_rad =
      0.261799f;                ///< 卡弹后退角度 (输出轴 rad) / Jam backoff output angle
  float jam_arrive_rad = 0.5f;  ///< 后退到位判据 (转子 rad) / Jam backoff arrival tol
  float heat_per_shot = 10.0f;  ///< 每发增量热量 / Heat increment per shot
  float heat_margin = 10.0f;    ///< 裁判系统热量保护余量 / Referee heat safety margin
  uint32_t ref_timeout_ms = 500U;  ///< 裁判系统消息超时 (ms) / Referee timeout (ms)
  bool allow_ref_offline_bench_test =
      false;  ///< 台架无裁判系统调试允许击发 / Bench test bypass

  const char* gimbal_cmd_topic = "gimbal_cmd";  ///< 云台控制指令 Topic / Gimbal cmd topic
  const char* launcher_cmd_topic =
      "launcher_cmd";  ///< 发射指令 Topic / Launcher cmd topic
  const char* gimbal_euler_topic =
      "gimbal_euler";                             ///< 头部欧拉角 Topic / Head Euler topic
  const char* gimbal_gyro_topic = "gimbal_gyro";  ///< 头部角速度 Topic / Head gyro topic
  const char* big_yaw_euler_topic =
      "big_yaw_euler";  ///< 大 Yaw 欧拉角 Topic / Big-yaw Euler topic
  const char* big_yaw_gyro_topic =
      "big_yaw_gyro";  ///< 大 Yaw 角速度 Topic / Big-yaw gyro topic
  const char* yaw_angle_topic =
      "small_yaw_angle";  ///< 小 Yaw 相对角输出 / Small-yaw output topic
  const char* pit_angle_topic =
      "pitchmotor_angle";  ///< Pitch 相对角输出 / Pitch output topic
  const char* neck_ext_topic =
      "neck_extended";  ///< 伸头就绪标志输出 / Neck extended flag topic
  const char* ctrl_sync_topic =
      "sentry_ctrl_sync";  ///< 跨板同步下发 / Upper->Lower sync topic
  const char* base_status_topic =
      "turtle_base_status";  ///< 下板状态回传 / Lower->Upper status topic
  const char* bullet_count_topic =
      "launcher_bullet_count";  ///< 估算发弹数 / Bullet count topic
  const char* launcher_ref_topic =
      "launcher_ref";  ///< 裁判系统发射数据 / Referee launcher topic
  const char* robot_game_ref_topic =
      "robot_game_ref";  ///< 裁判系统比赛状态 / Referee game topic

  uint32_t task_stack_depth = 2048U;  ///< 主环线程栈深度 / Main thread stack depth
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 主环线程优先级 / Thread priority
};

/**
 * @brief 2027 新龟哨上板控制模块（1 kHz 主环 + 5 拍摩擦轮慢环）。
 *        Upper-board head gimbal, neck retract interlock, tri-fric head, and
 *        atomic cross-board sync publisher (1 kHz main loop + 5-tick slow launcher loop).
 */
class TurtleHead
{
 public:
  /**
   * @brief 供 EventBinder 绑定的统一事件枚举（涵盖云台与转发给下板的底盘/拨弹模式）。
   *        Unified event IDs for EventBinder (head, chassis relay, and feeder modes).
   */
  enum class Mode : uint8_t
  {
    RELAX = 0U,    ///< 头部与底盘急停释放 Relax all actuators
    NORMAL = 1U,   ///< 伸头正常作战模式 Extended combat mode
    STRETCH = 2U,  ///< 缩头到伸头过渡模式 Transition from retracted to extended
    SHRINK = 3U,   ///< 缩头防御与底盘零位锁死 Retracted safe mode with chassis zero lock
    ENABLE = 4U,   ///< 解除急停并恢复先前工作模式 Re-enable previous active mode

    CHASSIS_RELAX = 0x10U,        ///< 请求下板底盘失能 Request chassis relax
    CHASSIS_INDEPENDENT = 0x11U,  ///< 请求底盘独立控制 Request chassis independent
    CHASSIS_ROTOR = 0x12U,        ///< 请求底盘小陀螺 Request chassis gyro spin
    CHASSIS_FOLLOW = 0x13U,       ///< 请求底盘跟随 Request chassis follow

    FEEDER_RELAX = 0x20U,       ///< 停止供弹与摩擦轮 Stop feeder and friction wheels
    FEEDER_CONTINUOUS = 0x21U,  ///< 开启连发供弹权限 Enable continuous feeding
  };

  /**
   * @brief 拨弹盘卡弹状态机状态。
   *        Feeder jam-detection state machine states.
   */
  enum class JamState : uint8_t
  {
    NORMAL = 0U,   ///< 正常供弹 Normal feeding
    SUSPECT = 1U,  ///< 疑似堵转计数中 Suspected high load counting
    CONFIRM = 2U,  ///< 确认卡弹并初始化反转 Jam confirmed, initialize backoff
    PROCESS = 3U,  ///< 执行反转退出 Executing backoff recovery
  };

  using Param = TurtleHeadParam;  ///< 配置参数类型别名 Configuration parameter type alias

  /**
   * @brief 构造 TurtleHead，绑定遥控/视觉事件并启动 1 kHz 主控线程。
   *        Construct TurtleHead, bind CMD/mode events, and launch the 1 kHz control
   * thread.
   *
   * @param motor_small_yaw 小 Yaw 电机（GM6020）引用。
   *                        Reference to the small-yaw motor (GM6020).
   * @param motor_pit 头部 Pitch 电机（DM4310）引用。
   *                  Reference to the head pitch motor (DM4310).
   * @param motor_neck 颈部伸缩电机（J4310）引用。
   *                   Reference to the neck extension motor (J4310).
   * @param fric 三路 G4 摩擦轮控制器引用。
   *             Reference to the tri-channel G4 friction motor controller.
   * @param motor_feeder 拨弹电机（M2006）引用。
   *                     Reference to the feeder motor (M2006).
   * @param cmd 控制命令中枢引用。
   *            Reference to the CMD command hub.
   * @param param 控制器、联锁与 Topic 配置参数。
   *              Controller, interlock, and topic configuration parameters.
   */
  TurtleHead(Motor& motor_small_yaw, Motor& motor_pit, Motor& motor_neck,
             G4FricMotor& fric, Motor& motor_feeder, CMD& cmd, const Param& param = {})
      : motor_yaw_(motor_small_yaw),
        motor_pit_(motor_pit),
        motor_neck_(motor_neck),
        fric_(fric),
        motor_feeder_(motor_feeder),
        cmd_(cmd),
        param_(param),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        pid_neck_angle_(param.pid_neck_angle),
        pid_neck_omega_(param.pid_neck_omega),
        pid_trig_speed_(param.pid_trig_speed),
        pid_trig_angle_(param.pid_trig_angle),
        topic_yaw_angle_(LibXR::Topic::CreateTopic<float>(param.yaw_angle_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_neck_ext_(LibXR::Topic::CreateTopic<bool>(param.neck_ext_topic)),
        topic_ctrl_sync_(LibXR::Topic::CreateTopic<TurtleSentry::SentryCtrlSync>(
            param.ctrl_sync_topic)),
        topic_base_status_(LibXR::Topic::CreateTopic<TurtleSentry::TurtleBaseStatus>(
            param.base_status_topic)),
        topic_bullet_count_(
            LibXR::Topic::CreateTopic<uint16_t>(param.bullet_count_topic)),
        topic_launcher_ref_(
            LibXR::Topic::CreateTopic<Referee::LauncherPack>(param.launcher_ref_topic)),
        topic_robot_game_ref_(
            LibXR::Topic::CreateTopic<RefereeTypes::RobotGameRefereePack>(
                param.robot_game_ref_topic)),
        mbc_(param.mbc),
        mbc_pit_(param.mbc.enable_pit),
        mbc_yaw_(param.mbc.enable_yaw)
  {
    auto lost_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, TurtleHead* self, uint32_t)
        {
          UNUSED(in_isr);
          self->SetMode(Mode::RELAX);
          self->SetMode(Mode::CHASSIS_RELAX);
          self->SetMode(Mode::FEEDER_RELAX);
        },
        this);

    auto mode_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, TurtleHead* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          self->SetMode(static_cast<Mode>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_cb);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, lost_cb);

    for (uint8_t id :
         {static_cast<uint8_t>(Mode::RELAX), static_cast<uint8_t>(Mode::NORMAL),
          static_cast<uint8_t>(Mode::STRETCH), static_cast<uint8_t>(Mode::SHRINK),
          static_cast<uint8_t>(Mode::ENABLE), static_cast<uint8_t>(Mode::CHASSIS_RELAX),
          static_cast<uint8_t>(Mode::CHASSIS_INDEPENDENT),
          static_cast<uint8_t>(Mode::CHASSIS_ROTOR),
          static_cast<uint8_t>(Mode::CHASSIS_FOLLOW),
          static_cast<uint8_t>(Mode::FEEDER_RELAX),
          static_cast<uint8_t>(Mode::FEEDER_CONTINUOUS)})
    {
      head_event_.Register(id, mode_cb);
    }

    thread_.Create(this, ThreadFunc, "turtle_head", param_.task_stack_depth,
                   param_.thread_priority);
  }

  TurtleHead(const TurtleHead&) = delete;
  TurtleHead& operator=(const TurtleHead&) = delete;

  /**
   * @brief 获取事件绑定器引用（供 EventBinder 绑定遥控挡位与模式）。
   *        Get the event router reference for EventBinder bindings.
   *
   * @return 头部模式事件对象引用。
   *         Reference to the head mode event object.
   */
  LibXR::Event& GetEvent() { return head_event_; }

  /**
   * @brief 设置头部、底盘中继或拨弹盘运行模式（线程安全）。
   *        Set head, chassis relay, or feeder mode (mutex-protected).
   *
   * @param mode 目标模式事件枚举。
   *             Target Mode enum value.
   */
  void SetMode(Mode mode)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    switch (mode)
    {
      case Mode::CHASSIS_RELAX:
        // 转发至下板 Chassis<Omni>：底盘失能 / Relay to lower board: chassis relax
        chassis_mode_ = 0U;
        return;
      case Mode::CHASSIS_INDEPENDENT:
        // 转发至下板 Chassis<Omni>：底盘独立控制 / Relay: chassis independent
        chassis_mode_ = 1U;
        return;
      case Mode::CHASSIS_ROTOR:
        // 转发至下板 Chassis<Omni>：小陀螺（缩头或未伸出时由 PublishCtrlSync 降级为
        // FOLLOW） Relay: chassis rotor (downgraded to FOLLOW by PublishCtrlSync unless
        // extended)
        chassis_mode_ = 2U;
        return;
      case Mode::CHASSIS_FOLLOW:
        // 转发至下板 Chassis<Omni>：底盘跟随 / Relay: chassis follow
        chassis_mode_ = 3U;
        return;
      case Mode::FEEDER_RELAX:
        // 停止摩擦轮启转并禁能拨弹 / Disable friction spin-up and feeder feeding
        feeder_mode_ = static_cast<uint8_t>(TurtleSentry::FeederMode::RELAX);
        return;
      case Mode::FEEDER_CONTINUOUS:
        // 允许摩擦轮就绪后连发 / Permit continuous feeding once friction wheels are ready
        feeder_mode_ = static_cast<uint8_t>(TurtleSentry::FeederMode::CONTINUOUS);
        return;
      case Mode::RELAX:
        // 急停锁存：在收到 ENABLE 前屏蔽 NORMAL/STRETCH/SHRINK 恢复
        // Emergency kill latch: block active modes until ENABLE arrives
        kill_active_ = true;
        if (requested_mode_ != Mode::RELAX)
        {
          requested_mode_ = Mode::RELAX;
          mode_changed_ = true;
        }
        return;
      case Mode::ENABLE:
        // 解除急停锁存并恢复记录的目标姿态模式 / Unlatch kill and restore desired active
        // mode
        kill_active_ = false;
        if (requested_mode_ != desired_active_mode_)
        {
          requested_mode_ = desired_active_mode_;
          mode_changed_ = true;
        }
        return;
      case Mode::NORMAL:
      case Mode::STRETCH:
      case Mode::SHRINK:
        // 记录期望活动姿态；若未处于急停锁存则立即触发模式切换边沿
        // Save desired posture mode; switch immediately unless kill-latched
        desired_active_mode_ = mode;
        if (!kill_active_ && (requested_mode_ != desired_active_mode_))
        {
          requested_mode_ = desired_active_mode_;
          mode_changed_ = true;
        }
        return;
    }
  }

  /**
   * @brief 监控周期空钩子，满足模块框架接口约定。
   *        Periodic monitor hook (no-op placeholder for module interface compatibility).
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 控制线程内部运行时状态快照。
   *        Internal runtime state tracked across iterations of the control loop.
   */
  struct LoopState
  {
    LibXR::MicrosecondTimestamp last_step_us =
        0U;  ///< 上次控制步时间戳 (us) Timestamp of previous control step (us)
    LibXR::MicrosecondTimestamp last_euler_us =
        0U;  ///< 最近收到头部欧拉角的时间戳 (us) Timestamp of last head Euler sample (us)
    LibXR::MicrosecondTimestamp last_gyro_us =
        0U;  ///< 最近收到头部角速度的时间戳 (us) Timestamp of last head gyro sample (us)
    LibXR::MicrosecondTimestamp last_big_euler_us =
        0U;  ///< 最近收到大 Yaw 欧拉角的时间戳 (us) Timestamp of last big-yaw Euler
             ///< sample (us)
    LibXR::MicrosecondTimestamp last_big_gyro_us =
        0U;  ///< 最近收到大 Yaw 角速度的时间戳 (us) Timestamp of last big-yaw gyro sample
             ///< (us)
    LibXR::MicrosecondTimestamp last_base_us =
        0U;  ///< 最近收到下板状态的时间戳 (us) Timestamp of last base status message (us)
    LibXR::MicrosecondTimestamp last_ref_us =
        0U;  ///< 最近收到裁判系统数据的时间戳 (us) Timestamp of last referee data (us)
    LibXR::MicrosecondTimestamp last_sync_pub_us =
        0U;  ///< 上次发布跨板同步帧的时间戳 (us) Timestamp of last sync publish (us)
    bool has_euler =
        false;  ///< 是否已收到头部欧拉角 Whether head Euler sample has arrived
    bool has_gyro = false;  ///< 是否已收到头部角速度 Whether head gyro sample has arrived
    bool has_big_euler =
        false;  ///< 是否已收到大 Yaw 欧拉角 Whether big-yaw Euler sample has arrived
    bool has_big_gyro =
        false;  ///< 是否已收到大 Yaw 角速度 Whether big-yaw gyro sample has arrived
    bool has_base = false;  ///< 是否已收到下板状态反馈 Whether base status has arrived
    bool has_ref =
        false;  ///< 是否已收到裁判系统发射数据 Whether referee launcher data has arrived
    Referee::LauncherPack ref_data{};  ///< 最新缓存的裁判系统发射数据包 Latest cached
                                       ///< referee launcher packet

    bool was_enabled = false;  ///< 上一拍是否处于使能状态 Whether actuators were enabled
                               ///< in previous step
    bool was_ai = false;  ///< 上一拍是否处于自瞄接管状态 Whether AI control was active in
                          ///< previous step
    bool yaw_center_ramp_init = false;  ///< 小 Yaw 归中斜坡是否已初始化 Whether small-yaw
                                        ///< centering ramp is initialized
    float yaw_center_ramp_val = 0.0f;   ///< 小 Yaw 归中斜坡当前目标相对角 (rad) Current
                                        ///< small-yaw centering ramp setpoint (rad)
    uint32_t shrink_dwell_acc_ms =
        0U;  ///< 缩头归中保持确认计时 (ms) Accumulated shrink center dwell time (ms)
    bool shrink_complete =
        false;  ///< 缩头联锁是否已完成到位 Whether retraction sequence has completed
    bool neck_retract_commanded =
        false;  ///< 是否已下发颈部缩回指令 Whether neck retraction has been commanded
    bool was_shrink_locked = false;  ///< 上一拍是否处于缩头锁死阶段 Whether
                                     ///< shrink-complete lock was active previously
    bool neck_stall_latch =
        false;  ///< 颈部电机堵转保护锁存标志 Neck motor stall protection latch
    uint32_t neck_stall_acc_ms =
        0U;  ///< 颈部堵转连续确认计时 (ms) Accumulated neck stall duration (ms)
    bool neck_idle_relaxed =
        false;  ///< 颈部到位后是否已自动失能 / Whether neck motor relaxed after settling
    uint32_t neck_idle_dwell_acc_ms =
        0U;  ///< 颈部到位失能确认累计计时 (ms) / Accumulated neck settle dwell (ms)
    bool pit_shrink_tucked =
        false;  ///< 缩头时 Pitch 是否已折叠到位 / Whether pitch reached tucked angle
    uint8_t hold_seq = 0U;  ///< 缩头 HOLD/LOCK 握手序号递增计数 Monotonic handshake
                            ///< sequence for HOLD/LOCK
    float last_big_gyro_z = 0.0f;  ///< 上一拍大 Yaw 惯性角速度 Z (rad/s) Previous big-yaw
                                   ///< Z angular velocity (rad/s)
    float big_gyro_z_ddot_filt = 0.0f;  ///< 滤波后的大 Yaw 角加速度 Z (rad/s^2) Filtered
                                        ///< big-yaw Z angular acceleration (rad/s^2)
    uint16_t state_seq =
        0U;                  ///< 跨板同步帧单调序号 Monotonic sequence for SentryCtrlSync
    uint32_t slow_div = 0U;  ///< 5 ms 慢环分频计数器 Divider counter for 5 ms slow loop
    bool fric_ready =
        false;  ///< 摩擦轮是否已达稳态就绪 Whether friction wheels are spun up and ready
    TurtleSentry::SentryCtrlSync
        last_published_sync{};  ///< 上一次发布的跨板同步快照 Snapshot of last published
                                ///< SentryCtrlSync
  };

  /**
   * @brief 将角度规范化到 [-pi, pi] 区间。
   *        Wrap an angle into the [-pi, pi] interval.
   *
   * @param angle 输入角度 (rad)。
   *              Input angle (rad).
   * @return 规范化后的角度 (rad)。
   *         Wrapped angle (rad).
   */
  static float WrapPi(float angle) { return TurtleSentry::WrapPi(angle); }

  /**
   * @brief 计算本控制周期的时间步长并对异常值限幅为 1 ms。
   *        Compute control step dt and clamp invalid/out-of-range intervals to 1 ms.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param last_step_us 上一步微秒时间戳（将在函数内更新为 now_us）。
   *                     Previous step timestamp (updated in-place to now_us).
   * @return 有效时间步长 (s)。
   *         Valid step duration (s).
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
   * @brief 静态线程入口，转发至实例主控循环 RunLoop()。
   *        Static thread entry point forwarding to the instance RunLoop().
   *
   * @param self TurtleHead 实例指针。
   *             Pointer to the TurtleHead instance.
   */
  static void ThreadFunc(TurtleHead* self) { self->RunLoop(); }

  /**
   * @brief 复位小 Yaw、Pitch 与颈部电机的全部角度/速度 PID 控制器状态。
   *        Reset all angle and rate PID controllers for small yaw, pitch, and neck.
   */
  void ResetAllPids()
  {
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_neck_angle_.Reset();
    pid_neck_omega_.Reset();
  }

  /**
   * @brief 以力矩模式驱动 GM6020 小 Yaw 电机。
   *        Drive the GM6020 small-yaw motor in torque control mode.
   *
   * @param torque_cmd 目标输出力矩指令 (N·m)。
   *                   Target torque command (N·m).
   */
  void DriveGm6020Torque(float torque_cmd)
  {
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_TORQUE;
    cmd.reduction_ratio = 1.0f;
    cmd.torque = torque_cmd;
    motor_yaw_.Control(cmd);
  }

  /**
   * @brief 更新三路 G4 摩擦轮控制并判定是否完成启转就绪。
   *        Update tri-channel G4 friction wheels and determine spin-up readiness.
   *
   * @param fric_enable_allowed 是否允许开启摩擦轮。
   *                            Whether friction wheel spin-up is permitted.
   * @param period_ms 本次慢环调用周期 (ms)。
   *                  Elapsed slow-loop period (ms).
   * @return 摩擦轮在线、运行且稳定超过就绪时间时返回 true。
   *         True when friction wheels are online, running, and spun up past ready dwell.
   */
  bool ComputeFricReady(bool fric_enable_allowed, uint32_t period_ms)
  {
    // 轮询三路 G4 电调 CAN 反馈（0x011~0x013），更新在线与运转状态
    // Poll tri-channel G4 ESC CAN feedback (0x011..0x013)
    fric_.Update();
    if (!fric_enable_allowed || !fric_.IsOnline())
    {
      // 门控未满足或任一有效通道离线：下发零转速停转帧并清零就绪计时
      // Gate closed or any active channel offline: broadcast stop and reset dwell
      fric_.Stop();
      static_cast<void>(fric_.Send());
      fric_spin_ms_ = 0U;
      return false;
    }

    // 下发三轮统一目标转速（0x010）并等待所有有效通道进入 STATUS_RUNNING
    // Command unified target RPM (0x010) and wait until all active channels report
    // running
    fric_.SetTargetRpm(param_.fric_target_rpm);
    static_cast<void>(fric_.Send());
    if (!fric_.IsRunning())
    {
      fric_spin_ms_ = 0U;
      return false;
    }

    // 连续运转满 fric_ready_ms 后置位摩擦轮就绪标志
    // Assert ready only after continuous running exceeds fric_ready_ms
    if (fric_spin_ms_ < param_.fric_ready_ms)
    {
      fric_spin_ms_ += period_ms;
    }
    return fric_spin_ms_ >= param_.fric_ready_ms;
  }

  /**
   * @brief 展开拨弹电机单圈编码器角度为连续累计角，离线时重置基线。
   *        Unwrap the feeder motor single-turn angle into continuous radians, resetting
   * on loss.
   *
   * @param trig_ok 拨弹电机反馈是否有效。
   *                Whether feeder motor feedback is valid.
   * @param fb_trig 拨弹电机当前反馈数据。
   *                Current feeder motor feedback data.
   */
  void UpdateFeederUnwrap(bool trig_ok, const Motor::Feedback& fb_trig)
  {
    if (trig_ok)
    {
      const float cur_wrap = fb_trig.abs_angle;
      if (!has_trig_unwrap_)
      {
        // 首次收到 M2006 反馈时建立单圈展开基线 / Initialize unwrap baseline on first
        // sample
        last_trig_wrap_ = cur_wrap;
        trig_total_rad_ = cur_wrap;
        has_trig_unwrap_ = true;
      }
      else
      {
        // 利用 std::remainder 取 [-pi, pi] 最短增量实现多圈连续展开
        // Accumulate shortest wrapped delta via std::remainder for multi-turn unwrapping
        trig_total_rad_ +=
            std::remainder(cur_wrap - last_trig_wrap_, static_cast<float>(LibXR::TWO_PI));
        last_trig_wrap_ = cur_wrap;
      }
    }
    else
    {
      // 拨弹电机掉线时清零展开与计弹基线，避免重连跳变误计弹
      // Reset unwrap and bullet baseline on motor loss to avoid false counts on reconnect
      has_trig_unwrap_ = false;
      has_bullet_baseline_ = false;
      partial_bullet_rad_ = 0.0f;
    }
  }

  /**
   * @brief 更新本地虚拟枪口热量并检查是否满足热量与电源门控条件。
   *        Update virtual barrel heat and check referee heat and power-output gates.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param ref_fresh 裁判系统数据是否在有效保鲜窗口内。
   *                  Whether referee data is within freshness timeout.
   * @param ref_data 最新缓存的裁判系统发射数据包。
   *                 Latest cached referee launcher packet.
   * @return 允许击发返回 true，否则返回 false。
   *         True if firing is permitted by heat and referee power gates.
   */
  bool UpdateVirtualHeatAndCheck(float dt, bool ref_fresh,
                                 const Referee::LauncherPack& ref_data)
  {
    // 本地虚拟热量按裁判冷却速率衰减，并单调向上对齐裁判实测热量
    // Decay virtual heat at referee cooling rate and clamp upward to reported heat
    const float cool_rate = ref_fresh
                                ? static_cast<float>(ref_data.rs.shooter_cooling_value +
                                                     ref_data.rb.cooling_acc)
                                : 0.0f;
    virtual_heat_ = std::max(0.0f, virtual_heat_ - cool_rate * dt);
    if (ref_fresh)
    {
      const float ref_heat = static_cast<float>(ref_data.ph.launcher_id1_17_heat);
      if (ref_heat > virtual_heat_)
      {
        virtual_heat_ = ref_heat;
      }
    }

    // 热量与发射电源门控（台架调试开关 allow_ref_offline_bench_test 可旁路裁判检查）
    // Check launcher power output and heat margin (bypassed only when bench-test flag is
    // set)
    const float heat_limit =
        ref_fresh ? static_cast<float>(ref_data.rs.shooter_heat_limit) : 0.0f;
    return param_.allow_ref_offline_bench_test ||
           (ref_fresh && (ref_data.rs.power_launcher_output != 0U) &&
            ((heat_limit <= 0.0f) ||
             ((virtual_heat_ + param_.heat_margin) <= heat_limit)));
  }

  /**
   * @brief 在停火或门控未满足时主动刹车或释放拨弹电机。
   *        Actively brake the feeder while spinning or relax it once below threshold.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param fb_trig 拨弹电机当前反馈数据。
   *                Current feeder motor feedback data.
   * @param reset_speed_when_stopped 停转后是否复位速度环 PID。
   *                                 Whether to reset the speed PID once stopped.
   */
  void BrakeOrRelaxFeeder(float dt, const Motor::Feedback& fb_trig,
                          bool reset_speed_when_stopped)
  {
    const float rotor_rpm =
        std::fabs(fb_trig.omega) * 60.0f / static_cast<float>(LibXR::TWO_PI);
    if (rotor_rpm > param_.stop_release_rotor_rpm)
    {
      // 转速仍高于释放阈值时施加限幅主动刹车电流 / Apply bounded active brake above
      // release RPM
      const float brake_curr =
          std::clamp(pid_trig_speed_.Calculate(0.0f, fb_trig.omega, dt),
                     -param_.stop_brake_curr_norm, param_.stop_brake_curr_norm);
      Motor::MotorCmd cmd{};
      cmd.mode = Motor::ControlMode::MODE_CURRENT;
      cmd.velocity = brake_curr;
      motor_feeder_.Control(cmd);
    }
    else
    {
      // 拨盘接近静止后释放电流以防堵转发热 / Relax motor once below release RPM
      if (reset_speed_when_stopped)
      {
        pid_trig_speed_.Reset();
      }
      motor_feeder_.Relax();
    }
  }

  /**
   * @brief 根据拨弹盘前向累计转角增量统计已发射弹丸数与本地虚拟热量。
   *        Accumulate estimated fired bullet count and virtual heat from forward feeder
   * travel.
   */
  void UpdateBulletAndHeatCount()
  {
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
      // 仅在非卡弹反转阶段统计超出历史最远转角的正向行程，按单发转角 step_rad
      // 计弹与加虚拟热量 Count forward travel past furthest_rad_ outside jam backoff to
      // tally bullets and heat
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
  }

  /**
   * @brief 更新拨弹盘卡弹检测与反转退出恢复状态机。
   *        Update the feeder jam-detection and backoff-recovery state machine.
   *
   * @param fb_trig 拨弹电机当前反馈数据。
   *                Current feeder motor feedback data.
   */
  void UpdateJamStateMachine(const Motor::Feedback& fb_trig)
  {
    // 力矩反馈或归一化电流指令任一超限即视为高负载 / High load if torque or current
    // command exceeds threshold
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
          // 负载虽高但拨盘仍持续前进超过阈值，重置堵转计时 / Still turning: reset stall
          // timer
          jam_motion_ref_rad_ = trig_total_rad_;
          jam_timer_ms_ = 0U;
        }
        else
        {
          // 连续停滞满 jam_confirm_ms 确认卡弹并设定后退目标角
          // Confirm jam after jam_confirm_ms stall and compute backoff target
          jam_timer_ms_ += 5U;
          if (jam_timer_ms_ >= param_.jam_confirm_ms)
          {
            jam_backoff_target_rad_ =
                trig_total_rad_ - param_.jam_back_angle_rad * param_.trig_reduction_ratio;
            jam_state_ = JamState::CONFIRM;
          }
        }
        break;
      case JamState::CONFIRM:
        // 进入反转前清零角度/速度环积分 / Reset angle and speed PIDs before reversal
        jam_timer_ms_ = 0U;
        pid_trig_angle_.Reset();
        pid_trig_speed_.Reset();
        jam_state_ = JamState::PROCESS;
        break;
      case JamState::PROCESS:
        // 反转到位或超时退出恢复，回到正常供弹 / Exit recovery on target arrival or
        // timeout
        jam_timer_ms_ += 5U;
        if ((std::fabs(jam_backoff_target_rad_ - trig_total_rad_) <
             param_.jam_arrive_rad) ||
            (jam_timer_ms_ >= param_.jam_process_ms))
        {
          jam_state_ = JamState::NORMAL;
          pid_trig_speed_.Reset();
        }
        break;
    }
  }

  /**
   * @brief 执行 5 ms 周期的拨弹供弹、卡弹反转与安全门控步进逻辑。
   *        Execute one 5 ms slow-loop feeder control step with safety gates and jam
   * recovery.
   *
   * @param dt 慢环步长 (s)。
   *           Slow-loop step duration (s).
   * @param gates_ok 上板使能、伸头、摩擦轮与供弹模式综合允许标志。
   *                 Combined gate flag for enable, neck extended, fric ready, and feeder
   * mode.
   * @param trig_ok 拨弹电机反馈是否在线有效。
   *                Whether feeder motor feedback is valid.
   * @param fb_trig 拨弹电机反馈数据。
   *                Feeder motor feedback data.
   * @param is_fire_req 当前发射指令请求标志。
   *                    Current fire request flag.
   * @param ref_fresh 裁判系统数据是否保鲜。
   *                  Whether referee data is fresh.
   * @param ref_data 最新缓存的裁判系统发射数据包。
   *                 Latest cached referee launcher packet.
   */
  void RunFeederSlowStep(float dt, bool gates_ok, bool trig_ok,
                         const Motor::Feedback& fb_trig, bool is_fire_req, bool ref_fresh,
                         const Referee::LauncherPack& ref_data)
  {
    UpdateFeederUnwrap(trig_ok, fb_trig);
    const bool heat_ok = UpdateVirtualHeatAndCheck(dt, ref_fresh, ref_data);
    // 综合安全门控：上板使能、伸头就绪、摩擦轮就绪、供弹模式、M2006
    // 在线、热量允许且无锁存故障 Combined safety gate: enable, neck extended, fric ready,
    // feeder mode, M2006 online, heat, no fault
    const bool full_gates_ok = gates_ok && trig_ok && heat_ok && !fault_latch_;

    if (!full_gates_ok)
    {
      // 门控断开时置位 waiting_release_，强制松开扳机后再恢复发射
      // Gate closed: latch waiting_release_ so trigger must release before firing resumes
      waiting_release_ = true;
      jam_state_ = JamState::NORMAL;
      jam_timer_ms_ = 0U;
      fire_rate_ramp_ = 0.0f;
      pid_trig_angle_.Reset();
      pid_trig_speed_.Reset();
      if (trig_ok)
      {
        BrakeOrRelaxFeeder(dt, fb_trig, false);
      }
      else
      {
        motor_feeder_.Relax();
      }
      return;
    }

    if (waiting_release_)
    {
      // 等待扳机释放沿，防止使能或热量恢复瞬间误击发 / Wait for trigger release edge
      if (!is_fire_req)
      {
        waiting_release_ = false;
      }
      else
      {
        fire_rate_ramp_ = 0.0f;
        pid_trig_speed_.Reset();
        motor_feeder_.Relax();
        return;
      }
    }

    if (!is_fire_req)
    {
      // 无发射请求时主动刹车停转 / Actively brake feeder when trigger is not asserted
      jam_state_ = JamState::NORMAL;
      jam_timer_ms_ = 0U;
      fire_rate_ramp_ = 0.0f;
      BrakeOrRelaxFeeder(dt, fb_trig, true);
      return;
    }

    UpdateBulletAndHeatCount();
    UpdateJamStateMachine(fb_trig);

    float out_curr_norm = 0.0f;
    if ((jam_state_ == JamState::CONFIRM) || (jam_state_ == JamState::PROCESS))
    {
      // 卡弹恢复路径：外环位置跟踪退弹目标 + 内环速度闭环输出电流
      // Jam recovery path: outer backoff angle PID -> inner speed PID -> current command
      const float omega_sp =
          pid_trig_angle_.Calculate(jam_backoff_target_rad_, trig_total_rad_, dt);
      out_curr_norm = pid_trig_speed_.Calculate(omega_sp, fb_trig.omega, dt);
      fire_rate_ramp_ = 0.0f;
    }
    else
    {
      // 正常连发路径：按 fire_rate_ramp 斜坡加速至目标射频，换算为转子目标角速度闭环
      // Normal feed path: ramp fire rate up to manual_shots_per_sec -> rotor speed PID
      const float max_delta = param_.fire_rate_ramp * dt;
      fire_rate_ramp_ += std::clamp(param_.manual_shots_per_sec - fire_rate_ramp_,
                                    -max_delta, max_delta);
      const float target_rotor_omega =
          (fire_rate_ramp_ / static_cast<float>(param_.bullets_per_rev)) *
          param_.trig_reduction_ratio * static_cast<float>(LibXR::TWO_PI);
      out_curr_norm = pid_trig_speed_.Calculate(target_rotor_omega, fb_trig.omega, dt);
    }

    last_trig_curr_norm_ = out_curr_norm;
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_CURRENT;
    cmd.velocity = out_curr_norm;
    motor_feeder_.Control(cmd);
  }

  /**
   * @brief 轮询所有异步订阅的话题并更新内部缓存与保鲜时间戳。
   *        Poll all asynchronous topic subscribers and update cached payloads and
   * timestamps.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   * @param gimbal_cmd_sub 云台控制指令订阅器。
   *                       Subscriber for gimbal command topic.
   * @param launcher_cmd_sub 发射控制指令订阅器。
   *                         Subscriber for launcher command topic.
   * @param euler_sub 头部欧拉角订阅器。
   *                  Subscriber for head Euler angle topic.
   * @param gyro_sub 头部角速度订阅器。
   *                 Subscriber for head gyroscope topic.
   * @param big_euler_sub 大 Yaw 欧拉角订阅器。
   *                      Subscriber for big-yaw Euler angle topic.
   * @param big_gyro_sub 大 Yaw 角速度订阅器。
   *                     Subscriber for big-yaw gyroscope topic.
   * @param base_sub 下板状态反馈订阅器。
   *                 Subscriber for lower-board status topic.
   * @param ref_sub 裁判系统发射数据订阅器。
   *                Subscriber for referee launcher pack topic.
   */
  void PollInputs(LibXR::MicrosecondTimestamp now_us, LoopState& state,
                  LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD>& gimbal_cmd_sub,
                  LibXR::Topic::ASyncSubscriber<CMD::LauncherCMD>& launcher_cmd_sub,
                  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>& euler_sub,
                  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>& gyro_sub,
                  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>& big_euler_sub,
                  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>& big_gyro_sub,
                  LibXR::Topic::ASyncSubscriber<TurtleSentry::TurtleBaseStatus>& base_sub,
                  LibXR::Topic::ASyncSubscriber<Referee::LauncherPack>& ref_sub)
  {
    if (gimbal_cmd_sub.Available())
    {
      gimbal_cmd_ = gimbal_cmd_sub.GetData();
      gimbal_cmd_sub.StartWaiting();
    }
    if (launcher_cmd_sub.Available())
    {
      launcher_cmd_ = launcher_cmd_sub.GetData();
      launcher_cmd_sub.StartWaiting();
    }
    if (euler_sub.Available())
    {
      euler_ = euler_sub.GetData();
      state.has_euler = true;
      state.last_euler_us = now_us;
      euler_sub.StartWaiting();
    }
    if (gyro_sub.Available())
    {
      gyro_ = gyro_sub.GetData();
      state.has_gyro = true;
      state.last_gyro_us = now_us;
      gyro_sub.StartWaiting();
    }
    if (big_euler_sub.Available())
    {
      big_euler_ = big_euler_sub.GetData();
      state.has_big_euler = true;
      state.last_big_euler_us = now_us;
      big_euler_sub.StartWaiting();
    }
    if (big_gyro_sub.Available())
    {
      big_gyro_ = big_gyro_sub.GetData();
      state.has_big_gyro = true;
      state.last_big_gyro_us = now_us;
      big_gyro_sub.StartWaiting();
    }
    if (base_sub.Available())
    {
      base_status_ = base_sub.GetData();
      state.has_base = true;
      state.last_base_us = now_us;
      base_sub.StartWaiting();
    }
    if (ref_sub.Available())
    {
      state.ref_data = ref_sub.GetData();
      state.has_ref = true;
      state.last_ref_us = now_us;
      ref_sub.StartWaiting();
    }
  }

  /**
   * @brief 进入或保持 RELAX/失能状态：释放头部三轴电机并复位滤波器与联锁状态。
   *        Enter or hold RELAX/disabled state: relax head motors and reset PIDs, MBC, and
   * interlock flags.
   *
   * @param ins_valid 头部 IMU 数据是否有效且未超时。
   *                  Whether head IMU data is valid and fresh.
   * @param ins_pit 头部当前惯性 Pitch 角 (rad)。
   *                Current head inertial pitch angle (rad).
   * @param ins_pit_gyro 头部当前惯性 Pitch 角速度 (rad/s)。
   *                     Current head inertial pitch angular rate (rad/s).
   * @param ins_yaw 头部当前惯性 Yaw 角 (rad)。
   *                Current head inertial yaw angle (rad).
   * @param ins_yaw_gyro 头部当前惯性 Yaw 角速度 (rad/s)。
   *                     Current head inertial yaw angular rate (rad/s).
   * @param neck_pos 当前颈部电机编码器位置 (rad)。
   *                 Current neck motor position (rad).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void StepRelaxState(bool ins_valid, float ins_pit, float ins_pit_gyro, float ins_yaw,
                      float ins_yaw_gyro, float neck_pos, LoopState& state)
  {
    // 所有失效/RELAX 状态：3 轴头部电机全部释放零力矩，并关闭摩擦轮与发射许可
    motor_yaw_.Relax();
    motor_pit_.Relax();
    motor_neck_.Relax();
    ResetAllPids();
    mbc_.Reset(ins_valid ? ins_pit : 0.0f, ins_valid ? ins_pit_gyro : 0.0f,
               ins_valid ? ins_yaw_gyro : 0.0f);
    target_yaw_ = ins_valid ? ins_yaw : 0.0f;
    target_pit_ = ins_valid ? ins_pit : 0.0f;
    neck_ramp_val_ = neck_pos;
    neck_ramp_target_ = neck_pos;
    state.yaw_center_ramp_init = false;
    state.shrink_dwell_acc_ms = 0U;
    state.shrink_complete = false;
    state.neck_retract_commanded = false;
    state.was_shrink_locked = false;
    state.neck_stall_latch = false;
    state.neck_stall_acc_ms = 0U;
    state.neck_idle_relaxed = false;
    state.neck_idle_dwell_acc_ms = 0U;
    state.pit_shrink_tucked = false;
    state.was_enabled = false;
    state.was_ai = false;
  }

  /**
   * @brief 执行 NORMAL 伸头作战模式：处理手/自瞄目标更新、软限位钳位与大 Yaw 模式选择。
   *        Execute NORMAL combat mode: update manual/AI setpoints, enforce relative yaw
   * limits, and select big-yaw mode.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param neck_ext_now 颈部当前是否处于伸出就绪窗口。
   *                     Whether the neck is currently within the extended window.
   * @param ins_yaw 头部当前惯性 Yaw 角 (rad)。
   *                Current head inertial yaw angle (rad).
   * @param ins_pit 头部当前惯性 Pitch 角 (rad)。
   *                Current head inertial pitch angle (rad).
   * @param small_yaw_rel 小 Yaw 相对大 Yaw 的编码器角 (rad)。
   *                      Small-yaw relative angle with respect to big yaw (rad).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   * @return 建议下发给下板的大 Yaw 运行模式。
   *         Recommended BigYawMode to dispatch to the lower board.
   */
  TurtleSentry::BigYawMode StepNormalMode(float dt, bool neck_ext_now, float ins_yaw,
                                          float ins_pit, float small_yaw_rel,
                                          LoopState& state)
  {
    // NORMAL 作战态：指令颈部伸出至 neck_stretch_pos；大 Yaw 依调试开关选 HOLD 或 FOLLOW
    // NORMAL combat mode: command neck extension; big yaw runs HOLD (debug) or FOLLOW
    state.yaw_center_ramp_init = false;
    state.neck_retract_commanded = false;
    neck_ramp_target_ = param_.neck_stretch_pos;
    const auto big_yaw_mode_cmd = param_.big_yaw_hold_only
                                      ? TurtleSentry::BigYawMode::HOLD
                                      : TurtleSentry::BigYawMode::FOLLOW;

    // 仅在自瞄模式、上位机在线且颈部已伸出就绪时允许自瞄接管
    // Enable AI aiming only when CMD is AUTO, AI gimbal is online, and neck is extended
    const bool ai_active = (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
                           cmd_.GetAIGimbalStatus() && neck_ext_now;
    if (ai_active != state.was_ai)
    {
      // 手动/自瞄切换沿锁定当前惯性角，避免目标突变 / Latch current attitude on mode edge
      target_yaw_ = ins_yaw;
      target_pit_ = ins_pit;
      state.was_ai = ai_active;
    }

    if (neck_ext_now)
    {
      if (ai_active)
      {
        // 自瞄安全门限校验：偏离当前惯性 Yaw 超过 ai_yaw_safe_gate 时保持当前姿态
        // AI safety gate: hold current INS attitude if setpoint jump exceeds
        // ai_yaw_safe_gate
        const float diff_to_ins = WrapPi(gimbal_cmd_.yaw - ins_yaw);
        if (std::fabs(diff_to_ins) < param_.ai_yaw_safe_gate)
        {
          // 斜坡跟踪上位机绝对角目标并限幅角速度/角加速度前馈
          // Slew-limit AI target angles and clamp velocity/acceleration feedforward
          const float dy = WrapPi(gimbal_cmd_.yaw - target_yaw_);
          target_yaw_ +=
              std::clamp(dy, -param_.ai_yaw_rate * dt, param_.ai_yaw_rate * dt);
          const float dp = gimbal_cmd_.pit - target_pit_;
          target_pit_ +=
              std::clamp(dp, -param_.ai_pit_rate * dt, param_.ai_pit_rate * dt);
          if (std::isfinite(gimbal_cmd_.yaw_dot))
          {
            target_yaw_dot_ = std::clamp(gimbal_cmd_.yaw_dot, -param_.ai_ff_omega_limit,
                                         param_.ai_ff_omega_limit);
          }
          if (std::isfinite(gimbal_cmd_.pit_dot))
          {
            target_pit_dot_ = std::clamp(gimbal_cmd_.pit_dot, -param_.ai_ff_omega_limit,
                                         param_.ai_ff_omega_limit);
          }
          if (std::isfinite(gimbal_cmd_.yaw_ddot))
          {
            target_yaw_ddot_ = std::clamp(gimbal_cmd_.yaw_ddot, -param_.ai_ff_accel_limit,
                                          param_.ai_ff_accel_limit);
          }
          if (std::isfinite(gimbal_cmd_.pit_ddot))
          {
            target_pit_ddot_ = std::clamp(gimbal_cmd_.pit_ddot, -param_.ai_ff_accel_limit,
                                          param_.ai_ff_accel_limit);
          }
        }
        else
        {
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
        }
      }
      else
      {
        // 手动模式：将遥控归一化杆量积分到世界系惯性目标角
        // Manual mode: integrate normalized stick rates into world-frame target angles
        target_yaw_ += gimbal_cmd_.yaw * param_.manual_yaw_rate * dt;
        target_pit_ += gimbal_cmd_.pit * param_.manual_pit_rate * dt;
      }
    }

    // 小 Yaw 相对于大 Yaw 的机械工作区软限位钳位 [small_yaw_min_rel, small_yaw_max_rel]
    // Clamp world target_yaw_ so projected small_yaw_rel stays within [min_rel, max_rel]
    const float yaw_err_from_rel = WrapPi(target_yaw_ - ins_yaw);
    const float projected_rel = small_yaw_rel + yaw_err_from_rel;
    const float clamped_rel =
        std::clamp(projected_rel, param_.small_yaw_min_rel, param_.small_yaw_max_rel);
    target_yaw_ = ins_yaw + (clamped_rel - small_yaw_rel);
    target_pit_ = std::clamp(target_pit_, param_.pit_min_angle, param_.pit_max_angle);
    return big_yaw_mode_cmd;
  }

  /**
   * @brief 执行 STRETCH 伸头过渡模式：调平 Pitch、小 Yaw 归中并斜坡伸出颈部。
   *        Execute STRETCH transition mode: level pitch, center small yaw, and ramp neck
   * to extended position.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param ins_yaw 头部当前惯性 Yaw 角 (rad)。
   *                Current head inertial yaw angle (rad).
   * @param small_yaw_rel 小 Yaw 相对大 Yaw 的编码器角 (rad)。
   *                      Small-yaw relative angle with respect to big yaw (rad).
   * @param neck_pos 当前颈部电机编码器位置 (rad)。
   *                 Current neck motor position (rad).
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   * @return 请求下板维持的大 Yaw 模式（LOCK_ZERO）。
   *         Requested BigYawMode (LOCK_ZERO) for the lower board.
   */
  TurtleSentry::BigYawMode StepStretchMode(float dt, float ins_yaw, float small_yaw_rel,
                                           float neck_pos, LoopState& state)
  {
    // STRETCH 伸头过渡态：调平 Pitch、将小 Yaw 归中至 small_yaw_shrink_rel 并伸出颈部，
    // 同时请求下板锁定大 Yaw 零位（LOCK_ZERO）防止伸展过程中干涉底盘
    // STRETCH transition: level pitch, slew small yaw to shrink_rel, extend neck, and
    // lock big yaw
    state.was_ai = false;
    state.neck_retract_commanded = false;
    target_pit_ =
        std::clamp(param_.level_pitch, param_.pit_min_angle, param_.pit_max_angle);

    if (!state.yaw_center_ramp_init)
    {
      state.yaw_center_ramp_val = small_yaw_rel;
      state.yaw_center_ramp_init = true;
    }
    const float delta = WrapPi(param_.small_yaw_shrink_rel - state.yaw_center_ramp_val);
    const float step = param_.yaw_center_rate * dt;
    state.yaw_center_ramp_val += std::clamp(delta, -step, step);
    target_yaw_ = ins_yaw + WrapPi(state.yaw_center_ramp_val - small_yaw_rel);

    const uint32_t elapsed_ms =
        (LibXR::Timebase::GetMilliseconds() - interlock_start_ms_).ToMillisecond();
    if (elapsed_ms > param_.interlock_timeout_ms)
    {
      // 联锁超时保护：冻结颈部斜坡在当前编码器位置 / Freeze neck ramp on interlock
      // timeout
      neck_ramp_target_ = neck_pos;
      neck_ramp_val_ = neck_pos;
    }
    else
    {
      neck_ramp_target_ = param_.neck_stretch_pos;
    }
    return TurtleSentry::BigYawMode::LOCK_ZERO;
  }

  /**
   * @brief 执行 SHRINK 缩头联锁模式：等待大 Yaw 零位锁稳、调平归中并安全缩回颈部。
   *        Execute SHRINK interlock mode: wait for big-yaw lock ack, level/center head,
   * and retract neck safely.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param lock_valid_now 下板是否报告大 Yaw 零位锁定稳定。
   *                       Whether the lower board reports big-yaw lock validity.
   * @param neck_ok 颈部电机反馈是否在线有效。
   *                Whether neck motor feedback is valid.
   * @param ins_yaw 头部当前惯性 Yaw 角 (rad)。
   *                Current head inertial yaw angle (rad).
   * @param ins_pit 头部当前惯性 Pitch 角 (rad)。
   *                Current head inertial pitch angle (rad).
   * @param small_yaw_rel 小 Yaw 相对大 Yaw 的编码器角 (rad)。
   *                      Small-yaw relative angle with respect to big yaw (rad).
   * @param fb_yaw 小 Yaw 电机反馈数据。
   *               Small-yaw motor feedback data.
   * @param fb_neck 颈部电机反馈数据。
   *                Neck motor feedback data.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   * @return 请求下板维持的大 Yaw 模式（LOCK_ZERO）。
   *         Requested BigYawMode (LOCK_ZERO) for the lower board.
   */
  TurtleSentry::BigYawMode StepShrinkMode(float dt, bool lock_valid_now, bool neck_ok,
                                          float ins_yaw, float ins_pit,
                                          float small_yaw_rel,
                                          const Motor::Feedback& fb_yaw,
                                          const Motor::Feedback& fb_neck,
                                          LoopState& state)
  {
    state.was_ai = false;
    target_pit_ =
        std::clamp(param_.level_pitch, param_.pit_min_angle, param_.pit_max_angle);

    if (!state.shrink_complete)
    {
      // 第一阶段：先等下板 LOCK_ZERO 零位锁稳并回显 hold_seq，再让小 Yaw 归中至缩头泊车角
      // Phase 1: wait for lower-board LOCK_ZERO ack before slewing small yaw to
      // shrink_rel
      const bool big_hold_acked =
          lock_valid_now && (base_status_.hold_ack_seq == state.hold_seq);

      if (!state.yaw_center_ramp_init)
      {
        state.yaw_center_ramp_val = small_yaw_rel;
        state.yaw_center_ramp_init = true;
      }

      if (big_hold_acked)
      {
        const float delta =
            WrapPi(param_.small_yaw_shrink_rel - state.yaw_center_ramp_val);
        const float step = param_.yaw_center_rate * dt;
        state.yaw_center_ramp_val += std::clamp(delta, -step, step);
      }
      target_yaw_ = ins_yaw + WrapPi(state.yaw_center_ramp_val - small_yaw_rel);

      // 第二阶段：确认大 Yaw 已锁、小 Yaw 在归中窗口且静止、Pitch 调平持续
      // shrink_dwell_ms Phase 2: verify big-yaw lock, small-yaw centering, and leveled
      // pitch for shrink_dwell_ms
      const bool pit_leveled =
          std::fabs(ins_pit - target_pit_) < param_.neck_pit_tolerance;
      const float yaw_shrink_err =
          std::fabs(WrapPi(small_yaw_rel - param_.small_yaw_shrink_rel));
      const bool yaw_in_shrink_window =
          yaw_shrink_err <= (param_.small_yaw_center_tol * 2.0f);
      const bool yaw_centered = (yaw_shrink_err <= param_.small_yaw_center_tol) &&
                                (std::fabs(fb_yaw.omega) <= param_.shrink_yaw_omega_tol);
      if (big_hold_acked && yaw_centered && pit_leveled)
      {
        state.shrink_dwell_acc_ms += 1U;
      }
      else
      {
        state.shrink_dwell_acc_ms = 0U;
      }

      // 第三阶段：联锁就绪后斜坡缩回颈部至 neck_shrink_pos；超时或失锁则冻结斜坡
      // Phase 3: retract neck once interlock dwells; hold ramp on timeout or lock loss
      const uint32_t elapsed_ms =
          (LibXR::Timebase::GetMilliseconds() - interlock_start_ms_).ToMillisecond();
      if (elapsed_ms > param_.interlock_timeout_ms)
      {
        neck_ramp_target_ = neck_ramp_val_;
      }
      else if (big_hold_acked && ((state.shrink_dwell_acc_ms >= param_.shrink_dwell_ms) ||
                                  (state.neck_retract_commanded && yaw_in_shrink_window)))
      {
        neck_ramp_target_ = param_.neck_shrink_pos;
        state.neck_retract_commanded = true;
      }
      else
      {
        neck_ramp_target_ = neck_ramp_val_;
        if (!big_hold_acked)
        {
          state.neck_retract_commanded = false;
        }
      }

      // 颈部缩回至 neck_shrink_done_tol 内且小 Yaw 仍在安全窗口，置位 shrink_complete
      // Latch shrink_complete once neck reaches shrink_pos inside the yaw window
      if (yaw_in_shrink_window && state.neck_retract_commanded && neck_ok &&
          (std::fabs(fb_neck.position - param_.neck_shrink_pos) <=
           param_.neck_shrink_done_tol))
      {
        state.shrink_complete = true;
      }
    }
    else
    {
      // 缩头到位：大 Yaw 与底盘零位刚性锁死，小 Yaw 在 StepActuators 中切换为相对角泊车
      // Shrink complete: maintain retracted neck while StepActuators engages shrink_lock
      // PD
      neck_ramp_target_ = param_.neck_shrink_pos;
    }
    return TurtleSentry::BigYawMode::LOCK_ZERO;
  }

  /**
   * @brief 计算并下发小 Yaw、Pitch（含重力矩/MBC/耦合前馈）与颈部（MIT 或双环）控制指令。
   *        Compute and apply actuator commands for small yaw, pitch (with
   * gravity/MBC/FF), and neck (MIT or cascade PID).
   *
   * @param dt 控制周期步长 (s)。
   *           Control step duration (s).
   * @param mode_now 当前生效的头部模式。
   *                 Currently active head mode.
   * @param big_ins_valid 大 Yaw IMU 数据是否有效且未超时。
   *                      Whether big-yaw IMU data is valid and fresh.
   * @param ins_yaw 头部当前惯性 Yaw 角 (rad)。
   *                Current head inertial yaw angle (rad).
   * @param ins_pit 头部当前惯性 Pitch 角 (rad)。
   *                Current head inertial pitch angle (rad).
   * @param ins_yaw_gyro 头部当前惯性 Yaw 角速度 (rad/s)。
   *                     Current head inertial yaw angular rate (rad/s).
   * @param ins_pit_gyro 头部当前惯性 Pitch 角速度 (rad/s)。
   *                     Current head inertial pitch angular rate (rad/s).
   * @param big_yaw_gyro_z 大 Yaw 惯性 Z 轴角速度 (rad/s)。
   *                       Big-yaw inertial Z angular velocity (rad/s).
   * @param small_yaw_rel 小 Yaw 相对大 Yaw 的编码器角 (rad)。
   *                      Small-yaw relative angle with respect to big yaw (rad).
   * @param fb_yaw 小 Yaw 电机反馈数据。
   *               Small-yaw motor feedback data.
   * @param fb_pit Pitch 电机反馈数据。
   *               Pitch motor feedback data.
   * @param fb_neck 颈部电机反馈数据。
   *                Neck motor feedback data.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void StepActuators(float dt, Mode mode_now, bool big_ins_valid, float ins_yaw,
                     float ins_pit, float ins_yaw_gyro, float ins_pit_gyro,
                     float big_yaw_gyro_z, float small_yaw_rel,
                     const Motor::Feedback& fb_yaw, const Motor::Feedback& fb_pit,
                     const Motor::Feedback& fb_neck, LoopState& state)
  {
    // 1) 颈部 J4310 位置斜坡规划与跟随超前限幅（防受阻后积分/位置指令无限拉远）
    // 1) Neck J4310 position ramp and max lead bound relative to measured position
    const float neck_delta = neck_ramp_target_ - neck_ramp_val_;
    const float neck_step = param_.neck_ramp_rate * dt;
    const float neck_step_applied = std::clamp(neck_delta, -neck_step, neck_step);
    neck_ramp_val_ += neck_step_applied;
    constexpr float NECK_MAX_LEAD_RAD = 0.45f;
    neck_ramp_val_ = std::clamp(neck_ramp_val_, fb_neck.position - NECK_MAX_LEAD_RAD,
                                fb_neck.position + NECK_MAX_LEAD_RAD);
    const float neck_vel_cmd = neck_step_applied / dt;

    // 颈部堵转监测：大偏差、低转速、高力矩持续 2500 ms 时锁存并释放颈部电机
    // Neck stall detector: latch protection after 2500 ms of high torque with minimal
    // motion
    const bool neck_stalled_now =
        (std::fabs(neck_ramp_target_ - fb_neck.position) > 0.20f) &&
        (std::fabs(fb_neck.omega) < 0.08f) && (std::fabs(fb_neck.torque) > 5.0f);
    if (neck_stalled_now)
    {
      if (state.neck_stall_acc_ms < 2500U)
      {
        state.neck_stall_acc_ms += 1U;
      }
      if (state.neck_stall_acc_ms >= 2500U)
      {
        state.neck_stall_latch = true;
        neck_ramp_val_ = fb_neck.position;
      }
    }
    else
    {
      state.neck_stall_acc_ms = 0U;
    }

    // 颈部运动使能策略：到位稳定后失能，依托气弹簧双稳态保位并降低发热
    // Motion-only neck enable: relax once settled at bistable target to reduce heating
    const float neck_err_to_target = std::fabs(neck_ramp_target_ - fb_neck.position);
    if (!param_.neck_idle_relax)
    {
      state.neck_idle_relaxed = false;
      state.neck_idle_dwell_acc_ms = 0U;
    }
    else if (state.neck_idle_relaxed)
    {
      if (neck_err_to_target > (param_.neck_idle_pos_tol + 0.12f))
      {
        state.neck_idle_relaxed = false;
        state.neck_idle_dwell_acc_ms = 0U;
        neck_ramp_val_ = fb_neck.position;
      }
    }
    else if (!state.neck_stall_latch)
    {
      if (neck_err_to_target <= param_.neck_idle_pos_tol)
      {
        if (state.neck_idle_dwell_acc_ms < param_.neck_idle_dwell_ms)
        {
          state.neck_idle_dwell_acc_ms += 1U;
        }
        if (state.neck_idle_dwell_acc_ms >= param_.neck_idle_dwell_ms)
        {
          state.neck_idle_relaxed = true;
          neck_ramp_val_ = fb_neck.position;
        }
      }
      else
      {
        state.neck_idle_dwell_acc_ms = 0U;
      }
    }

    // 2) Pitch DM4310 回退串级 PID + 重力偏置前馈（FLU 系：-pit_lc * sin(ins_pit +
    // pit_theta)）；颈部尚未越过 neck_pit_yield_pos 时让位并清空 PID/MBC，
    // 防止 Pitch ESO 饱和将头压死在限位上对抗气弹簧；死点区间内按配置叠加协同前馈助力。
    // 2) Pitch DM4310 cascade PID fallback + gravity bias feedforward; yield and reset
    // PID/MBC while neck has not cleared neck_pit_yield_pos so Pitch ESO saturation
    // cannot bind against the gas spring, and optionally apply configured deadpoint
    // assist torque.
    const bool stretch_neg = (param_.neck_stretch_pos < param_.neck_shrink_pos);
    const bool pit_yield = stretch_neg ? (fb_neck.position > param_.neck_pit_yield_pos)
                                       : (fb_neck.position < param_.neck_pit_yield_pos);
    const bool neck_stretching =
        !state.neck_stall_latch &&
        (stretch_neg
             ? (neck_ramp_target_ < fb_neck.position - param_.neck_stretch_assist_err)
             : (neck_ramp_target_ > fb_neck.position + param_.neck_stretch_assist_err));
    const bool neck_in_deadpoint =
        neck_stretching && (stretch_neg ? (fb_neck.position > param_.neck_deadpoint_pos)
                                        : (fb_neck.position < param_.neck_deadpoint_pos));
    const bool pit_assist_active =
        neck_in_deadpoint && (param_.pit_stretch_assist_torque != 0.0f);
    if (!pit_yield || (mode_now != Mode::SHRINK))
    {
      state.pit_shrink_tucked = false;
    }
    else if (fb_pit.position >= param_.pit_shrink_target_pos)
    {
      state.pit_shrink_tucked = true;
    }
    const bool pit_shrink_tuck = (mode_now == Mode::SHRINK) && pit_yield &&
                                 !state.pit_shrink_tucked &&
                                 (param_.pit_shrink_assist_torque != 0.0f);
    const float grav_pit = -param_.pit_lc * std::sin(ins_pit + param_.pit_theta);
    float pit_torque = 0.0f;
    if (pit_yield)
    {
      pid_pit_angle_.Reset();
      pid_pit_omega_.Reset();
    }
    else
    {
      const float pit_omega_sp =
          std::clamp(pid_pit_angle_.Calculate(target_pit_, ins_pit, dt) + target_pit_dot_,
                     -param_.pid_pit_angle.out_limit, param_.pid_pit_angle.out_limit);
      pit_torque = pid_pit_omega_.Calculate(pit_omega_sp, ins_pit_gyro, dt) +
                   mbc_.GetParam().j_pit * target_pit_ddot_ + grav_pit;
      const float pit_lim = pid_pit_omega_.OutLimit();
      if (pit_lim > 0.0f)
      {
        pit_torque = std::clamp(pit_torque, -pit_lim, pit_lim);
      }
    }

    // 3) 小 Yaw GM6020：区分常规世界系稳像路径与 SHRINK 到位后的机械安全泊车路径
    // (shrink_lock) 3) Small-yaw GM6020: world-frame stabilization vs SHRINK-complete
    // relative parking (shrink_lock)
    float yaw_torque = 0.0f;
    const bool shrink_lock =
        pit_yield || ((mode_now == Mode::SHRINK) &&
                      (state.neck_retract_commanded || state.shrink_complete));
    if (shrink_lock != state.was_shrink_locked)
    {
      pid_yaw_angle_.Reset();
      pid_yaw_omega_.Reset();
      state.was_shrink_locked = shrink_lock;
    }
    if (!shrink_lock)
    {
      // 常规世界系路径：串级 PID + 目标角加速度前馈，可选由 GimbalMbc + ESO 覆盖
      // World-frame path: cascade PID + accel FF, optionally overridden by GimbalMbc +
      // ESO
      const float yaw_omega_sp =
          std::clamp(pid_yaw_angle_.Calculate(target_yaw_, ins_yaw, dt) + target_yaw_dot_,
                     -param_.pid_yaw_angle.out_limit, param_.pid_yaw_angle.out_limit);
      yaw_torque = pid_yaw_omega_.Calculate(yaw_omega_sp, ins_yaw_gyro, dt) +
                   mbc_.GetParam().j_yaw0 * target_yaw_ddot_;
      const float yaw_lim = pid_yaw_omega_.OutLimit();
      if (yaw_lim > 0.0f)
      {
        yaw_torque = std::clamp(yaw_torque, -yaw_lim, yaw_lim);
      }

      const bool run_mbc_pit = mbc_pit_ && !pit_yield;
      if (run_mbc_pit || mbc_yaw_)
      {
        // GimbalMbc 刚体动力学 + ESO 扰动观测器补偿，并回传实际限幅力矩防观测量饱和
        // GimbalMbc rigid-body + ESO disturbance compensation; report applied torques
        // back
        const GimbalMbc::Reference ref{.pit_dot = target_pit_dot_,
                                       .pit_ddot = target_pit_ddot_,
                                       .yaw_dot = target_yaw_dot_,
                                       .yaw_ddot = target_yaw_ddot_};
        float mbc_pit_out = 0.0f;
        float mbc_yaw_out = 0.0f;
        mbc_.Step(dt, target_pit_ - ins_pit, WrapPi(target_yaw_ - ins_yaw), ins_pit,
                  ins_pit_gyro, ins_yaw_gyro, fb_pit.abs_angle, fb_yaw.omega, ref,
                  grav_pit, mbc_pit_out, mbc_yaw_out);
        if (run_mbc_pit)
        {
          pit_torque = mbc_pit_out;
        }
        else if (pit_yield)
        {
          pit_torque = pit_assist_active
                           ? param_.pit_stretch_assist_torque
                           : (pit_shrink_tuck ? param_.pit_shrink_assist_torque : 0.0f);
        }
        if (mbc_yaw_)
        {
          yaw_torque = mbc_yaw_out;
        }
        mbc_.Applied(pit_torque, yaw_torque);
      }
      else if (pit_yield)
      {
        mbc_.Reset(ins_pit, ins_pit_gyro, ins_yaw_gyro);
      }

      // 可选非同轴前偏甩鞭前馈（结合大 Yaw 惯性角速度/角加速度与相对速度阻尼）
      // Optional non-coaxial inertial coupling & relative-damping feedforward from
      // big-yaw IMU
      if (big_ins_valid &&
          ((param_.non_coaxial_kc != 0.0f) || (param_.non_coaxial_brel != 0.0f)))
      {
        yaw_torque += param_.non_coaxial_kc *
                          (std::cos(small_yaw_rel) * state.big_gyro_z_ddot_filt +
                           std::sin(small_yaw_rel) * big_yaw_gyro_z * big_yaw_gyro_z) +
                      param_.non_coaxial_brel * (ins_yaw_gyro - big_yaw_gyro_z);
      }
      DriveGm6020Torque(yaw_torque);
    }
    else
    {
      // shrink_lock 泊车路径：用相对编码器误差 + 相对角速度 PD 将小 Yaw 稳固锁在缩头角位
      // shrink_lock parking path: relative-angle PD locking small yaw at
      // small_yaw_shrink_rel
      const float err_rel = WrapPi(param_.small_yaw_shrink_rel - small_yaw_rel);
      const float rel_omega =
          big_ins_valid ? (ins_yaw_gyro - big_yaw_gyro_z) : fb_yaw.omega;
      yaw_torque = std::clamp(3.0f * err_rel - 0.12f * rel_omega, -0.6f, 0.6f);
      DriveGm6020Torque(yaw_torque);
    }

    // 4) 下发 Pitch DM4310 力矩指令与颈部 J4310 指令（堵转释放 / MIT / 串级力矩三选一）
    // 4) Dispatch Pitch DM4310 torque command and Neck J4310 (stall relax / MIT / cascade
    // PID)
    if (pit_yield)
    {
      if (pit_assist_active || pit_shrink_tuck)
      {
        Motor::MotorCmd pit_cmd{};
        pit_cmd.mode = Motor::ControlMode::MODE_TORQUE;
        pit_cmd.torque = pit_assist_active ? param_.pit_stretch_assist_torque
                                           : param_.pit_shrink_assist_torque;
        TurtleSentry::DriveDMMotorCmd(motor_pit_, fb_pit, pit_cmd, pid_pit_angle_,
                                      pid_pit_omega_);
      }
      else
      {
        motor_pit_.Relax();
      }
    }
    else
    {
      Motor::MotorCmd pit_cmd{};
      pit_cmd.mode = Motor::ControlMode::MODE_TORQUE;
      pit_cmd.torque = pit_torque;
      TurtleSentry::DriveDMMotorCmd(motor_pit_, fb_pit, pit_cmd, pid_pit_angle_,
                                    pid_pit_omega_);
    }

    if (state.neck_stall_latch || state.neck_idle_relaxed)
    {
      pid_neck_angle_.Reset();
      pid_neck_omega_.Reset();
      motor_neck_.Relax();
    }
    else if (param_.neck_mit_kp > 0.0f)
    {
      Motor::MotorCmd neck_cmd{};
      neck_cmd.mode = Motor::ControlMode::MODE_MIT;
      neck_cmd.position = neck_ramp_val_;
      neck_cmd.velocity = neck_vel_cmd;
      neck_cmd.kp = param_.neck_mit_kp;
      neck_cmd.kd = param_.neck_mit_kd;
      neck_cmd.torque = neck_in_deadpoint ? param_.neck_stretch_assist_torque : 0.0f;
      TurtleSentry::DriveDMMotorCmd(motor_neck_, fb_neck, neck_cmd, pid_neck_angle_,
                                    pid_neck_omega_);
    }
    else
    {
      const float neck_omega_sp =
          pid_neck_angle_.Calculate(neck_ramp_val_, fb_neck.position, dt);
      const float neck_torque =
          pid_neck_omega_.Calculate(neck_omega_sp, fb_neck.omega, dt);
      Motor::MotorCmd neck_cmd{};
      neck_cmd.mode = Motor::ControlMode::MODE_TORQUE;
      neck_cmd.torque = neck_torque;
      TurtleSentry::DriveDMMotorCmd(motor_neck_, fb_neck, neck_cmd, pid_neck_angle_,
                                    pid_neck_omega_);
    }
  }

  /**
   * @brief 按边沿触发或 10 ms 周期发布跨板原子同步帧 SentryCtrlSync。
   *        Publish the cross-board SentryCtrlSync snapshot on discrete edges or every 10
   * ms.
   *
   * @param now_us 当前微秒时间戳。
   *               Current microsecond timestamp.
   * @param allow_enable 上板是否满足使能条件。
   *                     Whether the upper board is allowed to stay enabled.
   * @param neck_ext_now 颈部是否伸出就绪。
   *                     Whether the neck is currently extended.
   * @param lock_valid_now 下板是否报告大 Yaw 零位锁定稳定。
   *                       Whether big-yaw zero lock is valid on the lower board.
   * @param mode_now 当前生效的头部模式。
   *                 Currently active head mode.
   * @param chassis_mode_req 请求的底盘模式枚举值。
   *                         Requested chassis mode value.
   * @param feeder_mode_req 请求的拨弹模式枚举值。
   *                        Requested feeder mode value.
   * @param big_yaw_mode_cmd 建议的大 Yaw 控制模式。
   *                         Commanded BigYawMode for the lower board.
   * @param state 循环状态结构体引用。
   *              Reference to the loop runtime state.
   */
  void PublishCtrlSync(LibXR::MicrosecondTimestamp now_us, bool allow_enable,
                       bool neck_ext_now, bool lock_valid_now, Mode mode_now,
                       uint8_t chassis_mode_req, uint8_t feeder_mode_req,
                       TurtleSentry::BigYawMode big_yaw_mode_cmd, LoopState& state)
  {
    TurtleSentry::SentryCtrlSync sync_now{};
    // 回显下板最新 auth_epoch 以完成重授权握手 / Echo lower-board auth_epoch
    sync_now.auth_ack = state.has_base ? base_status_.auth_epoch : 0U;
    uint8_t chassis_mode_out = allow_enable ? chassis_mode_req : 0U;
    // 未伸头就绪或处于 SHRINK 时将小陀螺 (2) 降级为跟随
    // (3)；若缩头到位后失去零位锁则强制底盘失能 (0) Downgrade ROTOR (2) to FOLLOW (3)
    // unless extended; drop chassis to RELAX (0) if lock lost post-shrink
    if (allow_enable && (!neck_ext_now || (mode_now == Mode::SHRINK)))
    {
      if (chassis_mode_out == 2U)
      {
        chassis_mode_out = 3U;
      }
    }
    if (allow_enable && (mode_now == Mode::SHRINK) && state.shrink_complete &&
        !lock_valid_now)
    {
      chassis_mode_out = 0U;
    }
    sync_now.chassis_mode = chassis_mode_out;
    sync_now.big_yaw_mode = static_cast<uint8_t>(big_yaw_mode_cmd);
    // 仅当上板使能、伸头到位且摩擦轮就绪时才允许向下板宣告非 RELAX 供弹模式
    // Gate feeder_mode on upper enable, neck extension, and friction-wheel readiness
    sync_now.feeder_mode = (allow_enable && neck_ext_now && state.fric_ready)
                               ? feeder_mode_req
                               : static_cast<uint8_t>(TurtleSentry::FeederMode::RELAX);
    sync_now.flags =
        (neck_ext_now ? TurtleSentry::SentryCtrlSync::FLAG_NECK_EXTENDED : 0U) |
        (state.fric_ready ? TurtleSentry::SentryCtrlSync::FLAG_FRIC_READY : 0U) |
        ((allow_enable && launcher_cmd_.isfire)
             ? TurtleSentry::SentryCtrlSync::FLAG_IS_FIRE
             : 0U);
    sync_now.hold_seq = state.hold_seq;
    sync_now.big_yaw_target = big_yaw_direct_target_;

    // 离散状态边沿立即发送，稳态按 10 ms 周期保活发布（state_seq 跳过 0 递增）
    // Publish immediately on discrete state edges or every 10 ms as heartbeat (non-zero
    // state_seq)
    const bool discrete_edge =
        (sync_now.auth_ack != state.last_published_sync.auth_ack) ||
        (sync_now.chassis_mode != state.last_published_sync.chassis_mode) ||
        (sync_now.big_yaw_mode != state.last_published_sync.big_yaw_mode) ||
        (sync_now.feeder_mode != state.last_published_sync.feeder_mode) ||
        (sync_now.flags != state.last_published_sync.flags) ||
        (sync_now.hold_seq != state.last_published_sync.hold_seq);
    const bool periodic_due = ((now_us - state.last_sync_pub_us).ToMillisecond() >= 10U);
    if (discrete_edge || periodic_due)
    {
      state.state_seq = static_cast<uint16_t>(
          (state.state_seq == 65535U) ? 1U : (state.state_seq + 1U));
      sync_now.state_seq = state.state_seq;
      topic_ctrl_sync_.Publish(sync_now, now_us);
      state.last_published_sync = sync_now;
      state.last_sync_pub_us = now_us;
    }
  }

  /**
   * @brief 1 kHz 主控线程循环：采集传感器、执行联锁与云台控制并调度 5 ms 发射慢环。
   *        1 kHz main control loop: poll topics, execute head/interlock control, and run
   * 5 ms launcher slow loop.
   */
  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> gimbal_cmd_sub(param_.gimbal_cmd_topic);
    LibXR::Topic::ASyncSubscriber<CMD::LauncherCMD> launcher_cmd_sub(
        param_.launcher_cmd_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_sub(
        param_.gimbal_euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_sub(
        param_.gimbal_gyro_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> big_euler_sub(
        param_.big_yaw_euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> big_gyro_sub(
        param_.big_yaw_gyro_topic);
    LibXR::Topic::ASyncSubscriber<TurtleSentry::TurtleBaseStatus> base_sub(
        param_.base_status_topic);
    LibXR::Topic::ASyncSubscriber<Referee::LauncherPack> ref_sub(
        param_.launcher_ref_topic);

    gimbal_cmd_sub.StartWaiting();
    launcher_cmd_sub.StartWaiting();
    euler_sub.StartWaiting();
    gyro_sub.StartWaiting();
    big_euler_sub.StartWaiting();
    big_gyro_sub.StartWaiting();
    base_sub.StartWaiting();
    ref_sub.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    LoopState state{};
    state.last_step_us = LibXR::Timebase::GetMicroseconds();

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      PollInputs(now_us, state, gimbal_cmd_sub, launcher_cmd_sub, euler_sub, gyro_sub,
                 big_euler_sub, big_gyro_sub, base_sub, ref_sub);
      const float dt = ComputeDt(now_us, state.last_step_us);

      const bool yaw_ok = (motor_yaw_.Update() == LibXR::ErrorCode::OK);
      const bool pit_ok = (motor_pit_.Update() == LibXR::ErrorCode::OK);
      const bool neck_ok = (motor_neck_.Update() == LibXR::ErrorCode::OK);
      const auto& fb_yaw = motor_yaw_.GetFeedback();
      const auto& fb_pit = motor_pit_.GetFeedback();
      const auto& fb_neck = motor_neck_.GetFeedback();

      const float ins_yaw = param_.yaw_imu_reverse ? -euler_.Yaw() : euler_.Yaw();
      const float ins_pit = param_.pit_imu_reverse ? -euler_.Pitch() : euler_.Pitch();
      const float ins_yaw_gyro = param_.yaw_imu_reverse ? -gyro_.z() : gyro_.z();
      const float ins_pit_gyro = param_.pit_imu_reverse ? -gyro_.y() : gyro_.y();
      const float big_yaw_ins =
          param_.big_yaw_imu_reverse ? -big_euler_.Yaw() : big_euler_.Yaw();
      const float big_yaw_gyro_z =
          param_.big_yaw_imu_reverse ? -big_gyro_.z() : big_gyro_.z();

      // 发布相对大 Yaw 的小 Yaw 编码器角与 Pitch 相对零点角，供下板 FOLLOW 随动与上层观测
      // Publish small-yaw and pitch relative angles for lower-board FOLLOW and telemetry
      float small_yaw_rel = WrapPi(fb_yaw.abs_angle - param_.small_yaw_zero);
      float pit_rel = WrapPi(fb_pit.position - param_.pit_zero);
      topic_yaw_angle_.Publish(small_yaw_rel, now_us);
      topic_pit_angle_.Publish(pit_rel, now_us);

      // 校验头部 IMU、大 Yaw IMU、下板状态、裁判数据及三轴电机反馈的保鲜与有限性
      // Supervise freshness and finiteness of head IMU, big-yaw IMU, base status,
      // referee, and motors

      const bool ins_valid =
          state.has_euler && state.has_gyro &&
          ((now_us - state.last_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - state.last_gyro_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          std::isfinite(ins_yaw) && std::isfinite(ins_pit) &&
          std::isfinite(ins_yaw_gyro) && std::isfinite(ins_pit_gyro);
      const bool big_ins_valid =
          state.has_big_euler && state.has_big_gyro &&
          ((now_us - state.last_big_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - state.last_big_gyro_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          std::isfinite(big_yaw_ins) && std::isfinite(big_yaw_gyro_z);
      const bool base_fresh =
          state.has_base && ((now_us - state.last_base_us).ToMillisecond() <=
                             param_.base_status_timeout_ms);
      const bool lock_valid_now =
          base_fresh &&
          ((base_status_.flags & TurtleSentry::TurtleBaseStatus::FLAG_LOCK_VALID) != 0U);
      const bool ref_fresh =
          state.has_ref &&
          ((now_us - state.last_ref_us).ToMillisecond() <= param_.ref_timeout_ms);
      const bool motors_valid =
          yaw_ok && pit_ok && neck_ok && std::isfinite(fb_yaw.abs_angle) &&
          std::isfinite(fb_pit.position) && std::isfinite(fb_neck.position);

      Mode mode_now = Mode::RELAX;
      bool mode_edge = false;
      uint8_t chassis_mode_req = 0U;
      uint8_t feeder_mode_req = 0U;
      {
        LibXR::Mutex::LockGuard lock(mutex_);
        mode_now = requested_mode_;
        mode_edge = mode_changed_;
        mode_changed_ = false;
        chassis_mode_req = chassis_mode_;
        feeder_mode_req = feeder_mode_;
      }

      if (big_ins_valid)
      {
        const float raw_acc = (big_yaw_gyro_z - state.last_big_gyro_z) / dt;
        state.big_gyro_z_ddot_filt += 0.1f * (raw_acc - state.big_gyro_z_ddot_filt);
        state.last_big_gyro_z = big_yaw_gyro_z;
      }
      else
      {
        state.last_big_gyro_z = 0.0f;
        state.big_gyro_z_ddot_filt = 0.0f;
      }

      // 仅当非 RELAX、三轴电机在线且头部 IMU 保鲜时允许头部闭环使能
      // Allow closed-loop head actuation only when not in RELAX, all 3 motors are valid,
      // and head IMU is fresh
      const bool allow_enable = (mode_now != Mode::RELAX) && motors_valid && ins_valid;
      bool neck_ext_now = false;
      auto big_yaw_mode_cmd = TurtleSentry::BigYawMode::RELAX;

      if (!allow_enable)
      {
        StepRelaxState(ins_valid, ins_pit, ins_pit_gyro, ins_yaw, ins_yaw_gyro,
                       fb_neck.position, state);
      }
      else
      {
        if (!state.was_enabled)
        {
          // 失能->使能上升沿：对齐当前姿态目标并复位 PID/MBC 与联锁状态
          // Disabled-to-enabled edge: latch current attitude and reset PIDs, MBC, and
          // interlocks
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
          neck_ramp_val_ = fb_neck.position;
          neck_ramp_target_ = fb_neck.position;
          state.yaw_center_ramp_init = false;
          state.shrink_dwell_acc_ms = 0U;
          state.shrink_complete = false;
          state.neck_retract_commanded = false;
          state.neck_stall_latch = false;
          state.neck_stall_acc_ms = 0U;
          state.neck_idle_relaxed = false;
          state.neck_idle_dwell_acc_ms = 0U;
          state.pit_shrink_tucked = false;
          interlock_start_ms_ = LibXR::Timebase::GetMilliseconds();
          ResetAllPids();
          mbc_.Reset(ins_pit, ins_pit_gyro, ins_yaw_gyro);
          state.was_enabled = true;
        }

        if (mode_edge)
        {
          // 姿态模式切换沿：重置联锁计时与缩头状态；进入 SHRINK 时递增 hold_seq
          // 请求下板握手 Mode-switch edge: reset interlock timers; increment hold_seq on
          // entering SHRINK
          interlock_start_ms_ = LibXR::Timebase::GetMilliseconds();
          state.shrink_dwell_acc_ms = 0U;
          state.neck_retract_commanded = false;
          state.neck_stall_latch = false;
          state.neck_stall_acc_ms = 0U;
          state.neck_idle_relaxed = false;
          state.neck_idle_dwell_acc_ms = 0U;
          state.pit_shrink_tucked = false;
          state.shrink_complete = false;
          if (mode_now == Mode::SHRINK)
          {
            state.hold_seq = static_cast<uint8_t>(
                (state.hold_seq == 255U) ? 1U : (state.hold_seq + 1U));
          }
        }

        // 伸头就绪窗口：颈部编码器在展开区间、Pitch 在允许区、未堵转且非 SHRINK 模式
        // Neck extended gate: encoder in window, pitch within limits, not stalled, and
        // not in SHRINK
        const bool neck_in_window =
            (fb_neck.position > param_.neck_angle_lower) &&
            (fb_neck.position < param_.neck_angle_upper) &&
            (ins_pit > param_.pit_min_angle - param_.neck_pit_tolerance) &&
            (ins_pit < param_.pit_max_angle + param_.neck_pit_tolerance);
        neck_ext_now =
            (mode_now != Mode::SHRINK) && neck_in_window && !state.neck_stall_latch;

        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;

        if (mode_now == Mode::NORMAL)
        {
          big_yaw_mode_cmd =
              StepNormalMode(dt, neck_ext_now, ins_yaw, ins_pit, small_yaw_rel, state);
        }
        else if (mode_now == Mode::STRETCH)
        {
          big_yaw_mode_cmd =
              StepStretchMode(dt, ins_yaw, small_yaw_rel, fb_neck.position, state);
        }
        else
        {
          big_yaw_mode_cmd = StepShrinkMode(dt, lock_valid_now, neck_ok, ins_yaw, ins_pit,
                                            small_yaw_rel, fb_yaw, fb_neck, state);
        }

        StepActuators(dt, mode_now, big_ins_valid, ins_yaw, ins_pit, ins_yaw_gyro,
                      ins_pit_gyro, big_yaw_gyro_z, small_yaw_rel, fb_yaw, fb_pit,
                      fb_neck, state);
      }

      // 5 拍分频执行 200 Hz (5 ms) 发射慢环：G4 摩擦轮控制 + M2006
      // 拨弹（launcher_cmd_.isfire 已由 CMD 依 FireMode 仲裁） 200 Hz (5 ms) launcher
      // slow loop: G4 friction wheels + M2006 feeder (isfire pre-arbitrated by
      // CMD::FireMode)
      if ((state.slow_div % 5U) == 0U)
      {
        const bool fric_allowed =
            allow_enable && neck_ext_now &&
            (feeder_mode_req ==
             static_cast<uint8_t>(TurtleSentry::FeederMode::CONTINUOUS));
        state.fric_ready = ComputeFricReady(fric_allowed, 5U);

        last_trig_ok_ = (motor_feeder_.Update() == LibXR::ErrorCode::OK);
        const auto& fb_trig = motor_feeder_.GetFeedback();
        const bool feeder_mode_ok =
            (feeder_mode_req ==
             static_cast<uint8_t>(TurtleSentry::FeederMode::CONTINUOUS));
        const bool gates_ok =
            allow_enable && neck_ext_now && state.fric_ready && feeder_mode_ok;
        RunFeederSlowStep(0.005f, gates_ok, last_trig_ok_, fb_trig, launcher_cmd_.isfire,
                          ref_fresh, state.ref_data);
        topic_bullet_count_.Publish(bullet_count_, now_us);
      }
      ++state.slow_div;

      topic_neck_ext_.Publish(neck_ext_now, now_us);
      PublishCtrlSync(now_us, allow_enable, neck_ext_now, lock_valid_now, mode_now,
                      chassis_mode_req, feeder_mode_req, big_yaw_mode_cmd, state);

      LibXR::Thread::SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_yaw_;   ///< 小 Yaw 电机（GM6020）引用 Small-yaw motor reference
  Motor& motor_pit_;   ///< 头部 Pitch 电机（DM4310）引用 Head pitch motor reference
  Motor& motor_neck_;  ///< 颈部伸缩电机（J4310）引用 Neck motor reference
  G4FricMotor&
      fric_;  ///< 三路 G4 摩擦轮控制器引用 Tri-channel G4 friction controller reference
  Motor& motor_feeder_;  ///< 拨弹电机（M2006）引用 Feeder motor reference
  CMD& cmd_;             ///< 控制命令中枢引用 CMD hub reference
  Param param_;          ///< 模块配置参数 Module configuration parameters

  LibXR::PID<float> pid_yaw_angle_;   ///< 小 Yaw 角度外环 PID Small-yaw angle PID
  LibXR::PID<float> pid_yaw_omega_;   ///< 小 Yaw 角速度内环 PID Small-yaw rate PID
  LibXR::PID<float> pid_pit_angle_;   ///< Pitch 角度外环 PID Pitch angle PID
  LibXR::PID<float> pid_pit_omega_;   ///< Pitch 角速度内环 PID Pitch rate PID
  LibXR::PID<float> pid_neck_angle_;  ///< 颈部位置外环 PID Neck position PID
  LibXR::PID<float> pid_neck_omega_;  ///< 颈部速度内环 PID Neck rate PID
  LibXR::PID<float> pid_trig_speed_;  ///< 拨弹速度环 PID Feeder speed PID
  LibXR::PID<float> pid_trig_angle_;  ///< 卡弹反转角度环 PID Jam-recovery angle PID

  uint16_t bullet_count_ = 0U;  ///< 估算累计发弹数 Estimated fired bullet count
  bool waiting_release_ =
      true;  ///< 故障或失能后等待扳机释放标志 Wait-for-trigger-release flag
  bool fault_latch_ = false;  ///< 发射故障锁存标志 Launcher fault latch flag
  bool last_trig_ok_ =
      false;  ///< 最近一次拨弹电机更新是否成功 Last feeder motor update status
  bool has_trig_unwrap_ =
      false;  ///< 拨弹角度多圈展开是否已初始化 Whether feeder angle unwrap is initialized
  float last_trig_wrap_ =
      0.0f;  ///< 上次拨弹单圈角度 (rad) Previous wrapped feeder angle (rad)
  float trig_total_rad_ =
      0.0f;  ///< 拨弹电机展开累计角度 (rad) Unwrapped total feeder angle (rad)
  bool has_bullet_baseline_ =
      false;  ///< 计弹基线位置是否已建立 Whether bullet counting baseline is set
  float furthest_rad_ =
      0.0f;  ///< 拨弹盘正向推进最远累计角 (rad) Furthest forward feeder angle (rad)
  float partial_bullet_rad_ = 0.0f;  ///< 当前未满一发弹丸的剩余转角 (rad) Remainder angle
                                     ///< toward next bullet (rad)
  float virtual_heat_ = 0.0f;  ///< 本地估算枪口热量 Locally estimated virtual barrel heat
  float fire_rate_ramp_ =
      0.0f;  ///< 射频斜坡当前目标 (Hz) Ramped firing rate setpoint (Hz)
  float last_trig_curr_norm_ =
      0.0f;  ///< 上次拨弹归一化电流输出 Last normalized feeder current command
  JamState jam_state_ =
      JamState::NORMAL;  ///< 当前卡弹状态机状态 Current jam state machine state
  uint32_t jam_timer_ms_ =
      0U;  ///< 卡弹判定/恢复计时器 (ms) Jam confirm/recovery timer (ms)
  float jam_motion_ref_rad_ = 0.0f;  ///< 卡弹疑似阶段参考角度 (rad) Reference angle for
                                     ///< motion reset in SUSPECT (rad)
  float jam_backoff_target_rad_ =
      0.0f;  ///< 卡弹反转退出目标角度 (rad) Target angle for jam backoff (rad)

  LibXR::Topic
      topic_yaw_angle_;  ///< 小 Yaw 相对角发布 Topic Small-yaw relative angle topic
  LibXR::Topic topic_pit_angle_;    ///< Pitch 相对角发布 Topic Pitch relative angle topic
  LibXR::Topic topic_neck_ext_;     ///< 颈部伸出就绪标志 Topic Neck-extended flag topic
  LibXR::Topic topic_ctrl_sync_;    ///< 跨板同步下发 Topic Upper-to-lower sync topic
  LibXR::Topic topic_base_status_;  ///< 下板状态回传 Topic Lower-to-upper status topic
  LibXR::Topic topic_bullet_count_;  ///< 估算发弹数发布 Topic Bullet count topic
  LibXR::Topic topic_launcher_ref_;  ///< 裁判系统发射数据 Topic Referee launcher topic
  LibXR::Topic
      topic_robot_game_ref_;  ///< 裁判系统比赛状态 Topic Referee game status topic

  LibXR::Event head_event_;  ///< 头部模式事件路由器 Head mode event router
  LibXR::Mutex mutex_;       ///< 模式状态切换互斥锁 Mutex protecting mode transitions
  Mode requested_mode_ =
      Mode::RELAX;  ///< 当前请求的头部模式 Currently requested head mode
  Mode desired_active_mode_ =
      Mode::NORMAL;  ///< 解除急停后恢复的目标活动模式 Desired active mode upon enable
  bool kill_active_ = true;    ///< 急停/失能锁存标志 Kill/relax lock flag
  bool mode_changed_ = false;  ///< 模式切换边沿通知标志 Mode change edge flag
  uint8_t chassis_mode_ =
      0U;  ///< 请求转发给下板的底盘模式 Requested chassis mode for lower board
  uint8_t feeder_mode_ = 0U;  ///< 当前请求的拨弹机构模式 Requested feeder mode

  CMD::GimbalCMD gimbal_cmd_{};      ///< 最新云台控制指令 Latest gimbal command
  CMD::LauncherCMD launcher_cmd_{};  ///< 最新发射控制指令 Latest launcher command
  LibXR::EulerAngle<float>
      euler_{};  ///< 最新头部 IMU 欧拉角 Latest head IMU Euler angles
  Eigen::Matrix<float, 3, 1> gyro_{
      0.0f, 0.0f, 0.0f};  ///< 最新头部 IMU 角速度 Latest head IMU gyro rates
  LibXR::EulerAngle<float>
      big_euler_{};  ///< 最新大 Yaw IMU 欧拉角 Latest big-yaw IMU Euler angles
  Eigen::Matrix<float, 3, 1> big_gyro_{
      0.0f, 0.0f, 0.0f};  ///< 最新大 Yaw IMU 角速度 Latest big-yaw IMU gyro rates
  TurtleSentry::TurtleBaseStatus
      base_status_{};  ///< 最新下板状态回传快照 Latest lower-board status snapshot

  float target_yaw_ =
      0.0f;  ///< 小 Yaw 惯性目标角 (rad) Small-yaw inertial target angle (rad)
  float target_pit_ = 0.0f;  ///< Pitch 惯性目标角 (rad) Pitch inertial target angle (rad)
  float big_yaw_direct_target_ =
      0.0f;  ///< 下板 DIRECT 模式目标角 (rad) Big-yaw DIRECT mode target (rad)
  float target_yaw_dot_ =
      0.0f;  ///< 自瞄 Yaw 前馈角速度 (rad/s) AI yaw feedforward velocity (rad/s)
  float target_yaw_ddot_ =
      0.0f;  ///< 自瞄 Yaw 前馈角加速度 (rad/s^2) AI yaw feedforward accel (rad/s^2)
  float target_pit_dot_ =
      0.0f;  ///< 自瞄 Pitch 前馈角速度 (rad/s) AI pitch feedforward velocity (rad/s)
  float target_pit_ddot_ =
      0.0f;  ///< 自瞄 Pitch 前馈角加速度 (rad/s^2) AI pitch feedforward accel (rad/s^2)
  float neck_ramp_target_ = 0.0f;  ///< 颈部目标位置 (rad) Neck target position (rad)
  float neck_ramp_val_ = 0.0f;  ///< 颈部斜坡当前设定点 (rad) Neck ramped setpoint (rad)
  LibXR::MillisecondTimestamp interlock_start_ms_ =
      0U;  ///< 伸缩联锁计时起点 (ms) Interlock phase start time (ms)
  uint32_t fric_spin_ms_ =
      0U;  ///< 摩擦轮连续运行稳态计时 (ms) Accumulated friction spin-up time (ms)

  GimbalMbc mbc_;  ///< 云台动量观察器动力学补偿器 Gimbal momentum-observer compensator
  bool mbc_pit_ =
      false;  ///< Pitch 轴是否启用 MBC 补偿 Whether MBC compensation is enabled for pitch
  bool mbc_yaw_ = false;  ///< 小 Yaw 轴是否启用 MBC 补偿 Whether MBC compensation is
                          ///< enabled for small yaw

  LibXR::Thread thread_;  ///< 1 kHz 控制主线程对象 1 kHz main control thread object
};
