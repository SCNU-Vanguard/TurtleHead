#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 2027 新龟哨上板一体化控制模块：小 Yaw GM6020 + Head Pitch DM4310 + Neck J4310 缩头联锁 + 三轮 G4 摩擦轮与跨板原子同步 / Upper sentry head controller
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
 * @brief 2027 新龟哨上板控制模块（1 kHz 主环 + 5 拍摩擦轮慢环）。
 *        Upper-board head gimbal, neck retract interlock, tri-fric head, and
 *        atomic cross-board sync publisher.
 */
class TurtleHead
{
 public:
  /// 供 EventBinder 绑定的统一事件枚举（涵盖云台与转发给下板的底盘/拨弹模式）
  enum class Mode : uint8_t
  {
    RELAX = 0U,
    NORMAL = 1U,
    STRETCH = 2U,
    SHRINK = 3U,
    ENABLE = 4U,

    CHASSIS_RELAX = 0x10U,
    CHASSIS_INDEPENDENT = 0x11U,
    CHASSIS_ROTOR = 0x12U,
    CHASSIS_FOLLOW = 0x13U,

    FEEDER_RELAX = 0x20U,
    FEEDER_CONTINUOUS = 0x21U,
  };

  struct Param
  {
    LibXR::PID<float>::Param pid_yaw_angle = {1.0f, 12.0f, 0.0f, 0.004f, 0.0f, 10.0f, true};
    LibXR::PID<float>::Param pid_yaw_omega = {1.0f, 0.71f, 4.5f, 0.0f, 0.333f, 2.2f, false};
    LibXR::PID<float>::Param pid_pit_angle = {1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 10.0f, false};
    LibXR::PID<float>::Param pid_pit_omega = {1.0f, 0.35f, 1.5f, 0.0f, 0.357f, 2.5f, false};
    LibXR::PID<float>::Param pid_neck_angle = {1.0f, 13.5f, 0.0f, 0.0f, 0.0f, 10.0f, false};
    LibXR::PID<float>::Param pid_neck_omega = {1.0f, 3.6f, 30.0f, 0.0f, 0.1f, 4.0f, false};

    float neck_mit_kp = 0.0f;
    float neck_mit_kd = 0.0f;

    float small_yaw_zero = 0.0f;
    float small_yaw_min_rel = -1.2f;  ///< 相对大 Yaw 机械限位下界 (rad)
    float small_yaw_max_rel = 1.2f;   ///< 相对大 Yaw 机械限位上界 (rad)
    float small_yaw_shrink_rel = 0.0f;
    float small_yaw_center_tol = 0.08f;
    float shrink_yaw_omega_tol = 0.15f;
    uint32_t shrink_dwell_ms = 30U;

    float pit_zero = 0.0f;
    float pit_max_angle = 0.11f;
    float pit_min_angle = -0.35f;
    float level_pitch = -0.058f;

    float neck_stretch_pos = 0.0f;
    float neck_shrink_pos = 0.8f;
    float neck_angle_upper = 0.20f;
    float neck_angle_lower = -0.23f;
    float neck_shrink_done_tol = 0.08f;
    float neck_pit_tolerance = 0.04f;

    float yaw_center_rate = 3.0f;
    float neck_ramp_rate = 3.0f;
    float manual_yaw_rate = 3.96f;
    float manual_pit_rate = 1.32f;
    float ai_yaw_rate = 8.0f;
    float ai_pit_rate = 2.5f;
    float ai_yaw_safe_gate = 1.5708f;
    float ai_ff_omega_limit = 8.0f;
    float ai_ff_accel_limit = 80.0f;

    bool pit_imu_reverse = false;
    bool yaw_imu_reverse = false;
    bool big_yaw_imu_reverse = false;
    uint32_t imu_timeout_ms = 50U;
    uint32_t base_status_timeout_ms = 120U;
    uint32_t interlock_timeout_ms = 5000U;

    bool big_yaw_hold_only = false;  ///< 调试开关：强制伸头期间大 Yaw 保持 HOLD
    float non_coaxial_kc = 0.0f;     ///< 非同轴前偏惯性耦合前馈系数
    float non_coaxial_brel = 0.0f;   ///< 相对角速度阻尼补偿系数

    float pit_lc = 0.66709f;
    float pit_theta = 2.7891f;
    GimbalMbc::Param mbc{};

    float fric_target_rpm = 8000.0f;
    float fric_rpm_tol = 1200.0f;
    uint32_t fric_ready_ms = 2500U;

    const char* gimbal_cmd_topic = "gimbal_cmd";
    const char* launcher_cmd_topic = "launcher_cmd";
    const char* gimbal_euler_topic = "gimbal_euler";
    const char* gimbal_gyro_topic = "gimbal_gyro";
    const char* big_yaw_euler_topic = "big_yaw_euler";
    const char* big_yaw_gyro_topic = "big_yaw_gyro";
    const char* yaw_angle_topic = "small_yaw_angle";
    const char* pit_angle_topic = "pitchmotor_angle";
    const char* neck_ext_topic = "neck_extended";
    const char* ctrl_sync_topic = "sentry_ctrl_sync";
    const char* base_status_topic = "turtle_base_status";
    const char* bullet_count_topic = "launcher_bullet_count";
    const char* robot_game_ref_topic = "robot_game_ref";

    uint32_t task_stack_depth = 2048U;
    LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;
  };

  TurtleHead(Motor& motor_small_yaw, Motor& motor_pit, Motor& motor_neck,
             G4FricMotor& fric, CMD& cmd, const Param& param = {})
      : motor_yaw_(motor_small_yaw),
        motor_pit_(motor_pit),
        motor_neck_(motor_neck),
        fric_(fric),
        cmd_(cmd),
        param_(param),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        pid_neck_angle_(param.pid_neck_angle),
        pid_neck_omega_(param.pid_neck_omega),
        topic_yaw_angle_(LibXR::Topic::CreateTopic<float>(param.yaw_angle_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_neck_ext_(LibXR::Topic::CreateTopic<bool>(param.neck_ext_topic)),
        topic_ctrl_sync_(
            LibXR::Topic::CreateTopic<TurtleSentry::SentryCtrlSync>(param.ctrl_sync_topic)),
        topic_base_status_(LibXR::Topic::CreateTopic<TurtleSentry::TurtleBaseStatus>(
            param.base_status_topic)),
        topic_bullet_count_(LibXR::Topic::CreateTopic<uint16_t>(param.bullet_count_topic)),
        topic_robot_game_ref_(LibXR::Topic::CreateTopic<RefereeTypes::RobotGameRefereePack>(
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

    for (uint8_t id : {static_cast<uint8_t>(Mode::RELAX),
                       static_cast<uint8_t>(Mode::NORMAL),
                       static_cast<uint8_t>(Mode::STRETCH),
                       static_cast<uint8_t>(Mode::SHRINK),
                       static_cast<uint8_t>(Mode::ENABLE),
                       static_cast<uint8_t>(Mode::CHASSIS_RELAX),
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

  LibXR::Event& GetEvent() { return head_event_; }

  void SetMode(Mode mode)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    switch (mode)
    {
      case Mode::CHASSIS_RELAX:
        chassis_mode_ = 0U;
        return;
      case Mode::CHASSIS_INDEPENDENT:
        chassis_mode_ = 1U;
        return;
      case Mode::CHASSIS_ROTOR:
        chassis_mode_ = 2U;
        return;
      case Mode::CHASSIS_FOLLOW:
        chassis_mode_ = 3U;
        return;
      case Mode::FEEDER_RELAX:
        feeder_mode_ = static_cast<uint8_t>(TurtleSentry::FeederMode::RELAX);
        return;
      case Mode::FEEDER_CONTINUOUS:
        feeder_mode_ = static_cast<uint8_t>(TurtleSentry::FeederMode::CONTINUOUS);
        return;
      case Mode::RELAX:
        kill_active_ = true;
        if (requested_mode_ != Mode::RELAX)
        {
          requested_mode_ = Mode::RELAX;
          mode_changed_ = true;
        }
        return;
      case Mode::ENABLE:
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
        desired_active_mode_ = mode;
        if (!kill_active_ && (requested_mode_ != desired_active_mode_))
        {
          requested_mode_ = desired_active_mode_;
          mode_changed_ = true;
        }
        return;
    }
  }

  void OnMonitor() {}

 private:
  static float WrapPi(float angle)
  {
    return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
  }

  static void ThreadFunc(TurtleHead* self) { self->RunLoop(); }

  void ResetAllPids()
  {
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_neck_angle_.Reset();
    pid_neck_omega_.Reset();
  }

  static void DriveDMMotorCmd(Motor& motor, const Motor::Feedback& fb,
                              const Motor::MotorCmd& cmd, LibXR::PID<float>& pid_ang,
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
      motor.Control(cmd);
    }
  }

  void DriveGm6020Torque(float torque_cmd)
  {
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_TORQUE;
    cmd.reduction_ratio = 1.0f;
    cmd.torque = torque_cmd;
    motor_yaw_.Control(cmd);
  }

  bool ComputeFricReady(bool fric_enable_allowed, uint32_t period_ms)
  {
    fric_.Update();
    if (!fric_enable_allowed || !fric_.IsOnline())
    {
      fric_.Stop();
      static_cast<void>(fric_.Send());
      fric_spin_ms_ = 0U;
      return false;
    }

    fric_.SetTargetRpm(param_.fric_target_rpm);
    static_cast<void>(fric_.Send());
    if (!fric_.IsRunning())
    {
      fric_spin_ms_ = 0U;
      return false;
    }

    const auto& rpm = fric_.GetActualRpm();
    const bool rpm_in_band =
        (std::fabs(std::fabs(static_cast<float>(rpm[0])) - param_.fric_target_rpm) <=
         param_.fric_rpm_tol) &&
        (std::fabs(std::fabs(static_cast<float>(rpm[1])) - param_.fric_target_rpm) <=
         param_.fric_rpm_tol) &&
        (std::fabs(std::fabs(static_cast<float>(rpm[2])) - param_.fric_target_rpm) <=
         param_.fric_rpm_tol);
    if (!rpm_in_band)
    {
      fric_spin_ms_ = 0U;
      return false;
    }

    if (fric_spin_ms_ < param_.fric_ready_ms)
    {
      fric_spin_ms_ += period_ms;
    }
    return fric_spin_ms_ >= param_.fric_ready_ms;
  }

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

    gimbal_cmd_sub.StartWaiting();
    launcher_cmd_sub.StartWaiting();
    euler_sub.StartWaiting();
    gyro_sub.StartWaiting();
    big_euler_sub.StartWaiting();
    big_gyro_sub.StartWaiting();
    base_sub.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    auto last_step_us = LibXR::Timebase::GetMicroseconds();
    LibXR::MicrosecondTimestamp last_euler_us = 0U;
    LibXR::MicrosecondTimestamp last_gyro_us = 0U;
    LibXR::MicrosecondTimestamp last_big_euler_us = 0U;
    LibXR::MicrosecondTimestamp last_big_gyro_us = 0U;
    LibXR::MicrosecondTimestamp last_base_us = 0U;
    LibXR::MicrosecondTimestamp last_sync_pub_us = 0U;
    bool has_euler = false;
    bool has_gyro = false;
    bool has_big_euler = false;
    bool has_big_gyro = false;
    bool has_base = false;

    bool was_enabled = false;
    bool was_ai = false;
    bool was_big_direct = false;
    bool yaw_center_ramp_init = false;
    float yaw_center_ramp_val = 0.0f;
    uint32_t shrink_dwell_acc_ms = 0U;
    bool shrink_complete = false;
    uint8_t hold_seq = 0U;
    float last_big_gyro_z = 0.0f;
    float big_gyro_z_ddot_filt = 0.0f;
    uint16_t state_seq = 0U;
    uint32_t slow_div = 0U;
    bool fric_ready = false;
    TurtleSentry::SentryCtrlSync last_published_sync{};

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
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
        has_euler = true;
        last_euler_us = now_us;
        euler_sub.StartWaiting();
      }
      if (gyro_sub.Available())
      {
        gyro_ = gyro_sub.GetData();
        has_gyro = true;
        last_gyro_us = now_us;
        gyro_sub.StartWaiting();
      }
      if (big_euler_sub.Available())
      {
        big_euler_ = big_euler_sub.GetData();
        has_big_euler = true;
        last_big_euler_us = now_us;
        big_euler_sub.StartWaiting();
      }
      if (big_gyro_sub.Available())
      {
        big_gyro_ = big_gyro_sub.GetData();
        has_big_gyro = true;
        last_big_gyro_us = now_us;
        big_gyro_sub.StartWaiting();
      }
      if (base_sub.Available())
      {
        base_status_ = base_sub.GetData();
        has_base = true;
        last_base_us = now_us;
        base_sub.StartWaiting();
        topic_bullet_count_.Publish(base_status_.bullet_count, now_us);
      }

      float dt = (now_us - last_step_us).ToSecondf();
      last_step_us = now_us;
      if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
      {
        dt = 0.001f;
      }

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

      const float small_yaw_rel = WrapPi(fb_yaw.abs_angle - param_.small_yaw_zero);
      const float pit_rel = WrapPi(fb_pit.position - param_.pit_zero);
      topic_yaw_angle_.Publish(small_yaw_rel, now_us);
      topic_pit_angle_.Publish(pit_rel, now_us);

      const bool ins_valid =
          has_euler && has_gyro &&
          ((now_us - last_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - last_gyro_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          std::isfinite(ins_yaw) && std::isfinite(ins_pit) &&
          std::isfinite(ins_yaw_gyro) && std::isfinite(ins_pit_gyro);

      const bool big_ins_valid =
          has_big_euler && has_big_gyro &&
          ((now_us - last_big_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - last_big_gyro_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          std::isfinite(big_yaw_ins) && std::isfinite(big_yaw_gyro_z);

      const bool base_fresh =
          has_base &&
          ((now_us - last_base_us).ToMillisecond() <= param_.base_status_timeout_ms);

      const bool motors_valid = yaw_ok && pit_ok && neck_ok &&
                                std::isfinite(fb_yaw.abs_angle) &&
                                std::isfinite(fb_pit.position) &&
                                std::isfinite(fb_neck.position);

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
        const float raw_acc = (big_yaw_gyro_z - last_big_gyro_z) / dt;
        big_gyro_z_ddot_filt += 0.1f * (raw_acc - big_gyro_z_ddot_filt);
        last_big_gyro_z = big_yaw_gyro_z;
      }
      else
      {
        last_big_gyro_z = 0.0f;
        big_gyro_z_ddot_filt = 0.0f;
      }

      const bool allow_enable = (mode_now != Mode::RELAX) && motors_valid && ins_valid;

      bool neck_ext_now = false;
      auto big_yaw_mode_cmd = TurtleSentry::BigYawMode::RELAX;

      if (!allow_enable)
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
        neck_ramp_val_ = fb_neck.position;
        neck_ramp_target_ = fb_neck.position;
        yaw_center_ramp_init = false;
        shrink_dwell_acc_ms = 0U;
        shrink_complete = false;
        was_enabled = false;
        was_ai = false;
        was_big_direct = false;
        big_yaw_mode_cmd = TurtleSentry::BigYawMode::RELAX;
      }
      else
      {
        if (!was_enabled)
        {
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
          neck_ramp_val_ = fb_neck.position;
          neck_ramp_target_ = fb_neck.position;
          yaw_center_ramp_init = false;
          shrink_dwell_acc_ms = 0U;
          shrink_complete = false;
          interlock_start_ms_ = LibXR::Timebase::GetMilliseconds();
          ResetAllPids();
          mbc_.Reset(ins_pit, ins_pit_gyro, ins_yaw_gyro);
          was_enabled = true;
        }

        if (mode_edge)
        {
          interlock_start_ms_ = LibXR::Timebase::GetMilliseconds();
          shrink_dwell_acc_ms = 0U;
          if (mode_now == Mode::SHRINK)
          {
            hold_seq = static_cast<uint8_t>((hold_seq == 255U) ? 1U : (hold_seq + 1U));
            shrink_complete = false;
          }
          else
          {
            shrink_complete = false;
          }
        }

        const bool neck_in_window =
            (fb_neck.position > param_.neck_angle_lower) &&
            (fb_neck.position < param_.neck_angle_upper) &&
            (ins_pit > param_.pit_min_angle - param_.neck_pit_tolerance) &&
            (ins_pit < param_.pit_max_angle + param_.neck_pit_tolerance);
        neck_ext_now = (mode_now != Mode::SHRINK) && neck_in_window;

        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;

        if (mode_now == Mode::NORMAL)
        {
          yaw_center_ramp_init = false;
          was_big_direct = false;
          neck_ramp_target_ = param_.neck_stretch_pos;
          big_yaw_mode_cmd = param_.big_yaw_hold_only
                                 ? TurtleSentry::BigYawMode::HOLD
                                 : TurtleSentry::BigYawMode::FOLLOW;

          const bool ai_active = (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
                                 cmd_.GetAIGimbalStatus() && neck_ext_now;
          if (ai_active != was_ai)
          {
            target_yaw_ = ins_yaw;
            target_pit_ = ins_pit;
            was_ai = ai_active;
          }

          if (neck_ext_now)
          {
            if (ai_active)
            {
              const float diff_to_ins = WrapPi(gimbal_cmd_.yaw - ins_yaw);
              if (std::fabs(diff_to_ins) < param_.ai_yaw_safe_gate)
              {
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
                  target_yaw_ddot_ =
                      std::clamp(gimbal_cmd_.yaw_ddot, -param_.ai_ff_accel_limit,
                                 param_.ai_ff_accel_limit);
                }
                if (std::isfinite(gimbal_cmd_.pit_ddot))
                {
                  target_pit_ddot_ =
                      std::clamp(gimbal_cmd_.pit_ddot, -param_.ai_ff_accel_limit,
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
              target_yaw_ += gimbal_cmd_.yaw * param_.manual_yaw_rate * dt;
              target_pit_ += gimbal_cmd_.pit * param_.manual_pit_rate * dt;
            }
          }

          // 小 Yaw 相对于大 Yaw 的机械软限位钳位
          const float yaw_err_from_rel = WrapPi(target_yaw_ - ins_yaw);
          const float projected_rel = small_yaw_rel + yaw_err_from_rel;
          const float clamped_rel =
              std::clamp(projected_rel, param_.small_yaw_min_rel, param_.small_yaw_max_rel);
          target_yaw_ = ins_yaw + (clamped_rel - small_yaw_rel);
          target_pit_ = std::clamp(target_pit_, param_.pit_min_angle, param_.pit_max_angle);
        }
        else if (mode_now == Mode::STRETCH)
        {
          was_ai = false;
          was_big_direct = false;
          big_yaw_mode_cmd = TurtleSentry::BigYawMode::HOLD;
          target_pit_ =
              std::clamp(param_.level_pitch, param_.pit_min_angle, param_.pit_max_angle);

          if (!yaw_center_ramp_init)
          {
            yaw_center_ramp_val = small_yaw_rel;
            yaw_center_ramp_init = true;
          }
          const float delta = WrapPi(param_.small_yaw_shrink_rel - yaw_center_ramp_val);
          const float step = param_.yaw_center_rate * dt;
          yaw_center_ramp_val += std::clamp(delta, -step, step);
          target_yaw_ = ins_yaw + WrapPi(yaw_center_ramp_val - small_yaw_rel);

          const uint32_t elapsed_ms =
              (LibXR::Timebase::GetMilliseconds() - interlock_start_ms_).ToMillisecond();
          neck_ramp_target_ =
              (elapsed_ms > param_.interlock_timeout_ms) ? neck_ramp_val_ : param_.neck_stretch_pos;
        }
        else  // Mode::SHRINK
        {
          was_ai = false;
          target_pit_ =
              std::clamp(param_.level_pitch, param_.pit_min_angle, param_.pit_max_angle);

          if (!shrink_complete)
          {
            was_big_direct = false;
            big_yaw_mode_cmd = TurtleSentry::BigYawMode::HOLD;

            const bool big_hold_acked =
                base_fresh && (base_status_.hold_ack_seq == hold_seq);

            if (!yaw_center_ramp_init)
            {
              yaw_center_ramp_val = small_yaw_rel;
              yaw_center_ramp_init = true;
            }

            if (big_hold_acked)
            {
              const float delta = WrapPi(param_.small_yaw_shrink_rel - yaw_center_ramp_val);
              const float step = param_.yaw_center_rate * dt;
              yaw_center_ramp_val += std::clamp(delta, -step, step);
            }
            target_yaw_ = ins_yaw + WrapPi(yaw_center_ramp_val - small_yaw_rel);

            const bool pit_leveled =
                std::fabs(ins_pit - target_pit_) < param_.neck_pit_tolerance;
            const bool yaw_centered =
                (std::fabs(WrapPi(small_yaw_rel - param_.small_yaw_shrink_rel)) <=
                 param_.small_yaw_center_tol) &&
                (std::fabs(fb_yaw.omega) <= param_.shrink_yaw_omega_tol);
            if (big_hold_acked && yaw_centered && pit_leveled)
            {
              shrink_dwell_acc_ms += 1U;
            }
            else
            {
              shrink_dwell_acc_ms = 0U;
            }

            const uint32_t elapsed_ms =
                (LibXR::Timebase::GetMilliseconds() - interlock_start_ms_).ToMillisecond();
            if (elapsed_ms > param_.interlock_timeout_ms)
            {
              neck_ramp_target_ = neck_ramp_val_;
            }
            else if (big_hold_acked && (shrink_dwell_acc_ms >= param_.shrink_dwell_ms))
            {
              neck_ramp_target_ = param_.neck_shrink_pos;
            }
            else
            {
              neck_ramp_target_ = neck_ramp_val_;
            }

            if (std::fabs(fb_neck.position - param_.neck_shrink_pos) <=
                param_.neck_shrink_done_tol)
            {
              shrink_complete = true;
            }
          }
          else
          {
            // 缩头到位：失能小 Yaw，切换 CMD.yaw 控制下板大 Yaw（传世界系绝对角）
            neck_ramp_target_ = param_.neck_shrink_pos;
            if (big_ins_valid)
            {
              big_yaw_mode_cmd = TurtleSentry::BigYawMode::DIRECT;
              if (!was_big_direct)
              {
                big_yaw_direct_target_ = big_yaw_ins;
                was_big_direct = true;
              }
              if (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL)
              {
                const float dy = WrapPi(gimbal_cmd_.yaw - big_yaw_direct_target_);
                big_yaw_direct_target_ +=
                    std::clamp(dy, -param_.ai_yaw_rate * dt, param_.ai_yaw_rate * dt);
              }
              else
              {
                big_yaw_direct_target_ += gimbal_cmd_.yaw * param_.manual_yaw_rate * dt;
              }
            }
            else
            {
              was_big_direct = false;
              big_yaw_mode_cmd = TurtleSentry::BigYawMode::RELAX;
            }
          }
        }

        // 1 kHz 物理电机输出
        const float neck_delta = neck_ramp_target_ - neck_ramp_val_;
        const float neck_step = param_.neck_ramp_rate * dt;
        const float neck_step_applied = std::clamp(neck_delta, -neck_step, neck_step);
        neck_ramp_val_ += neck_step_applied;
        const float neck_vel_cmd = neck_step_applied / dt;

        const float grav_pit = -param_.pit_lc * std::sin(ins_pit + param_.pit_theta);
        const float pit_omega_sp = std::clamp(
            pid_pit_angle_.Calculate(target_pit_, ins_pit, dt) + target_pit_dot_,
            -param_.pid_pit_angle.out_limit, param_.pid_pit_angle.out_limit);
        float pit_torque = pid_pit_omega_.Calculate(pit_omega_sp, ins_pit_gyro, dt) +
                           mbc_.GetParam().j_pit * target_pit_ddot_ + grav_pit;
        const float pit_lim = pid_pit_omega_.OutLimit();
        if (pit_lim > 0.0f)
        {
          pit_torque = std::clamp(pit_torque, -pit_lim, pit_lim);
        }

        float yaw_torque = 0.0f;
        const bool small_yaw_active = !((mode_now == Mode::SHRINK) && shrink_complete);
        if (small_yaw_active)
        {
          const float yaw_omega_sp = std::clamp(
              pid_yaw_angle_.Calculate(target_yaw_, ins_yaw, dt) + target_yaw_dot_,
              -param_.pid_yaw_angle.out_limit, param_.pid_yaw_angle.out_limit);
          yaw_torque = pid_yaw_omega_.Calculate(yaw_omega_sp, ins_yaw_gyro, dt) +
                       mbc_.GetParam().j_yaw0 * target_yaw_ddot_;
          const float yaw_lim = pid_yaw_omega_.OutLimit();
          if (yaw_lim > 0.0f)
          {
            yaw_torque = std::clamp(yaw_torque, -yaw_lim, yaw_lim);
          }

          if (mbc_pit_ || mbc_yaw_)
          {
            const GimbalMbc::Reference ref{.pit_dot = target_pit_dot_,
                                           .pit_ddot = target_pit_ddot_,
                                           .yaw_dot = target_yaw_dot_,
                                           .yaw_ddot = target_yaw_ddot_};
            float mbc_pit_out = 0.0f;
            float mbc_yaw_out = 0.0f;
            mbc_.Step(dt, target_pit_ - ins_pit, WrapPi(target_yaw_ - ins_yaw), ins_pit,
                      ins_pit_gyro, ins_yaw_gyro, fb_pit.abs_angle, fb_yaw.omega, ref,
                      grav_pit, mbc_pit_out, mbc_yaw_out);
            if (mbc_pit_)
            {
              pit_torque = mbc_pit_out;
            }
            if (mbc_yaw_)
            {
              yaw_torque = mbc_yaw_out;
            }
            mbc_.Applied(pit_torque, yaw_torque);
          }

          // 可选非同轴前偏甩鞭前馈（直接使用本地 2 kHz Atom 大 Yaw 角速度）
          if (big_ins_valid && ((param_.non_coaxial_kc != 0.0f) ||
                                (param_.non_coaxial_brel != 0.0f)))
          {
            yaw_torque += param_.non_coaxial_kc *
                              (std::cos(small_yaw_rel) * big_gyro_z_ddot_filt +
                               std::sin(small_yaw_rel) * big_yaw_gyro_z * big_yaw_gyro_z) +
                          param_.non_coaxial_brel * (ins_yaw_gyro - big_yaw_gyro_z);
          }
          DriveGm6020Torque(yaw_torque);
        }
        else
        {
          motor_yaw_.Relax();
          pid_yaw_angle_.Reset();
          pid_yaw_omega_.Reset();
        }

        {
          Motor::MotorCmd pit_cmd{};
          pit_cmd.mode = Motor::ControlMode::MODE_TORQUE;
          pit_cmd.torque = pit_torque;
          DriveDMMotorCmd(motor_pit_, fb_pit, pit_cmd, pid_pit_angle_, pid_pit_omega_);
        }

        if (param_.neck_mit_kp > 0.0f)
        {
          Motor::MotorCmd neck_cmd{};
          neck_cmd.mode = Motor::ControlMode::MODE_MIT;
          neck_cmd.position = neck_ramp_val_;
          neck_cmd.velocity = neck_vel_cmd;
          neck_cmd.kp = param_.neck_mit_kp;
          neck_cmd.kd = param_.neck_mit_kd;
          DriveDMMotorCmd(motor_neck_, fb_neck, neck_cmd, pid_neck_angle_, pid_neck_omega_);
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
          DriveDMMotorCmd(motor_neck_, fb_neck, neck_cmd, pid_neck_angle_, pid_neck_omega_);
        }
      }

      // 每 5 拍（5 ms）执行一次三路摩擦轮慢控制与连续 fric_ready 判定
      if ((slow_div % 5U) == 0U)
      {
        const bool fric_allowed =
            allow_enable && neck_ext_now &&
            (feeder_mode_req ==
             static_cast<uint8_t>(TurtleSentry::FeederMode::CONTINUOUS));
        fric_ready = ComputeFricReady(fric_allowed, 5U);
      }
      ++slow_div;

      topic_neck_ext_.Publish(neck_ext_now, now_us);

      // 组装跨板原子快照：关键字段边沿变化立即发，稳态每 10 ms（100 Hz）心跳发
      TurtleSentry::SentryCtrlSync sync_now{};
      sync_now.auth_ack = has_base ? base_status_.auth_epoch : 0U;
      sync_now.chassis_mode = allow_enable ? chassis_mode_req : 0U;
      sync_now.big_yaw_mode = static_cast<uint8_t>(big_yaw_mode_cmd);
      sync_now.feeder_mode =
          (allow_enable && neck_ext_now && fric_ready)
              ? feeder_mode_req
              : static_cast<uint8_t>(TurtleSentry::FeederMode::RELAX);
      sync_now.flags = (neck_ext_now ? TurtleSentry::SentryCtrlSync::FLAG_NECK_EXTENDED : 0U) |
                       (fric_ready ? TurtleSentry::SentryCtrlSync::FLAG_FRIC_READY : 0U) |
                       ((allow_enable && launcher_cmd_.isfire)
                            ? TurtleSentry::SentryCtrlSync::FLAG_IS_FIRE
                            : 0U);
      sync_now.hold_seq = hold_seq;
      sync_now.big_yaw_target = big_yaw_direct_target_;

      const bool discrete_edge =
          (sync_now.auth_ack != last_published_sync.auth_ack) ||
          (sync_now.chassis_mode != last_published_sync.chassis_mode) ||
          (sync_now.big_yaw_mode != last_published_sync.big_yaw_mode) ||
          (sync_now.feeder_mode != last_published_sync.feeder_mode) ||
          (sync_now.flags != last_published_sync.flags) ||
          (sync_now.hold_seq != last_published_sync.hold_seq);
      const bool periodic_due = ((now_us - last_sync_pub_us).ToMillisecond() >= 10U);
      if (discrete_edge || periodic_due)
      {
        state_seq = static_cast<uint16_t>((state_seq == 65535U) ? 1U : (state_seq + 1U));
        sync_now.state_seq = state_seq;
        topic_ctrl_sync_.Publish(sync_now, now_us);
        last_published_sync = sync_now;
        last_sync_pub_us = now_us;
      }

      LibXR::Thread::SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_yaw_;
  Motor& motor_pit_;
  Motor& motor_neck_;
  G4FricMotor& fric_;
  CMD& cmd_;
  Param param_;

  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  LibXR::PID<float> pid_neck_angle_;
  LibXR::PID<float> pid_neck_omega_;

  LibXR::Topic topic_yaw_angle_;
  LibXR::Topic topic_pit_angle_;
  LibXR::Topic topic_neck_ext_;
  LibXR::Topic topic_ctrl_sync_;
  LibXR::Topic topic_base_status_;
  LibXR::Topic topic_bullet_count_;
  LibXR::Topic topic_robot_game_ref_;

  LibXR::Event head_event_;
  LibXR::Mutex mutex_;
  Mode requested_mode_ = Mode::RELAX;
  Mode desired_active_mode_ = Mode::NORMAL;
  bool kill_active_ = true;
  bool mode_changed_ = false;
  uint8_t chassis_mode_ = 0U;
  uint8_t feeder_mode_ = 0U;

  CMD::GimbalCMD gimbal_cmd_{};
  CMD::LauncherCMD launcher_cmd_{};
  LibXR::EulerAngle<float> euler_{};
  Eigen::Matrix<float, 3, 1> gyro_{0.0f, 0.0f, 0.0f};
  LibXR::EulerAngle<float> big_euler_{};
  Eigen::Matrix<float, 3, 1> big_gyro_{0.0f, 0.0f, 0.0f};
  TurtleSentry::TurtleBaseStatus base_status_{};

  float target_yaw_ = 0.0f;
  float target_pit_ = 0.0f;
  float big_yaw_direct_target_ = 0.0f;
  float target_yaw_dot_ = 0.0f;
  float target_yaw_ddot_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float neck_ramp_target_ = 0.0f;
  float neck_ramp_val_ = 0.0f;
  LibXR::MillisecondTimestamp interlock_start_ms_ = 0U;
  uint32_t fric_spin_ms_ = 0U;

  GimbalMbc mbc_;
  bool mbc_pit_ = false;
  bool mbc_yaw_ = false;

  LibXR::Thread thread_;
};
