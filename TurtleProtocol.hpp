#pragma once

#include <cmath>
#include <cstdint>

#include "Motor.hpp"
#include "libxr_def.hpp"
#include "pid.hpp"

/**
 * @brief 2027 龟哨上下板跨板通信协议与公共工具命名空间。
 *        Cross-board communication protocol and shared utilities for the 2027 Turtle
 * Sentry.
 */
namespace TurtleSentry
{

/**
 * @brief 大 Yaw 运行模式（经 SentryCtrlSync 从上板下发至下板）。
 *        Big-yaw operating mode dispatched from the upper board via SentryCtrlSync.
 */
enum class BigYawMode : uint8_t
{
  RELAX = 0U,   ///< 失能释放 Relax and disable torque
  FOLLOW = 1U,  ///< 伸头主从模式：低带宽跟随 small_yaw 归零 Follow small_yaw toward zero
  HOLD = 2U,    ///< 锁住当前大 Yaw 惯性角（单轴调试）Hold current inertial yaw
  DIRECT = 3U,  ///< 跟踪上板下发的世界系绝对角目标 Track world-frame yaw setpoint
  LOCK_ZERO =
      4U,  ///< 相对底盘零点刚性锁死（缩头/伸展态防撞）Lock relative to chassis zero
};

/**
 * @brief 拨弹机构运行模式（允许供弹白名单仅含 CONTINUOUS）。
 *        Feeder operating mode (feeding is allowed only in CONTINUOUS).
 */
enum class FeederMode : uint8_t
{
  RELAX = 0U,       ///< 拨弹停止 Stop feeder
  CONTINUOUS = 1U,  ///< 连续供弹（带卡弹反转恢复）Continuous feed with jam recovery
};

/**
 * @brief 跨板控制同步原子快照（Upper -> Lower，16 B 自然对齐，CAN-FD 1 帧直达）。
 *        Upper-to-lower cross-board control sync snapshot (16 B natural alignment, single
 * CAN-FD frame).
 */
struct SentryCtrlSync
{
  static constexpr uint8_t FLAG_NECK_EXTENDED =
      (1U << 0U);  ///< 颈部已伸出标志 Neck extended flag
  static constexpr uint8_t FLAG_FRIC_READY =
      (1U << 1U);  ///< 摩擦轮就绪标志 Friction wheels ready flag
  static constexpr uint8_t FLAG_IS_FIRE =
      (1U << 2U);  ///< 允许发射请求标志 Fire request flag

  uint16_t state_seq = 0U;  ///< 上板每次发布递增（0 保留为无效值）Upper monotonic
                            ///< sequence (0 reserved invalid)
  uint16_t auth_ack =
      0U;  ///< 回显最新收到的 auth_epoch Echoed TurtleBaseStatus::auth_epoch
  uint8_t chassis_mode = 0U;  ///< 对应 ChassisMode 枚举值 Target ChassisMode value
  uint8_t big_yaw_mode = 0U;  ///< BigYawMode 枚举值 BigYawMode value
  uint8_t feeder_mode = 0U;   ///< FeederMode 枚举值 FeederMode value
  uint8_t flags = 0U;         ///< FLAG_* 位掩码 Bitmask of FLAG_*
  uint8_t hold_seq =
      0U;  ///< 缩头 HOLD/LOCK 握手请求序号 Handshake sequence for HOLD/LOCK
  uint8_t reserved[3]{};  ///< 保留对齐字节（置 0）Reserved alignment bytes (zero)
  float big_yaw_target =
      0.0f;  ///< 世界系绝对目标角 (rad) World-frame big-yaw setpoint (rad)
};
static_assert(sizeof(SentryCtrlSync) == 16U);

/**
 * @brief 下板状态与重授权挑战回传（Lower -> Upper，8 B 自然对齐，CAN-FD 1 帧直达）。
 *        Lower-to-upper status and re-auth challenge snapshot (8 B natural alignment,
 * single CAN-FD frame).
 */
struct TurtleBaseStatus
{
  static constexpr uint8_t FLAG_JAM_ACTIVE =
      (1U << 0U);  ///< 卡弹反转恢复中标志 Jam reversal active flag
  static constexpr uint8_t FLAG_FAULT_LATCH =
      (1U << 1U);  ///< 故障锁存标志 Fault latched flag
  static constexpr uint8_t FLAG_WAITING_RELEASE =
      (1U << 2U);  ///< 等待释放确认标志 Waiting trigger release flag
  static constexpr uint8_t FLAG_BIG_YAW_ONLINE =
      (1U << 3U);  ///< 大 Yaw 电机在线标志 Big-yaw motor online flag
  static constexpr uint8_t FLAG_FEEDER_ONLINE =
      (1U << 4U);  ///< 拨弹电机在线标志 Feeder motor online flag
  static constexpr uint8_t FLAG_LOCK_VALID =
      (1U << 5U);  ///< 大 Yaw 零位锁定稳定标志 Big-yaw zero-lock valid flag

  uint16_t auth_epoch = 1U;    ///< 上电初值为 1，每次失联超限自增（跳过 0）Re-auth epoch
                               ///< (non-zero, starts at 1)
  uint16_t bullet_count = 0U;  ///< 估算供弹数 Estimated fired bullet count
  uint8_t hold_ack_seq = 0U;  ///< 大 Yaw 锁稳后回显 hold_seq Echoed hold_seq when settled
  uint8_t flags = 0U;         ///< FLAG_* 状态位掩码 Bitmask of FLAG_*
  uint16_t reserved = 0U;     ///< 保留字节（置 0）Reserved padding (zero)
};
static_assert(sizeof(TurtleBaseStatus) == 8U);

/**
 * @brief 将角度规范化到 [-pi, pi] 区间。
 *        Wrap an angle into the [-pi, pi] interval.
 *
 * @param angle 输入角度 (rad)。
 *              Input angle (rad).
 * @return 规范化后的角度 (rad)。
 *         Wrapped angle (rad).
 */
inline float WrapPi(float angle)
{
  return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
}

/**
 * @brief 按 DM 电机状态机下发控制帧，包含过温断电与故障清错。
 *        Drive a DM motor according to its state machine, including over-temperature
 *        shutdown, enable, and fault recovery.
 *
 * @param motor DM 电机实例引用。
 *              Reference to the DM motor instance.
 * @param fb 电机当前反馈数据。
 *           Current motor feedback data.
 * @param cmd 待下发的电机控制指令。
 *            Motor control command to apply.
 * @param pid_ang 外环角度 PID（禁用或清错时复位）。
 *                Outer angle PID controller (reset on disable or fault clear).
 * @param pid_vel 内环速度 PID（禁用或清错时复位）。
 *                Inner velocity PID controller (reset on disable or fault clear).
 */
inline void DriveDMMotorCmd(Motor& motor, const Motor::Feedback& fb,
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

}  // namespace TurtleSentry
