#pragma once

#include <cstdint>

namespace TurtleSentry
{

/// 大 Yaw 运行模式（经 SentryCtrlSync 从上板下发至下板）
enum class BigYawMode : uint8_t
{
  RELAX = 0U,
  FOLLOW = 1U,  ///< 伸头主从模式：低带宽跟随 small_yaw -> 0
  HOLD = 2U,    ///< 锁住当前大 Yaw 惯性角（用于缩头联锁或单轴调试）
  DIRECT = 3U,  ///< 缩头到位模式：跟踪上板下发的世界系绝对角目标
};

/// 拨弹机构运行模式（允许供弹白名单仅含 CONTINUOUS）
enum class FeederMode : uint8_t
{
  RELAX = 0U,
  CONTINUOUS = 1U,
};

/// 跨板控制同步原子快照（Upper -> Lower，16 B 自然对齐，CAN-FD 1 帧直达）
struct SentryCtrlSync
{
  static constexpr uint8_t FLAG_NECK_EXTENDED = (1U << 0U);
  static constexpr uint8_t FLAG_FRIC_READY = (1U << 1U);
  static constexpr uint8_t FLAG_IS_FIRE = (1U << 2U);

  uint16_t state_seq = 0U;     ///< 上板每次发布递增（0 保留为无效值）
  uint16_t auth_ack = 0U;      ///< 回显最新收到的 TurtleBaseStatus::auth_epoch
  uint8_t chassis_mode = 0U;   ///< 对应 ChassisMode 枚举值
  uint8_t big_yaw_mode = 0U;   ///< BigYawMode
  uint8_t feeder_mode = 0U;    ///< FeederMode
  uint8_t flags = 0U;          ///< FLAG_* 位掩码
  uint8_t hold_seq = 0U;       ///< 缩头 HOLD 握手请求序号
  uint8_t reserved[3]{};       ///< 置 0
  float big_yaw_target = 0.0f; ///< 世界系绝对目标角 (rad)
};
static_assert(sizeof(SentryCtrlSync) == 16U);

/// 下板状态与重授权挑战回传（Lower -> Upper，8 B 自然对齐，CAN-FD 1 帧直达）
struct TurtleBaseStatus
{
  static constexpr uint8_t FLAG_JAM_ACTIVE = (1U << 0U);
  static constexpr uint8_t FLAG_FAULT_LATCH = (1U << 1U);
  static constexpr uint8_t FLAG_WAITING_RELEASE = (1U << 2U);
  static constexpr uint8_t FLAG_BIG_YAW_ONLINE = (1U << 3U);
  static constexpr uint8_t FLAG_FEEDER_ONLINE = (1U << 4U);

  uint16_t auth_epoch = 1U;    ///< 上电=1，每次失联超限自增（跳过 0）
  uint16_t bullet_count = 0U;  ///< 估算供弹数
  uint8_t hold_ack_seq = 0U;   ///< 大 Yaw 进入 HOLD 并稳定后回显 hold_seq
  uint8_t flags = 0U;          ///< FLAG_* 状态掩码
  uint16_t reserved = 0U;      ///< 置 0
};
static_assert(sizeof(TurtleBaseStatus) == 8U);

}  // namespace TurtleSentry
