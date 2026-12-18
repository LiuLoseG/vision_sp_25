#ifndef IO__GIMBAL__MC02_PROTOCOL_HPP
#define IO__GIMBAL__MC02_PROTOCOL_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "tools/crc.hpp"

// mc02 下位机通信协议（USB 虚拟串口）
//
// 帧格式：
//   | 帧头 0x5A (1B) | 数据长度 (1B) | cmd_id (2B) | crc8 (1B) | data (nB) | crc16 (2B) |
// - 数据长度 = data 段字节数（mc02->pc: 39，pc->mc02: 25）
// - crc8: 多项式 x^8+x^5+x^4+1，初值 0xff，覆盖 帧头+数据长度+cmd_id（前 4 字节）
// - crc16: 多项式 x^16+x^12+x^5+1，初值 0xffff，覆盖 帧头..data（整包除去 crc16）
// - CRC 计算复用 tools/crc.cpp 的查表法（CRC8_TABLE / CRC16_TABLE，与 DJI crc8_crc16 参考实现一致）
// - 多字节字段按小端存放（与 STM32 / x86 本机一致）
namespace io::mc02
{
constexpr uint8_t HEADER = 0x5A;

constexpr uint16_t CMD_ID_MC02_TO_PC = 0x01;
constexpr uint16_t CMD_ID_PC_TO_MC02 = 0x11;

#pragma pack(push, 1)

struct ToPcData
{
  uint8_t color;  // 敌方装甲板颜色 0: 未获取 1: 红色 2: 蓝色
  float q[4];     // IMU 四元数，wxyz 顺序
  float yaw;      // 当前云台水平角 (rad)
  float yaw_vel;  // 当前水平角速度 (rad/s)
  float pitch;    // 当前云台俯仰角 (rad)
  float pitch_vel;  // 当前俯仰角速度 (rad/s)
  float bullet_speed;  // 子弹速度 (m/s)
  uint16_t bullet_count;  // 累计发射次数
};

struct FromPcData
{
  uint8_t mode;  // 0: 不控制 1: 控云台不开火 2: 控云台且开火
  float yaw;      // 目标水平角 (rad)
  float yaw_vel;  // 水平角速度前馈 (rad/s)
  float yaw_acc;  // 水平角加速度前馈 (rad/s^2)
  float pitch;    // 目标俯仰角 (rad)
  float pitch_vel;  // 俯仰角速度前馈 (rad/s)
  float pitch_acc;  // 俯仰角加速度前馈 (rad/s^2)
};

struct ToPcFrame
{
  uint8_t head;
  uint8_t length;
  uint16_t cmd_id;
  uint8_t crc8;
  ToPcData data;
  uint16_t crc16;
};

struct FromPcFrame
{
  uint8_t head;
  uint8_t length;
  uint16_t cmd_id;
  uint8_t crc8;
  FromPcData data;
  uint16_t crc16;
};

#pragma pack(pop)

static_assert(sizeof(ToPcData) == 39);
static_assert(sizeof(FromPcData) == 25);
static_assert(sizeof(ToPcFrame) == 46);
static_assert(sizeof(FromPcFrame) == 32);

inline FromPcFrame encode_from_pc(const FromPcData & data)
{
  FromPcFrame frame{};
  frame.head = HEADER;
  frame.length = static_cast<uint8_t>(sizeof(FromPcData));
  frame.cmd_id = CMD_ID_PC_TO_MC02;
  frame.data = data;
  frame.crc8 = tools::get_crc8(reinterpret_cast<const uint8_t *>(&frame), 4);
  frame.crc16 = tools::get_crc16(
    reinterpret_cast<const uint8_t *>(&frame), offsetof(FromPcFrame, crc16));
  return frame;
}

// 校验一帧 mc02->pc 数据（buf 从帧头开始，至少 sizeof(ToPcFrame) 字节）
inline bool decode_to_pc(const uint8_t * buf, size_t size, ToPcData & data)
{
  if (size < sizeof(ToPcFrame)) return false;

  ToPcFrame frame;
  std::memcpy(&frame, buf, sizeof(frame));

  if (frame.head != HEADER) return false;
  if (frame.length != sizeof(ToPcData)) return false;
  if (frame.cmd_id != CMD_ID_MC02_TO_PC) return false;
  if (frame.crc8 != tools::get_crc8(buf, 4)) return false;
  if (frame.crc16 != tools::get_crc16(buf, offsetof(ToPcFrame, crc16))) return false;

  data = frame.data;
  return true;
}

// 载荷语义检查（CRC 之外）：颜色范围、四元数模长、浮点有限性。
// 仅用于诊断/上层校验，decode_to_pc 仍以帧格式与 CRC 为准。
inline bool validate_to_pc_data(const ToPcData & data, const char ** reason = nullptr)
{
  auto fail = [reason](const char * msg) {
    if (reason) *reason = msg;
    return false;
  };

  if (data.color > 2) return fail("color 超出范围（期望 0/1/2）");
  for (int i = 0; i < 4; ++i)
    if (!std::isfinite(data.q[i])) return fail("四元数包含 NaN/Inf");

  const float q_norm = std::sqrt(
    data.q[0] * data.q[0] + data.q[1] * data.q[1] + data.q[2] * data.q[2] +
    data.q[3] * data.q[3]);
  if (std::fabs(q_norm - 1.0f) > 0.05f) return fail("四元数模长偏离 1");

  const float scalars[] = {
    data.yaw, data.yaw_vel, data.pitch, data.pitch_vel, data.bullet_speed};
  for (float v : scalars)
    if (!std::isfinite(v)) return fail("角度/速度包含 NaN/Inf");

  if (reason) *reason = nullptr;
  return true;
}

// 仅校验帧头部分（帧头/长度/cmd_id/crc8），用于流式解析时提前丢弃错帧
inline bool check_to_pc_header(const uint8_t * buf, size_t size)
{
  if (size < 5) return false;
  if (buf[0] != HEADER) return false;
  if (buf[1] != sizeof(ToPcData)) return false;
  if ((static_cast<uint16_t>(buf[2]) | (static_cast<uint16_t>(buf[3]) << 8)) !=
      CMD_ID_MC02_TO_PC)
    return false;
  return buf[4] == tools::get_crc8(buf, 4);
}

}  // namespace io::mc02

#endif  // IO__GIMBAL__MC02_PROTOCOL_HPP
