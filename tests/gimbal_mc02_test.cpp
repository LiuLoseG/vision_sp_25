// io::Gimbal mc02 协议测试：协议编解码 + 伪终端(PTY)端到端收发
// 运行：./build/gimbal_mc02_test
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <memory>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/mc02_protocol.hpp"
#include "tools/crc.hpp"

using namespace std::chrono_literals;

namespace mc02 = io::mc02;

namespace
{
int failures = 0;

void check(bool cond, const char * msg)
{
  if (!cond) {
    std::cerr << "[FAIL] " << msg << "\n";
    failures++;
  }
}

bool near(float a, float b, float eps = 1e-5f) { return std::fabs(a - b) < eps; }

bool write_all(int fd, const uint8_t * data, size_t size)
{
  size_t sent = 0;
  while (sent < size) {
    const auto n = ::write(fd, data + sent, size - sent);
    if (n > 0) {
      sent += static_cast<size_t>(n);
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      std::this_thread::sleep_for(1ms);
      continue;
    }
    return false;
  }
  return true;
}

mc02::FromPcData sample_from_pc()
{
  mc02::FromPcData d{};
  d.mode = 2;
  d.yaw = 0.123f;
  d.yaw_vel = 0.456f;
  d.yaw_acc = 0.789f;
  d.pitch = -0.234f;
  d.pitch_vel = -0.345f;
  d.pitch_acc = -0.456f;
  return d;
}

mc02::ToPcData sample_to_pc()
{
  mc02::ToPcData d{};
  d.color = 1;
  d.q[0] = 1.0f;
  d.q[1] = 0.0f;
  d.q[2] = 0.0f;
  d.q[3] = 0.0f;
  d.yaw = 0.5f;
  d.yaw_vel = 0.1f;
  d.pitch = 0.2f;
  d.pitch_vel = 0.02f;
  d.bullet_speed = 22.5f;
  d.bullet_count = 1234;
  return d;
}

void test_protocol()
{
  // CRC 查表法参考向量（DJI crc8_crc16 表）
  const uint8_t crc8_vec[] = {0x5A, 0x27, 0x01, 0x00};
  const uint8_t crc16_vec[] = {0x5A, 0x19, 0x11, 0x00};
  check(tools::get_crc8(crc8_vec, 4) == 0x02, "CRC8 lookup-table vector");
  check(tools::get_crc16(crc16_vec, 4) == 0x9f5b, "CRC16 lookup-table vector");

  // pc->mc02 编码
  const auto from_pc = sample_from_pc();
  const auto frame = mc02::encode_from_pc(from_pc);
  const auto * bytes = reinterpret_cast<const uint8_t *>(&frame);

  check(sizeof(frame) == 32, "pc->mc02 frame size");
  check(frame.head == 0x5A, "pc->mc02 header 0x5A");
  check(frame.length == 25, "pc->mc02 length field = data size (25)");
  check(frame.cmd_id == 0x11, "pc->mc02 cmd_id 0x11");
  check(frame.crc8 == tools::get_crc8(bytes, 4), "pc->mc02 crc8");
  check(
    frame.crc16 == tools::get_crc16(bytes, offsetof(mc02::FromPcFrame, crc16)),
    "pc->mc02 crc16");
  check(frame.data.mode == 2, "pc->mc02 mode payload");
  check(near(frame.data.yaw_acc, 0.789f), "pc->mc02 yaw_acc payload");

  // mc02->pc 解码
  const auto to_pc = sample_to_pc();
  mc02::ToPcFrame rx{};
  rx.head = mc02::HEADER;
  rx.length = sizeof(mc02::ToPcData);
  rx.cmd_id = mc02::CMD_ID_MC02_TO_PC;
  rx.data = to_pc;
  const auto * rxb = reinterpret_cast<const uint8_t *>(&rx);
  rx.crc8 = tools::get_crc8(rxb, 4);
  rx.crc16 = tools::get_crc16(rxb, offsetof(mc02::ToPcFrame, crc16));

  mc02::ToPcData decoded{};
  check(!mc02::decode_to_pc(rxb, sizeof(rx) - 1, decoded), "mc02->pc short frame rejected");
  check(mc02::check_to_pc_header(rxb, sizeof(rx)), "mc02->pc header check");
  check(mc02::decode_to_pc(rxb, sizeof(rx), decoded), "mc02->pc decode");
  check(decoded.color == to_pc.color, "mc02->pc color");
  check(near(decoded.q[0], to_pc.q[0]), "mc02->pc quaternion");
  check(near(decoded.yaw, to_pc.yaw), "mc02->pc yaw");
  check(near(decoded.pitch_vel, to_pc.pitch_vel), "mc02->pc pitch_vel");
  check(near(decoded.bullet_speed, to_pc.bullet_speed), "mc02->pc bullet_speed");
  check(decoded.bullet_count == to_pc.bullet_count, "mc02->pc bullet_count");

  // 载荷语义校验
  const char * reason = nullptr;
  check(mc02::validate_to_pc_data(to_pc, &reason), "payload validation accepts sample");
  auto bad_color = to_pc;
  bad_color.color = 3;
  check(!mc02::validate_to_pc_data(bad_color, &reason) && reason != nullptr,
        "payload validation rejects invalid color");
  auto bad_q = to_pc;
  bad_q.q[0] = 0.0f;
  check(!mc02::validate_to_pc_data(bad_q, &reason), "payload validation rejects zero quaternion");
  auto bad_nan = to_pc;
  bad_nan.yaw = std::nanf("");
  check(!mc02::validate_to_pc_data(bad_nan, &reason), "payload validation rejects NaN");

  // 破坏 CRC 后必须拒收
  auto bad = rx;
  bad.crc16 ^= 0x0001;
  check(!mc02::decode_to_pc(reinterpret_cast<const uint8_t *>(&bad), sizeof(bad), decoded),
        "mc02->pc bad crc16 rejected");
}

void test_gimbal_pty()
{
  const int master_fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  check(master_fd >= 0, "posix_openpt");
  if (master_fd < 0) return;

  check(grantpt(master_fd) == 0, "grantpt");
  check(unlockpt(master_fd) == 0, "unlockpt");
  const char * slave_name = ptsname(master_fd);
  check(slave_name != nullptr, "ptsname");
  if (!slave_name) return;

  const std::string config_path = "/tmp/gimbal_mc02_test.yaml";
  {
    FILE * f = std::fopen(config_path.c_str(), "w");
    check(f != nullptr, "write temp config");
    if (f) {
      std::fprintf(f, "com_port: \"%s\"\nbaudrate: 921600\n", slave_name);
      std::fclose(f);
    }
  }

  const auto to_pc = sample_to_pc();
  std::atomic<bool> stop{false};
  int frames_written = 0;

  std::thread writer([&]() {
    int counter = 0;
    while (!stop.load()) {
      mc02::ToPcFrame frame{};
      frame.head = mc02::HEADER;
      frame.length = sizeof(mc02::ToPcData);
      frame.cmd_id = mc02::CMD_ID_MC02_TO_PC;
      frame.data = to_pc;
      const auto * b = reinterpret_cast<const uint8_t *>(&frame);
      frame.crc8 = tools::get_crc8(b, 4);
      frame.crc16 = tools::get_crc16(b, offsetof(mc02::ToPcFrame, crc16));

      // 偶尔插入垃圾字节，测试接收端帧同步
      if (counter++ % 10 == 0) {
        const uint8_t garbage[] = {0x00, 0x11, 0x22};
        write_all(master_fd, garbage, sizeof(garbage));
      }
      if (write_all(master_fd, reinterpret_cast<const uint8_t *>(&frame), sizeof(frame))) {
        frames_written++;
      }
      std::this_thread::sleep_for(5ms);
    }
  });

  // 等待 writer 先发出几帧，再构造 Gimbal（构造函数会等待首帧四元数）
  std::this_thread::sleep_for(20ms);
  auto gimbal = std::make_unique<io::Gimbal>(config_path);

  // 串口打开(raw)之前写入 master 的数据可能被 pty 行规程回显，先清掉
  {
    uint8_t drain[256];
    while (::read(master_fd, drain, sizeof(drain)) > 0) {
    }
  }

  // 等待接收线程更新状态
  std::this_thread::sleep_for(50ms);

  const auto state = gimbal->state();
  check(gimbal->mode() == io::GimbalMode::AUTO_AIM, "mc02 mode -> AUTO_AIM");
  check(state.color == 1, "mc02 state color");
  check(near(state.yaw, to_pc.yaw), "mc02 state yaw");
  check(near(state.yaw_vel, to_pc.yaw_vel), "mc02 state yaw_vel");
  check(near(state.pitch, to_pc.pitch), "mc02 state pitch");
  check(near(state.pitch_vel, to_pc.pitch_vel), "mc02 state pitch_vel");
  check(near(state.bullet_speed, to_pc.bullet_speed), "mc02 state bullet_speed");
  check(state.bullet_count == to_pc.bullet_count, "mc02 state bullet_count");

  const auto q = gimbal->q(std::chrono::steady_clock::now());
  check(near(static_cast<float>(q.w()), 1.0f, 1e-3f), "mc02 quaternion wxyz -> q.w");

  // 发送一帧 pc->mc02，并从 PTY master 读回校验
  const auto from_pc = sample_from_pc();
  gimbal->send(
    from_pc.mode == 2, from_pc.mode == 2, from_pc.yaw, from_pc.yaw_vel, from_pc.yaw_acc,
    from_pc.pitch, from_pc.pitch_vel, from_pc.pitch_acc);

  std::vector<uint8_t> tx;
  const auto deadline = std::chrono::steady_clock::now() + 500ms;
  while (tx.size() < sizeof(mc02::FromPcFrame) && std::chrono::steady_clock::now() < deadline) {
    pollfd pfd{master_fd, POLLIN, 0};
    if (poll(&pfd, 1, 20) <= 0) continue;
    uint8_t buf[64];
    const auto n = ::read(master_fd, buf, sizeof(buf));
    if (n > 0) tx.insert(tx.end(), buf, buf + n);
  }

  check(tx.size() >= sizeof(mc02::FromPcFrame), "pc->mc02 tx frame received");
  if (tx.size() >= sizeof(mc02::FromPcFrame)) {
    mc02::FromPcFrame got{};
    std::memcpy(&got, tx.data(), sizeof(got));
    const auto * b = reinterpret_cast<const uint8_t *>(&got);
    check(got.head == 0x5A, "tx header");
    check(got.length == 25, "tx length");
    check(got.cmd_id == 0x11, "tx cmd_id");
    check(got.crc8 == tools::get_crc8(b, 4), "tx crc8");
    check(got.crc16 == tools::get_crc16(b, offsetof(mc02::FromPcFrame, crc16)), "tx crc16");
    check(got.data.mode == 2, "tx mode");
    check(near(got.data.yaw, from_pc.yaw), "tx yaw");
    check(near(got.data.yaw_vel, from_pc.yaw_vel), "tx yaw_vel");
    check(near(got.data.yaw_acc, from_pc.yaw_acc), "tx yaw_acc");
    check(near(got.data.pitch, from_pc.pitch), "tx pitch");
    check(near(got.data.pitch_vel, from_pc.pitch_vel), "tx pitch_vel");
    check(near(got.data.pitch_acc, from_pc.pitch_acc), "tx pitch_acc");
  }

  stop.store(true);
  writer.join();
  gimbal.reset();
  ::close(master_fd);
  std::remove(config_path.c_str());

  check(frames_written > 0, "writer sent frames");
}

}  // namespace

int main()
{
  test_protocol();
  test_gimbal_pty();

  if (failures == 0) {
    std::cout << "[PASS] gimbal_mc02_test\n";
    return 0;
  }
  std::cerr << failures << " check(s) failed\n";
  return 1;
}
