#include "gimbal.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <vector>

#include "mc02_protocol.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");
  if (yaml["mc02_pitch_inverted"] && yaml["mc02_pitch_inverted"].as<bool>()) {
    mc02_pitch_inverted_ = true;
    tools::logger()->warn(
      "[Gimbal] mc02_pitch_inverted=true：发送前对 pitch/vel/acc 取反（适配未按协议取反的下位机固件）");
  }

  try {
    serial_.setPort(com_port);
    if (yaml["baudrate"]) {
      serial_.setBaudrate(static_cast<uint32_t>(yaml["baudrate"].as<double>()));
    } else {
      // USB 虚拟串口对波特率通常不敏感；若为 USB-UART 请在 yaml 中显式配置 baudrate
      serial_.setBaudrate(921600);
    }
    auto timeout = serial::Timeout::simpleTimeout(5);
    serial_.setTimeout(timeout);
    serial_.open();
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  // 独占串口：Linux 下两个进程可同时 open 同一个 tty，select 会同时唤醒双方，
  // 一方读走数据后另一方 read() 返回 0，serial 库会误报 "device disconnected?" 并刷屏。
  if (!acquire_port_lock()) {
    try {
      serial_.close();
    } catch (...) {
    }
    exit(1);
  }

  tools::logger()->info("[Gimbal] protocol: mc02, port: {}", com_port);

  // 可选原始通讯数据转储：yaml mc02_dump_dir，环境变量 MC02_DUMP_DIR 优先级更高
  std::string dump_dir;
  if (yaml["mc02_dump_dir"]) dump_dir = yaml["mc02_dump_dir"].as<std::string>();
  if (const char * env_dump = std::getenv("MC02_DUMP_DIR"); env_dump && env_dump[0] != '\0') {
    dump_dir = env_dump;
  }
  if (!dump_dir.empty()) {
    try {
      std::filesystem::create_directories(dump_dir);
      const auto rx_path = std::filesystem::path(dump_dir) / "rx.bin";
      const auto tx_path = std::filesystem::path(dump_dir) / "tx.bin";
      rx_dump_.open(rx_path, std::ios::binary | std::ios::trunc);
      tx_dump_.open(tx_path, std::ios::binary | std::ios::trunc);
      if (rx_dump_.is_open() && tx_dump_.is_open()) {
        tools::logger()->info(
          "[Gimbal] mc02 原始数据转储: rx={}, tx={}", rx_path.string(), tx_path.string());
      } else {
        tools::logger()->warn("[Gimbal] 无法打开 mc02 数据转储文件，转储已关闭");
        rx_dump_.close();
        tx_dump_.close();
      }
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] 创建 mc02 数据转储目录失败: {}", e.what());
    }
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  queue_.pop();
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  try {
    serial_.close();
  } catch (...) {
  }
  release_port_lock();
  if (rx_dump_.is_open()) {
    rx_dump_.flush();
    rx_dump_.close();
  }
  if (tx_dump_.is_open()) {
    tx_dump_.flush();
    tx_dump_.close();
  }
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  while (true) {
    auto [q_a, t_a] = queue_.pop();
    auto [q_b, t_b] = queue_.front();
    auto t_ab = tools::delta_time(t_a, t_b);
    auto t_ac = tools::delta_time(t_a, t);
    auto k = t_ac / t_ab;
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) return q_c;
    if (!(t_a < t && t <= t_b)) continue;

    return q_c;
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  mc02::FromPcData data{};
  data.mode = control ? (fire ? 2 : 1) : 0;
  // 协议约定 PC→MCU 控制 pitch 抬头为负；若下位机固件按 IMU roll（抬头为正）
  // 直接使用该值，位置/前馈都需要取反，否则会越打越偏并顶到限位。
  if (mc02_pitch_inverted_) {
    pitch = -pitch;
    pitch_vel = -pitch_vel;
    pitch_acc = -pitch_acc;
  }
  data.yaw = yaw;
  data.yaw_vel = yaw_vel;
  data.yaw_acc = yaw_acc;
  data.pitch = pitch;
  data.pitch_vel = pitch_vel;
  data.pitch_acc = pitch_acc;

  const auto frame = mc02::encode_from_pc(data);
  std::lock_guard<std::mutex> lock(tx_mutex_);
  try {
    const auto written =
      serial_.write(reinterpret_cast<const uint8_t *>(&frame), sizeof(frame));
    if (tx_dump_.is_open() && written > 0) {
      tx_dump_.write(
        reinterpret_cast<const char *>(&frame), static_cast<std::streamsize>(written));
    }
    tx_error_count_ = 0;
  } catch (const std::exception & e) {
    if (tx_error_count_ == 0) {
      tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
    } else if (tx_error_count_ % 100 == 0) {
      tools::logger()->debug(
        "[Gimbal] Failed to write serial ({} 次): {}", tx_error_count_, e.what());
    }
    ++tx_error_count_;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] mc02 read_thread started.");

  std::vector<uint8_t> buffer;
  buffer.reserve(256);
  int timeout_count = 0;
  int consecutive_read_errors = 0;
  constexpr int kMaxConsecutiveReadErrors = 20;  // 连续异常约 100ms 后重连
  auto last_error_log = std::chrono::steady_clock::now() - std::chrono::seconds(1);

  while (!quit_) {
    if (timeout_count > 1000) {  // 5ms 超时下约 5s 无数据，尝试重连
      timeout_count = 0;
      consecutive_read_errors = 0;
      tools::logger()->warn("[Gimbal] Too many timeouts, attempting to reconnect...");
      reconnect();
      buffer.clear();
      continue;
    }

    uint8_t first = 0;
    size_t n = 0;
    try {
      n = serial_.read(&first, 1);
      consecutive_read_errors = 0;
    } catch (const std::exception & e) {
      ++consecutive_read_errors;
      const auto now = std::chrono::steady_clock::now();
      // 限速：首次和之后每秒最多一条，避免设备掉线时刷爆日志
      if (consecutive_read_errors == 1 || now - last_error_log >= std::chrono::seconds(1)) {
        tools::logger()->warn(
          "[Gimbal] mc02 serial read failed ({} 次): {}", consecutive_read_errors, e.what());
        last_error_log = now;
      }

      if (consecutive_read_errors >= kMaxConsecutiveReadErrors) {
        tools::logger()->warn(
          "[Gimbal] 串口连续 {} 次读取失败，尝试重新打开串口...", consecutive_read_errors);
        consecutive_read_errors = 0;
        timeout_count = 0;
        buffer.clear();
        reconnect();
        continue;
      }

      // 必须退避，否则异常时会无延时忙等
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }

    if (n == 0) {
      timeout_count++;
      continue;
    }

    timeout_count = 0;
    buffer.push_back(first);
    if (rx_dump_.is_open()) {
      rx_dump_.write(reinterpret_cast<const char *>(&first), 1);
    }

    // 尽量一次性取走已经到达的字节，降低延迟与系统调用次数
    try {
      size_t avail = serial_.available();
      while (avail > 0 && buffer.size() < 4096) {
        const auto to_read = std::min<size_t>(avail, 256);
        std::vector<uint8_t> chunk(to_read);
        const auto m = serial_.read(chunk.data(), to_read);
        if (m == 0) break;
        if (rx_dump_.is_open()) {
          rx_dump_.write(
            reinterpret_cast<const char *>(chunk.data()), static_cast<std::streamsize>(m));
        }
        buffer.insert(buffer.end(), chunk.begin(), chunk.begin() + m);
        avail = serial_.available();
      }
    } catch (const std::exception & e) {
      ++consecutive_read_errors;
      const auto now = std::chrono::steady_clock::now();
      if (now - last_error_log >= std::chrono::seconds(1)) {
        tools::logger()->debug("[Gimbal] mc02 drain failed: {}", e.what());
        last_error_log = now;
      }
    }

    while (buffer.size() >= 5) {
      if (buffer[0] != mc02::HEADER) {
        auto it = std::find(buffer.begin() + 1, buffer.end(), mc02::HEADER);
        buffer.erase(buffer.begin(), it);
        continue;
      }

      if (!mc02::check_to_pc_header(buffer.data(), buffer.size())) {
        buffer.erase(buffer.begin());
        continue;
      }

      if (buffer.size() < sizeof(mc02::ToPcFrame)) break;

      mc02::ToPcData data;
      if (!mc02::decode_to_pc(buffer.data(), sizeof(mc02::ToPcFrame), data)) {
        buffer.erase(buffer.begin());
        continue;
      }

      const auto t = std::chrono::steady_clock::now();
      Eigen::Quaterniond q(data.q[0], data.q[1], data.q[2], data.q[3]);
      queue_.push({q, t});

      {
        std::lock_guard<std::mutex> lock(mutex_);
        state_.yaw = data.yaw;
        state_.yaw_vel = data.yaw_vel;
        state_.pitch = data.pitch;
        state_.pitch_vel = data.pitch_vel;
        state_.bullet_speed = data.bullet_speed;
        state_.bullet_count = data.bullet_count;
        state_.color = data.color;
        // mc02->pc 数据里没有云台模式字段：收到数据即视为自瞄模式
        mode_ = GimbalMode::AUTO_AIM;
      }

      buffer.erase(buffer.begin(), buffer.begin() + sizeof(mc02::ToPcFrame));
    }

    if (buffer.size() > 4096) buffer.clear();
  }

  tools::logger()->info("[Gimbal] mc02 read_thread stopped.");
}

bool Gimbal::acquire_port_lock()
{
  if (port_lock_fd_ >= 0) return true;

  const auto port = serial_.getPort();
  port_lock_fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (port_lock_fd_ < 0) {
    tools::logger()->warn(
      "[Gimbal] 串口加锁失败: 无法打开 {}: {}", port, std::strerror(errno));
    return false;
  }

  if (::flock(port_lock_fd_, LOCK_EX | LOCK_NB) != 0) {
    const int err = errno;
    ::close(port_lock_fd_);
    port_lock_fd_ = -1;
    if (err == EWOULDBLOCK || err == EAGAIN) {
      tools::logger()->error(
        "[Gimbal] 串口 {} 已被另一个进程占用：请确认没有重复启动自瞄程序或串口测试工具，"
        "关闭旧进程后再启动（同一串口被两个进程同时读会报 device disconnected? 刷屏）",
        port);
    } else {
      tools::logger()->error(
        "[Gimbal] 串口 {} 加锁失败: {}", port, std::strerror(err));
    }
    return false;
  }

  return true;
}

void Gimbal::release_port_lock()
{
  if (port_lock_fd_ < 0) return;
  ::flock(port_lock_fd_, LOCK_UN);
  ::close(port_lock_fd_);
  port_lock_fd_ = -1;
}

void Gimbal::reconnect()
{
  const int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
    } catch (const std::exception & e) {
      tools::logger()->debug("[Gimbal] close serial failed: {}", e.what());
    }
    release_port_lock();

    // 分段睡眠，析构设置 quit_ 后能尽快退出
    for (int j = 0; j < 10 && !quit_; ++j) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (quit_) break;

    try {
      serial_.open();  // 尝试重新打开
      if (!acquire_port_lock()) {
        serial_.close();
        continue;
      }
      queue_.clear();
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
    }
  }
}

}  // namespace io