// mc02 下位机实机通讯测试工具（USB 虚拟串口）
// 用法：./build/gimbal_mc02_comm_test --config=configs/irayple_mpc.yaml --duration=5
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include "io/gimbal/mc02_protocol.hpp"
#include "serial/serial.h"
#include "tools/crc.hpp"

namespace mc02 = io::mc02;
using Clock = std::chrono::steady_clock;

namespace
{
volatile std::sig_atomic_t stop_requested = 0;

void handle_signal(int) { stop_requested = 1; }

// 与 io::Gimbal 使用同一 flock 约定：串口只允许一个进程独占打开，
// 避免两个进程同时读同一个 tty 触发 "device reports readiness to read ..." 刷屏。
struct PortLock
{
  int fd = -1;

  ~PortLock()
  {
    if (fd >= 0) {
      ::flock(fd, LOCK_UN);
      ::close(fd);
    }
  }

  bool acquire(const std::string & path)
  {
    fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd < 0) {
      fmt::print(stderr, "串口加锁失败: 无法打开 {}: {}\n", path, std::strerror(errno));
      return false;
    }
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
      const int err = errno;
      ::close(fd);
      fd = -1;
      if (err == EWOULDBLOCK || err == EAGAIN) {
        fmt::print(
          stderr, "串口 {} 已被另一个进程占用（自瞄程序或其他串口工具正在运行），退出\n", path);
      } else {
        fmt::print(stderr, "串口 {} 加锁失败: {}\n", path, std::strerror(err));
      }
      return false;
    }
    return true;
  }
};

struct Options
{
  std::string config = "configs/irayple_mpc.yaml";
  std::string port;
  bool port_explicit = false;
  uint32_t baudrate = 921600;
  bool baudrate_explicit = false;
  double duration = 5.0;
  int send_mode = -1;
  double send_rate = 50.0;
  float yaw = 0.0f;
  float pitch = 0.0f;
  uint64_t print_every = 0;
  uint64_t print_tx_every = 0;
  std::string dump_path;
  std::string dump_tx_path;
};

struct Stats
{
  uint64_t rx_bytes = 0;
  uint64_t valid_frames = 0;
  uint64_t bad_length = 0;
  uint64_t bad_cmd = 0;
  uint64_t bad_crc8 = 0;
  uint64_t bad_crc16 = 0;
  uint64_t decode_errors = 0;
  uint64_t skipped_bytes = 0;
  uint64_t payload_anomalies = 0;
  uint64_t tx_frames = 0;
  uint64_t write_errors = 0;
  uint64_t read_errors = 0;
};

void print_usage()
{
  fmt::print(
    "用法: gimbal_mc02_comm_test [选项]\n"
    "\n"
    "选项:\n"
    "  --config=<yaml>      读取 com_port / baudrate 的配置文件（默认 configs/irayple_mpc.yaml）\n"
    "  --port=<device>      串口设备（如 /dev/ttyACM0 或 /dev/gimbal），覆盖配置值\n"
    "  --baud=<int>         波特率（默认取配置或 921600；USB 虚拟串口通常不敏感）\n"
    "  --duration=<sec>     测试时长，0 表示持续运行到 Ctrl+C（默认 5）\n"
    "  --send-mode=<0|1|2>  可选：周期发送 pc->mc02 帧\n"
    "                       0=不控制 1=控云台不开火 2=控云台且开火；默认不发送（只收）\n"
    "  --send-rate=<hz>     发送频率（默认 50 Hz）\n"
    "  --yaw=<rad>          发送 mode 1/2 时的目标 yaw（默认 0）\n"
    "  --pitch=<rad>        发送 mode 1/2 时的目标 pitch（默认 0）\n"
    "  --print-every=<N>    每 N 个有效帧打印一行解码值（默认 0=不逐帧打印；1=全部）\n"
    "  --print-tx-every=<N> 每 N 个发送帧打印一行发送值（默认 0=不逐帧打印）\n"
    "  --dump=<file>        把接收到的原始字节保存到文件（可用 xxd 查看十六进制）\n"
    "  --dump-tx=<file>     把发送的原始帧字节保存到文件（可用 xxd 查看十六进制）\n"
    "  -h, --help           显示本帮助\n");
}

bool parse_options(int argc, char ** argv, Options & opts)
{
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto parse_int = [&](const std::string & prefix, int & out) {
      try {
        out = std::stoi(arg.substr(prefix.size()));
        return true;
      } catch (...) {
        fmt::print(stderr, "无效参数: {}\n", arg);
        return false;
      }
    };
    auto parse_double = [&](const std::string & prefix, double & out) {
      try {
        out = std::stod(arg.substr(prefix.size()));
        return true;
      } catch (...) {
        fmt::print(stderr, "无效参数: {}\n", arg);
        return false;
      }
    };

    if (arg == "-h" || arg == "--help") {
      print_usage();
      std::exit(0);
    } else if (arg.rfind("--config=", 0) == 0) {
      opts.config = arg.substr(std::string("--config=").size());
    } else if (arg.rfind("--port=", 0) == 0) {
      opts.port = arg.substr(std::string("--port=").size());
      opts.port_explicit = true;
    } else if (arg.rfind("--baud=", 0) == 0) {
      int baud = 0;
      if (!parse_int("--baud=", baud) || baud <= 0) {
        fmt::print(stderr, "无效 --baud（需为正整数）: {}\n", arg);
        return false;
      }
      opts.baudrate = static_cast<uint32_t>(baud);
      opts.baudrate_explicit = true;
    } else if (arg.rfind("--duration=", 0) == 0) {
      if (!parse_double("--duration=", opts.duration) || opts.duration < 0) {
        fmt::print(stderr, "无效 --duration（需 >= 0）: {}\n", arg);
        return false;
      }
    } else if (arg.rfind("--send-mode=", 0) == 0) {
      if (!parse_int("--send-mode=", opts.send_mode) || opts.send_mode < 0 || opts.send_mode > 2) {
        fmt::print(stderr, "无效 --send-mode（需为 0/1/2）: {}\n", arg);
        return false;
      }
    } else if (arg.rfind("--send-rate=", 0) == 0) {
      if (!parse_double("--send-rate=", opts.send_rate) || opts.send_rate <= 0) {
        fmt::print(stderr, "无效 --send-rate（需 > 0）: {}\n", arg);
        return false;
      }
    } else if (arg.rfind("--yaw=", 0) == 0) {
      double v = 0;
      if (!parse_double("--yaw=", v) || !std::isfinite(v)) {
        fmt::print(stderr, "无效 --yaw: {}\n", arg);
        return false;
      }
      opts.yaw = static_cast<float>(v);
    } else if (arg.rfind("--pitch=", 0) == 0) {
      double v = 0;
      if (!parse_double("--pitch=", v) || !std::isfinite(v)) {
        fmt::print(stderr, "无效 --pitch: {}\n", arg);
        return false;
      }
      opts.pitch = static_cast<float>(v);
    } else if (arg.rfind("--print-every=", 0) == 0) {
      int n_frames = 0;
      if (!parse_int("--print-every=", n_frames) || n_frames < 0) {
        fmt::print(stderr, "无效 --print-every（需 >= 0）: {}\n", arg);
        return false;
      }
      opts.print_every = static_cast<uint64_t>(n_frames);
    } else if (arg.rfind("--print-tx-every=", 0) == 0) {
      int n_frames = 0;
      if (!parse_int("--print-tx-every=", n_frames) || n_frames < 0) {
        fmt::print(stderr, "无效 --print-tx-every（需 >= 0）: {}\n", arg);
        return false;
      }
      opts.print_tx_every = static_cast<uint64_t>(n_frames);
    } else if (arg.rfind("--dump=", 0) == 0) {
      opts.dump_path = arg.substr(std::string("--dump=").size());
    } else if (arg.rfind("--dump-tx=", 0) == 0) {
      opts.dump_tx_path = arg.substr(std::string("--dump-tx=").size());
    } else if (!arg.empty() && arg[0] != '-') {
      // 兼容位置参数：*.yaml 视为配置文件，否则视为串口设备
      if (arg.size() >= 5 && arg.substr(arg.size() - 5) == ".yaml") {
        opts.config = arg;
      } else {
        opts.port = arg;
        opts.port_explicit = true;
      }
    } else {
      fmt::print(stderr, "未知参数: {}\n\n", arg);
      print_usage();
      return false;
    }
  }
  return true;
}

void resolve_port(Options & opts)
{
  if (!opts.port_explicit || !opts.baudrate_explicit) {
    try {
      YAML::Node yaml = YAML::LoadFile(opts.config);
      if (!opts.port_explicit && yaml["com_port"]) {
        opts.port = yaml["com_port"].as<std::string>();
      }
      if (!opts.baudrate_explicit && yaml["baudrate"]) {
        opts.baudrate = static_cast<uint32_t>(yaml["baudrate"].as<double>());
      }
    } catch (const std::exception & e) {
      if (!opts.port_explicit) {
        fmt::print(stderr, "读取配置 {} 失败: {}\n", opts.config, e.what());
        std::exit(1);
      }
    }
  }

  if (opts.port.empty()) {
    fmt::print(stderr, "未指定串口：请使用 --port=/dev/ttyACM0 或 --config=configs/irayple_mpc.yaml\n");
    std::exit(1);
  }
}

float quaternion_norm(const mc02::ToPcData & d)
{
  return std::sqrt(d.q[0] * d.q[0] + d.q[1] * d.q[1] + d.q[2] * d.q[2] + d.q[3] * d.q[3]);
}

void print_sample(const mc02::ToPcData & d)
{
  constexpr float kRadToDeg = 57.2957795f;
  fmt::print(
    "  color={} q(wxyz)=({:.3f},{:.3f},{:.3f},{:.3f}) |q|={:.3f}\n"
    "  yaw={:.3f}rad({:.1f}°) yaw_vel={:.3f}rad/s pitch={:.3f}rad({:.1f}°) pitch_vel={:.3f}rad/s\n"
    "  bullet_speed={:.2f}m/s bullet_count={}\n",
    d.color, d.q[0], d.q[1], d.q[2], d.q[3], quaternion_norm(d), d.yaw, d.yaw * kRadToDeg,
    d.yaw_vel, d.pitch, d.pitch * kRadToDeg, d.pitch_vel, d.bullet_speed, d.bullet_count);
}

void print_frame_line(uint64_t index, const mc02::ToPcData & d, const char * anomaly)
{
  constexpr float kRadToDeg = 57.2957795f;
  fmt::print(
    "frame={} color={} q=({:.4f},{:.4f},{:.4f},{:.4f}) |q|={:.4f} "
    "yaw={:.4f}({:.1f}°) yaw_vel={:.4f} pitch={:.4f}({:.1f}°) pitch_vel={:.4f} "
    "bullet_speed={:.2f} bullet_count={}{}\n",
    index, d.color, d.q[0], d.q[1], d.q[2], d.q[3], quaternion_norm(d), d.yaw, d.yaw * kRadToDeg,
    d.yaw_vel, d.pitch, d.pitch * kRadToDeg, d.pitch_vel, d.bullet_speed, d.bullet_count,
    anomaly ? fmt::format(" [异常: {}]", anomaly) : std::string());
}

std::string to_hex(const uint8_t * data, size_t size)
{
  static constexpr char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(size * 3);
  for (size_t i = 0; i < size; ++i) {
    if (i > 0) out.push_back(' ');
    out.push_back(kHex[data[i] >> 4]);
    out.push_back(kHex[data[i] & 0x0F]);
  }
  return out;
}

void print_tx_frame_line(uint64_t index, const mc02::FromPcData & d)
{
  fmt::print(
    "tx_frame={} mode={} yaw={:.4f} yaw_vel={:.4f} yaw_acc={:.4f} "
    "pitch={:.4f} pitch_vel={:.4f} pitch_acc={:.4f}\n",
    index, d.mode, d.yaw, d.yaw_vel, d.yaw_acc, d.pitch, d.pitch_vel, d.pitch_acc);
}
}  // namespace

int main(int argc, char ** argv)
{
  Options opts;
  if (!parse_options(argc, argv, opts)) return 1;
  resolve_port(opts);

  if (opts.send_mode > 0) {
    fmt::print(
      stderr, "⚠ 警告：--send-mode={} 会真实控制云台{}，目标 yaw={:.3f} rad pitch={:.3f} rad\n",
      opts.send_mode, opts.send_mode == 2 ? "并开火" : "", opts.yaw, opts.pitch);
  }

  serial::Serial serial;
  try {
    serial.setPort(opts.port);
    serial.setBaudrate(opts.baudrate);
    auto timeout = serial::Timeout::simpleTimeout(5);
    serial.setTimeout(timeout);
    serial.open();
  } catch (const std::exception & e) {
    fmt::print(stderr, "打开串口失败 {}: {}\n", opts.port, e.what());
    return 1;
  }

  PortLock port_lock;
  if (!port_lock.acquire(opts.port)) {
    serial.close();
    return 1;
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  std::FILE * dump_file = nullptr;
  if (!opts.dump_path.empty()) {
    dump_file = std::fopen(opts.dump_path.c_str(), "wb");
    if (!dump_file) {
      fmt::print(stderr, "无法打开原始数据转储文件: {}\n", opts.dump_path);
      serial.close();
      return 1;
    }
  }
  std::FILE * dump_tx_file = nullptr;
  if (!opts.dump_tx_path.empty()) {
    dump_tx_file = std::fopen(opts.dump_tx_path.c_str(), "wb");
    if (!dump_tx_file) {
      fmt::print(stderr, "无法打开发送数据转储文件: {}\n", opts.dump_tx_path);
      if (dump_file) std::fclose(dump_file);
      serial.close();
      return 1;
    }
  }

  fmt::print("mc02 通讯测试：port={} baud={}\n", opts.port, opts.baudrate);
  if (opts.duration > 0)
    fmt::print("测试时长: {:.1f}s\n", opts.duration);
  else
    fmt::print("测试时长: 持续运行（Ctrl+C 结束）\n");

  if (opts.send_mode < 0)
    fmt::print("模式: 只接收（不发送）\n");
  else if (opts.send_mode == 0)
    fmt::print("模式: 周期发送 mode=0（不控制云台） @ {:.0f}Hz\n", opts.send_rate);
  else
    fmt::print(
      "模式: 周期发送 mode={}（会控制云台{}） @ {:.0f}Hz yaw={:.3f} pitch={:.3f}\n", opts.send_mode,
      opts.send_mode == 2 ? "并开火" : "", opts.send_rate, opts.yaw, opts.pitch);
  if (opts.print_every > 0)
    fmt::print("逐帧打印: 每 {} 个有效帧输出一行解码值\n", opts.print_every);
  if (opts.print_tx_every > 0)
    fmt::print("发送帧打印: 每 {} 个发送帧输出一行发送值\n", opts.print_tx_every);
  if (dump_file) fmt::print("原始字节转储: {}\n", opts.dump_path);
  if (dump_tx_file) fmt::print("发送帧原始转储: {}\n", opts.dump_tx_path);

  mc02::FromPcData tx_data{};
  tx_data.mode = static_cast<uint8_t>(std::max(opts.send_mode, 0));
  tx_data.yaw = opts.yaw;
  tx_data.pitch = opts.pitch;
  const auto tx_frame = mc02::encode_from_pc(tx_data);
  if (opts.send_mode >= 0) {
    fmt::print(
      "发送数据: mode={} yaw={:.4f} yaw_vel={:.4f} yaw_acc={:.4f} "
      "pitch={:.4f} pitch_vel={:.4f} pitch_acc={:.4f}\n",
      tx_data.mode, tx_data.yaw, tx_data.yaw_vel, tx_data.yaw_acc, tx_data.pitch, tx_data.pitch_vel,
      tx_data.pitch_acc);
    fmt::print(
      "发送帧 HEX({}B): {}\n", sizeof(tx_frame),
      to_hex(reinterpret_cast<const uint8_t *>(&tx_frame), sizeof(tx_frame)));
  }
  const auto tx_period =
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / opts.send_rate));
  const bool send_enabled = opts.send_mode >= 0;

  std::vector<uint8_t> buffer;
  buffer.reserve(512);
  Stats stats;
  mc02::ToPcData latest{};
  bool has_latest = false;
  const char * last_anomaly_reason = nullptr;

  const auto start = Clock::now();
  auto last_report = start;
  auto next_tx = start;
  uint64_t last_report_frames = 0;

  auto process_buffer = [&]() {
    while (buffer.size() >= 5) {
      if (buffer[0] != mc02::HEADER) {
        auto it = std::find(buffer.begin() + 1, buffer.end(), mc02::HEADER);
        stats.skipped_bytes += static_cast<uint64_t>(it - buffer.begin());
        buffer.erase(buffer.begin(), it);
        continue;
      }

      if (buffer[1] != sizeof(mc02::ToPcData)) {
        ++stats.bad_length;
        buffer.erase(buffer.begin());
        continue;
      }

      const uint16_t cmd =
        static_cast<uint16_t>(buffer[2]) | (static_cast<uint16_t>(buffer[3]) << 8);
      if (cmd != mc02::CMD_ID_MC02_TO_PC) {
        ++stats.bad_cmd;
        buffer.erase(buffer.begin());
        continue;
      }

      if (buffer[4] != tools::get_crc8(buffer.data(), 4)) {
        ++stats.bad_crc8;
        buffer.erase(buffer.begin());
        continue;
      }

      if (buffer.size() < sizeof(mc02::ToPcFrame)) break;

      const size_t crc16_off = offsetof(mc02::ToPcFrame, crc16);
      const uint16_t got_crc16 =
        static_cast<uint16_t>(buffer[crc16_off]) |
        (static_cast<uint16_t>(buffer[crc16_off + 1]) << 8);
      const uint16_t calc_crc16 = tools::get_crc16(buffer.data(), crc16_off);
      if (got_crc16 != calc_crc16) {
        ++stats.bad_crc16;
        buffer.erase(buffer.begin());
        continue;
      }

      mc02::ToPcData data;
      if (!mc02::decode_to_pc(buffer.data(), sizeof(mc02::ToPcFrame), data)) {
        ++stats.decode_errors;
        buffer.erase(buffer.begin());
        continue;
      }
      buffer.erase(buffer.begin(), buffer.begin() + sizeof(mc02::ToPcFrame));

      ++stats.valid_frames;
      latest = data;
      has_latest = true;

      const char * reason = nullptr;
      if (!mc02::validate_to_pc_data(data, &reason)) {
        ++stats.payload_anomalies;
        last_anomaly_reason = reason;
        if (stats.payload_anomalies <= 3) {
          fmt::print(
            stderr, "[载荷异常] {} (color={}, |q|={:.3f})\n", reason ? reason : "unknown",
            data.color, quaternion_norm(data));
        }
      }
      if (opts.print_every > 0 && stats.valid_frames % opts.print_every == 0) {
        print_frame_line(stats.valid_frames, data, reason);
        std::fflush(stdout);
      }
    }
  };

  while (!stop_requested) {
    const auto now = Clock::now();
    if (opts.duration > 0 && now - start >= std::chrono::duration_cast<Clock::duration>(
                   std::chrono::duration<double>(opts.duration))) {
      break;
    }

    if (send_enabled && now >= next_tx) {
      try {
        const auto written =
          serial.write(reinterpret_cast<const uint8_t *>(&tx_frame), sizeof(tx_frame));
        if (written == sizeof(tx_frame)) {
          ++stats.tx_frames;
          if (dump_tx_file) std::fwrite(&tx_frame, 1, sizeof(tx_frame), dump_tx_file);
          if (opts.print_tx_every > 0 && stats.tx_frames % opts.print_tx_every == 0) {
            print_tx_frame_line(stats.tx_frames, tx_data);
            std::fflush(stdout);
          }
        } else {
          ++stats.write_errors;
        }
      } catch (const std::exception & e) {
        ++stats.write_errors;
        if (stats.write_errors <= 3) fmt::print(stderr, "[写串口失败] {}\n", e.what());
      }
      next_tx += tx_period;
      if (next_tx <= now) next_tx = now + tx_period;
    }

    uint8_t first = 0;
    size_t n = 0;
    try {
      n = serial.read(&first, 1);
    } catch (const std::exception & e) {
      ++stats.read_errors;
      fmt::print(stderr, "[读串口失败] {}\n", e.what());
      break;
    }

    if (n > 0) {
      ++stats.rx_bytes;
      buffer.push_back(first);
      if (dump_file) std::fwrite(&first, 1, 1, dump_file);
      try {
        size_t avail = serial.available();
        while (avail > 0 && buffer.size() < 4096) {
          uint8_t chunk[256];
          const auto to_read = std::min<size_t>(avail, sizeof(chunk));
          const auto m = serial.read(chunk, to_read);
          if (m == 0) break;
          stats.rx_bytes += m;
          if (dump_file) std::fwrite(chunk, 1, m, dump_file);
          buffer.insert(buffer.end(), chunk, chunk + m);
          avail = serial.available();
        }
      } catch (const std::exception & e) {
        ++stats.read_errors;
        fmt::print(stderr, "[读串口失败] {}\n", e.what());
        break;
      }
      process_buffer();
    }

    const auto report_now = Clock::now();
    const double report_elapsed =
      std::chrono::duration<double>(report_now - last_report).count();
    if (report_elapsed >= 1.0) {
      const double total_elapsed = std::chrono::duration<double>(report_now - start).count();
      const double fps = (stats.valid_frames - last_report_frames) / report_elapsed;
      fmt::print(
        "[{:4.1f}s] rx={}B 有效帧={} ({:.1f}Hz) 错误[长度={} 命令={} CRC8={} CRC16={} 解码={}] "
        "跳过={}B 载荷异常={} tx={} 写错={}\n",
        total_elapsed, stats.rx_bytes, stats.valid_frames, fps, stats.bad_length, stats.bad_cmd,
        stats.bad_crc8, stats.bad_crc16, stats.decode_errors, stats.skipped_bytes,
        stats.payload_anomalies, stats.tx_frames, stats.write_errors);
      if (has_latest)
        print_sample(latest);
      else
        fmt::print("  尚未收到有效帧\n");
      std::fflush(stdout);
      if (dump_file) std::fflush(dump_file);
      if (dump_tx_file) std::fflush(dump_tx_file);
      last_report = report_now;
      last_report_frames = stats.valid_frames;
    }

    if (buffer.size() > 4096) buffer.erase(buffer.begin(), buffer.end() - 45);
  }

  // 若之前发送了控制帧，结束时补发一帧 mode=0，避免下位机保持最后控制/开火状态
  if (send_enabled && opts.send_mode > 0) {
    mc02::FromPcData stop_data{};
    stop_data.mode = 0;
    const auto stop_frame = mc02::encode_from_pc(stop_data);
    try {
      const auto written =
        serial.write(reinterpret_cast<const uint8_t *>(&stop_frame), sizeof(stop_frame));
      if (written == sizeof(stop_frame) && dump_tx_file) {
        std::fwrite(&stop_frame, 1, sizeof(stop_frame), dump_tx_file);
        fmt::print(
          "退出补发 mode=0 帧 HEX({}B): {}\n", sizeof(stop_frame),
          to_hex(reinterpret_cast<const uint8_t *>(&stop_frame), sizeof(stop_frame)));
      }
    } catch (const std::exception &) {
    }
  }

  serial.close();
  if (dump_file) std::fclose(dump_file);
  if (dump_tx_file) std::fclose(dump_tx_file);

  const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
  fmt::print("\n==== 测试结束（{:.1f}s）====\n", elapsed);
  fmt::print(
    "接收 {} 字节，有效帧 {}，平均 {:.1f} Hz\n", stats.rx_bytes, stats.valid_frames,
    elapsed > 0 ? stats.valid_frames / elapsed : 0.0);
  fmt::print(
    "错误：长度={} 命令={} CRC8={} CRC16={} 解码={} 跳过={}B 载荷异常={} 读错={}\n",
    stats.bad_length, stats.bad_cmd, stats.bad_crc8, stats.bad_crc16, stats.decode_errors,
    stats.skipped_bytes, stats.payload_anomalies, stats.read_errors);
  if (stats.payload_anomalies > 0 && last_anomaly_reason)
    fmt::print("最近载荷异常：{}\n", last_anomaly_reason);
  fmt::print("发送 {} 帧，写错 {}\n", stats.tx_frames, stats.write_errors);
  if (has_latest) {
    fmt::print("最后一帧：\n");
    print_sample(latest);
  }

  if (stats.valid_frames == 0) return 2;
  if (stats.bad_crc8 > 0 || stats.bad_crc16 > 0 || stats.payload_anomalies > 0) return 3;
  return 0;
}
