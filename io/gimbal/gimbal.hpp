#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{
enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw = 0;
  float yaw_vel = 0;
  float pitch = 0;
  float pitch_vel = 0;
  float bullet_speed = 0;
  uint16_t bullet_count = 0;
  uint8_t color = 0;  // 仅 mc02 协议提供：0 未获取 / 1 红色 / 2 蓝色
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;
  std::mutex tx_mutex_;

  // 可选：原始 MC02 串口数据转储（通过 yaml 的 mc02_dump_dir 或环境变量 MC02_DUMP_DIR 开启）
  std::ofstream rx_dump_;
  std::ofstream tx_dump_;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_;
  // 部分下位机固件（Flod_Gimbal 当前版本）把 PC 下发的 pitch 直接当作“抬头为正”
  // 使用，与协议约定“控制 pitch 抬头为负”相反；为 true 时发送前对 pitch/vel/acc 取反。
  bool mc02_pitch_inverted_ = false;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  void read_thread();
  void reconnect();
  bool acquire_port_lock();
  void release_port_lock();

  // flock 独占锁 fd，防止两个实例同时读同一个串口 tty
  int port_lock_fd_ = -1;
  // 串口写失败日志计数（避免断线时每帧刷 warn）
  int tx_error_count_ = 0;
};

}  // namespace io

#endif  // IO__GIMBAL_HPP