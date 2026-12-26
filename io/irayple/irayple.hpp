#ifndef IO__IRAYPLE_HPP
#define IO__IRAYPLE_HPP

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>

#include "io/camera.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
// iRAYPLE（大华华睿）面阵相机 HAL，目标机型 A3138CG000（1280x1024 / 92fps / GigE Vision 2.0）。
//
// 结构沿用 HikRobot 模块：守护线程负责「发现 → 打开 → 取流 → 失联重连」的生命周期，
// 采集线程独占 IMV_GetFrame + 像素格式转换，read() 从容量 1 的队列取帧。
// 相对 hikrobot.cpp 的改动：
//   1. SDK 资源（handle / 打开态 / 取流态）集中收口到 cleanup()，任何一步失败都不会泄漏句柄；
//   2. 取帧超时（IMV_TIMEOUT / IMV_RESTORE_STREAM / IMV_RECONNECT_DEVICE）只累计计数，
//      连续 1.6s（8×200ms）无帧才判定断流并重连，不会因偶发丢帧拆掉采集链路
//      （hikrobot 是一次超时就断链重连）；
//   3. 队列满时丢旧保新（ThreadSafeQueue<CameraData, true>），消费慢时拿到的是最新帧
//      而不是滞留在队列里的旧帧；
//   4. GenICam 参数全部按符号名设置（AcquisitionMode / ExposureAuto / GainAuto / BalanceWhiteAuto /
//      TriggerSelector / TriggerMode / AcquisitionFrameRate），不依赖各固件的枚举数值，
//      写入前检查 Available/Writeable 并按 Min/Max 限幅；
//   5. GigE 相机不做 libusb reset，重连采用 200ms 起步的指数退避（上限 2s）；
//      取流启动后 1s 内就断流（flapping）也计入失败退避，避免高频无意义重连；
//   6. 8bit 常见格式（Mono8 / BGR8 / RGB8 / BGRA8 / 四种 Bayer8，含带 padding 的行）
//      走 OpenCV 快路径（Bayer 命名与 OpenCV 常量相反，见 irayple.cpp）；其余格式回退
//      IMV_PixelConvert 并直接写入 cv::Mat，省一次整帧拷贝；转换异常/截断帧按坏帧丢弃；
//   7. wait_for 使用 wake 代数计数，避免析构/退避/提前唤醒时的丢唤醒。
//
// SDK 来源：iRAYPLE MVviewer 2.7.0.1 (Linux x86, Build 20261029) 的 MVSDK（IMV_* 接口）。
// 注意：libMVSDK.so.* 没有 SONAME，且与 MindVision 的 libMVSDK.so 同名，因此本模块链接的是
// 带完整版本号的 libMVSDK.so.2.7.0.1.422704，两者可以在同一个进程里共存。
class Irayple : public CameraBase
{
public:
  // exposure_ms: 曝光时间（毫秒，内部换算成 SDK 的微秒）
  // gain       : 模拟增益（dB）
  // serial     : 相机序列号 / 自定义名 / cameraKey（"厂商:序列号"）；留空则取枚举到的第一台
  // frame_rate : 目标帧率（Hz）；<= 0 表示不改动相机当前帧率设置
  // timestamp_compensation : true 时把帧时间戳从“PC 收到帧”回推到曝光中点
  //   （减去 frameInfo.recvFrameTime 网络传输时间和 exposure/2），使 EKF 观测时间、
  //   云台四元数插值与实际成像时刻一致，避免高速运动时多出 ~16ms 系统性滞后。
  Irayple(
    double exposure_ms, double gain, const std::string & serial, double frame_rate = 0.0,
    bool timestamp_compensation = false);
  ~Irayple() override;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  double exposure_us_;
  double gain_;
  double frame_rate_;
  std::string serial_;
  bool timestamp_compensation_ = false;

  // 以下三个指针/状态位只在 daemon 线程里改，capture 线程只读取 handle_ 并写 capturing_
  void * handle_ = nullptr;  // IMV_HANDLE（void*），避免在公共头文件里暴露厂商 SDK
  bool opened_ = false;
  bool grabbing_ = false;

  std::thread daemon_thread_;
  std::thread capture_thread_;
  std::atomic<bool> daemon_quit_{false};
  std::atomic<bool> capture_quit_{false};
  std::atomic<bool> capturing_{false};

  std::mutex wake_mutex_;
  std::condition_variable wake_cv_;
  std::uint64_t wake_gen_{0};

  // 同一类错误只 warn 一次（后续降为 debug），避免无相机时长期刷日志
  std::string last_failure_;

  // 丢旧保新：消费慢时保留最新一帧，不把旧帧积在队列里
  tools::ThreadSafeQueue<CameraData, true> queue_;

  void daemon_loop();
  bool open_device();
  bool start_capture();
  void capture_loop();
  void cleanup();
  void apply_parameters();
  void report_failure(const std::string & message);

  // GenICam 参数辅助：不可用/只读时静默跳过（仅 debug 日志），失败打 warn
  void set_enum(const char * name, const char * symbol);
  void set_double(const char * name, double value);
  void set_bool(const char * name, bool value);

  // 可被析构打断的等待，返回 true 表示收到退出信号
  bool wait_for(int ms);
  void wake();
};

}  // namespace io

#endif  // IO__IRAYPLE_HPP
