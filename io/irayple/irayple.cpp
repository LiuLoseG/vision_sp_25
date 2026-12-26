#include "irayple.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <string>

#include <fmt/format.h>
#ifdef __linux__
#include <pthread.h>
#endif

#include "IMVApi.h"
#include "tools/logger.hpp"

namespace io
{
namespace
{
constexpr unsigned int kFrameTimeoutMs = 200;
// 连续 8 次 200ms 拿不到帧（1.6s）才判定断流，避免偶发丢帧就断链重连
constexpr int kMaxConsecutiveTimeouts = 8;
// 连续 10 帧异常（status!=0 / 转码失败）也判定链路异常，走重连
constexpr int kMaxConsecutiveBadFrames = 10;
// 取流刚启动这么短时间内就退出，视为抖动（flapping），按失败计入退避
constexpr int kMinHealthyUptimeMs = 1000;
constexpr int kDaemonPeriodMs = 100;
constexpr int kBackoffMinMs = 200;
constexpr int kBackoffMaxMs = 2000;

// SDK 返回的是定长 char 数组，不保证一定带 '\0'，按数组长度截断后再拼日志/比较
std::string bounded_string(const char * s, size_t max_len)
{
  return std::string(s, ::strnlen(s, max_len));
}

void set_thread_name(const char * name)
{
#ifdef __linux__
  pthread_setname_np(pthread_self(), name);
#else
  (void)name;
#endif
}

const char * error_text(int code)
{
  switch (code) {
    case IMV_OK:
      return "IMV_OK";
    case IMV_ERROR:
      return "IMV_ERROR";
    case IMV_INVALID_HANDLE:
      return "IMV_INVALID_HANDLE";
    case IMV_INVALID_PARAM:
      return "IMV_INVALID_PARAM";
    case IMV_INVALID_FRAME:
      return "IMV_INVALID_FRAME";
    case IMV_INVALID_RESOURCE:
      return "IMV_INVALID_RESOURCE";
    case IMV_INVALID_IP:
      return "IMV_INVALID_IP(相机与主机不在同一网段)";
    case IMV_INVALID_ACCESS:
      return "IMV_INVALID_ACCESS(被其它程序占用或无权限)";
    case IMV_NOT_SUPPORT:
      return "IMV_NOT_SUPPORT";
    case IMV_RESTORE_STREAM:
      return "IMV_RESTORE_STREAM";
    case IMV_RECONNECT_DEVICE:
      return "IMV_RECONNECT_DEVICE";
    case IMV_NOT_AVAILABLE:
      return "IMV_NOT_AVAILABLE";
    case IMV_NOT_GRABBING:
      return "IMV_NOT_GRABBING";
    case IMV_NOT_CONNECTED:
      return "IMV_NOT_CONNECTED";
    case IMV_TIMEOUT:
      return "IMV_TIMEOUT";
    case IMV_IS_CONNECTED:
      return "IMV_IS_CONNECTED";
    case IMV_IS_GRABBING:
      return "IMV_IS_GRABBING";
    case IMV_OPEN_STREAMCHN_ERROR:
      return "IMV_OPEN_STREAMCHN_ERROR(打开流通道失败，检查网线/网卡带宽/防火墙)";
    case IMV_OPEN_CONTROLCHN_ERROR:
      return "IMV_OPEN_CONTROLCHN_ERROR(打开控制通道失败，检查 IP/端口占用)";
    case IMV_DRIVER_NOT_INSTALLED:
      return "IMV_DRIVER_NOT_INSTALLED(未安装 MVviewer 驱动) ";
    case IMV_CALL_DRIVER_ERROR:
      return "IMV_CALL_DRIVER_ERROR(驱动调用失败)";
    case IMV_IMAGE_SIZE_ERROR:
      return "IMV_IMAGE_SIZE_ERROR";
    default:
      return "IMV_ERROR(unknown)";
  }
}

const char * pixel_format_name(IMV_EPixelType format)
{
  switch (format) {
    case gvspPixelMono8:
      return "Mono8";
    case gvspPixelMono10:
      return "Mono10";
    case gvspPixelBGR8:
      return "BGR8";
    case gvspPixelRGB8:
      return "RGB8";
    case gvspPixelBGRA8:
      return "BGRA8";
    case gvspPixelBayRG8:
      return "BayerRG8";
    case gvspPixelBayGR8:
      return "BayerGR8";
    case gvspPixelBayGB8:
      return "BayerGB8";
    case gvspPixelBayBG8:
      return "BayerBG8";
    default:
      return "Unknown";
  }
}

// 8bit 常见格式（Mono8 / BGR8 / RGB8 / BGRA8 / 四种 Bayer8）走 OpenCV：
// SIMD 多线程、比 SDK 转码快且不依赖 SDK 的转码库；带 paddingX 的行也能按 stride 直接读。
// 其余格式（10/12/16bit Bayer、packed、planar 等）回退 IMV_PixelConvert，并直接写进 img
// 的缓冲区，避免再 clone 一次（少一次整帧 3.9MB 拷贝）。
//
// 注意 GigE Vision 的 Bayer 命名（按 2x2 左上角开始）与 OpenCV 的常量名是反的
// （OpenCV 按第二行第 2、3 列命名），实测对应关系：
//   GVSP BayerRG8 (RGGB) -> COLOR_BayerBG2BGR，  GVSP BayerGR8 (GRBG) -> COLOR_BayerGB2BGR
//   GVSP BayerGB8 (GBRG) -> COLOR_BayerGR2BGR，  GVSP BayerBG8 (BGGR) -> COLOR_BayerRG2BGR
enum class FastConvertResult
{
  kNotApplicable,  // 非快路径格式（或带 padding 时长度语义不明），交给 SDK
  kOk,
  kBadFrame        // 确认是坏帧（无 padding 且长度不足），不交给 SDK
};

int fast_path_bpp(IMV_EPixelType format)
{
  switch (format) {
    case gvspPixelMono8:
    case gvspPixelBayRG8:
    case gvspPixelBayGR8:
    case gvspPixelBayGB8:
    case gvspPixelBayBG8:
      return 1;
    case gvspPixelRGB8:
    case gvspPixelBGR8:
      return 3;
    case gvspPixelBGRA8:
      return 4;
    default:
      return 0;
  }
}

FastConvertResult try_fast_convert(
  const IMV_FrameInfo & info, const unsigned char * data, cv::Mat & img)
{
  const int bpp = fast_path_bpp(info.pixelFormat);
  if (bpp == 0) return FastConvertResult::kNotApplicable;

  const int width = static_cast<int>(info.width);
  const int height = static_cast<int>(info.height);
  const size_t stride = static_cast<size_t>(width) * static_cast<size_t>(bpp) + info.paddingX;
  // 防 stride*height 溢出（正常相机分辨率不会触发）
  if (stride > std::numeric_limits<size_t>::max() / static_cast<size_t>(height))
    return FastConvertResult::kBadFrame;
  const size_t required = stride * static_cast<size_t>(height);
  const size_t src_bytes = static_cast<size_t>(info.size);

  if (src_bytes < required) {
    // 带 padding 时 SDK 给出的 size 语义可能与 stride*height 不同（paddingY 等），
    // 退回 SDK 判断；无 padding 时长度不足就是截断帧，直接判坏帧避免越界。
    if (info.paddingX == 0 && info.paddingY == 0) {
      tools::logger()->debug(
        "[iRAYPLE] 帧大小异常: {}x{} {} size={} < {}", info.width, info.height,
        pixel_format_name(info.pixelFormat), info.size, required);
      return FastConvertResult::kBadFrame;
    }
    return FastConvertResult::kNotApplicable;
  }

  try {
    switch (info.pixelFormat) {
      case gvspPixelBGR8:
        img = cv::Mat(height, width, CV_8UC3, const_cast<unsigned char *>(data), stride).clone();
        return FastConvertResult::kOk;
      case gvspPixelRGB8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC3, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_RGB2BGR);
        return FastConvertResult::kOk;
      case gvspPixelBGRA8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC4, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_BGRA2BGR);
        return FastConvertResult::kOk;
      case gvspPixelBayRG8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC1, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_BayerBG2BGR);
        return FastConvertResult::kOk;
      case gvspPixelBayGR8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC1, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_BayerGB2BGR);
        return FastConvertResult::kOk;
      case gvspPixelBayGB8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC1, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_BayerGR2BGR);
        return FastConvertResult::kOk;
      case gvspPixelBayBG8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC1, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_BayerRG2BGR);
        return FastConvertResult::kOk;
      case gvspPixelMono8:
        cv::cvtColor(
          cv::Mat(height, width, CV_8UC1, const_cast<unsigned char *>(data), stride), img,
          cv::COLOR_GRAY2BGR);
        return FastConvertResult::kOk;
      default:
        return FastConvertResult::kNotApplicable;
    }
  } catch (const cv::Exception & e) {
    tools::logger()->debug("[iRAYPLE] OpenCV 转换异常: {}", e.what());
    return FastConvertResult::kBadFrame;
  } catch (const std::exception & e) {
    tools::logger()->debug("[iRAYPLE] 图像转换异常: {}", e.what());
    return FastConvertResult::kBadFrame;
  }
}

bool convert_to_bgr(IMV_HANDLE handle, const IMV_Frame & frame, cv::Mat & img)
{
  const auto & info = frame.frameInfo;
  if (frame.pData == nullptr) return false;
  if (
    info.width == 0 || info.height == 0 ||
    info.width > static_cast<unsigned int>(std::numeric_limits<int>::max()) ||
    info.height > static_cast<unsigned int>(std::numeric_limits<int>::max())) {
    tools::logger()->debug("[iRAYPLE] 帧分辨率异常: {}x{}", info.width, info.height);
    return false;
  }
  const int width = static_cast<int>(info.width);
  const int height = static_cast<int>(info.height);

  const auto fast = try_fast_convert(info, frame.pData, img);
  if (fast == FastConvertResult::kOk) return true;
  if (fast == FastConvertResult::kBadFrame) return false;

  // 回退：SDK 转码（直接写进 img，省掉一次 clone）
  if (info.size == 0) {
    tools::logger()->debug(
      "[iRAYPLE] 帧大小异常: {}x{} {} size=0", info.width, info.height,
      pixel_format_name(info.pixelFormat));
    return false;
  }
  img.create(height, width, CV_8UC3);

  IMV_PixelConvertParam param{};
  param.nWidth = info.width;
  param.nHeight = info.height;
  param.ePixelFormat = info.pixelFormat;
  param.pSrcData = frame.pData;
  param.nSrcDataLen = info.size;
  param.nPaddingX = info.paddingX;
  param.nPaddingY = info.paddingY;
  param.eBayerDemosaic = demosaicBilinear;
  param.eDstPixelFormat = gvspPixelBGR8;
  param.pDstBuf = img.data;
  param.nDstBufSize = static_cast<unsigned int>(img.total() * img.elemSize());

  const int ret = IMV_PixelConvert(handle, &param);
  if (ret != IMV_OK) {
    img.release();
    // 逐帧失败降为 debug，由 capture_loop 连续 10 帧后统一 warn
    tools::logger()->debug("[iRAYPLE] IMV_PixelConvert 失败: {}", error_text(ret));
    return false;
  }
  return true;
}
}  // namespace

Irayple::Irayple(
  double exposure_ms, double gain, const std::string & serial, double frame_rate,
  bool timestamp_compensation)
: exposure_us_(exposure_ms * 1e3),
  gain_(gain),
  frame_rate_(frame_rate),
  serial_(serial),
  timestamp_compensation_(timestamp_compensation),
  queue_(1)
{
  tools::logger()->info(
    "[iRAYPLE] 初始化：exposure={}ms gain={}dB frame_rate={}fps serial=\"{}\" "
    "timestamp_compensation={}",
    exposure_ms, gain, frame_rate, serial, timestamp_compensation);
  daemon_thread_ = std::thread{[this] { daemon_loop(); }};
}

Irayple::~Irayple()
{
  daemon_quit_ = true;
  wake();
  if (daemon_thread_.joinable()) daemon_thread_.join();
  tools::logger()->info("[iRAYPLE] Irayple destructed.");
}

void Irayple::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  CameraData data;
  queue_.pop(data);
  img = data.img;
  timestamp = data.timestamp;
}

void Irayple::daemon_loop()
{
  set_thread_name("irayple-daemon");
  tools::logger()->info("[iRAYPLE] daemon 线程启动");

  int failures = 0;
  bool stream_started = false;
  std::chrono::steady_clock::time_point started_at;

  while (!daemon_quit_) {
    if (capturing_) {
      // 取流中：定期醒来检查 capturing_（采集线程退出时会置 false 并唤醒这里）
      if (wait_for(kDaemonPeriodMs)) break;
      continue;
    }

    if (stream_started) {
      // 采集线程退出：存活足够久说明链路曾是稳定的，立即重连；
      // 刚启动就断流（flapping）则计入失败并退避，避免高频无意义重连。
      const auto uptime = std::chrono::steady_clock::now() - started_at;
      if (uptime < std::chrono::milliseconds(kMinHealthyUptimeMs)) {
        ++failures;
      } else {
        failures = 0;
      }
      stream_started = false;
    }

    cleanup();

    if (failures > 0) {
      // 指数退避：200 / 400 / 800 / 1600 / 2000 ms，避免无相机或抖动时空转刷日志
      const int backoff_ms =
        std::min(kBackoffMaxMs, kBackoffMinMs << std::min(failures - 1, 4));
      if (wait_for(backoff_ms)) break;
    }

    if (open_device() && start_capture()) {
      started_at = std::chrono::steady_clock::now();
      stream_started = true;
      last_failure_.clear();
      tools::logger()->info("[iRAYPLE] 取流已启动");
    } else {
      ++failures;
    }
  }

  cleanup();
  tools::logger()->info("[iRAYPLE] daemon 线程停止");
}

bool Irayple::open_device()
{
  IMV_DeviceList devices{};
  int ret = IMV_EnumDevices(&devices, interfaceTypeAll);
  if (ret != IMV_OK) {
    report_failure(fmt::format("[iRAYPLE] IMV_EnumDevices 失败: {}", error_text(ret)));
    return false;
  }
  if (devices.nDevNum == 0 || devices.pDevInfo == nullptr) {
    report_failure("[iRAYPLE] 未发现相机（请检查网线/供电，以及相机与主机 IP 是否同网段）");
    return false;
  }

  unsigned int index = 0;
  if (!serial_.empty()) {
    bool found = false;
    for (unsigned int i = 0; i < devices.nDevNum; ++i) {
      const auto & info = devices.pDevInfo[i];
      const std::string sn = bounded_string(info.serialNumber, sizeof(info.serialNumber));
      const std::string cname = bounded_string(info.cameraName, sizeof(info.cameraName));
      const std::string ckey = bounded_string(info.cameraKey, sizeof(info.cameraKey));
      if (serial_ == sn || serial_ == cname || serial_ == ckey) {
        index = i;
        found = true;
        break;
      }
    }
    if (!found) {
      report_failure(fmt::format(
        "[iRAYPLE] 未找到 serial=\"{}\" 的相机（已发现 {} 台）", serial_, devices.nDevNum));
      return false;
    }
  }

  const auto & info = devices.pDevInfo[index];
  const std::string model = bounded_string(info.modelName, sizeof(info.modelName));
  const std::string sn = bounded_string(info.serialNumber, sizeof(info.serialNumber));
  std::string ip;
  if (info.nCameraType == typeGigeCamera) {
    const auto & gige = info.DeviceSpecificInfo.gigeDeviceInfo;
    ip = bounded_string(gige.ipAddress, sizeof(gige.ipAddress));
  }
  tools::logger()->info(
    "[iRAYPLE] 发现相机: model={} serial={} ip={}（共 {} 台）", model, sn, ip, devices.nDevNum);

  ret = IMV_CreateHandle(&handle_, modeByIndex, &index);
  if (ret != IMV_OK) {
    handle_ = nullptr;
    report_failure(fmt::format("[iRAYPLE] IMV_CreateHandle 失败: {}", error_text(ret)));
    return false;
  }

  ret = IMV_Open(handle_);
  if (ret != IMV_OK) {
    report_failure(fmt::format("[iRAYPLE] IMV_Open 失败: {}", error_text(ret)));
    return false;  // daemon 下一轮 cleanup() 会销毁句柄
  }
  opened_ = true;

  // 参数设置失败不阻断取流（个别固件可能没有某些可选节点）
  apply_parameters();
  return true;
}

void Irayple::apply_parameters()
{
  // 全部按 GenICam SFNC 符号名设置，不依赖各固件的枚举数值
  set_enum("AcquisitionMode", "Continuous");
  set_enum("ExposureAuto", "Off");
  set_enum("GainAuto", "Off");
  set_enum("BalanceWhiteAuto", "Continuous");
  set_enum("TriggerSelector", "FrameStart");
  set_enum("TriggerMode", "Off");
  set_double("ExposureTime", exposure_us_);
  set_double("Gain", gain_);

  if (std::isfinite(frame_rate_) && frame_rate_ > 0.0) {
    set_bool("AcquisitionFrameRateEnable", true);
    set_double("AcquisitionFrameRate", frame_rate_);
  }

  // 回读确认（设置失败或被固件限制时，日志里能看出来）
  double exposure = 0.0, gain = 0.0, fps = 0.0;
  IMV_GetDoubleFeatureValue(handle_, "ExposureTime", &exposure);
  IMV_GetDoubleFeatureValue(handle_, "Gain", &gain);
  IMV_GetDoubleFeatureValue(handle_, "AcquisitionFrameRate", &fps);
  tools::logger()->info(
    "[iRAYPLE] 参数: ExposureTime={:.1f}us Gain={:.2f}dB AcquisitionFrameRate={:.1f}fps", exposure,
    gain, fps);
}

bool Irayple::start_capture()
{
  capture_quit_ = false;

  const int ret = IMV_StartGrabbing(handle_);
  if (ret != IMV_OK) {
    report_failure(fmt::format("[iRAYPLE] IMV_StartGrabbing 失败: {}", error_text(ret)));
    return false;
  }
  grabbing_ = true;
  capturing_ = true;
  try {
    capture_thread_ = std::thread{[this] { capture_loop(); }};
  } catch (const std::exception & e) {
    tools::logger()->warn("[iRAYPLE] 启动采集线程失败: {}", e.what());
    capturing_ = false;
    return false;  // grabbing_ 仍为 true，cleanup() 会负责 StopGrabbing
  }
  return true;
}

void Irayple::capture_loop()
{
  set_thread_name("irayple-capture");
  tools::logger()->info("[iRAYPLE] 采集线程启动");

  bool logged_first_frame = false;
  int consecutive_timeouts = 0;
  int consecutive_bad = 0;
  IMV_Frame frame{};

  // 采集侧性能统计（SP_PERF_LOG=1 时每 2s 打印一次），用于区分相机真实帧率与主循环处理帧率
  const bool perf_log = std::getenv("SP_PERF_LOG") != nullptr;
  auto stat_time = std::chrono::steady_clock::now();
  int stat_frames = 0;
  double recv_us_sum = 0.0, recv_us_max = 0.0, ts_delta_sum = 0.0;
  uint64_t last_ts = 0;

  while (!capture_quit_ && !daemon_quit_) {
    const int ret = IMV_GetFrame(handle_, &frame, kFrameTimeoutMs);
    if (ret != IMV_OK) {
      // 超时/SDK 自恢复中：只累计计数，不立刻拆链
      if (ret == IMV_TIMEOUT || ret == IMV_RESTORE_STREAM || ret == IMV_RECONNECT_DEVICE) {
        if (++consecutive_timeouts >= kMaxConsecutiveTimeouts) {
          tools::logger()->warn(
            "[iRAYPLE] 连续 {}ms 无新帧（最后一次: {}），断开重连",
            kFrameTimeoutMs * kMaxConsecutiveTimeouts, error_text(ret));
          break;
        }
        continue;
      }
      tools::logger()->warn("[iRAYPLE] IMV_GetFrame 失败: {}，断开重连", error_text(ret));
      break;
    }
    consecutive_timeouts = 0;

    // 时间戳默认取“拿到帧”的时刻；开启补偿时回推到曝光中点：
    // 传输结束≈收到帧时刻，因此曝光中点 = now - recvFrameTime - exposure/2。
    // 注意：recvFrameTime 在 SDK 中单位是微秒；异常大值（未填充/异常）做上限保护。
    const auto & info = frame.frameInfo;
    auto timestamp = std::chrono::steady_clock::now();
    if (timestamp_compensation_) {
      const double recv_us = std::min(static_cast<double>(info.recvFrameTime), 50000.0);
      const double exp_us = std::min(exposure_us_, 50000.0);
      timestamp -= std::chrono::microseconds(static_cast<int64_t>(recv_us + exp_us * 0.5));
    }

    bool ok = info.status == 0;
    if (!ok) tools::logger()->debug("[iRAYPLE] 丢弃异常帧 status={}", info.status);

    if (perf_log && ok) {
      ++stat_frames;
      recv_us_sum += info.recvFrameTime;
      recv_us_max = std::max(recv_us_max, static_cast<double>(info.recvFrameTime));
      if (last_ts != 0) ts_delta_sum += static_cast<double>(info.timeStamp - last_ts);
      last_ts = info.timeStamp;
      const auto stat_now = std::chrono::steady_clock::now();
      const double stat_dt = std::chrono::duration<double>(stat_now - stat_time).count();
      if (stat_dt >= 2.0) {
        tools::logger()->info(
          "[iRAYPLE] capture {:.1f}fps recvFrameTime avg {:.0f}us max {:.0f}us "
          "timeStampDelta avg {:.0f}",
          stat_frames / stat_dt, recv_us_sum / stat_frames, recv_us_max,
          last_ts != 0 ? ts_delta_sum / stat_frames : 0.0);
        stat_time = stat_now;
        stat_frames = 0;
        recv_us_sum = recv_us_max = ts_delta_sum = 0.0;
      }
    }

    cv::Mat img;
    if (ok) {
      // 兜底：OpenCV 分配/转换异常也按坏帧处理，不让采集线程 terminate
      try {
        ok = convert_to_bgr(handle_, frame, img);
      } catch (const std::exception & e) {
        tools::logger()->debug("[iRAYPLE] 图像转换异常: {}", e.what());
        ok = false;
      }
    }

    if (ok) {
      consecutive_bad = 0;
      if (!logged_first_frame) {
        logged_first_frame = true;
        tools::logger()->info(
          "[iRAYPLE] 首帧: {}x{} {} ({} bytes)", info.width, info.height,
          pixel_format_name(info.pixelFormat), info.size);
      }
      queue_.push({img, timestamp});
    }

    const int release_ret = IMV_ReleaseFrame(handle_, &frame);
    if (release_ret != IMV_OK) {
      tools::logger()->warn("[iRAYPLE] IMV_ReleaseFrame 失败: {}", error_text(release_ret));
      break;
    }

    if (!ok && ++consecutive_bad >= kMaxConsecutiveBadFrames) {
      tools::logger()->warn(
        "[iRAYPLE] 连续 {} 帧异常/转码失败，断开重连", consecutive_bad);
      break;
    }
  }

  capturing_ = false;
  wake();  // 让 daemon 立即处理重连，而不是等满 100ms 轮询周期
  tools::logger()->info("[iRAYPLE] 采集线程停止");
}

void Irayple::cleanup()
{
  capture_quit_ = true;
  if (capture_thread_.joinable()) capture_thread_.join();
  queue_.clear();  // 丢掉断链前残留的旧帧，避免重连后 read() 拿到过期画面

  if (grabbing_) {
    const int ret = IMV_StopGrabbing(handle_);
    if (ret != IMV_OK)
      tools::logger()->warn("[iRAYPLE] IMV_StopGrabbing 失败: {}", error_text(ret));
    grabbing_ = false;
  }
  if (opened_) {
    const int ret = IMV_Close(handle_);
    if (ret != IMV_OK) tools::logger()->warn("[iRAYPLE] IMV_Close 失败: {}", error_text(ret));
    opened_ = false;
  }
  if (handle_ != nullptr) {
    const int ret = IMV_DestroyHandle(handle_);
    if (ret != IMV_OK)
      tools::logger()->warn("[iRAYPLE] IMV_DestroyHandle 失败: {}", error_text(ret));
    handle_ = nullptr;
  }
  capturing_ = false;
}

void Irayple::set_enum(const char * name, const char * symbol)
{
  if (!IMV_FeatureIsAvailable(handle_, name)) {
    tools::logger()->debug("[iRAYPLE] 属性 {} 不可用，跳过", name);
    return;
  }
  if (!IMV_FeatureIsWriteable(handle_, name)) {
    tools::logger()->debug("[iRAYPLE] 属性 {} 不可写，跳过", name);
    return;
  }
  const int ret = IMV_SetEnumFeatureSymbol(handle_, name, symbol);
  if (ret != IMV_OK)
    tools::logger()->warn("[iRAYPLE] 设置 {} = \"{}\" 失败: {}", name, symbol, error_text(ret));
}

void Irayple::set_double(const char * name, double value)
{
  if (!std::isfinite(value)) {
    tools::logger()->warn("[iRAYPLE] {}={} 非有限数值，跳过设置", name, value);
    return;
  }
  if (!IMV_FeatureIsAvailable(handle_, name)) {
    tools::logger()->debug("[iRAYPLE] 属性 {} 不可用，跳过", name);
    return;
  }
  if (!IMV_FeatureIsWriteable(handle_, name)) {
    tools::logger()->debug("[iRAYPLE] 属性 {} 不可写，跳过", name);
    return;
  }

  double lo = 0.0, hi = 0.0;
  if (
    IMV_GetDoubleFeatureMin(handle_, name, &lo) == IMV_OK &&
    IMV_GetDoubleFeatureMax(handle_, name, &hi) == IMV_OK && lo <= hi) {
    const double clamped = std::clamp(value, lo, hi);
    if (clamped != value)
      tools::logger()->warn(
        "[iRAYPLE] {}={} 超出相机范围 [{}, {}]，已限幅为 {}", name, value, lo, hi, clamped);
    value = clamped;
  }

  const int ret = IMV_SetDoubleFeatureValue(handle_, name, value);
  if (ret != IMV_OK)
    tools::logger()->warn("[iRAYPLE] 设置 {} = {} 失败: {}", name, value, error_text(ret));
}

void Irayple::set_bool(const char * name, bool value)
{
  if (!IMV_FeatureIsAvailable(handle_, name)) {
    tools::logger()->debug("[iRAYPLE] 属性 {} 不可用，跳过", name);
    return;
  }
  if (!IMV_FeatureIsWriteable(handle_, name)) {
    tools::logger()->debug("[iRAYPLE] 属性 {} 不可写，跳过", name);
    return;
  }
  const int ret = IMV_SetBoolFeatureValue(handle_, name, value);
  if (ret != IMV_OK)
    tools::logger()->warn("[iRAYPLE] 设置 {} = {} 失败: {}", name, value, error_text(ret));
}

void Irayple::report_failure(const std::string & message)
{
  if (message == last_failure_) {
    // 同一类错误重复发生：降为 debug，避免无相机时每 2s 刷一条 warn
    tools::logger()->debug("{}", message);
    return;
  }
  tools::logger()->warn("{}", message);
  last_failure_ = message;
}

bool Irayple::wait_for(int ms)
{
  std::unique_lock<std::mutex> lock(wake_mutex_);
  // wake() 既用于 daemon 退出，也用于采集线程退出时提前唤醒 daemon。
  // 用代数计数避免两种丢唤醒：a) wake() 在 wait 之前调用；b) 谓词只等 daemon_quit_
  // 会忽略采集线程的提前唤醒。返回 true 表示收到 daemon 退出信号。
  const std::uint64_t gen = wake_gen_;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
  while (!daemon_quit_ && wake_gen_ == gen) {
    if (wake_cv_.wait_until(lock, deadline) == std::cv_status::timeout) break;
  }
  return daemon_quit_.load();
}

void Irayple::wake()
{
  std::lock_guard<std::mutex> lock(wake_mutex_);
  ++wake_gen_;
  wake_cv_.notify_all();
}

}  // namespace io
