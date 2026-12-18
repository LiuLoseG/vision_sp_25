// io::Irayple 的无硬件迭代测试：用 tests/irayple_mock_sdk.cpp 顶替 IMV_* 符号，
// 覆盖 基本取流/Bayer 映射、队列丢旧保新、断链/超时/各类 SDK 故障注入、SDK 转码回退、
// 8bit 快路径与 padding、参数限幅、按 serial/cameraKey/cameraName 选机、属性缺失、资源闭合。
// 运行：./build/irayple_test
#include <chrono>
#include <cmath>
#include <cstdio>
#include <dirent.h>
#include <fstream>
#include <string>
#include <thread>

#include <opencv2/opencv.hpp>

#include "IMVApi.h"
#include "irayple_mock_sdk.hpp"
#include "io/camera.hpp"

namespace
{
using namespace std::chrono_literals;

int g_failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond);  \
      ++g_failures;                                                     \
    }                                                                   \
  } while (0)

std::string write_config(const std::string & body)
{
  const std::string path = "/tmp/irayple_hal_test.yaml";
  std::ofstream ofs(path);
  ofs << body;
  return path;
}

bool close_color(const cv::Vec3b & p, int b, int g, int r, int tol = 8)
{
  return std::abs(static_cast<int>(p[0]) - b) <= tol &&
         std::abs(static_cast<int>(p[1]) - g) <= tol &&
         std::abs(static_cast<int>(p[2]) - r) <= tol;
}

bool has_thread_named(const std::string & wanted)
{
  DIR * dir = opendir("/proc/self/task");
  if (!dir) return false;
  bool found = false;
  while (dirent * ent = readdir(dir)) {
    if (ent->d_name[0] == '.') continue;
    std::ifstream f(std::string("/proc/self/task/") + ent->d_name + "/comm");
    std::string name;
    std::getline(f, name);
    if (name == wanted) {
      found = true;
      break;
    }
  }
  closedir(dir);
  return found;
}

void test_basic_bayer()
{
  std::printf("[test] 基本取流 + BayerRG8 -> BGR + 参数下发\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_solid_rgb(200, 100, 50);  // R=200 G=100 B=50 => BGR=(50,100,200)
  const auto cfg = write_config(
    "camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 12.5\nframe_rate: 85.0\n"
    "serial: \"MOCK0001\"\n");

  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    auto prev_ts = std::chrono::steady_clock::now();
    for (int i = 0; i < 15; ++i) {
      camera.read(img, ts);
      CHECK(img.type() == CV_8UC3);
      CHECK(img.cols == 1280 && img.rows == 1024);
      CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
      CHECK(ts >= prev_ts);
      prev_ts = ts;
    }
    CHECK(has_thread_named("irayple-daemon"));
    CHECK(has_thread_named("irayple-capture"));
  }

  const auto & st = mock_imv::stats();
  CHECK(st.create_handle >= 1);
  CHECK(st.device_index == 0);
  CHECK(st.open >= 1);
  CHECK(st.start_grabbing >= 1);
  CHECK(std::abs(st.set_exposure_us - 2500.0) < 1e-6);
  CHECK(std::abs(st.set_gain_db - 12.5) < 1e-6);
  CHECK(std::abs(st.set_frame_rate - 85.0) < 1e-6);
  CHECK(st.set_trigger_mode == "Off");
  CHECK(st.set_exposure_auto == "Off");
  CHECK(st.stop_grabbing >= 1);
  CHECK(st.close >= 1);
  CHECK(st.destroy >= 1);
  CHECK(st.released == st.frames_out);  // 每一帧都 ReleaseFrame，无泄漏
  CHECK(st.enum_devices >= 1);
  CHECK(st.set_acquisition_mode == "Continuous");
  CHECK(st.set_balance_white_auto == "Continuous");
  CHECK(st.stop_grabbing == st.start_grabbing);
  CHECK(st.close == st.open);
  CHECK(st.destroy == st.create_handle);
  std::printf(
    "  frames_out=%d released=%d pixel_convert=%d\n", st.frames_out.load(), st.released.load(),
    st.pixel_convert.load());
}

void test_drop_oldest()
{
  std::printf("[test] 队列丢旧保新（慢消费时读到最新帧）\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_solid_rgb(10, 10, 10);
  mock_imv::set_frame_counter_marker(true);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\n");

  io::Camera camera(cfg);
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (mock_imv::stats().frames_out < 60 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  CHECK(mock_imv::stats().frames_out >= 60);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  camera.read(img, ts);
  // (8,8) 起 4x4 区块写的是推进该帧时的帧计数（uint8）
  const int decoded = img.at<cv::Vec3b>(10, 10)[0];
  const int produced = mock_imv::stats().frames_out;
  const int diff = ((produced & 0xFF) - decoded + 256) % 256;
  CHECK(diff <= 40);  // 拿到的是最新帧；若丢新保旧，这里会是 0 附近的旧帧
  std::printf("  decoded=%d produced=%d diff=%d\n", decoded, produced, diff);
}

void test_reconnect()
{
  std::printf("[test] 断链（连续 IMV_TIMEOUT >= 阈值）→ 自动重连继续出图\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_solid_rgb(20, 30, 40);
  mock_imv::set_disconnect_after(15);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 60; ++i) camera.read(img, ts);

  const auto & st = mock_imv::stats();
  CHECK(st.frames_out >= 60);
  CHECK(st.timeouts >= 8);  // > kMaxConsecutiveTimeouts(8) 之前的 8 次超时累计
  CHECK(st.start_grabbing >= 2);
  CHECK(st.open >= 2);
  CHECK(st.close >= 1);
  CHECK(st.destroy >= 1);
  CHECK(close_color(img.at<cv::Vec3b>(512, 640), 40, 30, 20));
  std::printf(
    "  frames_out=%d timeouts=%d open=%d start_grabbing=%d\n", st.frames_out.load(),
    st.timeouts.load(), st.open.load(), st.start_grabbing.load());
}

void test_fast_paths_rgb_bgra()
{
  std::printf("[test] 8bit 快路径：RGB8 / BGRA8 → BGR，不走 IMV_PixelConvert\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_solid_rgb(200, 100, 50);  // 期望 BGR=(50,100,200)
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  for (int fmt : {gvspPixelRGB8, gvspPixelBGRA8}) {
    mock_imv::set_pixel_format(fmt);
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    for (int i = 0; i < 3; ++i) {
      camera.read(img, ts);
      CHECK(img.type() == CV_8UC3);
      CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
    }
  }
  CHECK(mock_imv::stats().pixel_convert == 0);
}

void test_padding_fast_path()
{
  std::printf("[test] 带 padding（paddingX/Y != 0）的 8bit 快路径按 stride 正确取图\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_padding(16, 4);  // padding 字节填 0xAA，stride 算错会读错像素
  mock_imv::set_solid_rgb(200, 100, 50);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  const int formats[] = {gvspPixelBayRG8, gvspPixelRGB8, gvspPixelBGRA8, gvspPixelBGR8};
  for (int fmt : formats) {
    mock_imv::set_pixel_format(fmt);
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    CHECK(img.cols == 1280 && img.rows == 1024);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
    CHECK(close_color(img.at<cv::Vec3b>(0, 0), 50, 100, 200, 12));
    CHECK(close_color(img.at<cv::Vec3b>(1023, 1279), 50, 100, 200, 12));
  }
  CHECK(mock_imv::stats().pixel_convert == 0);
}

void test_sdk_fallback_mono10()
{
  std::printf("[test] Mono10（非快路径）走 IMV_PixelConvert 回退\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelMono10);
  mock_imv::set_solid_rgb(200, 100, 50);  // gray=116 -> 10bit 464 -> 8bit 116
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    for (int i = 0; i < 5; ++i) {
      camera.read(img, ts);
      CHECK(img.type() == CV_8UC3);
      const auto p = img.at<cv::Vec3b>(512, 640);
      CHECK(std::abs(static_cast<int>(p[0]) - 116) <= 1);
      CHECK(p[0] == p[1] && p[1] == p[2]);
    }
  }
  CHECK(mock_imv::stats().pixel_convert >= 5);
  std::printf("  pixel_convert=%d\n", mock_imv::stats().pixel_convert.load());
}

void test_fast_paths()
{
  std::printf("[test] 8bit 快路径：4 种 Bayer / Mono8 / BGR8 颜色正确\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_solid_rgb(200, 100, 50);  // 期望 BGR=(50,100,200)
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  const int bayer_formats[] = {gvspPixelBayRG8, gvspPixelBayGR8, gvspPixelBayGB8, gvspPixelBayBG8};
  for (int fmt : bayer_formats) {
    mock_imv::set_pixel_format(fmt);
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  }

  // Mono8: 灰度取 (200+100+50)/3 = 116，三通道相等
  mock_imv::set_pixel_format(gvspPixelMono8);
  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    const auto p = img.at<cv::Vec3b>(512, 640);
    CHECK(std::abs(static_cast<int>(p[0]) - 116) <= 2);
    CHECK(p[0] == p[1] && p[1] == p[2]);
  }

  // 已是 BGR8：直接拷贝
  mock_imv::set_pixel_format(gvspPixelBGR8);
  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  }
  CHECK(mock_imv::stats().pixel_convert == 0);
}

void test_convert_failure_reconnect()
{
  std::printf("[test] IMV_PixelConvert 连续失败 → 重连，恢复后继续出图\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelMono10);  // 非快路径格式，走 SDK 转码
  mock_imv::set_solid_rgb(200, 100, 50);
  mock_imv::set_pixel_convert_fail(true);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  // 10 帧连续转码失败 → 断开 → 第二次打开
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (mock_imv::stats().open < 2 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  CHECK(mock_imv::stats().open >= 2);
  mock_imv::set_pixel_convert_fail(false);

  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 5; ++i) camera.read(img, ts);
  const auto p = img.at<cv::Vec3b>(512, 640);
  CHECK(std::abs(static_cast<int>(p[0]) - 116) <= 1);
  CHECK(mock_imv::stats().pixel_convert >= 10);
  std::printf(
    "  open=%d pixel_convert=%d\n", mock_imv::stats().open.load(),
    mock_imv::stats().pixel_convert.load());
}

void test_clamp()
{
  std::printf("[test] 曝光/帧率超范围自动限幅\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_exposure_range(10.0, 4000.0);
  // 10ms = 10000us > max 4000 => 应限幅为 4000；frame_rate 200 > 92 => 限幅为 92
  const auto cfg = write_config(
    "camera_name: \"irayple\"\nexposure_ms: 10\ngain: 1.0\nframe_rate: 200.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  camera.read(img, ts);

  const auto & st = mock_imv::stats();
  CHECK(std::abs(st.set_exposure_us - 4000.0) < 1e-6);
  CHECK(std::abs(st.set_frame_rate - 92.0) < 1e-6);
  CHECK(st.set_frame_rate_enable_count == 1);
  CHECK(st.set_frame_rate_enable_value == 1);
  std::printf(
    "  exposure_us=%.1f frame_rate=%.1f\n", st.set_exposure_us.load(), st.set_frame_rate.load());
}

void test_clamp_low_and_gain()
{
  std::printf("[test] 曝光下界 / 增益下界自动限幅\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_exposure_range(10.0, 4000.0);
  const auto cfg = write_config(
    "camera_name: \"irayple\"\nexposure_ms: 0.001\ngain: -5.0\n");  // 1us<10us, -5dB<0dB

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  camera.read(img, ts);

  const auto & st = mock_imv::stats();
  CHECK(std::abs(st.set_exposure_us - 10.0) < 1e-6);
  CHECK(std::abs(st.set_gain_db - 0.0) < 1e-6);
  std::printf(
    "  exposure_us=%.1f gain_db=%.1f\n", st.set_exposure_us.load(), st.set_gain_db.load());
}

void test_serial_select()
{
  std::printf("[test] 按 serial / cameraKey / cameraName 选机，找不到时不打开\n");
  const auto cfg_for = [](const std::string & sel) {
    return write_config(
      "camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\nserial: \"" + sel + "\"\n");
  };

  const std::string selections[] = {"MOCK0002", "Huaray:MOCK0002", "CAM0002"};
  for (const auto & sel : selections) {
    mock_imv::reset();
    mock_imv::set_device_count(2);  // index0=MOCK0001, index1=MOCK0002
    mock_imv::set_pixel_format(gvspPixelBayRG8);
    io::Camera camera(cfg_for(sel));
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    CHECK(mock_imv::stats().device_index == 1);
    CHECK(mock_imv::stats().open >= 1);
  }

  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  {
    io::Camera camera(cfg_for("NOT_EXIST"));
    std::this_thread::sleep_for(250ms);
    CHECK(mock_imv::stats().open == 0);
    CHECK(mock_imv::stats().enum_devices >= 1);
  }
}

void test_open_failure_recovery()
{
  std::printf("[test] IMV_Open 失败一次（IMV_INVALID_IP）→ 销毁句柄并重试成功\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_open_failures(1);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 5; ++i) camera.read(img, ts);

  const auto & st = mock_imv::stats();
  CHECK(st.open_fail == 1);
  CHECK(st.create_handle >= 2);
  CHECK(st.open >= 1);
  CHECK(st.destroy >= 1);  // 打开失败后 cleanup() 把句柄销毁了
  CHECK(st.start_grabbing >= 1);
  std::printf(
    "  open_fail=%d create_handle=%d open=%d destroy=%d\n", st.open_fail.load(),
    st.create_handle.load(), st.open.load(), st.destroy.load());
}

void test_enum_failure_recovery()
{
  std::printf("[test] IMV_EnumDevices 失败一次 → 退避重试成功\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_enum_failures(1);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  camera.read(img, ts);
  CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  CHECK(mock_imv::stats().enum_devices >= 2);
  CHECK(mock_imv::stats().open >= 1);
}

void test_start_grabbing_failure_recovery()
{
  std::printf("[test] IMV_StartGrabbing 失败一次 → cleanup 释放句柄后重试成功\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_start_grabbing_failures(1);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  }
  const auto & st = mock_imv::stats();
  CHECK(st.start_grabbing >= 2);  // 第一次失败 + 第二次成功
  CHECK(st.stop_grabbing == 1);   // 仅对成功的那次 StartGrabbing 调 StopGrabbing
  CHECK(st.open >= 2);
  CHECK(st.close >= 1);
  CHECK(st.destroy >= 1);
}

void test_fatal_get_frame_recovery()
{
  std::printf("[test] IMV_GetFrame 返回致命错误 → 立即断链重连（不计超时窗口）\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_get_frame_fatal_error(IMV_NOT_CONNECTED, 1);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 5; ++i) camera.read(img, ts);
  const auto & st = mock_imv::stats();
  CHECK(st.open >= 2);
  CHECK(st.start_grabbing >= 2);
  CHECK(st.timeouts == 0);
  CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
}

void test_release_failure_recovery()
{
  std::printf("[test] IMV_ReleaseFrame 失败 → 断链重连并恢复出图\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_release_failures(1);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    for (int i = 0; i < 8; ++i) camera.read(img, ts);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  }
  const auto & st = mock_imv::stats();
  CHECK(st.open >= 2);
  CHECK(st.frames_out - st.released == 1);  // 仅失败的那一帧没计入 released
}

void test_transient_timeouts_no_reconnect()
{
  std::printf("[test] 短暂超时（< 阈值）不重连，流继续\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_disconnect_after(5, 4);  // 4 < kMaxConsecutiveTimeouts(8)
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 20; ++i) camera.read(img, ts);
  const auto & st = mock_imv::stats();
  CHECK(st.timeouts >= 4);
  CHECK(st.open == 1);
  CHECK(st.start_grabbing == 1);
  CHECK(st.frames_out >= 20);  // 超时不计入帧计数；20 次 read 至少需要 20 帧
  CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
}

void test_bad_frames()
{
  std::printf("[test] 少量异常帧（status!=0）被丢弃，不触发重连\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_bad_frames_after(5, 3);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 20; ++i) camera.read(img, ts);

  const auto & st = mock_imv::stats();
  CHECK(st.frames_out >= 23);  // 20 帧正常 + 3 帧被丢
  CHECK(st.open == 1);         // 未重连（3 < kMaxConsecutiveBadFrames=10）
  CHECK(st.frames_out - st.released <= 1);  // 采集线程可能有一帧在飞
  std::printf("  frames_out=%d open=%d\n", st.frames_out.load(), st.open.load());
}

void test_bad_frames_reconnect()
{
  std::printf("[test] 连续 10 帧异常（status!=0）→ 断开重连后恢复\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_bad_frames_after(2, 10);  // 2 帧正常 + 10 帧异常 -> 重连
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 8; ++i) {
    camera.read(img, ts);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  }
  const auto & st = mock_imv::stats();
  CHECK(st.open >= 2);
  CHECK(st.frames_out >= 12);
  CHECK(st.released >= st.frames_out - 1);
}

void test_corrupt_frames_reconnect()
{
  std::printf("[test] 截断帧（frameInfo.size 不足）被丢弃，连续 10 帧后重连\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_corrupt_frame_sizes(10);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  for (int i = 0; i < 5; ++i) {
    camera.read(img, ts);
    CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
  }
  const auto & st = mock_imv::stats();
  CHECK(st.open >= 2);
  CHECK(st.pixel_convert == 0);  // 截断帧在快路径长度校验就被拒，不交 SDK
  CHECK(st.frames_out >= 15);
}

void test_frame_rate_disabled()
{
  std::printf("[test] 未配置 frame_rate：不改动相机帧率节点\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\n");  // 无 gain/frame_rate

  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
  }
  const auto & st = mock_imv::stats();
  CHECK(st.set_frame_rate_enable_count == 0);
  CHECK(std::abs(st.set_frame_rate - (-1.0)) < 1e-9);  // 从未设置
  CHECK(std::abs(st.set_gain_db - 0.0) < 1e-9);        // 默认 gain=0 仍显式下发
  CHECK(std::abs(st.set_exposure_us - 2500.0) < 1e-6);
}

void test_missing_optional_features()
{
  std::printf("[test] 固件缺少可选属性（BalanceWhiteAuto/TriggerSelector/Gain）时跳过并继续取流\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  mock_imv::set_feature_available("BalanceWhiteAuto", false);
  mock_imv::set_feature_available("TriggerSelector", false);
  mock_imv::set_feature_available("Gain", false);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    for (int i = 0; i < 3; ++i) {
      camera.read(img, ts);
      CHECK(close_color(img.at<cv::Vec3b>(512, 640), 50, 100, 200));
    }
  }
  const auto & st = mock_imv::stats();
  CHECK(st.set_balance_white_auto.empty());
  CHECK(std::abs(st.set_gain_db - (-1.0)) < 1e-9);      // 从未下发
  CHECK(std::abs(st.set_exposure_us - 2500.0) < 1e-6);  // 其它属性照常
}

void test_repeated_create_destroy()
{
  std::printf("[test] 反复创建/销毁（5 轮）：资源计数闭合、无泄漏\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  for (int round = 0; round < 5; ++round) {
    io::Camera camera(cfg);
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    for (int i = 0; i < 3; ++i) camera.read(img, ts);
  }
  const auto & st = mock_imv::stats();
  CHECK(st.create_handle == 5);
  CHECK(st.destroy == 5);
  CHECK(st.open == 5);
  CHECK(st.close == 5);
  CHECK(st.start_grabbing == 5);
  CHECK(st.stop_grabbing == 5);
  CHECK(st.frames_out == st.released);
}

void test_throughput()
{
  std::printf("[test] 吞吐：BayerRG8 1280x1024 → BGR（OpenCV 快路径）\n");
  mock_imv::reset();
  mock_imv::set_device_count(1);
  mock_imv::set_pixel_format(gvspPixelBayRG8);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  io::Camera camera(cfg);
  cv::Mat img;
  std::chrono::steady_clock::time_point ts;
  camera.read(img, ts);  // 预热一帧
  const auto t0 = std::chrono::steady_clock::now();
  constexpr int frames = 200;
  for (int i = 0; i < frames; ++i) camera.read(img, ts);
  const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const double fps = frames / sec;
  CHECK(fps > 60.0);  // 本机实测远高于相机最高 92fps，转换不是瓶颈
  std::printf("  %.1f fps (%.2f ms/帧)\n", fps, 1000.0 / fps);
}

void test_no_device()
{
  std::printf("[test] 无相机：重试不崩、析构不被退避卡住\n");
  mock_imv::reset();
  mock_imv::set_device_count(0);
  const auto cfg = write_config("camera_name: \"irayple\"\nexposure_ms: 2.5\ngain: 1.0\n");

  const auto t0 = std::chrono::steady_clock::now();
  {
    io::Camera camera(cfg);
    std::this_thread::sleep_for(250ms);
  }
  const auto elapsed =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
      .count();
  CHECK(mock_imv::stats().open == 0);
  CHECK(elapsed < 1500);
  std::printf("  open=%d elapsed=%lldms\n", mock_imv::stats().open.load(), (long long)elapsed);
}

}  // namespace

int main()
{
  test_basic_bayer();
  test_drop_oldest();
  test_reconnect();
  test_fast_paths();
  test_fast_paths_rgb_bgra();
  test_padding_fast_path();
  test_sdk_fallback_mono10();
  test_convert_failure_reconnect();
  test_clamp();
  test_clamp_low_and_gain();
  test_serial_select();
  test_open_failure_recovery();
  test_enum_failure_recovery();
  test_start_grabbing_failure_recovery();
  test_fatal_get_frame_recovery();
  test_release_failure_recovery();
  test_transient_timeouts_no_reconnect();
  test_bad_frames();
  test_bad_frames_reconnect();
  test_corrupt_frames_reconnect();
  test_frame_rate_disabled();
  test_missing_optional_features();
  test_repeated_create_destroy();
  test_throughput();
  test_no_device();

  if (g_failures == 0) {
    std::printf("\nALL IRAYPPLE HAL TESTS PASSED\n");
    return 0;
  }
  std::printf("\n%d CHECK(S) FAILED\n", g_failures);
  return 1;
}
