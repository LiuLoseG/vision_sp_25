#ifndef TESTS__IRAYPLE_MOCK_SDK_HPP
#define TESTS__IRAYPLE_MOCK_SDK_HPP

#include <atomic>
#include <string>

// iRAYPLE MVSDK（IMV_*）的内存桩，用于在没有真实相机/驱动的情况下迭代测试 io::Irayple。
// 通过 LD 静态链接进测试可执行文件，符号覆盖真实 libIRAYPLE_MVSDK.so 中的定义。
namespace mock_imv
{
// 计数器均为 atomic：采集/守护线程会并发更新，测试主线程会轮询读取（便于跑 TSan）
struct Stats
{
  std::atomic<int> enum_devices{0};
  std::atomic<int> create_handle{0};
  std::atomic<int> open{0};
  std::atomic<int> open_fail{0};
  std::atomic<int> close{0};
  std::atomic<int> destroy{0};
  std::atomic<int> start_grabbing{0};
  std::atomic<int> stop_grabbing{0};
  std::atomic<int> get_frame{0};
  std::atomic<int> timeouts{0};
  std::atomic<int> pixel_convert{0};
  std::atomic<int> frames_out{0};
  std::atomic<int> released{0};
  std::atomic<int> device_index{-1};
  std::atomic<double> set_exposure_us{-1.0};
  std::atomic<double> set_gain_db{-1.0};
  std::atomic<double> set_frame_rate{-1.0};
  std::atomic<int> set_frame_rate_enable_count{0};
  std::atomic<int> set_frame_rate_enable_value{-1};
  std::string set_trigger_mode;
  std::string set_exposure_auto;
  std::string set_acquisition_mode;
  std::string set_balance_white_auto;
};

Stats & stats();
void reset();

// 设备枚举
void set_device_count(int count);
void set_serial(const std::string & serial);
void set_camera_name(int index, const std::string & name);  // 模拟 GenICam UserDefinedName

// 帧内容
void set_pixel_format(int format);        // IMV_EPixelType 数值
void set_frame_size(int width, int height);
void set_padding(int padding_x, int padding_y);
void set_solid_rgb(int r, int g, int b);  // 纯色图样（按当前像素格式排布 Bayer）
void set_frame_counter_marker(bool enable);  // 在 (8,8) 起 4x4 区块写入帧计数（uint8 回绕）

// 故障注入
// 累计发出 frames 帧后进入断链窗口（连续返回 burst 次 IMV_TIMEOUT，随后恢复），-1 关闭
void set_disconnect_after(int frames, int burst = 10);
// 前 n 次 IMV_Open 返回 IMV_INVALID_IP（模拟不在同一网段/被占用）
void set_open_failures(int n);
// 前 n 次 IMV_EnumDevices 返回 IMV_ERROR
void set_enum_failures(int n);
// 前 n 次 IMV_StartGrabbing 返回 IMV_OPEN_STREAMCHN_ERROR
void set_start_grabbing_failures(int n);
// 前 n 次 IMV_GetFrame 返回指定致命错误码（不等到超时，应立即重连）
void set_get_frame_fatal_error(int code, int n);
// 前 n 次 IMV_ReleaseFrame 返回 IMV_ERROR
void set_release_failures(int n);
// 累计发出 after 帧后，接下来的 count 帧 frameInfo.status = 1（异常帧）
void set_bad_frames_after(int after, int count);
// 接下来 count 帧的 frameInfo.size 被截断成非法值（模拟残帧；数据长度检查应拦下）
void set_corrupt_frame_sizes(int count);
// IMV_PixelConvert 一律返回 IMV_NOT_SUPPORT（线程安全，可在采集期间切换）
void set_pixel_convert_fail(bool enable);
void set_exposure_range(double lo_us, double hi_us);
// 某 GenICam 属性不可用（IMV_FeatureIsAvailable 返回 false），模拟固件缺少可选节点
void set_feature_available(const std::string & name, bool available);
}  // namespace mock_imv

#endif  // TESTS__IRAYPLE_MOCK_SDK_HPP
