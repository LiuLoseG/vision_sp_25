#include "irayple_mock_sdk.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <new>
#include <vector>

#include "IMVApi.h"

namespace mock_imv
{
namespace
{
constexpr uintptr_t kFakeHandle = 0x1001;
constexpr uintptr_t kFakeFrameHandle = 0x2002;

// 独立于 State 之外的故障开关：测试线程可在采集进行中安全切换
std::atomic<bool> g_pixel_convert_fail{false};

struct State
{
  Stats stats;
  int device_count = 1;
  std::string serial = "MOCK0001";
  std::string camera_name[2] = {"CAM0001", "CAM0002"};
  int pixel_format = gvspPixelBayRG8;
  int width = 1280;
  int height = 1024;
  int padding_x = 0;
  int padding_y = 0;
  int r = 200, g = 100, b = 50;
  bool marker = false;
  bool fault_fired = false;
  int disconnect_after = -1;
  int fault_burst = 10;  // > 客户端 kMaxConsecutiveTimeouts(8)，保证触发一次重连
  int open_fail_remaining = 0;
  int enum_fail_remaining = 0;
  int start_fail_remaining = 0;
  int release_fail_remaining = 0;
  int fatal_get_frame_remaining = 0;
  int fatal_get_frame_code = IMV_NOT_CONNECTED;
  int bad_after = -1;
  int bad_count = 0;
  int bad_emitted = 0;
  int corrupt_size_remaining = 0;
  double exposure_lo = 10.0, exposure_hi = 1000000.0;
  double exposure_us = 5000.0;
  double gain_db = 0.0;
  double frame_rate = 90.0;
  bool frame_rate_enabled = false;
  bool opened = false;
  bool grabbing = false;
  int frame_index = 0;      // 累计已发出帧数（不随重连清零）
  int fault_remaining = 0;  // 断链窗口剩余次数
  std::vector<unsigned char> frame;
  IMV_DeviceInfo dev_infos[2];
  std::vector<std::string> unavailable_features;
};

State & st()
{
  static State s;
  return s;
}

// 每个像素在帧缓冲区里占的字节数（含 10bit 放在 16bit 容器里的 Mono10）
int bytes_per_pixel(int fmt)
{
  switch (fmt) {
    case gvspPixelRGB8:
    case gvspPixelBGR8:
      return 3;
    case gvspPixelBGRA8:
      return 4;
    case gvspPixelMono10:
      return 2;
    default:
      return 1;
  }
}

size_t frame_stride(const State & s)
{
  return static_cast<size_t>(s.width) * bytes_per_pixel(s.pixel_format) +
         static_cast<size_t>(std::max(0, s.padding_x));
}

int channel_of(int fmt, int x, int y)
{
  // 返回 0=R 1=G 2=B
  struct Pat
  {
    char c00, c01, c10, c11;
  };
  const Pat * pat = nullptr;
  static const Pat rg{0, 1, 1, 2};   // RGGB
  static const Pat gr{1, 0, 2, 1};   // GRBG
  static const Pat gb{1, 2, 0, 1};   // GBRG
  static const Pat bg{2, 1, 1, 0};   // BGGR
  switch (fmt) {
    case gvspPixelBayRG8:
      pat = &rg;
      break;
    case gvspPixelBayGR8:
      pat = &gr;
      break;
    case gvspPixelBayGB8:
      pat = &gb;
      break;
    case gvspPixelBayBG8:
      pat = &bg;
      break;
    default:
      return 0;
  }
  if ((y & 1) == 0) return (x & 1) == 0 ? pat->c00 : pat->c01;
  return (x & 1) == 0 ? pat->c10 : pat->c11;
}

void rebuild_frame()
{
  State & s = st();
  const int bpp = bytes_per_pixel(s.pixel_format);
  const size_t stride = frame_stride(s);
  const size_t rows =
    static_cast<size_t>(s.height) + static_cast<size_t>(std::max(0, s.padding_y));
  // padding 字节填 0xAA：若客户端 stride 算错，会读到 0xAA 导致像素断言失败
  s.frame.assign(stride * rows, 0xAA);

  const unsigned char rgb[3] = {
    static_cast<unsigned char>(s.r), static_cast<unsigned char>(s.g),
    static_cast<unsigned char>(s.b)};
  const unsigned char gray = static_cast<unsigned char>((s.r + s.g + s.b) / 3);

  for (int y = 0; y < s.height; ++y) {
    unsigned char * row = &s.frame[static_cast<size_t>(y) * stride];
    for (int x = 0; x < s.width; ++x) {
      if (s.pixel_format == gvspPixelMono8) {
        row[x] = gray;
      } else if (
        s.pixel_format == gvspPixelBayRG8 || s.pixel_format == gvspPixelBayGR8 ||
        s.pixel_format == gvspPixelBayGB8 || s.pixel_format == gvspPixelBayBG8) {
        const int ch = channel_of(s.pixel_format, x, y);
        row[x] = rgb[ch];
      } else if (s.pixel_format == gvspPixelMono10) {
        const unsigned short v = static_cast<unsigned short>(gray) * 4;  // 缩放到 10bit 范围
        unsigned char * p = row + static_cast<size_t>(x) * 2;
        p[0] = static_cast<unsigned char>(v & 0xFF);
        p[1] = static_cast<unsigned char>((v >> 8) & 0xFF);
      } else if (s.pixel_format == gvspPixelRGB8) {
        unsigned char * p = row + static_cast<size_t>(x) * bpp;
        p[0] = rgb[0];
        p[1] = rgb[1];
        p[2] = rgb[2];
      } else if (s.pixel_format == gvspPixelBGR8) {
        unsigned char * p = row + static_cast<size_t>(x) * bpp;
        p[0] = rgb[2];
        p[1] = rgb[1];
        p[2] = rgb[0];
      } else {  // BGRA8
        unsigned char * p = row + static_cast<size_t>(x) * bpp;
        p[0] = rgb[2];
        p[1] = rgb[1];
        p[2] = rgb[0];
        p[3] = 255;
      }
    }
  }
}

void write_marker()
{
  State & s = st();
  if (!s.marker) return;
  const int bpp = bytes_per_pixel(s.pixel_format);
  const size_t stride = frame_stride(s);
  const unsigned char v = static_cast<unsigned char>(s.frame_index & 0xFF);
  for (int y = 8; y < 12; ++y) {
    for (int x = 8; x < 12; ++x) {
      unsigned char * p = &s.frame[static_cast<size_t>(y) * stride + static_cast<size_t>(x) * bpp];
      for (int c = 0; c < bpp; ++c) p[c] = v;
    }
  }
}

void fill_device_infos()
{
  State & s = st();
  for (int i = 0; i < 2; ++i) {
    auto & d = s.dev_infos[i];
    std::memset(&d, 0, sizeof(d));
    d.nCameraType = typeGigeCamera;
    d.nInterfaceType = interfaceTypeGige;
    std::strncpy(d.vendorName, "Huaray", sizeof(d.vendorName) - 1);
    std::strncpy(d.modelName, "A3138CG000", sizeof(d.modelName) - 1);
    std::strncpy(d.cameraName, s.camera_name[i].c_str(), sizeof(d.cameraName) - 1);
    const std::string sn = (i == 0) ? s.serial : "MOCK0002";
    std::strncpy(d.serialNumber, sn.c_str(), sizeof(d.serialNumber) - 1);
    const std::string key = "Huaray:" + sn;
    std::strncpy(d.cameraKey, key.c_str(), sizeof(d.cameraKey) - 1);
    const std::string ip = "192.168.1." + std::to_string(10 + i);
    std::strncpy(
      d.DeviceSpecificInfo.gigeDeviceInfo.ipAddress, ip.c_str(),
      sizeof(d.DeviceSpecificInfo.gigeDeviceInfo.ipAddress) - 1);
  }
}

bool known_feature(const char * name)
{
  static const char * names[] = {
    "ExposureTime", "Gain", "AcquisitionFrameRate", "AcquisitionFrameRateEnable",
    "ExposureAuto", "GainAuto", "BalanceWhiteAuto", "TriggerSelector", "TriggerMode",
    "AcquisitionMode"};
  for (const char * n : names) {
    if (std::strcmp(n, name) == 0) return true;
  }
  return false;
}

bool feature_available(const State & s, const char * name)
{
  if (!name || !known_feature(name)) return false;
  for (const auto & n : s.unavailable_features) {
    if (n == name) return false;
  }
  return true;
}

}  // namespace

Stats & stats() { return st().stats; }

void reset()
{
  // Stats 里有 atomic，State 不可赋值；原地析构 + 重建
  st().~State();
  new (&st()) State{};
  rebuild_frame();
  g_pixel_convert_fail.store(false);
}

void set_device_count(int count) { st().device_count = count; }
void set_serial(const std::string & serial) { st().serial = serial; }
void set_camera_name(int index, const std::string & name)
{
  if (index >= 0 && index < 2) st().camera_name[index] = name;
}

void set_pixel_format(int format)
{
  st().pixel_format = format;
  rebuild_frame();
}

void set_frame_size(int width, int height)
{
  st().width = width;
  st().height = height;
  rebuild_frame();
}

void set_padding(int padding_x, int padding_y)
{
  st().padding_x = std::max(0, padding_x);
  st().padding_y = std::max(0, padding_y);
  rebuild_frame();
}

void set_solid_rgb(int r, int g, int b)
{
  st().r = r;
  st().g = g;
  st().b = b;
  rebuild_frame();
}

void set_frame_counter_marker(bool enable) { st().marker = enable; }
void set_disconnect_after(int frames, int burst)
{
  st().disconnect_after = frames;
  st().fault_burst = std::max(1, burst);
}
void set_open_failures(int n) { st().open_fail_remaining = n; }
void set_enum_failures(int n) { st().enum_fail_remaining = n; }
void set_start_grabbing_failures(int n) { st().start_fail_remaining = n; }
void set_get_frame_fatal_error(int code, int n)
{
  st().fatal_get_frame_code = code;
  st().fatal_get_frame_remaining = n;
}
void set_release_failures(int n) { st().release_fail_remaining = n; }

void set_bad_frames_after(int after, int count)
{
  st().bad_after = after;
  st().bad_count = count;
  st().bad_emitted = 0;
}

void set_corrupt_frame_sizes(int count) { st().corrupt_size_remaining = count; }

void set_pixel_convert_fail(bool enable) { g_pixel_convert_fail.store(enable); }

void set_exposure_range(double lo_us, double hi_us)
{
  st().exposure_lo = lo_us;
  st().exposure_hi = hi_us;
}

void set_feature_available(const std::string & name, bool available)
{
  auto & v = st().unavailable_features;
  v.erase(std::remove(v.begin(), v.end(), name), v.end());
  if (!available) v.push_back(name);
}

}  // namespace mock_imv

// ---------------------------------------------------------------------------
// IMV_* C API 桩实现（签名必须与 IMVApi.h / IMVDefines.h 一致）
// ---------------------------------------------------------------------------
extern "C" {

int IMV_EnumDevices(IMV_DeviceList * pDeviceList, unsigned int interfaceType)
{
  (void)interfaceType;
  auto & s = mock_imv::st();
  if (!pDeviceList) return IMV_INVALID_PARAM;
  s.stats.enum_devices++;
  if (s.enum_fail_remaining > 0) {
    --s.enum_fail_remaining;
    pDeviceList->nDevNum = 0;
    pDeviceList->pDevInfo = nullptr;
    return IMV_ERROR;
  }
  if (s.device_count <= 0) {
    pDeviceList->nDevNum = 0;
    pDeviceList->pDevInfo = nullptr;
    return IMV_OK;
  }
  mock_imv::fill_device_infos();
  pDeviceList->nDevNum = static_cast<unsigned int>(std::min(s.device_count, 2));
  pDeviceList->pDevInfo = s.dev_infos;
  return IMV_OK;
}

int IMV_CreateHandle(IMV_HANDLE * handle, IMV_ECreateHandleMode mode, void * pIdentifier)
{
  auto & s = mock_imv::st();
  if (!handle || !pIdentifier) return IMV_INVALID_PARAM;
  if (mode != modeByIndex) return IMV_INVALID_PARAM;  // mock 只支持按索引打开
  const auto index = *static_cast<unsigned int *>(pIdentifier);
  if (index >= static_cast<unsigned int>(std::min(s.device_count, 2))) return IMV_INVALID_PARAM;
  s.stats.create_handle++;
  s.stats.device_index = static_cast<int>(index);
  *handle = reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle);
  return IMV_OK;
}

int IMV_DestroyHandle(IMV_HANDLE handle)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  s.stats.destroy++;
  s.opened = false;
  s.grabbing = false;
  return IMV_OK;
}

int IMV_Open(IMV_HANDLE handle)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (s.open_fail_remaining > 0) {
    --s.open_fail_remaining;
    s.stats.open_fail++;
    return IMV_INVALID_IP;
  }
  s.stats.open++;
  s.opened = true;
  return IMV_OK;
}

int IMV_Close(IMV_HANDLE handle)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  s.stats.close++;
  s.opened = false;
  return IMV_OK;
}

int IMV_StartGrabbing(IMV_HANDLE handle)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!s.opened) return IMV_NOT_CONNECTED;
  s.stats.start_grabbing++;
  if (s.start_fail_remaining > 0) {
    --s.start_fail_remaining;
    return IMV_OPEN_STREAMCHN_ERROR;
  }
  s.grabbing = true;
  if (s.frame.empty()) mock_imv::rebuild_frame();
  return IMV_OK;
}

int IMV_StopGrabbing(IMV_HANDLE handle)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  s.stats.stop_grabbing++;
  s.grabbing = false;
  return IMV_OK;
}

int IMV_GetFrame(IMV_HANDLE handle, IMV_Frame * pFrame, unsigned int timeoutMS)
{
  (void)timeoutMS;
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFrame) return IMV_INVALID_PARAM;
  s.stats.get_frame++;
  if (!s.grabbing) return IMV_NOT_GRABBING;

  // 故障注入：致命错误（模拟掉线），不经过超时窗口、应立即触发重连
  if (s.fatal_get_frame_remaining > 0) {
    --s.fatal_get_frame_remaining;
    return s.fatal_get_frame_code;
  }

  // 故障注入：累计发出 disconnect_after 帧后进入一次断链窗口（连续返回 IMV_TIMEOUT）
  if (s.disconnect_after >= 0 && !s.fault_fired && s.frame_index >= s.disconnect_after) {
    s.fault_fired = true;
    s.fault_remaining = s.fault_burst;
  }
  if (s.fault_remaining > 0) {
    --s.fault_remaining;
    s.stats.timeouts++;
    return IMV_TIMEOUT;
  }

  if (s.frame.empty()) mock_imv::rebuild_frame();
  mock_imv::write_marker();

  int status = 0;
  if (s.bad_after >= 0 && s.bad_emitted < s.bad_count && s.frame_index >= s.bad_after) {
    status = 1;
    s.bad_emitted++;
  }

  unsigned int reported_size = static_cast<unsigned int>(s.frame.size());
  if (s.corrupt_size_remaining > 0) {
    --s.corrupt_size_remaining;
    reported_size = static_cast<unsigned int>(s.width);  // 明显小于一帧所需字节数
  }

  std::memset(pFrame, 0, sizeof(*pFrame));
  pFrame->frameHandle = reinterpret_cast<IMV_FRAME_HANDLE>(mock_imv::kFakeFrameHandle);
  pFrame->pData = s.frame.data();
  pFrame->frameInfo.blockId = static_cast<uint64_t>(s.frame_index);
  pFrame->frameInfo.status = static_cast<unsigned int>(status);
  pFrame->frameInfo.width = static_cast<unsigned int>(s.width);
  pFrame->frameInfo.height = static_cast<unsigned int>(s.height);
  pFrame->frameInfo.size = reported_size;
  pFrame->frameInfo.pixelFormat = static_cast<IMV_EPixelType>(s.pixel_format);
  pFrame->frameInfo.timeStamp = static_cast<uint64_t>(s.frame_index) * 10000ULL;
  pFrame->frameInfo.paddingX = static_cast<unsigned int>(std::max(0, s.padding_x));
  pFrame->frameInfo.paddingY = static_cast<unsigned int>(std::max(0, s.padding_y));

  s.frame_index++;
  s.stats.frames_out = s.frame_index;
  return IMV_OK;
}

int IMV_ReleaseFrame(IMV_HANDLE handle, IMV_Frame * pFrame)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFrame || pFrame->frameHandle != reinterpret_cast<IMV_FRAME_HANDLE>(mock_imv::kFakeFrameHandle))
    return IMV_INVALID_FRAME_HANDLE;
  if (s.release_fail_remaining > 0) {
    --s.release_fail_remaining;
    return IMV_ERROR;
  }
  s.stats.released++;
  return IMV_OK;
}

int IMV_PixelConvert(IMV_HANDLE handle, IMV_PixelConvertParam * param)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!param || !param->pSrcData || !param->pDstBuf) return IMV_INVALID_PARAM;
  s.stats.pixel_convert++;
  if (mock_imv::g_pixel_convert_fail.load()) return IMV_NOT_SUPPORT;
  if (param->eDstPixelFormat != gvspPixelBGR8) return IMV_NOT_SUPPORT;

  int src_bpp = 0;
  switch (param->ePixelFormat) {
    case gvspPixelBGR8:
    case gvspPixelRGB8:
      src_bpp = 3;
      break;
    case gvspPixelBGRA8:
      src_bpp = 4;
      break;
    case gvspPixelMono8:
      src_bpp = 1;
      break;
    case gvspPixelMono10:
      src_bpp = 2;
      break;
    default:
      return IMV_NOT_SUPPORT;
  }

  const size_t width = param->nWidth;
  const size_t height = param->nHeight;
  const size_t stride = width * static_cast<size_t>(src_bpp) + param->nPaddingX;
  if (width == 0 || height == 0 || param->nSrcDataLen < stride * height)
    return IMV_INVALID_PARAM;  // 源数据长度不足时拒绝，避免测试桩越界读

  const size_t pixels = width * height;
  if (param->nDstBufSize < pixels * 3) return IMV_INSUFFICIENT_MEMORY;

  for (size_t y = 0; y < height; ++y) {
    const unsigned char * row = param->pSrcData + y * stride;
    unsigned char * dst_row = param->pDstBuf + y * width * 3;
    for (size_t x = 0; x < width; ++x) {
      unsigned char r = 0, g = 0, b = 0;
      if (param->ePixelFormat == gvspPixelRGB8) {
        const unsigned char * p = row + x * 3;
        r = p[0];
        g = p[1];
        b = p[2];
      } else if (param->ePixelFormat == gvspPixelBGR8) {
        const unsigned char * p = row + x * 3;
        b = p[0];
        g = p[1];
        r = p[2];
      } else if (param->ePixelFormat == gvspPixelBGRA8) {
        const unsigned char * p = row + x * 4;
        b = p[0];
        g = p[1];
        r = p[2];
      } else if (param->ePixelFormat == gvspPixelMono8) {
        r = g = b = row[x];
      } else {  // Mono10：小端 16bit 容器，10bit -> 8bit 右移 2
        const unsigned char * p = row + x * 2;
        const unsigned int v =
          static_cast<unsigned int>(p[0]) | (static_cast<unsigned int>(p[1]) << 8);
        r = g = b = static_cast<unsigned char>(std::min<unsigned int>(255, v >> 2));
      }
      unsigned char * d = dst_row + x * 3;
      d[0] = b;
      d[1] = g;
      d[2] = r;
    }
  }
  param->nDstDataLen = static_cast<unsigned int>(pixels * 3);
  return IMV_OK;
}

bool IMV_FeatureIsAvailable(IMV_HANDLE handle, const char * pFeatureName)
{
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return false;
  return mock_imv::feature_available(mock_imv::st(), pFeatureName);
}

bool IMV_FeatureIsWriteable(IMV_HANDLE handle, const char * pFeatureName)
{
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return false;
  return mock_imv::feature_available(mock_imv::st(), pFeatureName);
}

int IMV_GetDoubleFeatureValue(IMV_HANDLE handle, const char * pFeatureName, double * pDoubleValue)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFeatureName || !pDoubleValue) return IMV_INVALID_PARAM;
  const std::string name(pFeatureName);
  if (name == "ExposureTime") {
    *pDoubleValue = s.exposure_us;
  } else if (name == "Gain") {
    *pDoubleValue = s.gain_db;
  } else if (name == "AcquisitionFrameRate") {
    *pDoubleValue = s.frame_rate;
  } else {
    return IMV_NOT_SUPPORT;
  }
  return IMV_OK;
}

int IMV_GetDoubleFeatureMin(IMV_HANDLE handle, const char * pFeatureName, double * pDoubleValue)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFeatureName || !pDoubleValue) return IMV_INVALID_PARAM;
  const std::string name(pFeatureName);
  if (name == "ExposureTime") {
    *pDoubleValue = s.exposure_lo;
  } else if (name == "Gain") {
    *pDoubleValue = 0.0;
  } else if (name == "AcquisitionFrameRate") {
    *pDoubleValue = 1.0;
  } else {
    return IMV_NOT_SUPPORT;
  }
  return IMV_OK;
}

int IMV_GetDoubleFeatureMax(IMV_HANDLE handle, const char * pFeatureName, double * pDoubleValue)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFeatureName || !pDoubleValue) return IMV_INVALID_PARAM;
  const std::string name(pFeatureName);
  if (name == "ExposureTime") {
    *pDoubleValue = s.exposure_hi;
  } else if (name == "Gain") {
    *pDoubleValue = 40.0;
  } else if (name == "AcquisitionFrameRate") {
    *pDoubleValue = 92.0;
  } else {
    return IMV_NOT_SUPPORT;
  }
  return IMV_OK;
}

int IMV_SetDoubleFeatureValue(IMV_HANDLE handle, const char * pFeatureName, double doubleValue)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFeatureName) return IMV_INVALID_PARAM;
  const std::string name(pFeatureName);
  if (name == "ExposureTime") {
    if (doubleValue < s.exposure_lo || doubleValue > s.exposure_hi) return IMV_INVALID_RANGE;
    s.exposure_us = doubleValue;
    s.stats.set_exposure_us = doubleValue;
  } else if (name == "Gain") {
    if (doubleValue < 0.0 || doubleValue > 40.0) return IMV_INVALID_RANGE;
    s.gain_db = doubleValue;
    s.stats.set_gain_db = doubleValue;
  } else if (name == "AcquisitionFrameRate") {
    if (!s.frame_rate_enabled) return IMV_NOT_AVAILABLE;
    if (doubleValue < 1.0 || doubleValue > 92.0) return IMV_INVALID_RANGE;
    s.frame_rate = doubleValue;
    s.stats.set_frame_rate = doubleValue;
  } else {
    return IMV_NOT_SUPPORT;
  }
  return IMV_OK;
}

int IMV_SetBoolFeatureValue(IMV_HANDLE handle, const char * pFeatureName, bool boolValue)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFeatureName) return IMV_INVALID_PARAM;
  const std::string name(pFeatureName);
  if (name == "AcquisitionFrameRateEnable") {
    s.stats.set_frame_rate_enable_count++;
    s.stats.set_frame_rate_enable_value = boolValue ? 1 : 0;
    s.frame_rate_enabled = boolValue;
    return IMV_OK;
  }
  return IMV_NOT_SUPPORT;
}

int IMV_SetEnumFeatureSymbol(IMV_HANDLE handle, const char * pFeatureName, const char * pEnumSymbol)
{
  auto & s = mock_imv::st();
  if (handle != reinterpret_cast<IMV_HANDLE>(mock_imv::kFakeHandle)) return IMV_INVALID_HANDLE;
  if (!pFeatureName || !pEnumSymbol) return IMV_INVALID_PARAM;
  if (!mock_imv::known_feature(pFeatureName)) return IMV_NOT_SUPPORT;
  const std::string name(pFeatureName);
  if (name == "TriggerMode") s.stats.set_trigger_mode = pEnumSymbol;
  if (name == "ExposureAuto") s.stats.set_exposure_auto = pEnumSymbol;
  if (name == "AcquisitionMode") s.stats.set_acquisition_mode = pEnumSymbol;
  if (name == "BalanceWhiteAuto") s.stats.set_balance_white_auto = pEnumSymbol;
  return IMV_OK;
}

}  // extern "C"
