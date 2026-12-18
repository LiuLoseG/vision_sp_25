# io/irayple — iRAYPLE（大华华睿）相机硬件抽象层

面向 **iRAYPLE A3138CG000**（A 系列标准小面阵，彩色 GigE）：

| 参数 | 值 |
|---|---|
| 传感器 | SmartSens SC130GS，1/2.7″ CMOS，全局快门，彩色（Bayer） |
| 分辨率 / 帧率 | 1280 × 1024（1.3 MP），最高约 92 fps |
| 像元 / 位深 | 4.0 µm × 4.0 µm，10 bit |
| 接口 | GigE Vision 2.0 / GenICam（1 Gbps，PoE 或 DC 9~24 V） |
| 镜头 | C-mount |

模块与 `io/hikrobot`、`io/mindvision` 同构：实现 `io::CameraBase`，对外只暴露
`read(cv::Mat &, time_point &)`，由 `io::Camera` 根据 yaml 里的 `camera_name: "irayple"` 创建。

## 目录

```
io/irayple/
├── irayple.hpp / irayple.cpp   # HAL 实现（Irayple : CameraBase）
├── include/                    # 厂商 SDK 头文件（IMVApi.h、IMVDefines.h）
└── lib/amd64/                  # 厂商 SDK 运行库（最小依赖集，见下）
```

## SDK 来源（换 SDK 时按此更新）

- 官方下载：iRAYPLE 官网 → 服务支持 → 下载中心 → 机器视觉 → 软件 →
  *机器视觉工业相机客户端 MVviewer Ver2.7.0.1（Linux x86）Build20261029*
  （`https://www.irayple.com/api/cn/download/downloadList?nav_id=30&page=1&keywords=Linux`）
- 从 MVviewer 的 `X86_SDK/lib/m64x86` 取下列文件（扁平放进 `lib/amd64/`）：
  - `libMVSDK.so.2.7.0.1.422704`（**保留版本号文件名**，并建别名
    `libIRAYPLE_MVSDK.so -> libMVSDK.so.2.7.0.1.422704`，原因见“链接要点”）
  - `GenICam/bin/Linux64_x64/` 下 7 个：`libGenApi_*`、`libGCBase_*`、`libLog_*`、
    `liblog4cpp_*`、`libNodeMapData_*`、`libXmlParser_*`、`libMathParser_*`
  - `libImageSave.so`、`libImageConvert.so`、`libiImageProcessing64.so`、`libTinyXml.so`、
    `libcompress_decode.so`、`liblog4cpp.so`
  - 符号链接：`libcompress_decode.so.1 -> libcompress_decode.so`、
    `liblog4cpp.so.5 -> liblog4cpp.so`
- 不随仓库携带：`libusb-1.0.so.0`（用系统的，仓库已依赖 `usb-1.0`）、GUI/Qt 相关库
  （`libMVSDKGuiQt.so`、`libVideoRender.so`、`libquazip.so`、`libspc.so`、`libAuth.so`、Qt 等，取流用不到）。
- 只 vendor 了 x86_64；ARM64 需要把 MVviewer ARM 包（`Jetson_TX1/` 下同名文件 +
  对应 `GenICam/bin` 的 `gcc485` 版 GenICam 库）放到 `io/irayple/lib/arm64/`。

## 配置（yaml）

```yaml
camera_name: "irayple"
exposure_ms: 2.5      # 曝光时间（毫秒，内部 ×1000 变成 SDK 的微秒）
gain: 16.9            # 可选，模拟增益（dB），默认 0
serial: ""            # 可选，按序列号 / 用户自定义名 / "厂商:序列号" 选机；空 = 第一台
frame_rate: 85.0      # 可选，限制帧率 (Hz)；<=0 = 不改相机当前帧率
```

`ExposureAuto`/`GainAuto` 会被强制关掉（`Off`），`BalanceWhiteAuto` 设为 `Continuous`，
`TriggerMode` 设为 `Off`（连续采集），与 `hikrobot` 模块的行为一致。

## 设计要点（参考 hikrobot 并做的优化）

1. **资源收口**：SDK 资源（`IMV_HANDLE` / `opened_` / `grabbing_`）全部由 `cleanup()` 统一释放；
   `open_device()` 任何一步失败都不会泄漏句柄（hikrobot 早期失败分支会漏 handle）。
2. **不因偶发超时断链**：`IMV_GetFrame` 超时（`IMV_TIMEOUT` / `IMV_RESTORE_STREAM` /
   `IMV_RECONNECT_DEVICE`）只累计计数，连续 1.6s（8×200ms）无帧才判定断流重连；
   hikrobot 是一次 `MV_CC_GetImageBuffer` 失败就直接结束采集线程、整条链路重来。
3. **丢旧保新队列**：`ThreadSafeQueue<CameraData, true>`，队列满时丢旧帧，消费慢时
   `read()` 拿到的是最新帧而不是被旧帧堵住。
4. **符号名设置参数**：用 `IMV_SetEnumFeatureSymbol`（SFNC 符号）而不是厂商枚举数值
   （`AcquisitionMode`/`ExposureAuto`/`GainAuto`/`BalanceWhiteAuto`/`TriggerSelector`/
   `TriggerMode`）；写之前检查 `IMV_FeatureIsAvailable/Writeable`，double 参数按
   `GetDoubleFeatureMin/Max` 自动限幅并告警，非有限数值跳过。
5. **GigE 重连退避与抖动保护**：不做 libusb reset；失败重试间隔 200ms → 400 → 800 → 1600 → 2000ms 封顶。
   取流启动后 1s 内就断流（flapping）也计入失败并退避，避免“能打开但秒断”时高频重连。
   同一类错误只 warn 第一次（后续降为 debug），无相机长期运行时不会刷日志。
6. **像素转换（快路径 + 回退）**：
   - 8bit 常见格式（BGR8 / RGB8 / BGRA8 / Mono8 / 四种 Bayer8），包括带 `paddingX` 的帧：
     直接走 OpenCV（SIMD 多线程），按 `stride = width × bpp + paddingX` 构造 `cv::Mat`；
     **不再走 SDK 的 `IMV_PixelConvert`**；
   - 其余格式（10/12/16bit Bayer、packed、planar 等）：回退 `IMV_PixelConvert`（`demosaicBilinear`，
     输出 `gvspPixelBGR8`），并且直接写进 `cv::Mat` 缓冲区，省掉一次整帧 clone（3.9MB/帧）；
   - 帧长度校验防越界：无 padding 的快路径帧长度不足直接判坏帧；带 padding 时 size 语义不明确则交给 SDK；
   - ⚠️ GigE Vision 的 Bayer 命名（按 2×2 左上角）与 OpenCV 常量名是**反的**，已实测验证：
     `BayerRG8(RGGB)→COLOR_BayerBG2BGR`、`BayerGR8(GRBG)→COLOR_BayerGB2BGR`、
     `BayerGB8(GBRG)→COLOR_BayerGR2BGR`、`BayerBG8(BGGR)→COLOR_BayerRG2BGR`。
     映射写错会把红/蓝通道互换，直接导致灯条颜色筛选失效（`lightbar_color_mask`）。
7. **异常帧处理**：`frameInfo.status != 0`、帧长度/分辨率非法、`cv::Exception` 转码异常、
   `IMV_PixelConvert` 失败的帧丢弃；连续 10 帧异常才断开重连。重连时 `queue_.clear()` 丢掉断链前残留的旧帧。
8. **线程与稳定性**：daemon/采集线程用 `pthread_setname_np` 命名（`irayple-daemon` /
   `irayple-capture`，方便 top/htop 排查）；采集线程创建失败也有异常保护（不会卡死重连）；
   等待用 wake 代数计数（`wake_gen_`），避免析构/退避/提前唤醒时的丢唤醒；
   枚举结果空指针、SDK 定长字符串未以 `\0` 结尾等边界情况也有防护；常见错误码带中文提示
   （如 `IMV_INVALID_IP`/`IMV_OPEN_STREAMCHN_ERROR`/`IMV_DRIVER_NOT_INSTALLED`）。
9. **封装**：`irayple.hpp` 里不包含厂商头文件（`IMV_HANDLE` 就是 `void*`），
   厂商头文件/include 路径只在实现和 `io` 的 PUBLIC include 中。
10. **选机与容错**：`serial` 同时匹配设备序列号 / 用户自定义名 / `厂商:序列号`（cameraKey）；
    `IMV_EnumDevices`/`IMV_Open`/`IMV_StartGrabbing` 首次失败都会走统一 `cleanup()` 后重试。

## 测试（无相机也能跑）

`./build/irayple_test`（源码 `tests/irayple_test.cpp` + `tests/irayple_mock_sdk.cpp`）：
链接时用内存桩 `tests/irayple_mock_sdk.cpp` 顶替 `IMV_*` 符号（不链真实 imv 实现），
覆盖：

| 用例 | 验证点 |
|---|---|
| 基本取流 | 1280×1024 BayerRG8 → BGR 颜色正确（验证 Bayer 映射）、曝光/增益/帧率下发、`ReleaseFrame` 无泄漏、资源计数闭合 |
| 丢旧保新 | 不消费时推进 60+ 帧，读到的是最新帧（帧内容里写帧计数） |
| 断链重连 | 连续 `IMV_TIMEOUT` ≥ 阈值 → 自动清理/重开/重新取流，60 帧连续 |
| 8bit 快路径（Bayer/Mono8/BGR8） | 4 种 Bayer / Mono8 / BGR8 颜色全部正确，`pixel_convert=0` |
| 8bit 快路径（RGB8/BGRA8） | RGB8 / BGRA8 → BGR 正确，`pixel_convert=0` |
| padding 快路径 | paddingX=16 / paddingY=4（padding 填 0xAA），4 种格式中心与边角像素都正确，`pixel_convert=0` |
| SDK 回退（Mono10） | 10bit 非快路径走 `IMV_PixelConvert`，灰度/通道正确 |
| 转码失败重连 | `IMV_PixelConvert` 连续 10 次失败 → 重连；恢复后继续出图 |
| 参数超上限限幅 | `exposure_ms: 10`（>max 4ms）/`frame_rate: 200`（>92fps）被限幅并下发 |
| 参数下界限幅 | `exposure_ms: 0.001`（<10µs）/`gain: -5`（<0dB）被限幅 |
| 按 serial/cameraKey/cameraName 选机 | 2 台设备时三种标识都能选中第 2 台；不存在的 serial 不打开 |
| 枚举失败恢复 | 首次 `IMV_EnumDevices` 返回错误 → 退避重试成功 |
| Open 失败恢复 | 首次 `IMV_Open` 返回 `IMV_INVALID_IP` → 销毁句柄后重试成功 |
| StartGrabbing 失败恢复 | 首次 `IMV_StartGrabbing` 返回错误 → cleanup 关闭/销毁句柄后重试；不对失败的 Start 调 Stop |
| GetFrame 致命错误 | 返回 `IMV_NOT_CONNECTED` → 立即重连（`timeouts==0`） |
| ReleaseFrame 失败 | 断链重连并恢复出图；仅失败那帧未计入 released |
| 短暂超时不重连 | 连续 4 次超时（<8）不触发重连，流继续 |
| 少量异常帧 | `status=1` 的 3 帧被丢弃、不触发重连 |
| 连续异常帧重连 | `status=1` 连续 10 帧 → 重连后恢复 |
| 截断帧 | `frameInfo.size` 不足的 10 帧被丢弃且不走 SDK 转码 → 重连后恢复 |
| 未配置帧率 | `frame_rate` 未配置时不设置 `AcquisitionFrameRateEnable/AcquisitionFrameRate` |
| 可选属性缺失 | `BalanceWhiteAuto`/`TriggerSelector`/`Gain` 不可用时跳过，仍正常出图 |
| 反复创建销毁 | 5 轮 create/destroy，create==destroy、open==close、start==stop、frames==released |
| 吞吐 | BayerRG8 1280×1024 → BGR 快路径：本机数千 fps（≫ 相机 92fps） |
| 无相机 | 退避重试不崩，析构不被退避阻塞（耗时 ~250ms） |

```bash
# 构建并运行
cmake --build build --target irayple_test -j8 && ./build/irayple_test
# 或通过 ctest（CMakeLists 已 enable_testing + add_test）
ctest --test-dir build -R irayple --output-on-failure
```

已做的额外验证：本轮连续 10 次运行 10/10 通过（每轮约 3.1s）；ASan+UBSan 无报错；
ThreadSanitizer（需 `setarch $(uname -m) -R` 关 ASLR）下 HAL/mock 无 data race
（仅剩 3 条来自闭源 libMvCameraControl.so 的旧式 mutex 警告，与本模块无关）。

真实相机接入后建议先用 `./build/camera_test --config-path=configs/camera.yaml --display`
确认能出图、帧率与颜色正常，再跑 `standard`。

## 真实相机验证记录（2026-12-18，MV-A3138CG000）

- 相机：`MV-A3138CG000`，序列号 `DG00851DAK00052`，IP `192.168.31.88`
  （主机网卡配 `192.168.31.100/24` 同网段后打开成功）。
- 参数：`Gain` 实际范围 **[1, 32] dB**（配置 0 会被限幅到 1 并告警）；
  `ExposureTime` 2500/5000/20000µs、`AcquisitionFrameRate` 8/9/10fps 均正常下发并回读。
- 取流：首帧 `1280×1024 BayerRG8`（1310720 bytes，padding 0/0，status 0）；
  8fps 连续 80 帧约 10.8s，dt 0.1248~0.1252s（中位 0.1250s），无超时/异常帧/重连。
- 颜色映射：同一帧与厂商 `IMV_PixelConvert`（BGR8, `demosaicBilinear`）逐像素对比，
  `COLOR_BayerBG2BGR` 平均绝对差 **0.35**，反过来的 `COLOR_BayerRG2BGR` 为 17.90，
  确认 GigE Vision Bayer 命名与 OpenCV 常量相反的映射正确。
- 带宽：本次接入用的 USB 网卡是 **100Mb 链路**（`ethtool` 仅支持 10/100），
  配 9/10fps 时实际约 8.65fps（SDK 不报错，链路已饱和）；8fps 约 84Mbps 稳定。
  要跑到 92fps 需换千兆网卡/原生千兆网口。
- 异常恢复：进程被 SIGTERM 强杀后相机仍处于取流状态时，再次启动的第一次连接会
  无帧（SDK `IMV_StartGrabbing` 仍返回 OK），1.6s 超时后自动重连即恢复出图。
- 析构耗时约 0.11s（最坏不超过采集线程 `IMV_GetFrame` 的 200ms 超时）。
- 低照度噪点实测（同一暗场景，8fps，两帧时间差噪声等效 sigma）：
  `10ms/10dB` 均值≈50、sigma≈21（SNR≈2.5，彩色噪点明显）；
  `50ms/3dB` 均值≈58、sigma≈8（SNR≈7.5，画面干净）；
  `80ms/1dB` 均值≈39、sigma≈4（SNR≈10.5，更暗但最干净）。
  暗场景建议优先加长曝光（8fps 下最多约 120ms）并把 Gain 压到 1~3dB；同时改善照明/开大光圈最有效。
- 附：SDK 启动时 stderr 会打印一行 `Unload Universal Ethernet drivers.`，不影响取流。

## 链接要点（踩坑记录）

- **与 MindVision 库同名**：MindVision 的库是 `libMVSDK.so`（SONAME = `libMVSDK.so`），
  iRAYPLE 的库文件是 `libMVSDK.so.2.7.0.1.422704` 且**没有 SONAME**。
  CMake 会把完整路径改写成 `-lMVSDK`（会链到 MindVision 的同名库 → IMV_* 全部 undefined），
  所以这里建了别名 `libIRAYPLE_MVSDK.so -> libMVSDK.so.2.7.0.1.422704` 并链接它，
  `DT_NEEDED` 记录为 `libIRAYPLE_MVSDK.so`，两个库可以同时被同一个可执行文件加载。
  不要把它改名为 `libMVSDK.so`。
- **二级依赖需要 DT_RPATH**：`libMVSDK` 依赖的 GenICam 等库与它放在同一目录，
  但 glibc 的 `DT_RUNPATH` 只对直接依赖生效（`libMVSDK` 自己的 RPATH 是 `./`）。
  所以 `io/CMakeLists.txt` 给 `io` 加了接口链接选项 `-Wl,--disable-new-dtags`，
  让可执行文件生成可传递的 `DT_RPATH`（包含 `io/irayple/lib/amd64`）。
- 校验：`readelf -d build/camera_test | grep RPATH` 应能看到 `io/irayple/lib/amd64`，
  `ldd build/camera_test | grep -E 'not found'` 应为空。

## 运行注意

- GigE 相机需要与主机网卡 **同一网段**，否则 `IMV_Open` 返回
  `IMV_INVALID_IP (-107)`（日志会提示）。IP 可用官方 MVviewer 客户端修改。
- **带宽**：A3138CG000 满分辨率 1280×1024 × 8bit × 92fps ≈ 0.96 Gbps，已贴近千兆网线速率
  （含包头开销实际跑不满）；建议配 `frame_rate: 60~85`，或在 MVviewer/网卡开巨帧并把
  `GevSCPSPacketSize` 调到最大。
- 板载闪存/参数可通过 MVviewer 设置；本模块每次打开都会覆盖曝光/增益/帧率。
- Linux 下用官方 `MVviewer_...run` 安装一次可得到 GigE 内核驱动（Universal Pro）与
  `ldconfig` 配置（`/etc/ld.so.conf.d/MV_SDK.conf`），对取图稳定性更好；本仓库自带的
  运行库已足够跑通取图，无需把 SDK 装进系统也能编译运行。
- 目标机器没有相机时，`camera_test` 的守护线程会按退避周期重试（日志
  `未发现相机…` / `未找到 serial=…`），不会崩溃。
