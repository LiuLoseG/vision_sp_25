# 相机画面与装甲检测常用命令

> 工作目录：`/home/liu/vision_sp_25`  
> 同一时刻只能有一个程序占用相机；请用 `q` / `Ctrl+C` / `pkill -INT` 正常退出（会停止取流并关闭相机），不要 `kill -9`，否则相机可能短暂残留取流状态，下次启动需等约 1.6s 自动重连恢复。

## 1. 关闭相机画面

在画面窗口内按 `q` 退出（装甲检测窗口按 `q` 或 `Esc`），或在终端中执行：

```bash
# 关闭普通相机画面
pkill -INT -x camera_test

# 关闭装甲检测画面
pkill -INT -f 'build/camera_detect_test'
```

查看当前是否还有相机程序在运行：

```bash
pgrep -af 'build/camera_(test|detect_test)' || echo none
```

## 2. 开启普通相机画面（带实时 FPS）

```bash
cd /home/liu/vision_sp_25
./build/camera_test --config-path=configs/irayple.yaml --display
```

- 窗口标题：`img - 8.00 fps ...`，画面左上角显示绿色 `FPS: 8.00`
- 退出：点击画面按 `q`，或在终端按 `Ctrl+C`
- 配置：`configs/irayple.yaml`（50ms 曝光 / 3dB 增益 / 8fps，低噪声普通画面）

## 3. 开启装甲板识别检测画面

```bash
cd /home/liu/vision_sp_25

# 默认 YOLO 后端（与 standard 管线一致）
./build/camera_detect_test configs/irayple_armor.yaml

# 传统灯条 + 分类器后端
./build/camera_detect_test configs/irayple_armor.yaml -t=true
```

- 画面叠加：装甲旋转绿框 + `颜色 编号 大小 置信度`，左上角显示 `FPS / armors / detect ms / 后端`
- 按 `s` 保存带检测结果的截图到 `/tmp/armor_detect_*.png`
- 按 `q` 或 `Esc` 退出
- 配置：`configs/irayple_armor.yaml`（30ms 曝光 / 1dB 增益 / 8fps，降噪版本）
  - 红方：`enemy_color: "red"`；蓝方：改为 `"blue"`
  - 若只想出检测框、不要求编号分类：将 `relax_type_check` 改为 `true`

### 离线单图检测（不打开相机）

```bash
./build/camera_detect_test configs/irayple_armor.yaml \
  --image=/path/to/frame.png --output=/tmp/armor_detect_image.png
```

## 3.5 iRAYPLE 相机内外参标定与测试（MC02）

> 详细图文操作、参数调整、光圈/对焦旋钮影响、代码导读与二次修改：
> - `docs/1.irayple_intrinsics_calibration.html`（内参）
> - `docs/2.irayple_extrinsics_calibration.html`（外参）
> - `docs/3.irayple_runtime_validation.html`（标定后的实车验证与重投影检查）
> - `docs/4.irayple_auto_aim_runtime.html`（自瞄启动、MC02 通讯测试、数据抓取与监控）
> - `docs/5.irayple_aim_tuning.html`（检测/跟踪/MPC/offset 调参与 rm_aim_sim 仿真测试）
>
> 本节只给命令速查。

专用工具：
- `capture_irayple`：iRAYPLE 采图；连接 MC02 时同时保存 `i.txt`（四元数 wxyz，来自 `io::Gimbal`，与运行时同源）；`--no-gimbal=true` 只保存 jpg（仅内参标定可用）。
- `capture_handeye_irayple`：外参自动采集：固定标定板，程序通过 MC02 自动做 5×5 yaw/pitch 扫描，每个姿态等云台稳定、标定板稳定识别后保存 `i.jpg + i.txt`（发送 `mode=1`，不开火；会转动云台，注意安全）。
- `calibrate_irayple`：离线标定，`--mode=intrinsics` / `handeye` / `robotworld`。
- 配置：`configs/calibration_irayple.yaml`（标定板、相机、MC02、`R_gimbal2imubody`、内外参）。

> 注意：OpenCV `CommandLineParser` 使用 `--key=value`（或短名 `-x=value`）写法，例如 `--config-path=... --mode=intrinsics`，不要写成 `-c 路径` 的空格形式。旧的 `calib_test_irayple` 独立测试程序与 `scripts/check_calibration.py` 已从仓库清理；现在用 `calibrate_irayple` 自身的重投影统计 + `auto_aim_debug_mpc` 的 `reprojection` 窗口完成测试。

```bash
cd /home/liu/vision_sp_25

# 停掉正在占用相机/串口的程序（同一时刻只能一个进程使用相机和 MC02）
pkill -INT -f 'build/auto_aim_debug_mpc' 2>/dev/null || true
pkill -INT -f 'build/standard_mpc' 2>/dev/null || true

cmake --build build --target capture_irayple capture_handeye_irayple calibrate_irayple -j8

# ⓪ 先完成内参：采内参图（不接 MC02，只保存 jpg；本车标定板为 DFVision Q12-400-30 棋盘格 11x8 内角点、方格 30 mm）
./build/capture_irayple --config-path=configs/calibration_irayple.yaml \
  --output-folder=assets/img_irayple_calib --no-gimbal=true \
  --auto-capture=true --max-images=20 --interval=800 --min-move=12.0

# ① 内参标定：输出 camera_matrix / distort_coeffs → 同步写入 calibration_irayple.yaml 与 irayple_mpc.yaml
./build/calibrate_irayple --config-path=configs/calibration_irayple.yaml \
  --input-folder=assets/img_irayple_calib --mode=intrinsics

# ② 外参自动采集：标定板固定不动（约 2 m、竖直），清空目录后运行；程序自动控制云台做 5x5 扫描
rm -rf assets/img_irayple_handeye && mkdir -p assets/img_irayple_handeye
./build/capture_handeye_irayple --config-path=configs/calibration_irayple.yaml \
  --output-folder=assets/img_irayple_handeye \
  --yaw-span=0.16 --pitch-span=0.12 --yaw-steps=5 --pitch-steps=5

# ③ 外参解算：robotworld（主结果，附带标定板水平距离/偏角）与 handeye 交叉验证
./build/calibrate_irayple --config-path=configs/calibration_irayple.yaml \
  --input-folder=assets/img_irayple_handeye --mode=robotworld
./build/calibrate_irayple --config-path=configs/calibration_irayple.yaml \
  --input-folder=assets/img_irayple_handeye --mode=handeye
# 把输出 R_gimbal2imubody / R_camera2gimbal / t_camera2gimbal 同步替换到两个配置文件

# ④ 实车验证：reprojection 窗口绿框贴合装甲（按 q 或 Ctrl+C 退出）
./build/auto_aim_debug_mpc configs/irayple_mpc.yaml
```

验收参考：
- 内参：平均重投影误差 `< 0.5 px`（至少 `< 1 px`）；`fx≈fy`，`cx/cy` 在图像中心附近，数值合理；
- 外参：`handeye` 与 `robotworld` 结果一致（旋转差 `< 1°`、平移差 mm 级）；`robotworld` 标定板水平距离与卷尺相符；`|t_camera2gimbal|` 为厘米级并与物理安装一致（本车 ≈ 0.206 m）；安装偏角几度以内；
- 实车：`reprojection` 窗口绿色框贴合装甲四角，`detection` 检测框与绿框一致；`observation` 当前保持 `pnp`（单板自转测试中 UVL 整车状态会漂移发散，多板整车验证后再切换；若切 UVL 需确认 `UVL 初始化` 四点误差 `< 8 px`）；
- 编号规则：`i.jpg` / `i.txt` 必须从 1 开始连续，中间编号缺失会导致后面文件不被读取。

## 4. iRAYPLE + MPC 自瞄启动

配置：`configs/irayple_mpc.yaml`（iRAYPLE A3138CG000 + MPC 规划器，串口云台为 STM32 USB 虚拟串口的 by-id 路径，mc02 协议）。

> 2026-12-22 已完成本车内参 + 手眼外参标定并验证。实车自转单装甲板测试中 UVL 的整车状态（r/w/yaw）在单板可见时退化、识别框漂移发散；PnP + 位姿滤波实测连续稳定跟踪，因此 `configs/irayple_mpc.yaml` 当前使用 `observation: pnp`（UVL 代码保留，多板实车验证后可再切换）。若更换相机镜头、动相机支架、换下位机/IMU 安装，需重新标定（见 3.5 节）。

### 4.0 启动与关闭（完整版）

**① 确认硬件在线**

```bash
cd /home/liu/vision_sp_25

# MC02 下位机应为 STM32 Virtual COM Port（by-id 路径）
ls -l /dev/serial/by-id/
# 应看到：usb-STMicroelectronics_STM32_Virtual_ComPort_315736783233-if00 -> ../../ttyACM0

# iRAYPLE 相机网卡应 LOWER_UP 且能 ping 通相机
ip -br link show enx00e04c424d98
ping -c 1 192.168.31.88
```

**② 编译（首次使用或改代码后）**

```bash
cmake --build build --target standard_mpc auto_aim_debug_mpc gimbal_mc02_comm_test -j8
```

**③ 清理占用相机/串口的旧进程（同一时刻只能运行一个相机程序）**

```bash
pkill -INT -f 'build/auto_aim_debug_mpc' 2>/dev/null || true
pkill -INT -f 'build/standard_mpc' 2>/dev/null || true
pkill -INT -f 'build/camera_detect_test' 2>/dev/null || true
pkill -INT -x camera_test 2>/dev/null || true
```

**④ 启动自瞄（调试版：检测窗口 + 重投影窗口 + MC02 下发目标数据）**

> ⚠️ **下面“后台启动”和“前台直接运行”二选一，不要两条都执行**：同一时刻跑两个实例会同时抢占同一个 MC02 串口和 iRAYPLE 相机，表现为 `[Gimbal] mc02 serial read failed: SerialException device reports readiness to read but returned no data (device disconnected?)` 疯狂刷屏、`[iRAYPLE] 未发现相机`。现在 `io::Gimbal` 已对串口加独占锁，重复启动的第二个实例会报“串口已被另一个进程占用”并直接退出。

```bash
# 后台启动（推荐；VS Code snap 终端也可用，避免 snap 环境污染 Qt 窗口）
setsid -f env -i HOME="$HOME" USER="${USER:-liu}" PATH=/usr/bin:/bin \
  DISPLAY="${DISPLAY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" \
  DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
  XAUTHORITY="${XAUTHORITY:-}" \
  QT_QPA_PLATFORM=xcb QT_FONT_DPI=96 QT_SCALE_FACTOR=1 \
  QT_AUTO_SCREEN_SCALE_FACTOR=0 QT_ENABLE_HIGHDPI_SCALING=0 \
  ./build/auto_aim_debug_mpc configs/irayple_mpc.yaml \
  > /tmp/irayple_mpc_debug.log 2>&1 < /dev/null

# 前台直接运行（Ctrl+C 退出；在普通 GNOME 终端下可直接用）
env QT_QPA_PLATFORM=xcb QT_FONT_DPI=96 QT_SCALE_FACTOR=1 \
  QT_AUTO_SCREEN_SCALE_FACTOR=0 QT_ENABLE_HIGHDPI_SCALING=0 \
  ./build/auto_aim_debug_mpc configs/irayple_mpc.yaml
```

- 会打开两个 640×512 窗口，均已去掉 OpenCV Qt 工具栏/状态栏（避免高 DPI 下窗口被撑大、文字错乱）：
  - `detection`：YOLO 检测框 + 识别标签（颜色/编号/大小/置信度）
  - `reprojection`：跟踪到的装甲（绿框）+ MPC 本帧瞄准点（红框）
- 调试版同样会通过 mc02 向云台发控制指令；**不要在车未做好安全准备时运行**。
- 需要保存 MC02 原始收发数据时，在 `env -i` 的参数中追加 `MC02_DUMP_DIR=/tmp/mc02_run`（放在 `./build/auto_aim_debug_mpc` 之前），收发原始字节写入 `/tmp/mc02_run/rx.bin`、`tx.bin`。
- 实车无窗口版（更快，不需要显示环境；同样会打开 mc02 下发）：
  ```bash
  setsid -f ./build/standard_mpc configs/irayple_mpc.yaml \
    > /tmp/irayple_mpc.log 2>&1 < /dev/null
  ```

**⑤ 查看运行状态/日志**

```bash
pgrep -af 'build/auto_aim_debug_mpc' || echo stopped
tail -f /tmp/irayple_mpc_debug.log      # 实车版看 /tmp/irayple_mpc.log
```

正常日志应出现：
- `[Gimbal] protocol: mc02, port: /dev/serial/by-id/...`
- `[iRAYPLE] 取流已启动`、`首帧: 1280x1024 BayerRG8`
- 识别并确认目标：`[Tracker] state: ...`、`[AutoAim] 目标已确认，下发云台目标数据: yaw=... pitch=... fire=...`
- 通讯单位：`yaw/pitch` 为 **rad**，`yaw_vel/pitch_vel` 为 **rad/s**，`yaw_acc/pitch_acc` 为 **rad/s²**（MC02 通讯与单片机内部均为 rad 制）。

**⑥ 关闭**

```bash
# 调试版
pkill -INT -f 'build/auto_aim_debug_mpc'
# 实车版
pkill -INT -f 'build/standard_mpc'

# 等待 0.1~1s（相机正常停流）后确认已退出
pgrep -af 'build/auto_aim_debug_mpc' || echo stopped
```

- 前台运行时也可以 `Ctrl+C`，或在 `reprojection` 窗口按 `q`。
- **不要用 `kill -9`**，否则相机可能残留取流状态，下次启动需等约 1.6s 自动重连恢复。

**⑦ 其它说明**

- 红/蓝方：改配置里的 `enemy_color: "red"`（蓝方改 `"blue"`）；需与目标装甲颜色一致，否则 Tracker 会把其它颜色过滤掉（表现为识别到但不下发）。
- 串口云台设备：`com_port` 当前为 `/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_315736783233-if00`（对应 `/dev/ttyACM0`，插拔或存在其它 ACM 设备时编号可能变化，优先用 by-id）；`baudrate: 921600`，协议固定为 mc02。
- 开火阈值：MPC 程序用 `planner` 段的 `fire_thresh`（不是 `shooter` 段的容差）。
- 实车微调项：`yaw_offset`、`pitch_offset`、`decision_speed`、`high_speed_delay_time`、`low_speed_delay_time`。
- 相机参数：`camera_name: "irayple"`、`serial: "DG00851DAK00052"`、`exposure_ms: 10.0`、`gain: 3.0`、`frame_rate: 92.0`。
- 标定：`camera_matrix` / `distort_coeffs` / `R_gimbal2imubody` / `R_camera2gimbal` / `t_camera2gimbal` 已完成实测标定（2026-12-22，18 张内参图 + 25 组手眼数据）。
  若更换镜头/相机支架/下位机需用 iRAYPLE 专用工具（见 3.5 节）重新标定；当前 `observation: pnp`。

### 4.1 mc02 下位机通讯测试

编译测试工具：

```bash
cmake --build build --target gimbal_mc02_comm_test -j8
```

安全测试（只接收，不下发任何控制指令，云台不动）：

```bash
# 使用配置里的 com_port（当前为 STM32 VCP 的 by-id 路径）
./build/gimbal_mc02_comm_test --config=configs/irayple_mpc.yaml --duration=5

# 或用实际串口覆盖配置
./build/gimbal_mc02_comm_test --port=/dev/ttyACM0 --baud=921600 --duration=5
```

输出每秒统计：接收字节、有效帧数与帧率、长度/命令/CRC8/CRC16/解码错误数、跳过字节数、载荷异常数，并打印最近一帧的 color、四元数、yaw/pitch、子弹速度与发射计数。

可选：周期发送 `mode=0`（不控制云台）帧测试上位机→下位机发送链路：

```bash
./build/gimbal_mc02_comm_test --port=/dev/ttyACM0 --duration=5 --send-mode=0 --send-rate=50
```

查看收发数据值：

```bash
# 每 N 个接收帧打印一行解码值（1=每帧，100≈10行/秒，1000≈1行/秒）
./build/gimbal_mc02_comm_test --port=/dev/ttyACM1 --duration=5 --print-every=100

# 同时打印发送值，并保存双向原始字节
./build/gimbal_mc02_comm_test --port=/dev/ttyACM1 --duration=5 \
  --send-mode=0 --send-rate=50 --print-every=100 --print-tx-every=5 \
  --dump=/tmp/mc02_rx.bin --dump-tx=/tmp/mc02_tx.bin

xxd /tmp/mc02_rx.bin | head -30
xxd /tmp/mc02_tx.bin | head -30
```

> 不限时运行：`--duration=0`，配合 `--print-every` / `--print-tx-every` 可实时观察收发值；持续收发测试建议把输出重定向到日志后 `tail -f`。

> ⚠️ `--send-mode=1/2` 会真实控制云台（`2` 还会开火），仅在台架安全状态下使用；结束时程序会自动补发一帧 `mode=0`。

### 4.2 自瞄程序运行时获取 MC02 数据流

自瞄程序（`standard_mpc` / `auto_aim_debug_mpc`）运行时会独占串口，不能再同时运行 `gimbal_mc02_comm_test` 或 `cat /dev/ttyACM1`。使用 `io::Gimbal` 内置的原始数据转储：

```bash
# 每次运行用独立目录；rx.bin / tx.bin 会被覆盖
MC02_DUMP_DIR=/tmp/mc02_run ./build/standard_mpc configs/irayple_mpc.yaml

# 或调试版
MC02_DUMP_DIR=/tmp/mc02_run ./build/auto_aim_debug_mpc configs/irayple_mpc.yaml
```

也可以在配置文件中设置（环境变量优先）：

```yaml
mc02_dump_dir: "/tmp/mc02_run"
```

运行后得到：
- `/tmp/mc02_run/rx.bin`：mc02→pc 原始串口字节（含错帧/垃圾字节）
- `/tmp/mc02_run/tx.bin`：pc→mc02 实际发送的帧字节（每帧 32B）

离线解析（统计帧数/CRC 错误/载荷异常，并可导出 CSV）：

```bash
python3 scripts/mc02_parse.py /tmp/mc02_run/rx.bin --csv /tmp/mc02_run/rx.csv
python3 scripts/mc02_parse.py /tmp/mc02_run/tx.bin --tx --csv /tmp/mc02_run/tx.csv
# CSV 抽稀（例如每 10 帧写一行）
python3 scripts/mc02_parse.py /tmp/mc02_run/rx.bin --csv /tmp/mc02_run/rx.csv --stride 10
```

> 注意：`configs/irayple_mpc.yaml` 的 `com_port` 当前是 `/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_315736783233-if00`；若换了下位机/串口，请按 `ls -l /dev/serial/by-id/` 的实际结果修改，不要写死 `/dev/ttyACM*`。


## 5. 后台静默运行（终端不刷屏）

```bash
cd /home/liu/vision_sp_25

# 普通画面
setsid -f ./build/camera_test --config-path=configs/irayple.yaml --display \
  > /tmp/camera_display.log 2>&1 < /dev/null

# 装甲检测画面
setsid -f ./build/camera_detect_test configs/irayple_armor.yaml \
  > /tmp/armor_detect.log 2>&1 < /dev/null

# iRAYPLE + MPC 自瞄调试版（检测窗口 + 重投影窗口；先确保没有其它程序占用相机）
setsid -f env -i HOME="$HOME" USER="${USER:-liu}" PATH=/usr/bin:/bin \
  DISPLAY="${DISPLAY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" \
  DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
  XAUTHORITY="${XAUTHORITY:-}" \
  QT_QPA_PLATFORM=xcb QT_FONT_DPI=96 QT_SCALE_FACTOR=1 \
  QT_AUTO_SCREEN_SCALE_FACTOR=0 QT_ENABLE_HIGHDPI_SCALING=0 \
  ./build/auto_aim_debug_mpc configs/irayple_mpc.yaml \
  > /tmp/irayple_mpc_debug.log 2>&1 < /dev/null

# iRAYPLE + MPC 实车自瞄（无窗口；先确保没有其它程序占用相机）
setsid -f ./build/standard_mpc configs/irayple_mpc.yaml \
  > /tmp/irayple_mpc.log 2>&1 < /dev/null
```

查看日志：

```bash
tail -f /tmp/camera_display.log
tail -f /tmp/armor_detect.log
tail -f /tmp/irayple_mpc.log          # 实车自瞄
tail -f /tmp/irayple_mpc_debug.log    # 调试版自瞄
```

关闭后台画面/程序仍使用 `pkill -INT ...`：

```bash
pkill -INT -x camera_test
pkill -INT -f 'build/camera_detect_test'
pkill -INT -f 'build/standard_mpc'   # 关闭 MPC 自瞄（调试版为 build/auto_aim_debug_mpc）
```

## 6. 相关配置

| 配置文件 | 用途 | 相机参数 |
|---|---|---|
| `configs/irayple.yaml` | 普通实时画面 | `exposure_ms: 50`、`gain: 3`、`frame_rate: 8` |
| `configs/irayple_armor.yaml` | 装甲板识别/检测 | `exposure_ms: 30`、`gain: 1`、`frame_rate: 8` |
| `configs/irayple_mpc.yaml` | iRAYPLE + MPC 自瞄（`standard_mpc` / `auto_aim_debug_mpc`；已标定，`observation: pnp`） | `exposure_ms: 10`、`gain: 3`、`frame_rate: 92` |

- 相机：iRAYPLE `MV-A3138CG000`，序列号 `DG00851DAK00052`，相机 IP `192.168.31.88`
- 主机网卡：`enx00e04c424d98`（RTL8153 千兆 USB 网卡），NetworkManager 连接「有线连接 1」，静态 IP `192.168.31.100/24`
- 千兆链路下实测 92fps 配置约 86fps（1280×1024 BayerRG8 约 0.9Gbps，接近千兆上限）

## 7. 仿真器（rm_aim_sim）开启与关闭

仿真器默认目录为 `$HOME/rm_aim_sim`（可用环境变量 `RM_AIM_SIM_DIR` 指定），需提前编译本仓库客户端：

```bash
cmake --build build --target standard_sim auto_aim_debug_mpc_sim -j8
```

### 方式 A：一键启动 / 停止（推荐）

```bash
cd /home/liu/vision_sp_25

# 启动仿真器（默认场景：蓝方步兵3，4m 静止靶）+ 自瞄客户端（自瞄默认开）
./scripts/sim_up.sh

# 启动时自瞄默认“关”，由仿真画面里的复选框控制
./scripts/sim_up.sh --button

# 客户端换成 MPC 规划器版本（auto_aim_debug_mpc_sim）
./scripts/sim_up.sh --mpc

# 指定仿真场景
./scripts/sim_up.sh --config=res://configs/translate.cfg

# 查看客户端实时日志（Ctrl+C 退出查看，不影响运行）
./scripts/sim_up.sh log

# 关闭仿真器 + 自瞄客户端，并清理 /dev/shm/rm_aim_sim_default
./scripts/sim_stop.sh
```

- 两个进程都用 `setsid + nohup` 脱离终端运行，关闭终端/VS Code 不会连带退出
- 日志：仿真器 `/tmp/rm_aim_sim.log`，客户端 `/tmp/rm_aim_sim_client.log`
- PID 文件：`/tmp/rm_aim_sim.pid`、`/tmp/rm_aim_sim_client.pid`

### 方式 B：分开手动启动 / 关闭

```bash
# 终端 1：启动仿真器（保持该窗口打开）
./scripts/run_sim.sh
./scripts/run_sim.sh --config=res://configs/spin.cfg
SIM_REMOTE=0 ./scripts/run_sim.sh        # 启动时自瞄开关为“关”

# 关闭仿真器：在该终端按 Ctrl+C，或直接关闭仿真器窗口
```

```bash
# 终端 2：连接已运行的仿真器并启动自瞄客户端
./scripts/sim_client.sh                  # 一直跑，Ctrl+C 退出（会优雅停火）
./scripts/sim_client.sh 30               # 跑 30 秒后自动退出
./scripts/sim_client.sh 0 --show         # 打开 OpenCV 检测窗口
# 关闭客户端：Ctrl+C 即可
```

> `sim_client.sh` 只连接已经运行的仿真器，不会替你启停仿真器。  
> 若在 VS Code(snap) 终端里发现帧率异常低/自瞄失锁，脚本已自动清除 snap 的软件渲染环境变量；可检查 `grep 'Using Device' /tmp/rm_aim_sim.log` 应显示 Intel Iris Xe。

## 8. 自瞄开启与关闭

自瞄的“开/关”由仿真器画面左侧 **「云台控制 / GIMBAL」** 面板最下面的 **「本机自瞄控制」** 复选框控制（写入 `state.json` 的 `ipc.enabled`，客户端 20ms 内响应）：

- **开启自瞄**：勾选「本机自瞄控制」
  - `sim_up.sh` / `run_sim.sh` 默认启动即开启（`--remote`）
  - `sim_up.sh --button` 或 `SIM_REMOTE=0 ./scripts/run_sim.sh` 启动时为关闭，需要手动勾选
- **关闭自瞄**：取消勾选「本机自瞄控制」，客户端会立即停止跟踪/开火
- **彻底关闭自瞄程序**（连同仿真器）：
  ```bash
  ./scripts/sim_stop.sh
  ```
- **只关闭自瞄客户端**（保留仿真器）：
  - 运行 `sim_client.sh` 的终端按 `Ctrl+C`
  - 或 `pkill -TERM -f 'build/standard_sim'`（MPC 版为 `pkill -TERM -f 'build/auto_aim_debug_mpc_sim'`）

查看当前仿真器/客户端进程与状态：

```bash
pgrep -af 'godot|standard_sim|auto_aim_debug_mpc_sim'
python3 -m json.tool /dev/shm/rm_aim_sim_default/state.json 2>/dev/null | grep -A5 '"ipc"'
```