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

## 4. 后台静默运行（终端不刷屏）

```bash
cd /home/liu/vision_sp_25

# 普通画面
setsid -f ./build/camera_test --config-path=configs/irayple.yaml --display \
  > /tmp/camera_display.log 2>&1 < /dev/null

# 装甲检测画面
setsid -f ./build/camera_detect_test configs/irayple_armor.yaml \
  > /tmp/armor_detect.log 2>&1 < /dev/null
```

查看日志：

```bash
tail -f /tmp/camera_display.log
tail -f /tmp/armor_detect.log
```

关闭后台画面仍使用前面的 `pkill -INT ...` 命令。

## 5. 相关配置

| 配置文件 | 用途 | 相机参数 |
|---|---|---|
| `configs/irayple.yaml` | 普通实时画面 | `exposure_ms: 50`、`gain: 3`、`frame_rate: 8` |
| `configs/irayple_armor.yaml` | 装甲板识别/检测 | `exposure_ms: 30`、`gain: 1`、`frame_rate: 8` |

- 相机：iRAYPLE `MV-A3138CG000`，序列号 `DG00851DAK00052`，相机 IP `192.168.31.88`
- 主机网卡：`enx00e07a10139a`，NetworkManager 连接 `irayple-cam`，静态 IP `192.168.31.100/24`
- 当前使用的是 100Mb USB 转网口（RTL8152），全分辨率帧率上限约 8.65fps；换 USB3 千兆网卡后可提升到 60~85fps

## 6. 仿真器（rm_aim_sim）开启与关闭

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

## 7. 自瞄开启与关闭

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