#!/usr/bin/env bash
# 接入一个**已经在运行**的 rm_aim_sim 仿真器。
#
# 本脚本只运行本仓库的自瞄客户端：**不会启动、也不会关闭仿真器**。
# 默认 standard_sim + configs/sim.yaml；SIM_MPC=1 时用
# auto_aim_debug_mpc_sim + configs/sim_mpc.yaml（实车校准参数）。
# 仿真器的开关完全由你自己在另一个终端 / 窗口里控制。
#
# 用法：
#   ./scripts/sim_client.sh                  # 一直跑，Ctrl+C 退出（会优雅停火）
#   ./scripts/sim_client.sh 30               # 跑 30 秒后自己退出
#   ./scripts/sim_client.sh 30 --no-fire     # 额外参数原样传给客户端
#   ./scripts/sim_client.sh 0 --show         # 打开 OpenCV 检测窗口
#   SIM_MPC=1 ./scripts/sim_client.sh 30     # 用 MPC 客户端 + configs/sim_mpc.yaml
#
# 前置（另一个终端，自己决定什么时候关）：
#   ./scripts/run_sim.sh                                        # 默认场景
#   ./scripts/run_sim.sh --config=res://configs/translate.cfg    # 指定场景
#
# 想看实时曲线：先打开 PlotJuggler（Streaming -> UDP Server -> JSON -> 9870）。
#
# 自瞄开关：客户端只负责跟踪/发射，真正的“开/关”由仿真画面左侧「云台控制 / GIMBAL」
# 面板里的「本机自瞄控制」复选框控制（写进 state.json 的 ipc.enabled，客户端 20ms 内响应）。
# 所以可以一直开着本脚本，需要时在画面里点勾选框即可。
set -uo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${SIM_MPC:-0}" == "1" ]]; then
  BIN="$ROOT/build/auto_aim_debug_mpc_sim"
  CONFIG="$ROOT/configs/sim_mpc.yaml"
else
  BIN="$ROOT/build/standard_sim"
  CONFIG="$ROOT/configs/sim.yaml"
fi

DURATION="0"
if [[ $# -gt 0 && "$1" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  DURATION="$1"
  shift
fi
EXTRA=("$@")

usage() {
  sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

# ---------- 找共享内存通道（仿真器 > 0.4 用 /dev/shm/rm_aim_sim_<channel>/）----------
CHANNEL="${RM_AIM_SIM_CHANNEL:-}"
if [[ -z "$CHANNEL" && -f /dev/shm/rm_aim_sim_default/state.json ]]; then
  CHANNEL="default"
fi
if [[ -z "$CHANNEL" ]]; then
  mapfile -t found < <(
    find /dev/shm -maxdepth 2 -name state.json -path '/dev/shm/rm_aim_sim_*' 2>/dev/null
  )
  if [[ ${#found[@]} -eq 1 ]]; then
    CHANNEL="$(basename "$(dirname "${found[0]}")")"
    CHANNEL="${CHANNEL#rm_aim_sim_}"
  elif [[ ${#found[@]} -gt 1 ]]; then
    printf '发现多个运行中的仿真器，请用 RM_AIM_SIM_CHANNEL=<通道名> 指定：\n' >&2
    printf '  %s\n' "${found[@]}" >&2
    exit 1
  fi
fi

if [[ -z "$CHANNEL" ]]; then
  cat >&2 <<'MSG'
[sim_client] 没有发现运行中的仿真器。

本脚本不会替你启停仿真器，请先在另一个终端把它启动起来：

    cd ~/vision_sp_25
    ./scripts/run_sim.sh                                      # 默认场景
    ./scripts/run_sim.sh --config=res://configs/translate.cfg  # 指定场景

仿真器窗口保持开着，然后再回到本终端执行 ./scripts/sim_client.sh
（想结束时直接在仿真器窗口里关掉 / Ctrl+C 它自己那个终端即可）
MSG
  exit 1
fi

if [[ ! -x "$BIN" ]]; then
  printf '找不到 %s，先编译：\n  cmake --build %s/build --target %s -j8\n' \
    "$BIN" "$ROOT" "$(basename "$BIN")" >&2
  exit 1
fi

printf '[sim_client] 通道=%s 时长=%ss（0 = 一直跑，Ctrl+C 退出）\n' "$CHANNEL" "$DURATION"
printf '[sim_client] 自瞄开关：仿真画面左侧「云台控制 / GIMBAL」面板里的「本机自瞄控制」复选框，可随时勾选/取消\n'
printf '[sim_client] PlotJuggler: Streaming -> UDP Server -> JSON -> 端口 9870\n'

cd "$ROOT" || exit 1
exec "$BIN" "$CONFIG" --channel="$CHANNEL" --duration="$DURATION" ${EXTRA[@]+"${EXTRA[@]}"}
