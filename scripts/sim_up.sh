#!/usr/bin/env bash
# 一键启动 rm_aim_sim 仿真器 + 本仓库自瞄客户端。
# 两个进程都用 setsid+nohup 脱离终端运行：VS Code 崩溃/关终端都不会连带退出。
#
# 用法：
#   ./scripts/sim_up.sh                 # 仿真器（自瞄开关=开）+ 客户端(standard_sim)
#   ./scripts/sim_up.sh --button        # 仿真器启动时自瞄“关”，由画面复选框控制
#   ./scripts/sim_up.sh --mpc           # 客户端换成 MPC 版（auto_aim_debug_mpc_sim + configs/sim_mpc.yaml）
#   ./scripts/sim_up.sh --config=res://configs/translate.cfg
#   ./scripts/sim_up.sh log             # tail 客户端日志
#   ./scripts/sim_stop.sh               # 停止仿真器 + 客户端
#
# 日志：仿真器 /tmp/rm_aim_sim.log，客户端 /tmp/rm_aim_sim_client.log
# PID ：/tmp/rm_aim_sim.pid、/tmp/rm_aim_sim_client.pid
set -uo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SIM_DIR="${RM_AIM_SIM_DIR:-$HOME/rm_aim_sim}"
BIN="$ROOT/build/standard_sim"
CONFIG="$ROOT/configs/sim.yaml"
SIM_LOG=/tmp/rm_aim_sim.log
CLIENT_LOG=/tmp/rm_aim_sim_client.log
SIM_PIDFILE=/tmp/rm_aim_sim.pid
CLIENT_PIDFILE=/tmp/rm_aim_sim_client.pid
SHM=/dev/shm/rm_aim_sim_default

if [[ "${1:-}" == "log" ]]; then
  exec tail -n 40 -f "$CLIENT_LOG"
fi

alive() { [[ -f "$1" ]] && kill -0 "$(cat "$1" 2>/dev/null)" 2>/dev/null; }

REMOTE=1
MPC=0
ARGS=()
for arg in "$@"; do
  case "$arg" in
    --button)  REMOTE=0 ;;
    --mpc)     MPC=1 ;;
    -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)         ARGS+=("$arg") ;;
  esac
done

# 客户端命令：默认 standard_sim（Aimer+Shooter），--mpc 时用 MPC 规划器版本
# （configs/sim_mpc.yaml = 仿真专属设置 + irayple_mpc.yaml 实车校准的算法参数）
if [[ $MPC -eq 1 ]]; then
  CLIENT_BIN="$ROOT/build/auto_aim_debug_mpc_sim"
  CLIENT_ARGS=("$ROOT/configs/sim_mpc.yaml")
else
  CLIENT_BIN="$BIN"
  CLIENT_ARGS=()
fi

# ---------- 0) 前置检查 ----------
[[ -x "$BIN" ]] || {
  printf '[sim_up] 找不到 %s，先编译：\n  cmake --build %s/build --target standard_sim -j8\n' \
    "$BIN" "$ROOT" >&2
  exit 1
}
[[ -x "$CLIENT_BIN" ]] || {
  printf '[sim_up] 找不到客户端 %s，先编译：\n  cmake --build %s/build --target %s -j8\n' \
    "$CLIENT_BIN" "$ROOT" "$(basename "$CLIENT_BIN")" >&2
  exit 1
}
[[ -x "$SIM_DIR/run.sh" ]] || {
  printf '[sim_up] 找不到仿真器：%s（可用 RM_AIM_SIM_DIR 指定）\n' "$SIM_DIR" >&2
  exit 1
}

# ---------- 1) 仿真器 ----------
if alive "$SIM_PIDFILE"; then
  printf '[sim_up] 仿真器已在运行（pid %s），跳过\n' "$(cat "$SIM_PIDFILE")"
elif compgen -G "/dev/shm/rm_aim_sim_*/state.json" > /dev/null; then
  printf '[sim_up] 检测到别的终端启动的仿真器，直接复用它（不做启停）\n'
else
  rm -rf "$SHM"
  SIM_REMOTE=$REMOTE setsid nohup bash -c 'echo $$ > "$0"; exec "$@"' "$SIM_PIDFILE" \
    "$ROOT/scripts/run_sim.sh" ${ARGS[@]+"${ARGS[@]}"} > "$SIM_LOG" 2>&1 < /dev/null &
  printf '[sim_up] 启动仿真器…（场景参数：%s）\n' "${ARGS[*]:-默认}"
  for _ in $(seq 1 90); do
    [[ -f "$SHM/state.json" ]] && break
    sleep 1
  done
  if [[ ! -f "$SHM/state.json" ]]; then
    printf '[sim_up] 仿真器 90s 内没有就绪，日志尾部：\n' >&2
    tail -20 "$SIM_LOG" >&2
    exit 1
  fi
  sleep 2   # 等它进入 RUNNING
  printf '[sim_up] 仿真器就绪（pid %s）\n' "$(cat "$SIM_PIDFILE" 2>/dev/null || echo '?')"
fi

# ---------- 2) 客户端 ----------
if alive "$CLIENT_PIDFILE"; then
  printf '[sim_up] 客户端已在运行（pid %s），跳过\n' "$(cat "$CLIENT_PIDFILE")"
elif pgrep -f "$ROOT/build/(standard_sim|auto_aim_debug_mpc_sim)" > /dev/null; then
  printf '[sim_up] 已有客户端在运行（pgrep 命中），跳过启动；需要重开请先 ./scripts/sim_stop.sh\n'
else
  setsid nohup bash -c 'echo $$ > "$0"; exec "$@"' "$CLIENT_PIDFILE" \
    "$CLIENT_BIN" ${CLIENT_ARGS[@]+"${CLIENT_ARGS[@]}"} > "$CLIENT_LOG" 2>&1 < /dev/null &
  sleep 3
  printf '[sim_up] 客户端已启动（%s，pid %s）\n' "$(basename "$CLIENT_BIN")" \
    "$(cat "$CLIENT_PIDFILE" 2>/dev/null || echo '?')"
fi

# ---------- 3) 状态与提示 ----------
echo '----------------------------------------'
tail -n 8 "$CLIENT_LOG" 2>/dev/null
echo '----------------------------------------'
if [[ $REMOTE -eq 0 ]]; then
  cat <<'MSG'
自瞄开关在「关」：到仿真器窗口左侧「云台控制 / GIMBAL」面板，
勾上「本机自瞄控制」即开始自瞄，取消勾选即暂停。
MSG
else
  cat <<'MSG'
自瞄开关在「开」：客户端应已在跟踪/发射；取消勾选仿真器里的「本机自瞄控制」可随时暂停。
MSG
fi
printf '实时日志：./scripts/sim_up.sh log\n停止全部：./scripts/sim_stop.sh\n'
