#!/usr/bin/env bash
# 停止 ./scripts/sim_up.sh 启动的仿真器与自瞄客户端，并清掉共享内存目录。
#
# 用法：
#   ./scripts/sim_stop.sh
set -uo pipefail

SIM_PIDFILE=/tmp/rm_aim_sim.pid
CLIENT_PIDFILE=/tmp/rm_aim_sim_client.pid
SHM=/dev/shm/rm_aim_sim_default
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

stop_one() {
  local name="$1" file="$2" pattern="$3"
  if [[ -f "$file" ]] && kill -0 "$(cat "$file" 2>/dev/null)" 2>/dev/null; then
    kill -TERM "$(cat "$file")" 2>/dev/null
    for _ in $(seq 1 20); do
      kill -0 "$(cat "$file")" 2>/dev/null || break
      sleep 0.2
    done
    kill -0 "$(cat "$file")" 2>/dev/null && kill -KILL "$(cat "$file")" 2>/dev/null
    printf '[sim_stop] 已停止 %s（pid %s）\n' "$name" "$(cat "$file")"
  else
    # pidfile 丢失/过期：按命令行兜底（只杀本仓库的，避免误伤别的 godot）
    if pgrep -f "$pattern" > /dev/null; then
      pkill -TERM -f "$pattern"
      sleep 0.5
      pkill -KILL -f "$pattern" 2>/dev/null
      printf '[sim_stop] 已按命令行停止 %s\n' "$name"
    else
      printf '[sim_stop] %s 没在运行\n' "$name"
    fi
  fi
  rm -f "$file"
}

stop_one 客户端 "$CLIENT_PIDFILE" "$ROOT/build/(standard_sim|auto_aim_debug_mpc_sim)"
stop_one 仿真器 "$SIM_PIDFILE" "rm_aim_sim/.tools/godot"

# 客户端退出时会尽力发一帧停控指令，稍等一下再删目录
sleep 0.5
rm -rf "$SHM"
printf '[sim_stop] 已清理 %s\n' "$SHM"
