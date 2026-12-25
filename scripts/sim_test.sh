#!/usr/bin/env bash
# 用本仓库自瞄代码（build/standard_sim / auto_aim_debug_mpc_sim）在 rm_aim_sim 仿真器上做闭环测试。
#
# 用法：
#   ./scripts/sim_test.sh                     # 跑 all：静止/平移/自转/复合靶，各 40s
#   ./scripts/sim_test.sh static 60           # 只测静止靶 60s
#   ./scripts/sim_test.sh combined 40         # 只测复合靶（平移+自转）
#   ./scripts/sim_test.sh all 40 --no-fire    # 只跟踪不发弹
#   SIM_MPC=1 ./scripts/sim_test.sh all 30    # 用 MPC 客户端 + configs/sim_mpc.yaml（实车校准参数）
#
# 场景：static / translate_slow / translate / spin / combined / combined_hard
# 输出：每个场景结束打印仿真端口径的 fired/hit/resolved/rate。
#
# 注意：本脚本会**自己启动并关闭**仿真器（每个场景重启一次，因为靶车会被打爆）。
# 如果你已经手动开着仿真器，请改用 ./scripts/sim_client.sh（不会启停仿真器）。
set -uo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SIM_DIR="${RM_AIM_SIM_DIR:-$HOME/rm_aim_sim}"
if [[ "${SIM_MPC:-0}" == "1" ]]; then
  BIN="$ROOT/build/auto_aim_debug_mpc_sim"
  CONFIG="${SIM_CONFIG:-$ROOT/configs/sim_mpc.yaml}"
else
  BIN="$ROOT/build/standard_sim"
  CONFIG="${SIM_CONFIG:-$ROOT/configs/sim.yaml}"
fi

SCENARIO="${1:-all}"
DURATION="${2:-40}"
shift 2 2>/dev/null || true
EXTRA=("$@")

if [[ ! -x "$BIN" ]]; then
  printf '找不到 %s，先编译：cmake --build %s/build --target %s -j8\n' \
    "$BIN" "$ROOT" "$(basename "$BIN")" >&2
  exit 1
fi
if [[ ! -x "$SIM_DIR/run.sh" ]]; then
  printf '找不到仿真器：%s\n' "$SIM_DIR" >&2
  exit 1
fi

# 已经有仿真器在运行就不插手：可能是你自己开的，不能把它杀掉。
if compgen -G "/dev/shm/rm_aim_sim_*/state.json" > /dev/null; then
  cat >&2 <<'MSG'
[sim_test] 检测到已有仿真器在运行，本脚本不做任何事。

本脚本需要自己启停仿真器（每个场景重启）。两种情况请自选：
  1) 只想接入当前开着的仿真器：./scripts/sim_client.sh [时长秒]
  2) 想跑完整场景矩阵：先自己关掉仿真器（窗口关闭 / Ctrl+C 它那个终端），再重跑本脚本
MSG
  exit 1
fi

export OPENCV_UI_BACKEND="${OPENCV_UI_BACKEND:-QT5}"
export QT_QPA_PLATFORMTHEME="${QT_QPA_PLATFORMTHEME:-}"

# 从 VS Code(snap) 终端启动时剔除 snap 注入的软件渲染变量（否则 Godot 走 llvmpipe
# 只有 ~10fps，帧间隔 0.1s+ 会让 Tracker 反复失真；见 scripts/run_sim.sh 注释）
if [[ "${LIBGL_DRIVERS_PATH:-}" == /snap/* ]]; then
  unset LIBGL_DRIVERS_PATH LIBGL_ALWAYS_SOFTWARE
fi

SIM_PID=""
cleanup() {
  # 只结束本脚本自己启动的那一个进程（子 shell 里 exec ./run.sh，最终 exec 成 godot，
  # PID 不变）。不再用 pkill -f godot：那会误杀你手动开着的仿真器。
  if [[ -n "$SIM_PID" ]] && kill -0 "$SIM_PID" 2>/dev/null; then
    kill "$SIM_PID" 2>/dev/null
    for _ in $(seq 1 10); do
      kill -0 "$SIM_PID" 2>/dev/null || break
      sleep 0.2
    done
    kill -0 "$SIM_PID" 2>/dev/null && kill -KILL "$SIM_PID" 2>/dev/null
  fi
  SIM_PID=""
  sleep 0.3
  rm -rf /dev/shm/rm_aim_sim_default
}
trap cleanup EXIT

run_scene() {
  local name="$1" cfg="$2"
  echo "=================== 场景: $name ==================="
  cleanup >/dev/null 2>&1
  rm -f /tmp/sim_scene.log
  # 子 shell 里用 exec，保证 SIM_PID 就是最终的 godot 进程（否则 kill 只能杀掉子 shell，
  # 残留的 godot 会在下一个场景继续抢 SharedMemory/GPU，帧率骤降、统计数据串会话）。
  ( cd "$SIM_DIR" && exec ./run.sh --max-fps 120 --disable-vsync -- --remote --config="$cfg" \
      --quit-after-seconds=$((DURATION + 60)) > /tmp/sim_scene.log 2>&1 ) &
  SIM_PID=$!

  # 等共享内存通道出现
  local ready=0
  for _ in $(seq 1 60); do
    if [[ -f /dev/shm/rm_aim_sim_default/state.json ]]; then
      ready=1
      break
    fi
    sleep 0.5
  done
  if [[ $ready -ne 1 ]]; then
    echo "[sim_test] 仿真器 30s 内没有就绪，日志尾部：" >&2
    tail -20 /tmp/sim_scene.log >&2
    cleanup >/dev/null 2>&1
    return 1
  fi
  sleep 8   # 让场景稳定（warmup + 云台归位）

  local log_file
  log_file="/tmp/sim_client_$(basename "$cfg" .cfg).log"
  ( cd "$ROOT" && "$BIN" "$CONFIG" --duration="$DURATION" ${EXTRA[@]+"${EXTRA[@]}"} 2>&1 \
      | tee "$log_file" \
      | grep -E '\[(Sim|MPC-Sim)\] 结束|\[(Sim|MPC-Sim)\] 致命错误|标定|检测后端' )

  # 仿真器侧的权威统计（与本轮客户端统计一致，用于交叉核对）
  python3 "$ROOT/tools/sim_impact_report.py" 2>/dev/null | head -2
  echo
}

case "$SCENARIO" in
  static)    run_scene "静止靶 4m" "$ROOT/configs/sim/static.cfg" ;;
  translate) run_scene "平移靶 2m/s" "$ROOT/configs/sim/translate.cfg" ;;
  translate_slow) run_scene "平移靶 1m/s" "$ROOT/configs/sim/translate_slow.cfg" ;;
  spin)      run_scene "自转靶 4rad/s" "$ROOT/configs/sim/spin.cfg" ;;
  combined)  run_scene "复合靶 平移1m/s+自转4rad/s" "$ROOT/configs/sim/combined.cfg" ;;
  combined_hard) run_scene "复合靶 平移2m/s+自转6rad/s" "$ROOT/configs/sim/combined_hard.cfg" ;;
  all)
    run_scene "静止靶 4m" "$ROOT/configs/sim/static.cfg"
    run_scene "平移靶 1m/s" "$ROOT/configs/sim/translate_slow.cfg"
    run_scene "平移靶 2m/s" "$ROOT/configs/sim/translate.cfg"
    run_scene "自转靶 4rad/s" "$ROOT/configs/sim/spin.cfg"
    run_scene "复合靶 平移1m/s+自转4rad/s" "$ROOT/configs/sim/combined.cfg"
    run_scene "复合靶 平移2m/s+自转6rad/s" "$ROOT/configs/sim/combined_hard.cfg"
    ;;
  *) echo "未知场景: $SCENARIO（可选 static/translate/translate_slow/spin/combined/combined_hard/all）" >&2; exit 1 ;;
esac
