#!/bin/bash
# start-gesture —— 启动 Gemini335 手势检测栈（grabber -> gesture_server）
# 用法: start-gesture [--force]
#   --force  已有进程在跑时先关闭再重启
set -u

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PROJ="$SCRIPT_DIR"
GRABBER="$PROJ/orbbec_sdk/tests/sdk_shm_grabber"
SERVER="$PROJ/gesture_server.py"
LOGDIR="$PROJ/logs"
PORT=8080
FORCE=0

for a in "$@"; do
  case "$a" in
    --force|-f) FORCE=1 ;;
    -h|--help) echo "用法: start-gesture [--force]"; exit 0 ;;
    *) echo "未知参数: $a" >&2; exit 2 ;;
  esac
done

[ -x "$GRABBER" ] || { echo "缺少 grabber: $GRABBER" >&2; exit 1; }
[ -f "$SERVER" ] || { echo "缺少 server: $SERVER" >&2; exit 1; }
mkdir -p "$LOGDIR"

running() {
  local pid
  for pid in $(ls /proc | grep -E '^[0-9]+$'); do
    [ "$(readlink -f /proc/$pid/exe 2>/dev/null)" = "$GRABBER" ] && return 0
  done
  return 1
}

if running; then
  if [ "$FORCE" = 1 ]; then
    echo "--force: 先关闭现有进程"
    "$PROJ/gestures/stop.sh" || true
    sleep 1
  else
    echo "grabber 已在运行；如需重启用 start-gesture --force"
    exit 0
  fi
fi

echo "[1] 启动 sdk_shm_grabber"
cd "$PROJ/orbbec_sdk" || exit 1
setsid ./tests/sdk_shm_grabber > "$LOGDIR/grabber.log" 2>&1 < /dev/null &
sleep 2

if ! running; then
  echo "  grabber 启动失败，看日志: $LOGDIR/grabber.log" >&2
  tail -5 "$LOGDIR/grabber.log" >&2
  exit 1
fi
echo "  ok"

echo "[2] 启动 gesture_server"
cd "$PROJ" || exit 1
SERVER_PIDS_BEFORE=$(pgrep -f "python3 $SERVER" 2>/dev/null | tr '\n' ' ')
setsid python3 "$SERVER" > "$LOGDIR/gesture_server.log" 2>&1 < /dev/null &

# 只认「启动后新出现且仍存活」的进程，避免旧实例占着端口造成假启动
SRV_PID=""
for _ in $(seq 1 24); do
  sleep 0.25
  for cand in $(pgrep -f "python3 $SERVER" 2>/dev/null); do
    case " $SERVER_PIDS_BEFORE " in *" $cand "*) continue ;; esac
    kill -0 "$cand" 2>/dev/null || continue
    SRV_PID=$cand
    break
  done
  [ -n "$SRV_PID" ] && break
done

if [ -z "$SRV_PID" ]; then
  echo "  启动失败：没有新的 gesture_server 进程存活" >&2
  tail -8 "$LOGDIR/gesture_server.log" >&2
  exit 1
fi

OWNER=$(ss -ltnp 2>/dev/null | grep ":$PORT " | grep -o "pid=[0-9]*" | head -1 | cut -d= -f2)
if [ -n "$OWNER" ] && [ "$OWNER" != "$SRV_PID" ]; then
  echo "  启动失败：端口 $PORT 被其它进程 pid=$OWNER 占用，新实例 pid=$SRV_PID 未接管" >&2
  tail -8 "$LOGDIR/gesture_server.log" >&2
  exit 1
fi
if ! kill -0 "$SRV_PID" 2>/dev/null; then
  echo "  启动失败：gesture_server pid=$SRV_PID 已退出" >&2
  tail -8 "$LOGDIR/gesture_server.log" >&2
  exit 1
fi

IP=$(hostname -I 2>/dev/null | awk '{print $1}')
echo "  ok -> http://${IP:-<board-ip>}:$PORT/ (pid=$SRV_PID)"
echo "== 启动完成 =="
exit 0