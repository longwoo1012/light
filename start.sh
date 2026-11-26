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
setsid python3 "$SERVER" > "$LOGDIR/gesture_server.log" 2>&1 < /dev/null &
sleep 3

if ss -ltn 2>/dev/null | grep -q ":$PORT "; then
  IP=$(hostname -I 2>/dev/null | awk '{print $1}')
  echo "  ok -> http://${IP:-<board-ip>}:$PORT/"
  echo "== 启动完成 =="
  exit 0
else
  echo "  端口 $PORT 未监听，看日志: $LOGDIR/gesture_server.log" >&2
  tail -5 "$LOGDIR/gesture_server.log" >&2
  exit 1
fi