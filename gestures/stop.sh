#!/bin/bash
# stop-gesture —— 安全关闭 Gemini335 手势检测栈
#   server  : <PROJ>/gesture_server.py
#   grabber : <PROJ>/orbbec_sdk/tests/sdk_shm_grabber
# 设计要点：
#   1) 路径按脚本自身位置推导，项目整体搬迁不用改脚本
#   2) 白名单精确匹配（cmdline 第二参数 / 可执行文件真实路径），不用 pkill -f 模糊匹配
#   3) SIGTERM 优雅退出，超时 5s 再 SIGKILL
#   4) 释放 8080 与 /dev/shm/orbbec_frame
#   5) 幂等：没有进程在跑也返回 0
#   6) --keep-camera 只关服务、按设计保留 grabber，此时 grabber 残留不算失败
set -u

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PROJ=$(cd "$SCRIPT_DIR/.." && pwd)
SERVER_SCRIPT="$PROJ/gesture_server.py"
GRABBER_BIN="$PROJ/orbbec_sdk/tests/sdk_shm_grabber"
SHM_FILE=/dev/shm/orbbec_frame
PORT=8080
GRACE_SEC=5

usage() {
  cat <<'EOT'
用法: stop-gesture [选项]
  无参数          关闭 grabber + gesture_server，释放 8080 与 /dev/shm
  --keep-camera   只关 gesture_server，保留相机取流 grabber（相机继续占用）
  --dry-run, -n   只列出将被关闭的进程，不实际执行
  -h, --help      显示本帮助

退出码: 0=已干净  1=仍有意外残留  2=参数错误
EOT
}

DRY=0
KEEP_CAM=0
for a in "$@"; do
  case "$a" in
    --dry-run|-n) DRY=1 ;;
    --keep-camera) KEEP_CAM=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $a" >&2; usage >&2; exit 2 ;;
  esac
done

# 只匹配「python 解释器 + 脚本绝对路径」的进程，避免误杀 grep/vim/其他同名脚本
find_server_pids() {
  local d pid cmd first second base resolved
  for d in /proc/[0-9]*; do
    pid=${d#/proc/}
    [ "$pid" = "$$" ] && continue
    [ -r "$d/cmdline" ] || continue
    cmd=$(tr '\0' '\n' < "$d/cmdline" 2>/dev/null) || continue
    [ -n "$cmd" ] || continue
    first=$(printf '%s\n' "$cmd" | sed -n '1p')
    second=$(printf '%s\n' "$cmd" | sed -n '2p')
    base=$(basename -- "$first")
    case "$base" in
      python|python3|python3.*|python.*)
        [ -n "$second" ] || continue
        case "$second" in -*) continue ;; esac
        # 绝对路径直接比；相对路径按进程 cwd 解析（兼容 python3 gesture_server.py 启动）
        case "$second" in
          /*) resolved="$second" ;;
          *)  resolved=$(readlink -f "/proc/$pid/cwd/$second" 2>/dev/null) ;;
        esac
        [ "$resolved" = "$SERVER_SCRIPT" ] && printf '%s\n' "$pid"
        ;;
    esac
  done
}

# 用 /proc/<pid>/exe 的真实路径匹配，拷贝/重命名的同名文件不会被误杀
find_grabber_pids() {
  local d pid exe
  for d in /proc/[0-9]*; do
    pid=${d#/proc/}
    [ "$pid" = "$$" ] && continue
    exe=$(readlink -f "$d/exe" 2>/dev/null) || continue
    [ "$exe" = "$GRABBER_BIN" ] && printf '%s\n' "$pid"
  done
}

stop_pid() {
  local pid=$1 label=$2 i=0
  if [ "$DRY" = 1 ]; then
    echo "  [dry-run] 将关闭 $label pid=$pid ($(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null))"
    return 0
  fi
  if ! kill -TERM "$pid" 2>/dev/null; then
    echo "  $label pid=$pid 已不存在"
    return 0
  fi
  while [ $i -lt $((GRACE_SEC * 5)) ]; do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.2
    i=$((i + 1))
  done
  if kill -0 "$pid" 2>/dev/null; then
    echo "  $label pid=$pid ${GRACE_SEC}s 未退出 -> SIGKILL"
    kill -KILL "$pid" 2>/dev/null
    sleep 0.5
  else
    echo "  $label pid=$pid 优雅退出"
  fi
}

port_listeners() {
  ss -ltnp 2>/dev/null | awk -v p=":$PORT\$" '$4 ~ p'
}

echo "== 关闭手势栈 (port=$PORT) =="

SERVER_PIDS=$(find_server_pids)
GRABBER_PIDS=$(find_grabber_pids)

if [ -n "$SERVER_PIDS" ]; then
  echo "[1] gesture_server"
  for p in $SERVER_PIDS; do stop_pid "$p" gesture_server; done
else
  echo "[1] gesture_server: 未在运行"
fi

if [ "$KEEP_CAM" = 1 ]; then
  echo "[2] sdk_shm_grabber: --keep-camera，跳过（相机仍被占用）"
elif [ -n "$GRABBER_PIDS" ]; then
  echo "[2] sdk_shm_grabber"
  for p in $GRABBER_PIDS; do stop_pid "$p" sdk_shm_grabber; done
else
  echo "[2] sdk_shm_grabber: 未在运行"
fi

if [ "$DRY" = 1 ]; then
  echo "== dry-run 结束，未做任何改动 =="
  exit 0
fi

# 等内核把 fd 收干净
sleep 0.5

RESULT=0

echo "[3] 端口检查"
LEFT=$(port_listeners)
if [ -n "$LEFT" ]; then
  echo "  仍被占用:"
  echo "$LEFT" | sed 's/^/    /'
  RESULT=1
else
  echo "  $PORT 已释放"
fi

echo "[4] 共享内存"
if [ -e "$SHM_FILE" ]; then
  if [ "$KEEP_CAM" = 1 ]; then
    echo "  $SHM_FILE 保留（--keep-camera）"
  elif [ -n "$(find_grabber_pids)" ]; then
    echo "  $SHM_FILE 保留（grabber 仍在运行）"
  else
    rm -f "$SHM_FILE" && echo "  $SHM_FILE 已删除"
  fi
else
  echo "  $SHM_FILE 不存在"
fi

echo "[5] 残留复查"
SERVER_LEFT=$(find_server_pids)
GRABBER_LEFT=$(find_grabber_pids)
if [ -n "$SERVER_LEFT" ]; then
  echo "  仍有 gesture_server pid:$(echo $SERVER_LEFT)"
  RESULT=1
fi
if [ -n "$GRABBER_LEFT" ]; then
  if [ "$KEEP_CAM" = 1 ]; then
    echo "  grabber 按 --keep-camera 保留 pid:$(echo $GRABBER_LEFT)（预期行为）"
  else
    echo "  仍有 sdk_shm_grabber pid:$(echo $GRABBER_LEFT)"
    RESULT=1
  fi
fi
if [ -z "$SERVER_LEFT" ] && { [ -z "$GRABBER_LEFT" ] || [ "$KEEP_CAM" = 1 ]; }; then
  echo "  无异常残留"
fi

if [ "$RESULT" = 0 ]; then
  echo "== 完成：手势栈已按要求关闭 =="
else
  echo "== 完成，但有意外残留，请检查上面输出 ==" >&2
fi
exit $RESULT