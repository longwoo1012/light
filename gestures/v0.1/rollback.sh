#!/bin/bash
# 回滚到 v0.1 baseline 并重启服务
# 路径全部按脚本自身位置推导，项目整体搬迁后仍可用
set -e

V01_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PROJ=$(cd "$V01_DIR/../.." && pwd)

"$PROJ/gestures/stop.sh" >/dev/null 2>&1 || true
sleep 1

cp -f "$V01_DIR/gesture_server.py" "$PROJ/gesture_server.py"
cp -f "$V01_DIR/sdk_shm_grabber.cpp" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber.cpp"
cp -f "$V01_DIR/bin/sdk_shm_grabber" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber"
chmod +x "$PROJ/orbbec_sdk/tests/sdk_shm_grabber"

# 拷贝回来的二进制可能带旧 RUNPATH，重新指向项目内 lib
if command -v patchelf >/dev/null 2>&1; then
  patchelf --set-rpath "$PROJ/orbbec_sdk/lib" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber" 2>/dev/null || true
fi

"$PROJ/start.sh"

echo "rolled back to v0.1:"
python3 -c "import urllib.request;print(urllib.request.urlopen('http://127.0.0.1:8080/stats',timeout=5).read().decode())" 2>/dev/null || echo "(stats 读取失败，看 logs/gesture_server.log)"