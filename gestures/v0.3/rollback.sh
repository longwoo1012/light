#!/bin/bash
# 回滚到 v0.3 baseline（paraformer + P0/P1/P2 优化版）并重启服务
# 路径全部按脚本自身位置推导，项目整体搬迁后仍可用
set -e

V03_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PROJ=$(cd "$V03_DIR/../.." && pwd)

"$PROJ/gestures/stop.sh" >/dev/null 2>&1 || true
sleep 1

cp -f "$V03_DIR/gesture_server.py" "$PROJ/gesture_server.py"
cp -f "$V03_DIR/asr_worker.py"     "$PROJ/asr_worker.py"
cp -f "$V03_DIR/gesture_rules.py"  "$PROJ/gesture_rules.py"
cp -f "$V03_DIR/patch_asr.py"      "$PROJ/patch_asr.py"
cp -f "$V03_DIR/patch_asr_engine.py" "$PROJ/patch_asr_engine.py"
cp -f "$V03_DIR/start.sh"          "$PROJ/start.sh"
chmod +x "$PROJ/start.sh"

mkdir -p "$PROJ/third_party/shims"
cp -f "$V03_DIR/third_party/shims/librosa.py" "$PROJ/third_party/shims/librosa.py"

cp -f "$V03_DIR/sdk_shm_grabber.cpp" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber.cpp"
cp -f "$V03_DIR/bin/sdk_shm_grabber" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber"
chmod +x "$PROJ/orbbec_sdk/tests/sdk_shm_grabber"

# 拷贝回来的二进制可能带旧 RUNPATH，重新指向项目内 lib
if command -v patchelf >/dev/null 2>&1; then
  patchelf --set-rpath "$PROJ/orbbec_sdk/lib" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber" 2>/dev/null || true
fi

"$PROJ/start.sh"

echo "rolled back to v0.3:"
python3 -c "import urllib.request;print(urllib.request.urlopen('http://127.0.0.1:8080/stats',timeout=5).read().decode())" 2>/dev/null || echo "(stats 读取失败，看 logs/gesture_server.log)"
python3 -c "import urllib.request;print(urllib.request.urlopen('http://127.0.0.1:8080/asr',timeout=5).read().decode())" 2>/dev/null || true
