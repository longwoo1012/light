#!/usr/bin/env python3
"""构建 gestures/v0.3 baseline（paraformer + P0/P1/P2 优化版）。

产物：
  gestures/v0.3/           目录存档（含 MANIFEST.txt + rollback.sh + 源码/二进制）
  gestures/v0.3.tar.gz     整包快照

可重复执行：覆盖同名文件，md5 每次按当前工作副本重算。
"""
import hashlib
import io
import os
import shutil
import subprocess
import sys

PROJ = "/userdata/rdkstudio/projects/gemini335-gesture"
V = os.path.join(PROJ, "gestures", "v0.3")
TAR = os.path.join(PROJ, "gestures", "v0.3.tar.gz")

# (源文件, 存档内相对路径, 是否可执行)
FILES = [
    ("gesture_server.py", "gesture_server.py", False),
    ("asr_worker.py", "asr_worker.py", False),
    ("gesture_rules.py", "gesture_rules.py", False),
    ("patch_asr.py", "patch_asr.py", False),
    ("patch_asr_engine.py", "patch_asr_engine.py", False),
    ("start.sh", "start.sh", True),
    ("third_party/shims/librosa.py", "third_party/shims/librosa.py", False),
    ("orbbec_sdk/tests/sdk_shm_grabber.cpp", "sdk_shm_grabber.cpp", False),
    ("orbbec_sdk/tests/sdk_shm_grabber", "bin/sdk_shm_grabber", True),
]

ROLLBACK = '''#!/bin/bash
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
'''

HEAD = '''=== 手势检测 + 语音字幕 Baseline v0.3 ===
日期: 2026-12-06
父基线: v0.2 (2026-12-06, gestures/v0.2)
状态: 已验证可用（main 9226d83：SDK 抓流 + MediaPipe CPU 手势 + MJPEG + paraformer 实时字幕）

相对 v0.2 的变化:
  + ASR 引擎切换  默认 paraformer（funasr_onnx，ONNX CPU quantize，/opt/models/paraformer-zh 228MB）
                  ASR_ENGINE=hbm 可回退官方 asr.hbm（BPU，即 v0.2 行为）
  + P0 抗噪/短句  自适应 VAD：底噪取 45s 窗口 P10 x1.6（下限 SILENCE_RMS=0.012，滞回 0.85）
                  子帧确认 CONFIRM_FRAMES=2 x SUBFRAME_SEC=0.25s
                  静音回合结算 SILENCE_RESET_SEC=1.2s；句尾补识别 MIN_UTT_SEC=0.30s
                  单字低能量幻觉过滤 JUNK_RMS=0.020
  + P1 拼接去重   窗口 CHUNK_SEC=3s / 步进 HOP_SEC=0.75s
                  跨窗按尾部重叠对齐（MIN_OVERLAP=2，difflib.SequenceMatcher），不再整句堆叠
                  无标点文本按 7~16 字插入停顿（PUNC_MIN_SEG / PUNC_MAX_SEG）
  + P2 字幕体验   预览步进 PREVIEW_HOP_SEC=0.25s；首次推理门槛 MIN_ASR_SEC=0.40s
                  推理最小间隔 INFER_MIN_INTERVAL=0.40s（避免细步进翻倍推理）
                  字幕 HOLD_SEC=8.0 保留 + FADE_SEC=1.5 淡出，长句按停顿折行
  + /asr 新增     final / first_text_ms / age / dbg 字段
  + third_party/shims/librosa.py   funasr_onnx 的 librosa 轻量替身（免 numba/scikit-learn）
  + patch_asr_engine.py            引擎切换补丁（幂等）
  + start.sh                       同步 P0 版启动逻辑

架构:
  C++ SDK 抓流端 (1280x720 MJPG, ~29.96fps)
    -> POSIX 共享内存 /dev/shm/orbbec_frame (64B header + JPEG, 原子 seq)
    -> Python 三线程服务 (reader / inference / render) + ASR 线程(asr)
    -> MJPEG HTTP 0.0.0.0:8080

语音链路:
  DJI Mic RX (USB 声卡 card 1 "Rx", 48kHz 立体声)
    -> arecord 单条常驻流（无设备时曾 3 次/s 忙等重试，已随设备就位退出）
    -> 重采样 16kHz 单声道
    -> VAD（自适应底噪 + 子帧确认）
    -> paraformer-zh (ONNX CPU quantize) / 或 ASR_ENGINE=hbm 走 asr.hbm
    -> 3s 窗口 / 0.75s 步进 -> 尾部重叠对齐去重 -> 字幕

环境版本:
  Python 3.12.3, mediapipe 0.10.18, protobuf 4.25.9,
  opencv-python 4.11.0, numpy 1.26.4, pillow 10.2.0, scipy 1.17.1
  funasr_onnx (paraformer-zh) / hbm_runtime (UCP 3.13.6 / DNN 4.7.5 HBRT)
  相机: Orbbec Gemini 335 (SN CP0T9630015D, USB3.2)

实测指标 (2026-12-06 20:4x, main 9226d83, 无手场景, ASR 常驻):
  grab 29.96 fps | infer 37.0 fps | render 29.8 fps | latency 26.9 ms
  ASR: first_text_ms 284~286 ms（真人语音实测）, chunks ~4/s, infer_ms 48.7
  资源: gesture_server ≈134% 单核, RSS ≈908 MB, 63 线程; grabber ≈1%; arecord ≈0%

端点:
  /          监控页面（含底部语音字幕条）
  /stream    MJPEG 流（画面底部有字幕条）
  /snapshot  单帧 JPEG（含字幕条）
  /stats     指标 JSON
  /asr       语音状态 JSON: text/raw/ts/rms/speaking/chunks/infer_ms/ready/error
             + final/first_text_ms/age/dbg

启动:
  cd {PROJ} && ./start.sh
停止:
  cd {PROJ} && ./gestures/stop.sh
回滚:
  bash gestures/v0.3/rollback.sh

文件 (md5 + size):
'''

TAIL = '''
已知限制:
  1. 麦克风需二次枚举：DJI Mic RX 首次枚举可能只暴露厂商接口
     (dmesg: config 1 has an invalid interface number: 6 but max is 3)，
     需重插一次 + snd-usb-audio 绑定后才出现 card 1；本内核不会自动加载该模块
  2. 识别精度：paraformer quantize 在低信噪比（rms≈0.01）下仍有错字
  3. 延迟：首字实测 ~285ms（预览），终稿受 1.2s 静音结算影响略晚 1~2s
  4. 麦克风独占：ASR 线程常驻占用 plughw:1,0，手动跑 asr_live.py 需先停服务
  5. CPU：MediaPipe CPU 推理 + MJPEG 渲染常驻约 1.3 个核
'''

def md5(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()

def main():
    os.makedirs(os.path.join(V, "bin"), exist_ok=True)
    os.makedirs(os.path.join(V, "third_party", "shims"), exist_ok=True)
    rows = []
    for src, dst, exe in FILES:
        s = os.path.join(PROJ, src)
        d = os.path.join(V, dst)
        if not os.path.isfile(s):
            print(f"MISSING {src}")
            sys.exit(1)
        shutil.copy2(s, d)
        if exe:
            os.chmod(d, 0o755)
        rows.append((dst, md5(d), os.path.getsize(d)))

    rb = os.path.join(V, "rollback.sh")
    io.open(rb, "w", encoding="utf-8", newline="\n").write(ROLLBACK)
    os.chmod(rb, 0o755)

    file_tbl = "\n".join(
        f"  {name:<34} {m}  {size:>8} B" for name, m, size in rows)

    manifest = HEAD.format(PROJ=PROJ) + file_tbl + TAIL

    mp = os.path.join(V, "MANIFEST.txt")
    io.open(mp, "w", encoding="utf-8").write(manifest)

    if os.path.exists(TAR):
        os.remove(TAR)
    subprocess.run(["tar", "czf", TAR, "-C", os.path.join(PROJ, "gestures"), "v0.3"],
                   check=True)

    print("BUILT")
    for name, m, size in rows:
        print(f"  {name:<34} {m}  {size}")
    print(f"  MANIFEST.txt                       {md5(mp)}  {os.path.getsize(mp)}")
    print(f"  rollback.sh                        {md5(rb)}  {os.path.getsize(rb)}")
    print(f"  tar                                {md5(TAR)}  {os.path.getsize(TAR)}")

if __name__ == "__main__":
    main()