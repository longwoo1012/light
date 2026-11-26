#!/usr/bin/env python3
"""构建 gestures/v0.2 baseline（语音字幕集成版）。

产物：
  gestures/v0.2/           目录存档（含 MANIFEST.txt + rollback.sh + 源码/二进制）
  gestures/v0.2.tar.gz     整包快照

可重复执行：覆盖同名文件，md5 每次按当前工作副本重算。
"""
import hashlib
import io
import os
import shutil
import subprocess
import sys

PROJ = "/userdata/rdkstudio/projects/gemini335-gesture"
V = os.path.join(PROJ, "gestures", "v0.2")
TAR = os.path.join(PROJ, "gestures", "v0.2.tar.gz")

# (源文件, 存档内相对路径, 是否可执行)
FILES = [
    ("gesture_server.py", "gesture_server.py", False),
    ("asr_worker.py", "asr_worker.py", False),
    ("gesture_rules.py", "gesture_rules.py", False),
    ("patch_asr.py", "patch_asr.py", False),
    ("start.sh", "start.sh", True),
    ("orbbec_sdk/tests/sdk_shm_grabber.cpp", "sdk_shm_grabber.cpp", False),
    ("orbbec_sdk/tests/sdk_shm_grabber", "bin/sdk_shm_grabber", True),
]

ROLLBACK = '''#!/bin/bash
# 回滚到 v0.2 baseline（语音字幕集成版）并重启服务
# 路径全部按脚本自身位置推导，项目整体搬迁后仍可用
set -e

V02_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PROJ=$(cd "$V02_DIR/../.." && pwd)

"$PROJ/gestures/stop.sh" >/dev/null 2>&1 || true
sleep 1

cp -f "$V02_DIR/gesture_server.py" "$PROJ/gesture_server.py"
cp -f "$V02_DIR/asr_worker.py"     "$PROJ/asr_worker.py"
cp -f "$V02_DIR/gesture_rules.py"  "$PROJ/gesture_rules.py"
cp -f "$V02_DIR/patch_asr.py"      "$PROJ/patch_asr.py"
cp -f "$V02_DIR/start.sh"          "$PROJ/start.sh"
chmod +x "$PROJ/start.sh"

cp -f "$V02_DIR/sdk_shm_grabber.cpp" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber.cpp"
cp -f "$V02_DIR/bin/sdk_shm_grabber" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber"
chmod +x "$PROJ/orbbec_sdk/tests/sdk_shm_grabber"

# 拷贝回来的二进制可能带旧 RUNPATH，重新指向项目内 lib
if command -v patchelf >/dev/null 2>&1; then
  patchelf --set-rpath "$PROJ/orbbec_sdk/lib" "$PROJ/orbbec_sdk/tests/sdk_shm_grabber" 2>/dev/null || true
fi

"$PROJ/start.sh"

echo "rolled back to v0.2:"
python3 -c "import urllib.request;print(urllib.request.urlopen('http://127.0.0.1:8080/stats',timeout=5).read().decode())" 2>/dev/null || echo "(stats 读取失败，看 logs/gesture_server.log)"
python3 -c "import urllib.request;print(urllib.request.urlopen('http://127.0.0.1:8080/asr',timeout=5).read().decode())" 2>/dev/null || true
'''


def md5(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    os.makedirs(os.path.join(V, "bin"), exist_ok=True)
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
        f"  {name:<28} {m}  {size:>8} B" for name, m, size in rows)

    manifest = f'''=== 手势检测 + 语音字幕 Baseline v0.2 ===
日期: 2026-12-06
父基线: v0.1 (2026-12-05, gestures/v0.1)
状态: 已验证可用（SDK 抓流 + MediaPipe CPU 推理 + MJPEG + 常驻 ASR 字幕）

相对 v0.1 的变化:
  + asr_worker.py   常驻 ASR 线程：DJI Mic -> 16k 单声道 -> asr.hbm -> 中文
                    模型单次加载常驻（BPU core 0），arecord 流式采集 3s/段，
                    自适应能量门限过滤静音（避免静音幻觉），结果保留 8s
  + gesture_server.py 底部中文字幕条（PIL + Noto Sans CJK，缓存重排）
                      新增 GET /asr；网页底部同步显示语音文本
  + patch_asr.py    对 gesture_server.py 的 8 处精确补丁（可重放，幂等）
  + start.sh        启动方式统一走 start.sh（含 stop.sh 配套）

架构:
  C++ SDK 抓流端 (1280x720 MJPG, ~29.96fps)
    -> POSIX 共享内存 /dev/shm/orbbec_frame (64B header + JPEG, 原子 seq)
    -> Python 三线程服务 (reader / inference / render) + ASR 线程(asr)
    -> MJPEG HTTP 0.0.0.0:8080

语音链路:
  DJI Mic RX (USB 声卡 card 1, 48kHz 立体声)
    -> arecord 流式采集 -> 重采样 16kHz 单声道
    -> 能量门限 (SILENCE_RMS=0.012, 自适应底噪 x2.5)
    -> asr.hbm (/opt/hobot/model/s600/basic/asr.hbm, 345MB, 3503 词表)
    -> 每段 (30000 samples / 1.875s) 时间片推理 -> 文本

环境版本:
  Python 3.12.3, mediapipe 0.10.18, protobuf 4.25.9,
  opencv-python 4.11.0, numpy 1.26.4, pillow 10.2.0, scipy 1.17.1
  hbm_runtime (UCP 3.13.6 / DNN 4.7.5 HBRT)
  相机: Orbbec Gemini 335 (SN CP0T9630015D, USB3.2)

实测指标 (无手场景, ASR 常驻线程运行中):
  grab_fps 29.96 | render_fps 29.74 | infer_fps 31.65 | latency 29.0ms
  ASR: 模型加载完成后 ready=true, 每段推理约 27ms

端点:
  /          监控页面（含底部语音字幕条）
  /stream    MJPEG 流（画面底部有字幕条）
  /snapshot  单帧 JPEG（含字幕条）
  /stats     指标 JSON
  /asr       语音状态 JSON: text/raw/ts/rms/speaking/chunks/infer_ms/ready/error

启动:
  cd {PROJ} && ./start.sh
停止:
  cd {PROJ} && ./gestures/stop.sh
回滚:
  bash gestures/v0.2/rollback.sh

文件 (md5 + size):
{file_tbl}

已知限制:
  1. 分段延迟：3s 一段，字幕出现比说话晚 3~4s
  2. 模型精度：官方样例 chi_sound.wav 实测有错字
     ("模型/过程/通义千问" 均识别偏差)，与官方 asr.py 预处理结果完全一致，
     属模型本身水平，非管线问题
  3. 麦克风独占：ASR 线程常驻占用 plughw:1,0，手动跑 asr_live.py 需先停服务
  4. 静音门限固定阈值 0.012，环境噪声大时需上调
'''

    mp = os.path.join(V, "MANIFEST.txt")
    io.open(mp, "w", encoding="utf-8").write(manifest)

    if os.path.exists(TAR):
        os.remove(TAR)
    subprocess.run(["tar", "czf", TAR, "-C", os.path.join(PROJ, "gestures"), "v0.2"],
                   check=True)

    print("BUILT")
    for name, m, size in rows:
        print(f"  {name:<28} {m}  {size}")
    print(f"  MANIFEST.txt                 {md5(mp)}  {os.path.getsize(mp)}")
    print(f"  rollback.sh                  {md5(rb)}  {os.path.getsize(rb)}")
    print(f"  tar                          {md5(TAR)}  {os.path.getsize(TAR)}")


if __name__ == "__main__":
    main()