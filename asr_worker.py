#!/usr/bin/env python3
"""ASR 常驻工作线程：DJI Mic -> 16k 单声道 -> asr.hbm -> 中文文本

设计要点：
  - 模型只加载一次，常驻复用（BPU core 0），避免每段重复初始化 345MB 模型
  - arecord 常驻流式采集，按 CHUNK_SEC 切段，段间无进程启停空隙
  - 能量门限（自适应底噪）过滤静音，避免模型在静音/噪声上输出幻觉文本
  - 识别结果保留 HOLD_SEC 秒后自动清空，供渲染线程读取

对外接口：
  start()      启动后台线程（幂等）
  get_state()  取当前状态快照 dict
"""
import json
import os
import subprocess
import sys
import threading
import time
from math import gcd

import numpy as np
from scipy.signal import resample_poly

PROJ = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(PROJ, "third_party", "shims"))

# paraformer: Paraformer ONNX/CPU（方案B，默认） | hbm: 官方 asr.hbm（BPU，v0.2 行为）
ENGINE = os.environ.get("ASR_ENGINE", "paraformer")
PARA_DIR = os.environ.get("ASR_PARA_DIR", "/opt/models/paraformer-zh")
MODEL = "/opt/hobot/model/s600/basic/asr.hbm"
VOCAB = "/app/res/labels/vocab.json"
DEVICE = "plughw:1,0"
SR = 48000
CHANNELS = 2
TARGET = 16000
MAXLEN = 30000            # 模型固定输入 1.875s @16k，长音频按段推理
CHUNK_SEC = 3
HOLD_SEC = 8.0
SILENCE_RMS = 0.012       # 实测底噪约 0.006，语音明显高于此值
SPECIAL = ("<pad>", "<s>", "</s>", "<unk>")

_lock = threading.Lock()
_state = {
    "engine": ENGINE,
    "text": "", "raw": "", "ts": 0.0, "rms": 0.0, "speaking": False,
    "chunks": 0, "infer_ms": 0.0, "error": "", "ready": False,
}
_thread = None


def get_state():
    with _lock:
        st = dict(_state)
    if st["text"] and time.time() - st["ts"] > HOLD_SEC:
        st["text"] = ""
    return st


def _clean(s):
    for sp in SPECIAL:
        s = s.replace(sp, "")
    s = s.replace("|", "")
    s = " ".join(s.split())
    return s.strip()


class _ParaEngine:
    """Paraformer (ONNX/CPU)，与 _Engine 同接口：transcribe(x) -> 文本。

    直接吃整段 16k 单声道 float32，模型内部处理分帧与 LFR；
    实测 RTF 约 0.03~0.05，3s 音频约 0.1~0.2s。
    """

    def __init__(self):
        from funasr_onnx import Paraformer
        self.m = Paraformer(PARA_DIR, batch_size=1, quantize=True)

    def transcribe(self, x):
        out = self.m(np.asarray(x, dtype=np.float32))
        if isinstance(out, list) and out and isinstance(out[0], dict):
            preds = out[0].get("preds")
            if isinstance(preds, (list, tuple)):
                return str(preds[0]).strip()
            return str(preds or "").strip()
        return str(out).strip()


def _build_engine():
    return _Engine() if ENGINE == "hbm" else _ParaEngine()


class _Engine:
    def __init__(self):
        import hbm_runtime
        self.m = hbm_runtime.HB_HBMRuntime(MODEL)
        self.name = self.m.model_names[0]
        self.out = self.m.output_names[self.name][0]
        try:
            self.m.set_scheduling_params(priority={self.name: 0},
                                         bpu_cores={self.name: [0]})
        except Exception as e:
            print("[asr] scheduling warn:", e, flush=True)
        with open(VOCAB, encoding="utf-8-sig") as f:
            d = json.load(f)
        self.id2tok = {v: k for k, v in d.items()}

    def transcribe(self, x):
        """x: float32 mono @16k -> 文本"""
        parts = []
        for i in range(0, len(x), MAXLEN):
            seg = x[i:i + MAXLEN]
            if len(seg) < MAXLEN:
                seg = np.concatenate([seg, np.zeros(MAXLEN - len(seg), np.float32)])
            t = ((seg - seg.mean()) / np.sqrt(seg.var() + 1e-5)).astype(np.float32)[None, :]
            o = self.m.run(t)[self.name]
            pred = np.argmax(o[self.out], axis=-1)[0]
            parts.append("".join(self.id2tok.get(int(k), "") for k in pred))
        return _clean(" ".join(parts))


def _open_stream():
    return subprocess.Popen(
        ["arecord", "-q", "-D", DEVICE, "-f", "S16_LE", "-r", str(SR),
         "-c", str(CHANNELS), "-t", "raw"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)


def _read_exact(stream, n):
    buf = b""
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            break
        buf += chunk
    return buf


def _decode(raw):
    x = np.frombuffer(raw, dtype="<i2").astype(np.float32) / 32768.0
    if CHANNELS > 1:
        x = x.reshape(-1, CHANNELS).mean(axis=1)
    if SR != TARGET:
        g = gcd(SR, TARGET)
        x = resample_poly(x, TARGET // g, SR // g).astype(np.float32)
    return x


def _loop():
    frame_bytes = SR * CHUNK_SEC * CHANNELS * 2
    eng = None
    floor = 0.006
    proc = None
    while True:
        try:
            if eng is None:
                eng = _build_engine()
                print(f"[asr] engine={ENGINE}", flush=True)
                with _lock:
                    _state["ready"] = True
            if proc is None or proc.poll() is not None:
                proc = _open_stream()
                print("[asr] arecord stream opened", flush=True)
            raw = _read_exact(proc.stdout, frame_bytes)
            if len(raw) < frame_bytes:
                proc.kill()
                proc = None
                time.sleep(0.3)
                continue
            x = _decode(raw)
            rms = float(np.sqrt((x ** 2).mean()))
            thr = max(SILENCE_RMS, floor * 2.5)
            speaking = rms > thr
            if not speaking:
                floor = floor * 0.98 + rms * 0.02
            with _lock:
                _state["rms"] = round(rms, 4)
                _state["speaking"] = speaking
                _state["chunks"] += 1
                _state["error"] = ""
            if not speaking:
                continue
            t1 = time.time()
            txt = eng.transcribe(x)
            dt = (time.time() - t1) * 1000.0
            with _lock:
                _state["infer_ms"] = round(dt, 1)
                _state["raw"] = txt
                if txt:
                    _state["text"] = txt
                    _state["ts"] = time.time()
        except Exception as e:
            with _lock:
                _state["error"] = f"{type(e).__name__}: {e}"
            print("[asr] err:", e, flush=True)
            try:
                if proc is not None:
                    proc.kill()
            except Exception:
                pass
            proc = None
            time.sleep(1.0)


def start():
    global _thread
    if _thread is None or not _thread.is_alive():
        _thread = threading.Thread(target=_loop, daemon=True, name="asr")
        _thread.start()
    return _thread


if __name__ == "__main__":
    start()
    try:
        while True:
            time.sleep(0.5)
            st = get_state()
            print(json.dumps(st, ensure_ascii=False), flush=True)
    except KeyboardInterrupt:
        pass