#!/usr/bin/env python3
"""两个 ASR 引擎对照测试：asr.hbm (BPU) vs Paraformer (ONNX/CPU)。

用法：
  PYTHONPATH=third_party/shims python3 asr_compare.py a.wav b.wav
  ... --ref "参考文本" --max-sec 20

输出每个引擎的识别文本、耗时、RTF；给了 --ref 时同时算字符错误率 CER。
"""
import argparse
import sys
import time
import wave
from math import gcd

import numpy as np
from scipy.signal import resample_poly

sys.path.insert(0, "third_party/shims")
PARA_DIR = "/opt/models/paraformer-zh"
REF_DEFAULT = "我是来自阿里云的大规模语言模型我叫通义千问"


def load16k(path, max_sec=None):
    with wave.open(path, "rb") as w:
        sr, ch = w.getframerate(), w.getnchannels()
        n = w.getnframes()
        if max_sec:
            n = min(n, int(sr * max_sec))
        raw = w.readframes(n)
    x = np.frombuffer(raw, dtype="<i2").astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    if sr != 16000:
        g = gcd(sr, 16000)
        x = resample_poly(x, 16000 // g, sr // g).astype(np.float32)
    return x


def cer(ref, hyp):
    ref, hyp = list(ref), list(hyp)
    d = np.zeros((len(ref) + 1, len(hyp) + 1), dtype=np.int32)
    d[:, 0] = np.arange(len(ref) + 1)
    d[0, :] = np.arange(len(hyp) + 1)
    for i in range(1, len(ref) + 1):
        for j in range(1, len(hyp) + 1):
            d[i, j] = min(d[i - 1, j] + 1, d[i, j - 1] + 1,
                          d[i - 1, j - 1] + (ref[i - 1] != hyp[j - 1]))
    return float(d[len(ref), len(hyp)]) / max(1, len(ref))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("wavs", nargs="+")
    ap.add_argument("--ref", default=None)
    ap.add_argument("--max-sec", type=float, default=None)
    ap.add_argument("--skip-hbm", action="store_true")
    ap.add_argument("--skip-para", action="store_true")
    a = ap.parse_args()

    hbm = para = None
    if not a.skip_hbm:
        print("[load] asr.hbm (BPU)...", flush=True)
        t0 = time.time()
        import asr_worker
        hbm = asr_worker._Engine()
        print(f"[load] asr.hbm {time.time()-t0:.1f}s", flush=True)
    if not a.skip_para:
        print("[load] Paraformer (CPU/ONNX)...", flush=True)
        t0 = time.time()
        from funasr_onnx import Paraformer
        para = Paraformer(PARA_DIR, batch_size=1, quantize=True)
        print(f"[load] Paraformer {time.time()-t0:.1f}s", flush=True)

    for path in a.wavs:
        x = load16k(path, a.max_sec)
        dur = len(x) / 16000.0
        print(f"\n=== {path}  {dur:.2f}s ===", flush=True)
        ref = a.ref
        if ref is None and "chi_sound" in path:
            ref = REF_DEFAULT
        if hbm is not None:
            t = time.time()
            txt = hbm.transcribe(x)
            dt = time.time() - t
            line = f"hbm   : {txt}\n        {dt:.2f}s RTF={dt/dur:.3f}"
            if ref:
                line += f"  CER={cer(ref, txt.replace(' ', '')):.3f}"
            print(line, flush=True)
        if para is not None:
            t = time.time()
            out = para(x)
            dt = time.time() - t
            txt = out[0]["preds"][0] if isinstance(out, list) and isinstance(out[0], dict) else str(out)
            line = f"para  : {txt}\n        {dt:.2f}s RTF={dt/dur:.3f}"
            if ref:
                line += f"  CER={cer(ref, txt):.3f}"
            print(line, flush=True)


if __name__ == "__main__":
    main()