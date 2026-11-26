#!/usr/bin/env python3
"""离线回放：把 wav 按 CHUNK_SEC/HOP_SEC 过一遍 ASR 拼接管线，与整段识别对照。

用法: python3 tests/asr_replay_test.py media/dji_live.wav
"""
import os, sys, time, wave
import numpy as np

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJ)
import asr_worker as W


def load16k(path):
    with wave.open(path) as f:
        sr, ch, n = f.getframerate(), f.getnchannels(), f.getnframes()
        x = np.frombuffer(f.readframes(n), dtype="<i2").astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    if sr != 16000:
        from scipy.signal import resample_poly
        from math import gcd
        g = gcd(sr, 16000)
        x = resample_poly(x, 16000 // g, sr // g).astype(np.float32)
    return x


def main(path):
    x = load16k(path)
    eng = W._build_engine()
    win = int(16000 * W.CHUNK_SEC)
    hop = int(16000 * W.HOP_SEC)
    t0 = time.time()
    acc = ""
    steps = []
    first_text_at = None
    for s in range(0, max(1, len(x) - win + 1), hop):
        seg = x[s:s + win]
        if len(seg) < win:
            seg = np.concatenate([seg, np.zeros(win - len(seg), np.float32)])
        t1 = time.time()
        raw = W._dedupe_tail(W._clean(eng.transcribe(seg)))
        dt = (time.time() - t1) * 1000
        acc = W._merge_text(acc, raw)
        if acc and first_text_at is None:
            first_text_at = s / 16000.0
        steps.append((round(s / 16000.0, 1), raw, round(dt, 1), acc))
    total = time.time() - t0
    print(f"== {os.path.basename(path)} {len(x)/16000:.2f}s  window={W.CHUNK_SEC}s hop={W.HOP_SEC}s ==")
    for t, raw, dt, acc in steps:
        print(f"[{t:5.1f}s] {dt:5.1f}ms raw={raw}")
    print("-- merged --")
    print(acc)
    print(f"-- stats: steps={len(steps)} 首字@{first_text_at}s wall={total:.2f}s RTF={total/(len(x)/16000):.3f}")
    print("-- whole-file single shot --")
    t1 = time.time()
    whole = W._dedupe_tail(W._clean(eng.transcribe(x)))
    print(whole)
    print(f"-- whole infer {(time.time()-t1)*1000:.0f}ms")
    print("-- same:", whole.strip() == acc.strip())


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(PROJ, "media", "dji_live.wav"))
