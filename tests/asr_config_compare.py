#!/usr/bin/env python3
"""参数矩阵：不同 窗口/步进 组合下的 首字延迟、更新间隔、文本质量(CER vs 整段)。
用法: python3 tests/asr_config_compare.py media/dji_live.wav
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


def cer(ref, hyp):
    if not ref:
        return 1.0
    d = np.arange(len(hyp) + 1)
    for i, rc in enumerate(ref, 1):
        prev, d[0] = d[0], i
        for j, hc in enumerate(hyp, 1):
            cur = d[j]
            d[j] = min(d[j] + 1, d[j - 1] + 1, prev + (rc != hc))
            prev = cur
    return d[len(hyp)] / len(ref)


def run(x, eng, win_s, hop_s):
    win, hop = int(16000 * win_s), int(16000 * hop_s)
    acc, first, t_all = "", None, 0.0
    n = 0
    for s in range(0, max(1, len(x) - win + 1), hop):
        seg = x[s:s + win]
        if len(seg) < win:
            seg = np.concatenate([seg, np.zeros(win - len(seg), np.float32)])
        t1 = time.time()
        raw = W._dedupe_tail(W._clean(eng.transcribe(seg)))
        t_all += time.time() - t1
        n += 1
        new = W._merge_text(acc, raw, 1.0 - hop_s / win_s)
        if new and first is None:
            first = s / 16000.0
        acc = new
    return acc, win_s, (t_all / max(1, n)) * 1000, n


def main(path):
    x = load16k(path)
    eng = W._build_engine()
    ref = W._dedupe_tail(W._clean(eng.transcribe(x)))
    print(f"ref({len(ref)}字): {ref}\n")
    print(f"{'win/hop':>10} {'首字s':>6} {'推理ms':>7} {'段数':>5} {'字数':>5} {'CER':>7}  merge")
    for win_s, hop_s in [(3, 1.5), (3, 0.75), (2, 1.0), (2, 0.5), (4, 1.0)]:
        t0 = time.time()
        acc, first, ms, n = run(x, eng, win_s, hop_s)
        print(f"{win_s}/{hop_s:<7} {str(first):>6} {ms:7.1f} {n:5d} {len(acc):5d} {cer(ref, acc):7.3f}  {acc[:60]}")
    print("\n备注: CER 以整段一次识别为参照(REF 本身含幻觉, 仅作相对比较)")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(PROJ, "media", "dji_live.wav"))
