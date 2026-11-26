#!/usr/bin/env python3
"""DJI Mic -> 16k 单声道 -> asr.hbm -> 文本

用法：
  python3 asr_live.py --record 5                 # 录 5 秒再识别
  python3 asr_live.py --file xxx.wav             # 识别已有文件
可选：
  --device plughw:1,0  --maxlen 30000  --core 0

不依赖 soundfile：用标准库 wave 读 wav，scipy 做重采样。
"""
import argparse
import json
import subprocess
import sys
import wave

import numpy as np
from scipy.signal import resample_poly

MODEL_DEFAULT = "/opt/hobot/model/s600/basic/asr.hbm"
VOCAB_DEFAULT = "/app/res/labels/vocab.json"
TARGET_RATE = 16000
MAXLEN = 30000


def read_wav_mono(path):
    with wave.open(path, "rb") as w:
        ch, sr, sw, n = w.getnchannels(), w.getframerate(), w.getsampwidth(), w.getnframes()
        raw = w.readframes(n)
    if sw != 2:
        raise ValueError(f"only 16-bit PCM supported, got sampwidth={sw}")
    x = np.frombuffer(raw, dtype="<i2").astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    return x, sr


def resample_to(x, sr, target=TARGET_RATE):
    if sr == target:
        return x
    from math import gcd
    g = gcd(sr, target)
    return resample_poly(x, target // g, sr // g).astype(np.float32)


def zscore(x):
    return (x - x.mean()) / np.sqrt(x.var() + 1e-5)


def record(device, seconds, out):
    subprocess.run(
        ["arecord", "-q", "-D", device, "-f", "S16_LE", "-r", "48000",
         "-c", "2", "-d", str(seconds), out],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", type=int, default=0, help="录 N 秒后识别")
    ap.add_argument("--file", default="", help="识别已有 wav/flac 之外的 wav")
    ap.add_argument("--device", default="plughw:1,0")
    ap.add_argument("--model", default=MODEL_DEFAULT)
    ap.add_argument("--vocab", default=VOCAB_DEFAULT)
    ap.add_argument("--maxlen", type=int, default=MAXLEN)
    ap.add_argument("--core", type=int, default=0, help="BPU 核心")
    a = ap.parse_args()

    if a.record:
        path = "/tmp/asr_live.wav"
        print(f"[rec] {a.record}s from {a.device}", flush=True)
        record(a.device, a.record, path)
    elif a.file:
        path = a.file
    else:
        sys.exit("需要 --record N 或 --file <wav>")

    x, sr = read_wav_mono(path)
    x = resample_to(x, sr)
    print(f"[in] {path} dur={len(x) / TARGET_RATE:.2f}s -> {TARGET_RATE}Hz", flush=True)

    import hbm_runtime
    m = hbm_runtime.HB_HBMRuntime(a.model)
    name = m.model_names[0]
    out_name = m.output_names[name][0]
    try:
        m.set_scheduling_params(priority={name: 0}, bpu_cores={name: [a.core]})
    except Exception as e:
        print("[warn] scheduling:", e, flush=True)

    with open(a.vocab, encoding="utf-8-sig") as f:
        d = json.load(f)
    id2tok = {v: k for k, v in d.items()}

    text = []
    for i in range(0, len(x), a.maxlen):
        seg = x[i:i + a.maxlen]
        if len(seg) < a.maxlen:
            seg = np.concatenate([seg, np.zeros(a.maxlen - len(seg), np.float32)])
        t = zscore(seg).astype(np.float32)[None, :]
        o = m.run(t)[name]
        pred = np.argmax(o[out_name], axis=-1)[0]
        s = "".join(id2tok.get(int(k), "") for k in pred).replace("<pad>", "")
        print(f"[{i / TARGET_RATE:5.1f}s] {s}", flush=True)
        text.append(s)

    print("[full] " + "".join(text))


if __name__ == "__main__":
    main()