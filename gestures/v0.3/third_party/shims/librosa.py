"""librosa 最小替身：仅实现 funasr-onnx 用到的那一个接口。

背景：funasr_onnx 顶层 `import librosa`，但只在使用「文件路径」入参时
调用 librosa.load()。本项目直接传 numpy 数组，因此不需要 numba/scikit-learn
那套重依赖。此替身用标准库 wave 实现 16-bit PCM WAV 读取，其它格式明确报错，
避免静默给出错误数据。
"""
import wave

import numpy as np


def load(path, sr=None, mono=True, dtype=np.float32, **kwargs):
    with wave.open(str(path), "rb") as w:
        if w.getsampwidth() != 2:
            raise NotImplementedError(
                f"librosa shim: only 16-bit PCM WAV supported, got sampwidth={w.getsampwidth()}")
        ch = w.getnchannels()
        file_sr = w.getframerate()
        raw = w.readframes(w.getnframes())
    x = np.frombuffer(raw, dtype="<i2").astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1) if mono else x.reshape(-1, ch)
    if sr is not None and sr != file_sr:
        from math import gcd
        from scipy.signal import resample_poly
        g = gcd(file_sr, int(sr))
        x = resample_poly(x, int(sr) // g, file_sr // g).astype(np.float32)
        file_sr = int(sr)
    return x, file_sr