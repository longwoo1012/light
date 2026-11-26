#!/usr/bin/env python3
"""P0 VAD/幻觉过滤 回归测试（断言版，失败返回非 0）。"""
import sys, os
import numpy as np

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJ)
src = open(os.path.join(PROJ, "asr_worker.py"), encoding="utf-8").read()
ns = {"__file__": "asr_worker.py", "__name__": "asr_test"}
exec(compile(src.split("class _ParaEngine")[0], "asr_head", "exec"), ns)
frame_rms, vad_step, is_junk, noise_floor = (
    ns["_frame_rms"], ns["_vad_step"], ns["_is_junk"], ns["_noise_floor"])
SR = 16000


def tone(amp, n=None):
    n = n or int(SR * 0.75)
    t = np.arange(n) / SR
    return (amp * np.sin(2 * np.pi * 300 * t)).astype(np.float32)


def main():
    failures = []

    def check(name, cond):
        print(("PASS " if cond else "FAIL ") + name)
        if not cond:
            failures.append(name)

    sub = frame_rms(tone(0.1), 3)
    check("子帧切成 3 段", len(sub) == 3)
    check("子帧 rms≈0.0707", all(abs(x - 0.0707) < 0.005 for x in sub))

    floor = noise_floor([0.006] * 20)
    check("底噪估计=0.006", abs(floor - 0.006) < 1e-6)
    check("语音尖峰不抬高底噪", noise_floor([0.006] * 18 + [0.05, 0.04]) < 0.007)

    check("静音不触发", vad_step(np.zeros(SR, np.float32), floor, False)[0] is False)
    one = np.concatenate([tone(0.05, int(SR * 0.25)), np.zeros(int(SR * 0.5), np.float32)])
    check("单子帧噪声被双帧确认拒绝", vad_step(one, floor, False)[0] is False)
    two = np.concatenate([tone(0.05, int(SR * 0.25)), tone(0.05, int(SR * 0.25)),
                          np.zeros(int(SR * 0.25), np.float32)])
    check("两子帧语音触发", vad_step(two, floor, False)[0] is True)

    quiet = tone(0.014)
    qrms = float(np.sqrt((quiet ** 2).mean()))
    check(f"轻声 rms={qrms:.4f} 可触发", vad_step(quiet, floor, False)[0] is True)

    thr_on = vad_step(tone(0.01), floor, True)[1]
    thr_off = vad_step(tone(0.01), floor, False)[1]
    check("滞回：发声时门限更低", thr_on < thr_off)

    check("单字低能量判幻觉", is_junk("嗯", 0.010) is True)
    check("单字高能量保留", is_junk("好", 0.030) is False)
    check("多字低能量保留", is_junk("你好", 0.008) is False)
    check("空文本判空", is_junk("", 0.005) is True)

    print("RESULT", "PASS" if not failures else f"FAIL({len(failures)})")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
