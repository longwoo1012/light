#!/usr/bin/env python3
"""ASR 常驻工作线程：DJI Mic -> 16k 单声道 -> asr.hbm / Paraformer -> 中文文本

设计要点：
  - 模型只加载一次，常驻复用（BPU core 0），避免每段重复初始化 345MB 模型
  - arecord 常驻流式采集，按 HOP_SEC 步进读流
  - 方案A（拼接层修复，2026-11-26）：
      * 3s 窗口 / 1.5s 步进：相邻窗口重叠 1.5s，句子跨窗不再被硬切成两半
      * 文本对齐裁剪：新窗口结果与已累积文本做「最长后缀-前缀」匹配，裁掉重叠区
      * 尾部重复折叠：模型自重复（如「延迟有多少延迟有多少」）压成一次
      * 静音回合重置：连续静音 >= SILENCE_RESET_SEC 视为一句说完，清空上下文
  - 能量门限（自适应底噪）过滤静音，避免模型在静音/噪声上输出幻觉文本
  - 识别结果保留 HOLD_SEC 秒后自动清空，供渲染线程读取

对外接口：
  start()      启动后台线程（幂等）
  get_state()  取当前状态快照 dict
"""
import collections
import json
import os
import subprocess
import sys
import threading
import time
from difflib import SequenceMatcher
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
CHUNK_SEC = 3             # 识别窗口长度（实测 2s 上下文不足，保持 3s）
HOP_SEC = 0.75            # 步进（P1: 1.5->0.75s，更新更跟手且不损质量）
SILENCE_RESET_SEC = 1.2   # 连续静音时长达到此值 -> 一句结束，清空累积
MIN_OVERLAP = 2           # 跨窗文本对齐的最小重叠字数
MIN_ASR_SEC = 0.40        # 首次推理所需最短语音（0.8->0.4，配合细步进压首字延迟）
PREVIEW_HOP_SEC = 0.25    # 采集/判停步进（0.75->0.25，首字更快出）
VAD_WIN_SEC = 0.75        # VAD 判定窗口：细步进下滚动复用
INFER_MIN_INTERVAL = 0.40 # 两次推理的最小音频间隔，避免细步进把推理次数翻倍
MAX_TEXT = 240            # 累积文本上限，避免字幕无限增长
HOLD_SEC = 8.0           # 文本保留时长，之后开始淡出
FADE_SEC = 1.5           # 淡出时长（渲染层按 age 线性降透明度）
SILENCE_RMS = 0.012       # 绝对下限（实测噪声帧 rms 峰值 0.0098，留 2dB 余量）
VAD_RATIO = 1.6           # 自适应门限 = 底噪 x 此系数
VAD_HYST = 0.85           # 已在发声时的回落系数（0.85：只做轻微滞回，不得低于底噪）
SUBFRAME_SEC = 0.25       # 子帧长度：每跳切成若干子帧判断
CONFIRM_FRAMES = 2        # 连续超阈子帧数达到此值才判为说话
JUNK_RMS = 0.020          # 单字结果且能量低于此值 -> 判为噪声幻觉
FLOOR_WINDOW = 60         # 底噪统计窗口（跳数，0.75s/跳 ≈ 45s）
FLOOR_PCT = 10            # 取窗口内第 10 百分位作为底噪
MIN_UTT_SEC = 0.30        # 句尾补识别：短于此长度的语句直接忽略
SPECIAL = ("<pad>", "<s>", "</s>", "<unk>")

_lock = threading.Lock()
_state = {
    "engine": ENGINE,
    "text": "", "raw": "", "ts": 0.0, "rms": 0.0, "speaking": False,
    "chunks": 0, "infer_ms": 0.0, "error": "", "ready": False,
    "final": False, "first_text_ms": 0.0,
}
_thread = None


def get_state():
    with _lock:
        st = dict(_state)
    age = (time.time() - st["ts"]) if st["ts"] else 0.0
    st["age"] = round(max(0.0, age), 2)
    if st["text"] and age > HOLD_SEC + FADE_SEC:
        st["text"] = ""
    if st["text"]:
        st["text"] = _add_punct(st["text"], final=bool(st.get("final")))
    return st


def _noise_floor(history, pct=FLOOR_PCT, lo=0.003):
    """滑动窗口百分位底噪：比 EMA 更抗瞬时语音/噪声干扰。"""
    if not history:
        return 0.006
    return max(lo, float(np.percentile(np.asarray(history, dtype=np.float64), pct)))


def _frame_rms(x, n):
    """把音频等分 n 段，返回每段 rms。"""
    if len(x) == 0:
        return []
    if n <= 1 or len(x) < n:
        return [float(np.sqrt((x ** 2).mean()))]
    step = max(1, len(x) // n)
    out = []
    for i in range(0, len(x), step):
        seg = x[i:i + step]
        if len(seg):
            out.append(float(np.sqrt((seg ** 2).mean())))
    return out


def _vad_step(hop, floor, was_speaking,
              ratio=VAD_RATIO, hyst=VAD_HYST,
              subframe_sec=SUBFRAME_SEC, confirm=CONFIRM_FRAMES):
    """子帧能量 + 双帧确认 + 滞回。返回 (speaking, thr)。

    滞回门限不得低于底噪（floor*1.05），否则一次尖峰触发后会被噪声永久锁死。
    同时要求整跳能量高于底噪，单靠子帧尖峰不足以维持发声态。
    """
    n = max(1, int(round(len(hop) / float(TARGET * subframe_sec))))
    sub = _frame_rms(hop, n)
    base = max(SILENCE_RMS, floor * ratio)
    thr = max(floor * 1.25, base * hyst) if was_speaking else base
    hits = sum(1 for r in sub if r > thr)
    rms = float(np.sqrt((np.asarray(hop, dtype=np.float64) ** 2).mean())) if len(hop) else 0.0
    # 整跳能量门限绑定实际底噪：噪声水平的声音无法维持发声态
    hold = max(SILENCE_RMS * 0.85, floor * 1.25)
    speaking = hits >= confirm and rms > hold
    return speaking, thr, (max(sub) if sub else 0.0), hits


def _is_junk(txt, rms):
    """单字结果 + 低能量 -> 噪声幻觉，丢弃。"""
    t = (txt or "").replace(" ", "")
    return len(t) <= 1 and rms < JUNK_RMS


def _clean(s):
    for sp in SPECIAL:
        s = s.replace(sp, "")
    s = s.replace("|", "")
    s = " ".join(s.split())
    return s.strip()


def _dedupe_tail(s):
    """折叠紧邻重复的尾段：'延迟有多少延迟有多少' -> '延迟有多少'。"""
    changed = True
    while changed:
        changed = False
        n = len(s)
        for k in range(n // 2, MIN_OVERLAP, -1):
            if s[-k:] == s[-2 * k:-k]:
                s = s[:-k]
                changed = True
                break
    return s


def _junction_dedupe(acc, add, maxk=6):
    """接缝去重：acc 尾部与 add 头部重复 2..6 字时只保留一份。"""
    for k in range(min(maxk, len(add)), 1, -1):
        if acc.endswith(add[:k]):
            return add[k:]
    return add

PUNC_CHARS = "，。！？、；：,.!?;:"
try:                       # 分词用于标点断句；缺失时退化为字符切分
    import jieba as _jieba
    _jieba.setLogLevel(60)
    jieba = _jieba
    _JIEBA_OK = True
except Exception:          # pragma: no cover
    jieba = None
    _JIEBA_OK = False
PUNC_PAUSE_WORDS = "了的地得吗呢吧啊呀哦嘛"
PUNC_MIN_SEG = 7          # 少于 7 字不插停顿
PUNC_MAX_SEG = 16         # 超过 16 字必须找切点


def _add_punct(text, final=False):
    """规则标点：按词边界切句加「，」，句末收「。」。

    优先用 jieba 分词，词尾是停顿字且已攒够最短句长就断句；
    无 jieba 时退化为按字符切。只做显示层加工，不改合并原文；已有标点原样返回。
    """
    text = (text or "").strip()
    if not text or any(ch in PUNC_CHARS for ch in text):
        return text
    if _JIEBA_OK:
        units = [w for w in jieba.cut(text) if w]
    else:
        units = list(text)
    parts, seg = [], ""
    for w in units:
        seg += w
        if len(seg) >= PUNC_MAX_SEG or (len(seg) >= PUNC_MIN_SEG and w[-1] in PUNC_PAUSE_WORDS):
            parts.append(seg)
            seg = ""
    if seg:
        parts.append(seg)
    out = "，".join(p for p in parts if p)
    if final:
        out = out.rstrip("，") + "。"
    return out


def _common_suffix(a, b):
    n = min(len(a), len(b))
    i = 0
    while i < n and a[-1 - i] == b[-1 - i]:
        i += 1
    return i


def _align_split(acc, new):
    """以 acc 尾部为锚，找出 new 中「已经说过」的部分长度。

    paraformer 每窗会整句重写，不是纯追加，所以不能按字数估切点。
    要求匹配块收尾于 acc 末尾（允许 2 字偏差），才算重叠锚点。
    返回 (new_cut, matched_len)，无可靠锚点返回 (None, 0)。
    """
    tail = acc[-(len(new) + 8):]
    best = (None, 0)
    for m in SequenceMatcher(None, tail, new, autojunk=False).get_matching_blocks():
        if m.size >= 3 and m.a + m.size >= len(tail) - 2 and m.size > best[1]:
            best = (m.b + m.size, m.size)
    return best


def _merge_text(acc, new, hint=0.5):
    """把新窗口结果并入累积文本。

    相邻窗口重叠 hint 比例。三步：
      1) 尾部锚点对齐：找 new 中已被 acc 覆盖的字符数，只追加其后内容；
      2) 无锚点但高相似：判为「模型改写同一段」，用 new 覆盖重叠区，
         而不是无脑追加，避免同一句堆叠多遍；
      3) 兜底：按 hint 估算切点 + ±5 字尾头吸附。
    """
    if not new:
        return acc
    if not acc:
        return new
    if new in acc or acc.endswith(new):
        return acc
    hint = max(0.0, min(1.0, hint))
    cut, matched = _align_split(acc, new)
    if cut is not None and matched >= max(3, int(round(0.22 * len(new)))):
        return _dedupe_tail(acc + _junction_dedupe(acc, new[cut:]))

    if SequenceMatcher(None, acc[-len(new):], new, autojunk=False).ratio() >= 0.45:
        keep = max(0, len(acc) - int(round(len(new) * hint)))
        base = acc[:keep]
        return _dedupe_tail(base + _junction_dedupe(base, new))

    est = int(round(len(new) * hint))
    best_k, best_s = est, -1e9
    for k in range(max(0, est - 5), min(len(new), est + 5) + 1):
        score = _common_suffix(acc, new[:k]) - 0.4 * abs(k - est)
        if score > best_s:
            best_s, best_k = score, k
    if best_s < 0:
        best_k = est
    return _dedupe_tail(acc + _junction_dedupe(acc, new[best_k:]))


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
    hop_bytes = int(SR * PREVIEW_HOP_SEC) * CHANNELS * 2
    vad_bytes = int(SR * VAD_WIN_SEC) * CHANNELS * 2
    win_bytes = int(SR * CHUNK_SEC) * CHANNELS * 2
    min_bytes = int(SR * MIN_ASR_SEC) * CHANNELS * 2
    min_utt_bytes = int(SR * MIN_UTT_SEC) * CHANNELS * 2
    eng = None
    floor = 0.006
    proc = None
    buf = bytearray()
    vad_buf = bytearray()   # VAD 滚动窗口（VAD_WIN_SEC）
    since_infer = 0.0       # 距上次推理累计的音频时长
    utt_start = 0.0         # 本句起点（墙钟），用于统计首字延迟
    sent_text = False       # 本句是否已出过文本
    acc = ""             # 本句已合并文本（攒满一个完整窗口后才有）
    preview = ""         # 短窗快速预览文本（会被完整窗口结果替换）
    previewing = False
    speech_bytes = 0
    rms_hist = collections.deque(maxlen=FLOOR_WINDOW)
    floor = 0.006
    utt_bytes = 0        # 本句累计语音字节（静音不清零，句尾补识别用）
    was_speaking = False
    silent_sec = 0.0
    while True:
        try:
            if eng is None:
                eng = _build_engine()
                print(f"[asr] engine={ENGINE}", flush=True)
                with _lock:
                    _state["ready"] = True
            if proc is None or proc.poll() is not None:
                proc = _open_stream()
                buf = bytearray()
                print("[asr] arecord stream opened", flush=True)
            raw = _read_exact(proc.stdout, hop_bytes)
            if len(raw) < hop_bytes:
                proc.kill()
                proc = None
                time.sleep(0.3)
                continue

            # 滑动窗口：新数据追加，保留最近 CHUNK_SEC
            buf += raw
            if len(buf) > win_bytes:
                del buf[:len(buf) - win_bytes]

            chunk = _decode(raw)
            rms = float(np.sqrt((chunk ** 2).mean()))
            rms_hist.append(rms)
            floor = _noise_floor(rms_hist)
            vad_buf += raw
            if len(vad_buf) > vad_bytes:
                del vad_buf[:len(vad_buf) - vad_bytes]
            prev_speaking = was_speaking
            if len(vad_buf) >= vad_bytes:
                speaking, thr, sub_max, hits = _vad_step(
                    _decode(bytes(vad_buf)), floor, was_speaking)
            else:
                speaking, thr, sub_max, hits = was_speaking, floor * VAD_RATIO, rms, 0
            was_speaking = speaking
            if speaking and not prev_speaking:
                utt_start = time.time()
                sent_text = False
                with _lock:                      # 开口即清掉上一句残留字幕
                    if _state["text"]:
                        _state["text"] = ""
                        _state["final"] = False
            with _lock:
                _state["rms"] = round(rms, 4)
                _state["dbg"] = f"thr={thr:.4f} submax={sub_max:.4f} hits={hits} floor={floor:.4f}"
                _state["speaking"] = speaking
                _state["chunks"] += 1
                _state["error"] = ""

            if not speaking:
                silent_sec += PREVIEW_HOP_SEC
                speech_bytes = 0
                since_infer = 0.0
                if silent_sec >= SILENCE_RESET_SEC and (acc or preview or utt_bytes >= min_utt_bytes):
                    # 一句结束：定格文本；没有任何窗口结果时，对整句补识别一次
                    final = acc or preview
                    if not final and utt_bytes >= min_utt_bytes:
                        seg = _decode(bytes(buf[-min(utt_bytes, win_bytes):]))
                        final = _dedupe_tail(_clean(eng.transcribe(seg)))
                        with _lock:
                            _state["raw"] = final
                    with _lock:
                        _state["text"] = final
                        _state["ts"] = time.time()
                        _state["final"] = True
                    sent_text = False
                    acc = ""
                    preview = ""
                    previewing = False
                    utt_bytes = 0
                continue

            silent_sec = 0.0
            speech_bytes = min(win_bytes, speech_bytes + len(raw))
            utt_bytes = min(win_bytes, utt_bytes + len(raw))
            avail = min(speech_bytes, win_bytes)
            since_infer += PREVIEW_HOP_SEC
            if avail < min_bytes or since_infer < INFER_MIN_INTERVAL:
                continue
            since_infer = 0.0

            seg = _decode(bytes(buf[-avail:]))
            t1 = time.time()
            txt = _dedupe_tail(_clean(eng.transcribe(seg)))
            dt = (time.time() - t1) * 1000.0
            if _is_junk(txt, rms):
                with _lock:
                    _state["infer_ms"] = round(dt, 1)
                continue

            if avail < win_bytes:
                # 短窗预览：先出字，等攒满完整窗口再整体替换
                previewing = True
                preview = txt
                with _lock:
                    _state["infer_ms"] = round(dt, 1)
                    _state["raw"] = txt
                    if txt:
                        if not sent_text:
                            _state["first_text_ms"] = round((time.time() - utt_start) * 1000.0)
                            sent_text = True
                        _state["text"] = txt
                        _state["ts"] = time.time()
                        _state["final"] = False
                continue

            if previewing or not acc:
                acc = txt
                previewing = False
            else:
                acc = _merge_text(acc, txt, 1.0 - HOP_SEC / CHUNK_SEC)
            preview = acc
            if len(acc) > MAX_TEXT:
                acc = acc[-MAX_TEXT:]
            with _lock:
                _state["infer_ms"] = round(dt, 1)
                _state["raw"] = txt
                if acc:
                    if not sent_text:
                        _state["first_text_ms"] = round((time.time() - utt_start) * 1000.0)
                        sent_text = True
                    _state["text"] = acc
                    _state["ts"] = time.time()
                    _state["final"] = False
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
            acc = ""
            preview = ""
            previewing = False
            speech_bytes = 0
            utt_bytes = 0
            was_speaking = False
            silent_sec = 0.0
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