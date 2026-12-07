#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""语音动作模式：唤醒词「老灯老灯」进入，语音控制 6 号夹爪。

行为：
  唤醒（老灯老灯 / 近音变体） -> 进入动作模式，15 秒无指令自动退出
  打开夹爪 / 夹爪打开 / 打开夹子 … -> 夹爪张开（177.6°）
  夹爪关闭 / 关闭夹爪 / 夹紧 …     -> 夹爪夹紧（140.0°）
  生气                            -> 执行 angry 任务（home_waypoint1 -> task_angry）
  开心                            -> 执行 go_home 任务（task_grasp_waypoint1 -> home_waypoint1 -> home）
  抓取 / 礼物                      -> 执行 grasp_home 任务（先张开夹爪，抓取 5 段 + 回 home 3 段，同一工作流）
  退出（退出动作 / 结束动作）      -> 立即退出动作模式并松扭矩

触发方式：在 ASR 流式文本里做模糊匹配，命中即「消费」到该位置，
同一句话不会重复触发；跨句（ASR 重新开句）时消费指针归零。
语音下发的姿态由夹爪保持（source=voice），直到下一条语音或动作模式超时。
"""
import difflib
import os
import threading
import time

import arm_ctrl
import asr_worker
import gripper

ACTION_TIMEOUT = float(os.environ.get("VOICE_ACTION_TIMEOUT", "15"))
CMD_COOLDOWN = float(os.environ.get("VOICE_CMD_COOLDOWN", "1.2"))

WAKE_VARIANTS = ("老灯老灯", "老登老登", "老丁老丁", "老邓老邓", "老灯灯灯", "老灯老登")
OPEN_VARIANTS = ("打开夹爪", "夹爪打开", "张开夹爪", "夹爪张开", "打开夹子",
                 "夹子打开", "打开爪子", "爪子打开", "夹爪放开")
CLOSE_VARIANTS = ("夹爪关闭", "关闭夹爪", "夹爪闭合", "闭合夹爪", "夹爪夹紧",
                  "夹紧夹爪", "关闭夹子", "夹子关闭", "夹爪合上")
EXIT_VARIANTS = ("退出动作", "结束动作", "退出夹爪")

# 短指令（2 字）：唤醒后直接触发机械臂任务（arm_ctrl.run_task）。
# 只做拼音归一后的连续子串匹配，不做模糊滑窗，避免「很开心」之类误触发。
TASK_SHORT = {"生气": "angry", "开心": "go_home",
              "抓取": "grasp_home", "抓去": "grasp_home",
              "礼物": "grasp_home", "里物": "grasp_home"}

WAKE_THRESH = 0.70
CMD_THRESH = 0.78

# 拼音级容错：ASR 常把「夹爪」转成「家长」「加爪」等近音词，字面 difflib 匹配不到
PY_SYL_THRESH = 0.72     # 拼音相似度阈值：允许 4 音节里错 1 个
MIN_SYL_MATCH = 3        # 至少命中 3 个音节，避免「打开」这类短词误触发

# 轻量同音映射（零依赖，替代 pypinyin）：把常见近音字归一到同一音节 token
_SYL_GROUPS = {
    "lao": "老劳牢姥",
    "deng": "灯登丁邓等瞪凳",
    "da": "大打达答",
    "kai": "开凯慨",
    "jia": "夹家加甲嘉假价架佳",
    "zhua": "爪抓找罩",
    "zhang": "张长章掌涨丈",
    "jin": "紧仅尽斤今金",
    "bi": "闭必毕币壁",
    "guan": "关官观馆冠",
    "fang": "放房防访",
    "zi": "子字紫自",
    "he": "合和河何盒",
    "tui": "退推",
    "chu": "出初除",
    "jie": "结节洁解届",
    "shu": "束树数书",
    "dong": "动洞冻栋",
    "zuo": "作做坐座",
    "sheng": "生声升笙胜剩绳",
    "qi": "气器汽起弃期七",
    "xin": "心新辛欣芯信",
}
_SYL = {}
for _syl_key, _chars in _SYL_GROUPS.items():
    for _c in _chars:
        _SYL[_c] = _syl_key

def _syl(s):
    """汉字串 -> 音节 token 序列（未收录的字用原字符）。"""
    return [_SYL.get(ch, ch) for ch in s]

def _sim(w, v):
    """返回 (字面相似度与拼音相似度的较大者, 拼音匹配到的音节数)。"""
    char_r = difflib.SequenceMatcher(None, w, v).ratio()
    m = difflib.SequenceMatcher(None, _syl(w), _syl(v))
    matched = sum(b.size for b in m.get_matching_blocks())
    return max(char_r, m.ratio()), matched

_lock = threading.Lock()
_state = {
    "mode": "idle", "wake_ts": 0.0, "last_cmd": "", "last_cmd_ts": 0.0,
    "text": "", "spoken": "", "consumed": 0, "hits": 0, "error": "",
    "timeout": ACTION_TIMEOUT, "ready": False,
}
_stop = threading.Event()
_thread = None


def _norm(s):
    """只保留汉字，去掉标点与空白，便于模糊匹配。"""
    return "".join(ch for ch in (s or "") if "\u4e00" <= ch <= "\u9fff")


def _find(text, variants, thresh):
    """返回 (end_index, variant)；取结束位置最靠前的命中。"""
    best = None
    n = len(text)
    for v in variants:
        L = len(v)
        for ln in (L - 1, L, L + 1):
            if ln <= 0 or ln > n:
                continue
            for i in range(0, n - ln + 1):
                if best is not None and i + ln > best[0]:
                    continue
                w = text[i:i + ln]
                score, matched = _sim(w, v)
                if score >= thresh or (score >= PY_SYL_THRESH and matched >= MIN_SYL_MATCH):
                    if best is None or (i + ln) < best[0]:
                        best = (i + ln, v)
    return best

def _find_exact(text, variants):
    """短指令匹配：拼音归一后要求整段连续命中，不做模糊扩展。
    返回 (消费位置, 命中的变体) 或 None。"""
    st = _syl(text)
    best = None
    for v in variants:
        sv = _syl(v)
        n = len(sv)
        for i in range(0, len(st) - n + 1):
            if st[i:i + n] == sv:
                if best is None or (i + n) < best[0]:
                    best = (i + n, v)
    return best


def _release_if_voice():
    try:
        st = gripper.get_state()
        if st.get("source") == "voice" and st.get("state") != "idle":
            ok, err = gripper.command("release", source="voice")
            print("[voice] 退出动作模式 -> 松开扭矩 ok=%s %s" % (ok, err), flush=True)
    except Exception as e:
        print("[voice] release err:", e, flush=True)


def _expire(now):
    with _lock:
        if _state["mode"] != "action":
            return
        if now - _state["wake_ts"] < ACTION_TIMEOUT:
            return
        _state["mode"] = "idle"
        _state["consumed"] = 0
        left = 0.0
    print("[voice] 动作模式超时 %.0fs，退出" % ACTION_TIMEOUT, flush=True)
    _release_if_voice()


def _process(text, synthetic=False):
    """处理一段（规范化后的）识别文本。synthetic=True 时不依赖 ASR 的句子状态。"""
    if not text:
        return []
    fired = []
    now = time.time()
    with _lock:
        if synthetic:
            _state["spoken"] = ""
            _state["consumed"] = 0
        else:
            if not text.startswith(_state["spoken"]) or len(text) < len(_state["spoken"]):
                _state["spoken"] = ""
                _state["consumed"] = 0
            _state["spoken"] = text
        _state["text"] = text
        consumed = _state["consumed"]
        mode = _state["mode"]

    # 只处理消费指针之后的新内容
    tail = text[consumed:]
    if not tail:
        _expire(now)
        return fired

    wake = _find(tail, WAKE_VARIANTS, WAKE_THRESH)
    if wake is not None:
        end = consumed + wake[0]
        with _lock:
            _state["mode"] = "action"
            _state["wake_ts"] = now
            _state["consumed"] = end
            _state["hits"] = _state["hits"] + 1
        print("[voice] 唤醒命中 %r -> 动作模式（%.0fs）" % (wake[1], ACTION_TIMEOUT), flush=True)
        fired.append("wake")
        # 唤醒词之后的内容留给下一次 tick，避免同句指令被漏掉
        return fired

    with _lock:
        mode = _state["mode"]
    if mode != "action":
        _expire(now)
        return fired

    exit_hit = _find(tail, EXIT_VARIANTS, CMD_THRESH)
    open_hit = _find(tail, OPEN_VARIANTS, CMD_THRESH)
    close_hit = _find(tail, CLOSE_VARIANTS, CMD_THRESH)
    task_hit = _find_exact(tail, tuple(TASK_SHORT))
    cands = [(h[0], kind, h[1]) for kind, h in
             (("exit", exit_hit), ("open", open_hit), ("close", close_hit)) if h]
    if task_hit:
        cands.append((task_hit[0], "task", task_hit[1]))
    if not cands:
        _expire(now)
        return fired
    cands.sort()
    _, kind, variant = cands[0]

    if kind == "exit":
        with _lock:
            _state["mode"] = "idle"
            _state["consumed"] = consumed + cands[0][0]
            _state["last_cmd"] = variant
            _state["last_cmd_ts"] = now
        print("[voice] 退出指令 %r" % variant, flush=True)
        _release_if_voice()
        fired.append("exit")
        return fired

    if kind == "task":
        task_name = TASK_SHORT.get(variant) or ""
        ok, err = False, ""
        try:
            res = arm_ctrl.run_task(task_name)
            ok = bool(res.get("ok"))
            err = str(res.get("error") or "")
        except Exception as e:
            err = "%s: %s" % (type(e).__name__, e)
        with _lock:
            _state["consumed"] = consumed + cands[0][0]
            _state["wake_ts"] = now
            _state["last_cmd"] = variant
            _state["last_cmd_ts"] = now
            _state["hits"] = _state["hits"] + 1
            _state["error"] = "" if ok else err
        if ok:
            print("[voice] 指令 %r -> 任务 %s（动作模式计时刷新）" % (variant, task_name), flush=True)
        else:
            print("[voice] 指令 %r -> 任务 %s 失败: %s" % (variant, task_name, err), flush=True)
        fired.append("task:" + task_name)
        return fired

    ok, err = gripper.command(kind, source="voice")
    if not ok:
        with _lock:
            _state["error"] = err
        return fired
    with _lock:
        _state["consumed"] = consumed + cands[0][0]
        _state["wake_ts"] = now            # 有指令就刷新动作模式计时
        _state["last_cmd"] = variant
        _state["last_cmd_ts"] = now
        _state["hits"] = _state["hits"] + 1
        _state["error"] = ""
    print("[voice] 指令 %r -> %s（动作模式计时刷新）" % (variant, kind), flush=True)
    fired.append(kind)
    return fired


def _loop():
    with _lock:
        _state["ready"] = True
    while not _stop.is_set():
        try:
            st = asr_worker.get_state()
            text = _norm(st.get("text") or "")
            if text:
                _process(text)
            else:
                with _lock:
                    if _state["spoken"]:
                        _state["spoken"] = ""
                        _state["consumed"] = 0
                _expire(time.time())
        except Exception as e:
            with _lock:
                _state["error"] = "%s: %s" % (type(e).__name__, e)
            print("[voice] loop err:", e, flush=True)
        time.sleep(0.08)


def start():
    global _thread
    if _thread is not None:
        return
    _stop.clear()
    _thread = threading.Thread(target=_loop, name="voice-cmd", daemon=True)
    _thread.start()
    print("[voice] 动作模式已启动：唤醒词「老灯老灯」，%0.fs 无指令自动退出" % ACTION_TIMEOUT,
          flush=True)


def say(text):
    """测试/调试入口：把一段文本直接喂进同一条匹配管线。"""
    return _process(_norm(text), synthetic=True)


def get_state():
    with _lock:
        st = dict(_state)
    left = max(0.0, ACTION_TIMEOUT - (time.time() - st["wake_ts"])) if st["mode"] == "action" else 0.0
    st["left_sec"] = round(left, 1)
    return st