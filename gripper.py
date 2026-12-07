#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手势 → 夹爪（飞特 HD1910M，默认 ID 6）控制。

映射：
  open_palm（张开手掌） -> 张开角度
  fist    （握拳）     -> 夹紧角度
  其它手势 / 无手      -> 松开扭矩（不主动回位）

所有写入都经 motor_monitor 的串口线程队列执行，不另开串口、不抢总线。
参数可在 gripper_config.json 里改，也可运行期通过 HTTP 调整：
  GET /gripper                                  当前状态与配置
  GET /gripper/flip                             张开/夹紧方向一键互换（写回配置文件）
  GET /gripper/set?open=2021&close=1793&enabled=1&speed=300&limit=500
"""
import json
import os
import threading
import time

import motor_monitor

GRIPPER_ID = int(os.environ.get("GRIPPER_ID", "6"))
CFG_PATH = os.environ.get(
    "GRIPPER_CFG",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "gripper_config.json"))

DEFAULTS = {
    "enabled": True,
    "invert": False,           # True：open/close 角度互换（方向反了用它）
    "base_counts": 1793,       # 标定基准（157.6°）
    "open_counts": 2021,       # 张开目标（177.8°，约 +20°）
    "close_counts": 1593,      # 夹紧目标（140.0°，实测到位 140.6°）
    "max_travel_counts": 400,  # 允许偏离基准的最大幅度（≈35°），防飞车
    "speed": 300,
    "acc": 20,
    "torque_limit": 500,       # 限扭矩安全档（0..1000）
    "hold_sec": 0.35,          # 手势需稳定多久才下发
    "idle_release_sec": 0.6,   # 无手势多久后松开扭矩
    "min_interval": 0.30,      # 两次指令最小间隔
}

_lock = threading.RLock()
_cfg = dict(DEFAULTS)
_state = {
    "id": GRIPPER_ID, "state": "idle", "want": "idle", "want_since": 0.0,
    "target": None, "target_deg": None, "sent_ts": 0.0, "moves": 0, "error": "",
    "source": "", "hold_torque": False,
}


def _coerce(key, val):
    if isinstance(DEFAULTS[key], bool):
        if isinstance(val, str):
            return val.strip().lower() not in ("0", "false", "no", "off", "")
        return bool(val)
    return type(DEFAULTS[key])(val)


def _load():
    global _cfg
    try:
        with open(CFG_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        for k, v in (data or {}).items():
            if k in DEFAULTS:
                _cfg[k] = _coerce(k, v)
    except FileNotFoundError:
        pass
    except Exception as e:
        print("[gripper] config load err:", e, flush=True)
    return dict(_cfg)


def _save():
    try:
        with open(CFG_PATH, "w", encoding="utf-8") as f:
            json.dump(_cfg, f, ensure_ascii=False, indent=2)
        return True
    except Exception as e:
        print("[gripper] config save err:", e, flush=True)
        return False


def start():
    cfg = _load()
    print(f"[gripper] id={GRIPPER_ID} enabled={cfg['enabled']} invert={cfg['invert']} "
          f"open={cfg['open_counts']} close={cfg['close_counts']} "
          f"speed={cfg['speed']} limit={cfg['torque_limit']}", flush=True)


def get_state():
    with _lock:
        st = dict(_state)
        cfg = dict(_cfg)
    st["enabled"] = cfg["enabled"]
    st["invert"] = cfg["invert"]
    st["cfg"] = cfg
    try:
        lw = motor_monitor.last_write()
        if lw.get("ts", 0) > st["sent_ts"] and lw.get("ok") is False:
            st["error"] = lw.get("error") or "write failed"
    except Exception:
        pass
    return st


def set_config(**kw):
    with _lock:
        for k, v in kw.items():
            if k in DEFAULTS:
                _cfg[k] = _coerce(k, v)
        ok = _save()
        cfg = dict(_cfg)
    return ok, cfg


def flip():
    with _lock:
        _cfg["invert"] = not _cfg["invert"]
        ok = _save()
        cfg = dict(_cfg)
    print(f"[gripper] invert -> {cfg['invert']}", flush=True)
    return ok, cfg


def _want_of(gestures):
    labels = [g.get("label") for g in (gestures or [])]
    has_open = "open_palm" in labels
    has_fist = "fist" in labels
    if has_open and has_fist:
        return "idle"          # 两只手给出相反指令：不动作
    if has_fist:
        return "close"
    if has_open:
        return "open"
    return "idle"


def _target_for(want, cfg):
    if want == "open":
        t = cfg["close_counts"] if cfg["invert"] else cfg["open_counts"]
    elif want == "close":
        t = cfg["open_counts"] if cfg["invert"] else cfg["close_counts"]
    else:
        return None
    base = int(cfg["base_counts"])
    travel = int(cfg["max_travel_counts"])
    return max(base - travel, min(base + travel, int(t)))


def _submit_move(kind, source, cfg):
    target = _target_for(kind, cfg)
    if target is None:
        return False, f"no target for {kind}"
    motor_monitor.submit({
        "op": "move", "id": GRIPPER_ID, "pos": target,
        "speed": cfg["speed"], "acc": cfg["acc"], "limit": cfg["torque_limit"],
    })
    with _lock:
        _state.update({
            "state": kind, "target": target,
            "target_deg": round(target * 360.0 / 4096.0, 1),
            "sent_ts": time.time(), "moves": _state["moves"] + 1,
            "error": "", "source": source,
            "hold_torque": (source in ("voice", "task")),
        })
    print(f"[gripper] {kind} <- {source}: goal {target} ({target * 360.0 / 4096.0:.1f}°)",
          flush=True)
    return True, ""


def _submit_release(source):
    motor_monitor.submit({"op": "torque", "id": GRIPPER_ID, "on": False})
    with _lock:
        _state.update({"state": "idle", "target": None, "target_deg": None,
                       "sent_ts": time.time(), "error": "", "source": source,
                       "hold_torque": False})
    print(f"[gripper] idle <- {source}: torque off", flush=True)
    return True, ""


def command(kind, source="voice"):
    """显式指令（语音/HTTP），不走手势去抖。kind: open | close | release"""
    with _lock:
        cfg = dict(_cfg)
    if not cfg["enabled"]:
        return False, "gripper disabled"
    if kind == "release":
        return _submit_release(source)
    if kind not in ("open", "close"):
        return False, f"unknown kind {kind}"
    return _submit_move(kind, source, cfg)


_task_locked = False


def set_task_lock(on):
    """任务执行期间锁住夹爪：手势不再下发开合/松扭矩，避免把夹住的东西放掉。"""
    global _task_locked
    _task_locked = bool(on)
    return {"ok": True, "locked": _task_locked}


def is_task_locked():
    return _task_locked


def update(gestures):
    """每个推理帧调用一次；gestures 为 gesture_server 的 gesture_state 列表。"""
    now = time.time()
    if _task_locked:
        return
    want = _want_of(gestures)
    with _lock:
        cfg = dict(_cfg)
        if not cfg["enabled"]:
            if _state["want"] != "idle":
                _state.update({"want": "idle", "want_since": now})
            return
        if want != _state["want"]:
            _state.update({"want": want, "want_since": now})
        need = cfg["idle_release_sec"] if want == "idle" else cfg["hold_sec"]
        if now - _state["want_since"] < need:
            return
        if want == _state["state"]:
            return
        if want == "idle":
            # 语音/任务下发的姿态由夹爪保持，不被「手势没手」放掉
            if _state["source"] in ("voice", "task") and _state.get("hold_torque"):
                return
            _submit_release("gesture")
            return
        if now - _state["sent_ts"] < cfg["min_interval"]:
            return
        _submit_move(want, "gesture", cfg)
