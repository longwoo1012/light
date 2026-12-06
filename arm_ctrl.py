#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关节控制模式：viewer 滑块「松手」后下发目标角。

流程：viewer 拖动滑块只在本地预览 -> 松开(change) POST /arm_ctrl/move ->
      本模块从电机当前原始位置到目标原始位置做七段插值（jerk 限幅 S 曲线）->
      规划线程按固定节拍把中间目标位置交给 motor_monitor 的串口线程写入。

固定参数（按需求）：控制模式 4（寄存器 33）、加速度 50（41）、速度 50（46）、力矩 100（48）。
只允许 J1-J5；夹爪（电机 6）仍由 gesture/voice 链路控制，这里不碰。
"""
import json
import math
import os
import threading
import time

import motor_monitor

HERE = os.path.dirname(os.path.abspath(__file__))
JOINT_MAP_PATH = os.path.join(HERE, "joint_map.json")

MODE = 0
ACC = 50
SPEED = 50
TORQUE_LIMIT = 100

ARM_JOINTS = ("Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5")

# ---- 七段插值参数（单位：计数 / 秒） ----
COUNTS_PER_DEG = 4096.0 / 360.0
V_MAX = 30.0 * COUNTS_PER_DEG      # 30 deg/s
A_MAX = 150.0 * COUNTS_PER_DEG     # 150 deg/s^2
J_MAX = 600.0 * COUNTS_PER_DEG     # 600 deg/s^3
SAMPLE_DT = 0.01                   # 轨迹采样步长
TICK = 0.05                        # 下发节拍
MAX_STEP_DEG = float(os.environ.get("ARM_CTRL_MAX_STEP_DEG", "120"))

_lock = threading.RLock()
_job = None
_worker_started = False
_state = {
    "enabled": {}, "moving": False, "joint": "", "motor": None,
    "start_raw": None, "target_raw": None, "target_deg": None,
    "samples": 0, "sent": 0, "error": "", "last_ts": 0.0, "moves": 0,
}


def _load_map():
    try:
        with open(JOINT_MAP_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            data = data.get("joints") or []
        if isinstance(data, list) and data:
            return data
    except Exception as e:
        print("[arm_ctrl] joint_map 读取失败:", e, flush=True)
    return [{"joint": "Joint_%d" % i, "motor": i, "sign": 1, "offset": 2048,
             "clamp": [-180, 180]} for i in range(1, 6)]


_JOINT_MAP = _load_map()


def _item_for(joint):
    for item in _JOINT_MAP:
        if item.get("joint") == joint:
            return item
    return None


def _scale(item):
    return float(item.get("scale") or (360.0 / 4096.0))


def raw_to_deg(item, raw):
    deg = (float(raw) - float(item.get("offset", 0))) * _scale(item) * float(item.get("sign", 1))
    lo, hi = item.get("clamp") or [-180, 180]
    return max(lo, min(hi, deg))


def deg_to_raw(item, deg):
    lo, hi = item.get("clamp") or [-180, 180]
    deg = max(lo, min(hi, float(deg)))
    return int(round(float(item.get("offset", 0)) + deg * float(item.get("sign", 1)) / _scale(item)))


def _acc_at(t, tj, ta, tc, apeak, jmax):
    """七段加速度曲线：加加速 -> 匀加速 -> 减加速 -> 匀速 -> 加减速 -> 匀减速 -> 减减速。"""
    if t < tj:
        return jmax * t
    t -= tj
    if t < ta:
        return apeak
    t -= ta
    if t < tj:
        return apeak - jmax * t
    t -= tj
    if t < tc:
        return 0.0
    t -= tc
    if t < tj:
        return -jmax * t
    t -= tj
    if t < ta:
        return -apeak
    t -= ta
    if t < tj:
        return -apeak + jmax * t
    return 0.0


def plan7(distance, vmax=V_MAX, amax=A_MAX, jmax=J_MAX, dt=SAMPLE_DT):
    """返回相对位移采样序列（单调递增到 distance），间隔 dt。"""
    d = abs(float(distance))
    if d < 1e-6:
        return [0.0]
    if vmax * jmax >= amax * amax:
        tj = amax / jmax
        ta = vmax / amax - tj
    else:
        tj = math.sqrt(vmax / jmax)
        ta = 0.0
    d_acc = vmax * (2 * tj + ta) / 2.0
    if 2 * d_acc <= d:
        v_peak = vmax
        tc = (d - 2 * d_acc) / vmax
    else:
        tc = 0.0
        v_peak = (-tj + math.sqrt(tj * tj + 4 * d / amax)) / 2.0
        if v_peak * jmax < amax * amax:      # 达不到 amax：只有加加速/减加速两段
            v_peak = (d * math.sqrt(jmax) / 2.0) ** (2.0 / 3.0)
            tj = math.sqrt(v_peak / jmax)
            ta = 0.0
        else:
            ta = v_peak / amax - tj
    apeak = jmax * tj
    total = 2 * (2 * tj + ta) + tc
    steps = max(1, int(math.ceil(total / dt)))
    samples = [0.0]
    q = 0.0
    v = 0.0
    for i in range(steps):
        a = _acc_at(i * dt, tj, ta, tc, apeak, jmax)
        v_new = v + a * dt
        q += (v + v_new) * 0.5 * dt
        v = v_new
        samples.append(q)
    samples[-1] = d
    return samples


def _motor(sid):
    for m in motor_monitor.get_state().get("motors", []):
        if m.get("id") == sid:
            return m
    return None


def _ensure_worker():
    global _worker_started
    with _lock:
        if _worker_started:
            return
        _worker_started = True
    threading.Thread(target=_worker, name="arm-ctrl", daemon=True).start()


def _worker():
    global _job
    while True:
        with _lock:
            job = _job
        if job is None:
            time.sleep(0.02)
            continue
        t0 = time.time()
        n = len(job["samples"])
        last = -1
        while True:
            with _lock:
                if _job is not job:
                    break
            idx = min(n - 1, int((time.time() - t0) / job["dt"]))
            if idx != last:
                pos = job["q0"] + job["sign"] * job["samples"][idx]
                motor_monitor.submit({"op": "goal", "id": job["sid"], "pos": int(round(pos))})
                last = idx
                with _lock:
                    _state["sent"] = last + 1
            if idx >= n - 1:
                break
            time.sleep(TICK)
        with _lock:
            if _job is job:
                _job = None
                _state.update({"moving": False, "last_ts": time.time()})


def enable(ids, on=True):
    ids = [int(i) for i in (ids or [])]
    for sid in ids:
        motor_monitor.submit({"op": "params", "id": sid, "mode": MODE, "acc": ACC,
                              "speed": SPEED, "limit": TORQUE_LIMIT, "torque": bool(on)})
    with _lock:
        for sid in ids:
            _state["enabled"][sid] = bool(on)
        _state.update({"error": "", "last_ts": time.time()})
    print("[arm_ctrl] %s ids=%s mode=%d acc=%d speed=%d limit=%d"
          % ("enable" if on else "disable", ids, MODE, ACC, SPEED, TORQUE_LIMIT), flush=True)
    return {"ok": True, "ids": ids, "on": bool(on), "state": get_state()}


def move(joint, deg):
    global _job
    if joint not in ARM_JOINTS:
        return {"ok": False, "error": "only J1-J5 are controllable, got %r" % (joint,)}
    item = _item_for(joint)
    if not item:
        return {"ok": False, "error": "no motor mapping for %s" % joint}
    try:
        deg = float(deg)
    except (TypeError, ValueError):
        return {"ok": False, "error": "bad target angle"}
    sid = int(item["motor"])
    m = _motor(sid)
    if not m or not m.get("online") or m.get("pos_raw") is None:
        return {"ok": False, "error": "motor %d offline" % sid}
    start = int(m["pos_raw"])
    target = deg_to_raw(item, deg)
    d_raw = target - start
    step_deg = abs(d_raw) / COUNTS_PER_DEG
    if step_deg > MAX_STEP_DEG:
        return {"ok": False, "error": "step %.1f deg exceeds limit %.1f deg"
                % (step_deg, MAX_STEP_DEG)}
    if not _state["enabled"].get(sid):
        motor_monitor.submit({"op": "params", "id": sid, "mode": MODE, "acc": ACC,
                              "speed": SPEED, "limit": TORQUE_LIMIT, "torque": True})
        with _lock:
            _state["enabled"][sid] = True
    samples = plan7(abs(d_raw))
    job = {"sid": sid, "joint": joint, "q0": start,
           "sign": 1 if d_raw >= 0 else -1, "samples": samples, "dt": SAMPLE_DT}
    _ensure_worker()
    with _lock:
        _job = job
        _state.update({
            "moving": True, "joint": joint, "motor": sid, "start_raw": start,
            "target_raw": target, "target_deg": round(raw_to_deg(item, target), 2),
            "samples": len(samples), "sent": 0, "error": "", "last_ts": time.time(),
            "moves": _state["moves"] + 1,
        })
    print("[arm_ctrl] move %s (M%d) raw %d -> %d  step=%.1f deg  points=%d"
          % (joint, sid, start, target, step_deg, len(samples)), flush=True)
    return {"ok": True, "joint": joint, "motor": sid, "start_raw": start,
            "target_raw": target, "target_deg": round(raw_to_deg(item, target), 2),
            "points": len(samples), "duration": round((len(samples) - 1) * SAMPLE_DT, 2)}


def stop():
    global _job
    with _lock:
        _job = None
        _state.update({"moving": False, "error": "", "last_ts": time.time()})
    return {"ok": True, "state": get_state()}


def get_state():
    with _lock:
        st = dict(_state)
        st["enabled"] = dict(_state["enabled"])
    st["params"] = {"mode": MODE, "acc": ACC, "speed": SPEED, "torque_limit": TORQUE_LIMIT}
    st["joints"] = list(ARM_JOINTS)
    try:
        lw = motor_monitor.last_write()
        if lw.get("ts", 0) > st.get("last_ts", 0) and lw.get("ok") is False:
            st["error"] = lw.get("error") or "write failed"
    except Exception:
        pass
    return st


if __name__ == "__main__":
    for d in (5, 20, 60, 120):
        s = plan7(d * COUNTS_PER_DEG)
        vmax = max((s[i + 1] - s[i]) / SAMPLE_DT for i in range(len(s) - 1))
        print("d=%5.1f deg  points=%4d  T=%.2fs  end=%.2f  vmax=%.1f deg/s"
              % (d, len(s), (len(s) - 1) * SAMPLE_DT, s[-1] / COUNTS_PER_DEG,
                 vmax / COUNTS_PER_DEG))