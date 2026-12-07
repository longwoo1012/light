#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关节控制模式：viewer 滑块「松手」后下发目标角。

流程：viewer 拖动滑块只在本地预览 -> 松开(change) POST /arm_ctrl/move ->
      本模块从电机当前原始位置到目标原始位置做七段插值（jerk 限幅 S 曲线）->
      规划线程按固定节拍把中间目标位置交给 motor_monitor 的串口线程写入。

固定参数：控制模式 0（寄存器 33）、加速度 50（41）、速度 50（46）、力矩 300（48，=30%）。
力矩 100（10%）在 5V 供电下推不动 J3/J4 这类负重关节，实测跟踪残差 12.7°，故默认提到 300。
只允许 J1-J5；夹爪（电机 6）仍由 gesture/voice 链路控制，这里不碰。
"""
import json
import math
import os
import re
import threading
import time

import gripper
import motor_monitor

HERE = os.path.dirname(os.path.abspath(__file__))
JOINT_MAP_PATH = os.path.join(HERE, "joint_map.json")
TRAJ_PATH = os.path.join(HERE, "trajectories.json")
HOME_PATH = os.path.join(HERE, "home.json")
TASKS_PATH = os.path.join(HERE, "tasks.json")
POSE_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


def _pose_path(name):
    """命名位姿文件：home -> home.json，其余 -> <name>.json（同目录）。"""
    name = str(name or "home")
    if not POSE_NAME_RE.match(name):
        raise ValueError("illegal pose name: %r" % name)
    return os.path.join(HERE, name + ".json")

MODE = 0
ACC = 50
SPEED = 50
TORQUE_LIMIT = 300

ARM_JOINTS = ("Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5")

# ---- 七段插值参数（单位：计数 / 秒） ----
COUNTS_PER_DEG = 4096.0 / 360.0
V_MAX = 30.0 * COUNTS_PER_DEG      # 30 deg/s
A_MAX = 150.0 * COUNTS_PER_DEG     # 150 deg/s^2
J_MAX = 600.0 * COUNTS_PER_DEG     # 600 deg/s^3
SAMPLE_DT = 0.01                   # 轨迹采样步长
TICK = 0.006                       # 下发轮询节拍（轨迹点按采样时刻对齐）
MAX_STEP_DEG = float(os.environ.get("ARM_CTRL_MAX_STEP_DEG", "120"))
# 使能阶段的稳定窗口：5V 供电下 30% 力矩撑不住当前姿态，会先下垂再被拉回，
# 所以使能力矩取 max(limit, PRIME_LIMIT_MIN)，并给足稳定时间再判定 drift。
PRIME_LIMIT_MIN = int(os.environ.get("ARM_PRIME_LIMIT_MIN", "500"))
PRIME_SETTLE = float(os.environ.get("ARM_PRIME_SETTLE", "1.2"))
PRIME_DRIFT_DEG = float(os.environ.get("ARM_PRIME_DRIFT_DEG", "3.0"))
TASK_STEP_PAUSE = float(os.environ.get("ARM_TASK_STEP_PAUSE", "0.4"))
TASK_STEP_TIMEOUT = float(os.environ.get("ARM_TASK_STEP_TIMEOUT", "60"))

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
            time.sleep(0.005)
            continue
        dt = float(job["dt"])
        n = len(job["alpha"])
        legs = job["legs"]
        try:
            motor_monitor.metrics_reset()
        except Exception:
            pass
        t0 = time.time()
        last = -1
        while True:
            with _lock:
                if _job is not job:
                    break
            idx = min(n - 1, int((time.time() - t0) / dt))
            if idx != last:
                a = job["alpha"][idx]
                motor_monitor.submit({"op": "goal_sync", "goals": [
                    {"id": leg["sid"], "pos": int(round(leg["q0"] + leg["delta"] * a))}
                    for leg in legs]})
                last = idx
                with _lock:
                    _state["sent"] = last + 1
            if idx >= n - 1:
                break
            # 对齐到下一个采样时刻，避免 sleep 抖动累积成丢点
            ahead = t0 + (idx + 1) * dt - time.time()
            if ahead > 0.001:
                time.sleep(ahead)
        # 轨迹结束：丢掉未执行的旧点（历史上正是它们让终点过冲后再回落），再钉一次精确终点
        dropped = -1
        try:
            dropped = motor_monitor.flush()
            motor_monitor.submit({"op": "goal_sync", "goals": [
                {"id": leg["sid"], "pos": int(leg["target"])} for leg in legs]})
        except Exception as e:
            print("[arm_ctrl] final pin failed: %s" % e, flush=True)
        with _lock:
            if _job is job:
                _job = None
                _state.update({"moving": False, "last_ts": time.time()})
        try:
            link = motor_monitor.metrics()
        except Exception:
            link = {}
        print("[arm_ctrl] worker done sent=%d dropped=%s link=%s" % (last + 1, dropped, link), flush=True)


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
        seq = motor_monitor.submit({"op": "params", "id": sid, "mode": MODE, "acc": ACC,
                                    "speed": SPEED, "limit": TORQUE_LIMIT, "torque": True})
        r = motor_monitor.wait_result(seq, timeout=3.0)
        if not r["ok"]:
            return {"ok": False, "error": "M%d enable failed: %s" % (sid, r["error"])}
        with _lock:
            _state["enabled"][sid] = True
    samples = plan7(abs(d_raw))
    span = samples[-1] or 1.0
    job = {"legs": [{"sid": sid, "joint": joint, "q0": start, "delta": d_raw}],
           "alpha": [s / span for s in samples], "dt": SAMPLE_DT}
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
    _task_abort.set()
    with _lock:
        _job = None
        _state.update({"moving": False, "error": "", "last_ts": time.time()})
    with _task_lock:
        if _task.get("running"):
            _task.update({"running": False, "error": "aborted", "ts": time.time()})
    return {"ok": True, "state": get_state(), "task": task_state()}


def probe(ids=None):
    """读回电机寄存器（只读诊断）：mode/torque/goal/speed/acc/limit/限位。"""
    ids = [int(i) for i in (ids or [1, 2, 3, 4, 5])]
    for sid in ids:
        motor_monitor.wait_result(motor_monitor.submit({"op": "probe", "id": sid}), timeout=3.0)
    probe_data = motor_monitor.get_state().get("probe", {})
    return {"ok": True, "probe": {str(k): v for k, v in probe_data.items() if k in ids}}


# ---------------- 命名位姿（home）与 MoveJ ----------------

def snapshot_pose():
    """读当前六轴实际角度。返回 (pose, err)；gripper 只记录，不参与五轴 MoveJ。"""
    st = motor_monitor.get_state() or {}
    age = st.get("age")
    if age is not None and float(age) > 2.0:
        return None, "motor state stale %.2fs" % float(age)
    motors = {m.get("id"): m for m in (st.get("motors") or [])}
    joints, raw = {}, {}
    for joint in ARM_JOINTS:
        item = _item_for(joint)
        if not item:
            return None, "no motor mapping for %s" % joint
        sid = int(item["motor"])
        m = motors.get(sid)
        if not m or not m.get("online") or m.get("pos_raw") is None:
            return None, "motor %d offline" % sid
        raw[joint] = int(m["pos_raw"])
        joints[joint] = round(raw_to_deg(item, raw[joint]), 2)
    grip = None
    gitem = _item_for("Joint_6")
    if gitem:
        g = motors.get(int(gitem["motor"]))
        if g and g.get("online") and g.get("pos_raw") is not None:
            grip = {"motor": int(gitem["motor"]), "raw": int(g["pos_raw"]),
                    "deg": round(raw_to_deg(gitem, g["pos_raw"]), 2)}
    return {"joints": joints, "raw": raw, "gripper": grip}, ""


def record_home(name="home", path=None):
    """把当前电机实际角度记录成命名位姿文件（默认 home.json）。"""
    try:
        p = path or _pose_path(name)
    except ValueError as e:
        return {"ok": False, "error": str(e)}
    pose, err = snapshot_pose()
    if err:
        return {"ok": False, "error": err}
    doc = {
        "_comment": "命名位姿：record 时读到的六轴实际角度（度）。MoveJ 以此为 target，"
                    "起点永远是执行时的当前实际角度；raw 为电机计数便于复核；"
                    "gripper 仅记录，不参与五轴 MoveJ。",
        "name": name,
        "recorded_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "joints": pose["joints"],
        "raw": pose["raw"],
        "gripper": pose["gripper"],
    }
    tmp = p + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(doc, f, ensure_ascii=False, indent=2)
        f.write("\n")
    os.replace(tmp, p)
    print("[arm_ctrl] record pose %s -> %s %s" % (name, p, pose["joints"]), flush=True)
    return {"ok": True, "name": name, "path": p, "pose": doc}


def load_home(name="home", path=None):
    """读命名位姿文件；缺失时返回 ok=False，不抛异常。"""
    try:
        p = path or _pose_path(name)
    except ValueError as e:
        return {"ok": False, "error": str(e)}
    try:
        with open(p, "r", encoding="utf-8") as f:
            d = json.load(f) or {}
    except FileNotFoundError:
        return {"ok": False, "error": "位姿 %s 未记录（%s 不存在）" % (name, p)}
    except Exception as e:
        return {"ok": False, "error": "位姿读取失败: %s" % e}
    if not isinstance(d, dict) or not (d.get("joints") or {}):
        return {"ok": False, "error": "位姿文件格式不对: %s" % p}
    d["path"] = p
    return {"ok": True, "name": d.get("name") or name, "pose": d}


def _preview_legs(pairs):
    """MoveJ 只读预算：各轴当前实际位置 -> 目标位置（不下发）。"""
    legs = []
    for joint, deg in pairs:
        item = _item_for(joint)
        if not item:
            return None, "no motor mapping for %s" % joint
        sid = int(item["motor"])
        m = _motor(sid)
        if not m or not m.get("online") or m.get("pos_raw") is None:
            return None, "motor %d offline" % sid
        try:
            deg = float(deg)
        except (TypeError, ValueError):
            return None, "bad target for %s" % joint
        start = int(m["pos_raw"])
        target = deg_to_raw(item, deg)
        legs.append({"joint": joint, "sid": sid, "q0": start, "delta": target - start,
                     "target": target, "deg": deg,
                     "start_deg": round(raw_to_deg(item, start), 2),
                     "target_deg": round(raw_to_deg(item, target), 2)})
    return legs, ""


def movej(targets=None, limit=None, name=None, dry_run=False):
    """MoveJ：以电机当前实际角度为起点，七段插值到指定关节角。

    targets: {"Joint_1": 179.2, ...} 或 [J1..J5]（度）
    name:    直接用已记录的命名位姿（如 "home"），与 targets 二选一
    dry_run: 只算轨迹不动作，用于执行前确认
    """
    if name:
        hp = load_home(name)
        if not hp.get("ok"):
            return {"ok": False, "error": hp.get("error")}
        tg = (hp.get("pose") or {}).get("joints") or {}
        pairs = [(j, tg.get(j)) for j in ARM_JOINTS]
    elif isinstance(targets, dict):
        pairs = [(j, targets.get(j)) for j in ARM_JOINTS]
    elif isinstance(targets, (list, tuple)):
        if len(targets) < len(ARM_JOINTS):
            return {"ok": False, "error": "need 5 target angles (J1-J5), got %d" % len(targets)}
        pairs = list(zip(ARM_JOINTS, targets))
    else:
        return {"ok": False, "error": "targets must be a dict or a 5-element list"}
    if any(v is None for _, v in pairs):
        return {"ok": False, "error": "need target angles for J1-J5"}

    legs, err = _preview_legs(pairs)
    if err:
        return {"ok": False, "error": err}
    dmax = max(abs(l["delta"]) for l in legs)
    step_deg = dmax / COUNTS_PER_DEG
    preview = {
        "name": name,
        "legs": [{"joint": l["joint"], "motor": l["sid"],
                  "start_deg": l["start_deg"], "target_deg": l["target_deg"],
                  "delta_deg": round(l["delta"] / COUNTS_PER_DEG, 2)} for l in legs],
        "max_step_deg": round(step_deg, 2),
    }
    if step_deg > MAX_STEP_DEG:
        return {"ok": False,
                "error": "step %.1f deg exceeds limit %.1f deg" % (step_deg, MAX_STEP_DEG),
                "preview": preview}
    if dry_run:
        samples = plan7(dmax) if dmax > 0 else [0.0]
        preview["points"] = len(samples)
        preview["duration"] = round((len(samples) - 1) * SAMPLE_DT, 2)
        return {"ok": True, "dry_run": True, "preview": preview}

    res = move_all({l["joint"]: l["deg"] for l in legs}, limit)
    res["mode"] = "movej"
    if name:
        res["name"] = name
    res["preview"] = preview
    return res


def load_trajectories():
    """读命名轨迹表；文件缺失或损坏时返回空表，不影响其它功能。"""
    try:
        with open(TRAJ_PATH, "r", encoding="utf-8") as f:
            return (json.load(f) or {}).get("trajectories") or {}
    except FileNotFoundError:
        return {}
    except Exception as e:
        print("[arm_ctrl] load trajectories failed: %s" % e, flush=True)
        return {}


def _apply_gripper_later(kind):
    while get_state().get("moving"):
        time.sleep(0.1)
    time.sleep(0.3)
    try:
        import gripper
        ok, err = gripper.command(kind, source="trajectory")
        print("[arm_ctrl] trajectory gripper %s -> ok=%s %s" % (kind, ok, err), flush=True)
    except Exception as e:
        print("[arm_ctrl] trajectory gripper failed: %s" % e, flush=True)


def run_trajectory(name, limit=None):
    """按名字执行预设轨迹：五关节同步七段插值，到位后再做夹爪动作。"""
    trajs = load_trajectories()
    t = trajs.get(name)
    if not t:
        return {"ok": False, "error": "unknown trajectory: %s" % name, "known": sorted(trajs)}
    joints = t.get("joints") or {}
    targets = [joints.get(j) for j in ARM_JOINTS]
    if any(v is None for v in targets):
        return {"ok": False, "error": "trajectory %s missing joints" % name,
                "need": list(ARM_JOINTS)}
    res = move_all(targets, limit)
    res["trajectory"] = name
    grip = t.get("gripper")
    if res.get("ok") and grip in ("open", "close"):
        threading.Thread(target=_apply_gripper_later, args=(grip,), daemon=True).start()
        res["gripper"] = grip
    return res


def move_all(targets, limit=None):
    """五关节同步七段插值：共用同一时间标度，路径 = 关节空间直线。

    折叠起始姿态的机械余量只有零点几毫米，单关节硬拗会被互锁顶住；
    同步插值保证轨迹始终落在仿真验证过的那条直线上。
    limit 为力矩限幅（0-1000，100=10%），默认用模块常量。
    """
    global _job
    limit = max(0, min(1000, int(TORQUE_LIMIT if limit is None else limit)))
    if isinstance(targets, dict):
        pairs = [(j, targets.get(j)) for j in ARM_JOINTS]
    else:
        pairs = list(zip(ARM_JOINTS, targets))
    if any(v is None for _, v in pairs):
        return {"ok": False, "error": "need target angles for J1-J5"}
    with _lock:
        if _job is not None:
            return {"ok": False, "error": "busy: a move is already running"}

    legs = []
    for joint, deg in pairs:
        item = _item_for(joint)
        if not item:
            return {"ok": False, "error": "no motor mapping for %s" % joint}
        sid = int(item["motor"])
        m = _motor(sid)
        if not m or not m.get("online") or m.get("pos_raw") is None:
            return {"ok": False, "error": "motor %d offline" % sid}
        try:
            deg = float(deg)
        except (TypeError, ValueError):
            return {"ok": False, "error": "bad target for %s" % joint}
        start = int(m["pos_raw"])
        target = deg_to_raw(item, deg)
        legs.append({"sid": sid, "joint": joint, "q0": start,
                     "delta": target - start, "target": target,
                     "deg": round(raw_to_deg(item, target), 2)})

    dmax = max(abs(l["delta"]) for l in legs)
    if dmax / COUNTS_PER_DEG > MAX_STEP_DEG:
        return {"ok": False, "error": "step %.1f deg exceeds limit %.1f"
                % (dmax / COUNTS_PER_DEG, MAX_STEP_DEG)}

    # 1) 使能：逐条等回执，不能把「已提交」当成「已使能」
    prime_limit = max(limit, PRIME_LIMIT_MIN)
    seqs = [motor_monitor.submit({"op": "params", "id": l["sid"], "mode": MODE,
                                  "acc": ACC, "speed": SPEED,
                                  "limit": prime_limit, "torque": True}) for l in legs]
    for leg, s in zip(legs, seqs):
        r = motor_monitor.wait_result(s, timeout=4.0)
        if not r["ok"]:
            return {"ok": False, "error": "M%d enable failed: %s" % (leg["sid"], r["error"])}
        with _lock:
            _state["enabled"][leg["sid"]] = True

    # 2) 目标钉在当前值，再读回扭矩寄存器确认真的上了扭矩
    for leg in legs:
        motor_monitor.wait_result(motor_monitor.submit(
            {"op": "goal", "id": leg["sid"], "pos": leg["q0"]}), timeout=3.0)
    for leg in legs:
        motor_monitor.wait_result(motor_monitor.submit(
            {"op": "probe", "id": leg["sid"]}), timeout=3.0)
    probe = motor_monitor.get_state().get("probe", {})
    bad = ["M%d torque=%s" % (l["sid"], (probe.get(l["sid"]) or {}).get("torque"))
           for l in legs if (probe.get(l["sid"]) or {}).get("torque") != 1]
    if bad:
        return {"ok": False, "error": "torque not on: " + ", ".join(bad), "probe": probe}

    def _check_drift():
        out = []
        for leg in legs:
            now = (_motor(leg["sid"]) or {}).get("pos_raw")
            if now is None:
                out.append("M%d offline" % leg["sid"])
            else:
                d = (now - leg["q0"]) / COUNTS_PER_DEG
                if abs(d) > PRIME_DRIFT_DEG:
                    out.append("M%d %.1f deg" % (leg["sid"], d))
        return out

    time.sleep(PRIME_SETTLE)
    drift = _check_drift()
    if drift:
        # 使能瞬间的重力下垂：重新钉住当前值，再给一轮稳定时间
        print("[arm_ctrl] prime drift %s -> re-pin & settle again" % ", ".join(drift), flush=True)
        for leg in legs:
            cur = (_motor(leg["sid"]) or {}).get("pos_raw")
            if cur is None:
                continue
            leg["q0"] = int(cur)
            leg["delta"] = leg["target"] - leg["q0"]
            motor_monitor.wait_result(motor_monitor.submit(
                {"op": "goal", "id": leg["sid"], "pos": leg["q0"]}), timeout=3.0)
        time.sleep(PRIME_SETTLE)
        drift = _check_drift()
    if drift:
        return {"ok": False, "error": "prime drift: " + ", ".join(drift)}

    ref = plan7(dmax) if dmax > 0 else [0.0]
    span = ref[-1] or 1.0
    alpha = [s / span for s in ref]
    job = {"legs": legs, "alpha": alpha, "dt": SAMPLE_DT}
    try:
        motor_monitor.flush()      # 清掉上一次遗留的目标点，避免起步先串到旧位置
    except Exception:
        pass
    _ensure_worker()
    with _lock:
        _job = job
        _state.update({
            "moving": True, "joint": "Joint_1..5", "motor": None,
            "start_raw": legs[0]["q0"], "target_raw": legs[0]["target"],
            "target_deg": None, "samples": len(alpha), "sent": 0,
            "error": "", "last_ts": time.time(),
            "moves": _state["moves"] + 1,
        })
    print("[arm_ctrl] move_all dmax=%.1f deg points=%d duration=%.2fs"
          % (dmax / COUNTS_PER_DEG, len(alpha), (len(alpha) - 1) * SAMPLE_DT), flush=True)
    return {"ok": True, "points": len(alpha),
            "duration": round((len(alpha) - 1) * SAMPLE_DT, 2),
            "limit": prime_limit,
            "legs": [{"joint": l["joint"], "motor": l["sid"], "start_raw": l["q0"],
                      "target_raw": l["target"], "target_deg": l["deg"]} for l in legs]}


# ---------------- 任务（多段 MoveJ 串接） ----------------
_task_lock = threading.RLock()
_task_abort = threading.Event()
_task = {"name": "", "steps": [], "index": -1, "running": False,
         "error": "", "ts": 0.0, "done": [], "log": []}


def load_tasks():
    try:
        with open(TASKS_PATH, "r", encoding="utf-8") as f:
            d = json.load(f) or {}
    except FileNotFoundError:
        return {"ok": False, "error": "tasks.json 不存在", "tasks": {}}
    except Exception as e:
        return {"ok": False, "error": "tasks.json 读取失败: %s" % e, "tasks": {}}
    tasks = d.get("tasks") if isinstance(d, dict) else None
    if not isinstance(tasks, dict):
        return {"ok": False, "error": "tasks.json 缺少 tasks 字段", "tasks": {}}
    return {"ok": True, "path": TASKS_PATH, "tasks": tasks}


def task_state():
    with _task_lock:
        st = dict(_task)
        st["steps"] = list(_task["steps"])
        st["done"] = list(_task["done"])
        st["log"] = list(_task["log"])
    return st


def _norm_step(s):
    """步骤归一：字符串 -> {"pose":..,"dwell":0,"gripper":None}；
    字典 -> {"pose":..,"dwell":秒,"gripper":open|close|auto|None}。"""
    if isinstance(s, str):
        return {"pose": s, "dwell": 0.0, "gripper": None}
    if isinstance(s, dict):
        pose = s.get("pose") or s.get("name")
        try:
            dwell = max(0.0, float(s.get("dwell") or 0.0))
        except (TypeError, ValueError):
            return None
        gp = s.get("gripper")
        gp = str(gp).strip().lower() if gp else None
        if gp not in (None, "open", "close", "auto"):
            return None
        if not pose:
            # 纯夹爪步骤：不移动，只下发 open/close（用于任务开头先张开）
            return {"pose": None, "dwell": dwell, "gripper": gp} if gp in ("open", "close") else None
        return {"pose": str(pose), "dwell": dwell, "gripper": gp}
    return None


def _gripper_counts():
    try:
        with open(os.path.join(HERE, "gripper_config.json"), "r", encoding="utf-8") as f:
            cfg = json.load(f) or {}
        return float(cfg.get("open_counts", 2021)), float(cfg.get("close_counts", 1593))
    except Exception:
        return 2021.0, 1593.0


def _resolve_gripper(step):
    """该段是否下发夹爪动作。open/close 直接用；auto 按位姿文件里的夹爪状态推断；None 不碰。"""
    want = step.get("gripper")
    if not want:
        return None
    if want in ("open", "close"):
        return want
    pose = load_home(step["pose"]).get("pose") or {}
    gp = pose.get("gripper") or {}
    st = str(gp.get("state") or "").strip().lower()
    if st in ("open", "close"):
        return st
    raw = gp.get("raw")
    if raw is None:
        return None
    o, c = _gripper_counts()
    return "open" if float(raw) >= (o + c) / 2.0 else "close"


def _task_steps(name):
    t = load_tasks()
    if not t.get("ok"):
        return None, t
    spec = t["tasks"].get(name)
    if not isinstance(spec, dict):
        return None, {"ok": False, "error": "no such task: %s" % name}
    raw = spec.get("steps") or []
    if not raw:
        return None, {"ok": False, "error": "task %s has no steps" % name}
    steps = []
    for s in raw:
        n = _norm_step(s)
        if n is None:
            return None, {"ok": False, "error": "bad step in task %s: %r" % (name, s)}
        steps.append(n)
    missing = [x["pose"] for x in steps if x["pose"] and not load_home(x["pose"]).get("ok")]
    if missing:
        return None, {"ok": False, "error": "missing pose files: %s" % ", ".join(missing)}
    return steps, spec


def preview_task(name):
    """只读预演：首段起点取当前实际角度，后续段起点取上一段终点；不下发任何指令。"""
    steps, spec = _task_steps(name)
    if steps is None:
        return spec
    cur = {}
    for joint in ARM_JOINTS:
        item = _item_for(joint)
        if not item:
            return {"ok": False, "error": "no motor mapping for %s" % joint}
        m = _motor(int(item["motor"]))
        if not m or not m.get("online") or m.get("pos_raw") is None:
            return {"ok": False, "error": "motor for %s offline" % joint}
        cur[joint] = int(m["pos_raw"])
    out = []
    total = 0.0
    for step in steps:
        legs = []
        dmax = 0
        if step["pose"]:
            pose = load_home(step["pose"])["pose"]
            for joint in ARM_JOINTS:
                item = _item_for(joint)
                target = deg_to_raw(item, pose["joints"][joint])
                delta = target - cur[joint]
                dmax = max(dmax, abs(delta))
                legs.append({"joint": joint, "motor": int(item["motor"]),
                             "start_deg": round(raw_to_deg(item, cur[joint]), 2),
                             "target_deg": round(raw_to_deg(item, target), 2),
                             "delta_deg": round(delta / COUNTS_PER_DEG, 2)})
                cur[joint] = target
        samples = plan7(dmax) if dmax > 0 else [0.0]
        dur = round((len(samples) - 1) * SAMPLE_DT, 2)
        total += dur + step["dwell"] + TASK_STEP_PAUSE
        out.append({"step": step["pose"], "dwell": step["dwell"],
                    "gripper": _resolve_gripper(step),
                    "no_move": bool(dmax == 0), "legs": legs,
                    "max_step_deg": round(dmax / COUNTS_PER_DEG, 2),
                    "points": len(samples), "duration": dur,
                    "over_limit": bool(dmax / COUNTS_PER_DEG > MAX_STEP_DEG)})
    return {"ok": True, "task": name, "steps": out, "total_duration": round(total, 2)}


def run_task(name):
    """异步执行任务：按 steps 顺序逐段 MoveJ，立即返回；进度看 /arm_ctrl/tasks。"""
    steps, spec = _task_steps(name)
    if steps is None:
        return spec
    with _task_lock:
        if _task.get("running"):
            return {"ok": False, "error": "busy: task %s is running" % _task.get("name")}
    with _lock:
        if _job is not None:
            return {"ok": False, "error": "busy: a move is already running"}
    _task_abort.clear()
    with _task_lock:
        _task.update({"name": name, "steps": list(steps), "index": -1, "running": True,
                      "error": "", "ts": time.time(), "done": [], "log": []})
    threading.Thread(target=_task_worker, args=(name, list(steps)),
                     name="arm-task", daemon=True).start()
    return {"ok": True, "task": name, "async": True,
            "steps": [x["pose"] or ("gripper:%s" % x["gripper"]) for x in steps]}


def _task_worker(name, steps):
    def finish(err):
        try:
            gripper.set_task_lock(False)
        except Exception:
            pass
        with _task_lock:
            _task.update({"running": False, "error": err, "ts": time.time()})

    try:
        gripper.set_task_lock(True)
    except Exception as e:
        print("[arm_ctrl] gripper task lock failed: %s" % e, flush=True)

    for i, step in enumerate(steps):
        pose = step["pose"]
        label = pose or ("gripper:%s" % step["gripper"])
        if _task_abort.is_set():
            return finish("aborted")
        with _task_lock:
            _task["index"] = i
            _task["log"].append("%s start" % label)

        if pose:
            legs, err = _preview_legs([(j, load_home(pose)["pose"]["joints"][j]) for j in ARM_JOINTS])
            if err:
                return finish("step %s: %s" % (pose, err))
        else:
            legs = []
        if legs and max(abs(l["delta"]) for l in legs) > 0:
            res = movej(name=pose)
            if not res.get("ok"):
                return finish("step %s: %s" % (pose, res.get("error")))
            t0 = time.time()
            while True:
                if _task_abort.is_set():
                    stop()
                    return finish("aborted")
                if not get_state().get("moving"):
                    break
                if time.time() - t0 > TASK_STEP_TIMEOUT:
                    return finish("step %s timeout" % pose)
                time.sleep(0.05)
        elif pose:
            with _task_lock:
                _task["log"].append("%s already at pose, skip MoveJ" % pose)

        kind = _resolve_gripper(step)
        if kind:
            ok, gerr = gripper.command(kind, source="task")
            with _task_lock:
                _task["log"].append("%s gripper %s %s"
                                    % (label, kind, "ok" if ok else gerr))
            if not ok:
                return finish("step %s gripper %s: %s" % (label, kind, gerr))

        if step["dwell"] > 0:
            t1 = time.time()
            while time.time() - t1 < step["dwell"]:
                if _task_abort.is_set():
                    stop()
                    return finish("aborted")
                time.sleep(0.05)
            with _task_lock:
                _task["log"].append("%s dwell %.1fs" % (label, step["dwell"]))

        with _task_lock:
            _task["done"].append(label)
            _task["log"].append("%s done" % label)
        if i < len(steps) - 1:
            time.sleep(TASK_STEP_PAUSE)
    finish("")


def get_state():
    with _lock:
        st = dict(_state)
        st["enabled"] = dict(_state["enabled"])
    st["params"] = {"mode": MODE, "acc": ACC, "speed": SPEED, "torque_limit": TORQUE_LIMIT}
    try:
        st["link"] = motor_monitor.metrics()
    except Exception:
        st["link"] = {}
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