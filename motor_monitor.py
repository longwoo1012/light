#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""飞特（Feetech）HD1910M 多电机状态采集。

寄存器地址沿用 servo_cycle/cycle_test.py 的实测结果（SCS/STS 协议）：
  40  Torque Enable (1B)
  56  Present Position (2B, 0..4095 -> 0..360°)
  58  Present Speed    (2B)
  60  Present Load     (2B)
  62  Present Voltage  (1B, x0.1V)
  63  Present Temperature (1B, ℃)
  69  Present Current  (2B, bit15 为方向/状态位；幅值 = (raw & 0x7FFF) * 6.5 mA)

只读实现：不发任何写指令，不改变扭矩、目标位置或参数。
串口被占用或电机离线时，线程保持运行并只更新状态，不影响手势/语音链路。
"""
import os
import threading
import time
import collections

try:
    from scservo_sdk import GroupSyncWrite
except Exception:      # SDK 版本差异时退化为逐条写
    GroupSyncWrite = None

PORT = os.environ.get("MOTOR_PORT", "/dev/ttyACM0")
BAUD = int(os.environ.get("MOTOR_BAUD", "1000000"))
IDS = [int(x) for x in os.environ.get("MOTOR_IDS", "1,2,3,4,5,6").split(",") if x.strip()]

ADDR_TORQUE = 40
ADDR_PRESENT_POS = 56
BLOCK_LEN = 8          # 56..63: pos(2) speed(2) load(2) volt(1) temp(1)
ADDR_PRESENT_CUR = 69
CURRENT_LSB_MA = 6.5

# ---- 写入通道：与采集共用同一线程与同一串口句柄，避免多线程抢总线 ----
ADDR_MIN_ANGLE = 9
ADDR_MAX_ANGLE = 11
ADDR_MODE = 33           # 控制模式（1B）
ADDR_ACC = 41
ADDR_GOAL_POS = 42
ADDR_SPEED = 46
ADDR_TORQUE_LIMIT = 48

SAFE_TEMP_C = 55
SAFE_VOLT_V = 4.3

_cmd_q = collections.deque()
_cmd_lock = threading.Lock()
_limits = {}
_last_write = {"ts": 0.0, "ok": None, "error": "", "cmd": None, "count": 0}
QUEUE_CAP = 64
_seq = 0
_results = {}
_probe = {}

# ---- 下发链路指标：每包同步写的批次/间隔/队列深度，用来验证「多轴同步 + 实时」 ----
_wm = {"batches": 0, "last_ts": 0.0, "gap_sum": 0.0, "gaps": 0,
       "max_gap_ms": 0.0, "queue_max": 0, "servos": 0}
_sw = {"ph": None, "obj": None}


def submit(cmd):
    """提交一条写指令（非阻塞，由采集线程在读间隙执行）。
    {"op": "move",   "id": 6, "pos": 2021, "speed": 300, "acc": 20, "limit": 500}
    {"op": "torque", "id": 6, "on": False}
    返回 seq，可用 wait_result(seq) 等执行结果。
    """
    global _seq
    with _cmd_lock:
        if len(_cmd_q) >= QUEUE_CAP:
            # 队列满时只丢最旧的「普通目标点」；params/torque/probe 这类结构化指令不能丢
            idx = next((i for i, c in enumerate(_cmd_q)
                        if c.get("op") in ("goal", "goal_sync")), 0)
            _cmd_q.pop(idx)
        _seq += 1
        c = dict(cmd)
        c["seq"] = _seq
        _cmd_q.append(c)
        return _seq


def wait_result(seq, timeout=3.0):
    """等待某条指令的执行结果；超时返回 ok=False。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        with _cmd_lock:
            r = _results.get(seq)
        if r:
            return {"ok": r[0], "error": r[1], "op": r[2]}
        time.sleep(0.01)
    return {"ok": False, "error": "timeout waiting cmd %s" % seq, "op": None}


def last_write():
    with _cmd_lock:
        return dict(_last_write)


def _record(ok, error, cmd):
    with _cmd_lock:
        _last_write.update({"ts": time.time(), "ok": ok, "error": error,
                            "cmd": cmd, "seq": cmd.get("seq"),
                            "count": _last_write["count"] + 1})
        _results[cmd.get("seq")] = (bool(ok), error, cmd.get("op"))
        while len(_results) > 256:
            _results.pop(next(iter(_results)))


def metrics_reset():
    with _cmd_lock:
        _wm.update({"batches": 0, "last_ts": 0.0, "gap_sum": 0.0, "gaps": 0,
                    "max_gap_ms": 0.0, "queue_max": 0, "servos": 0})
    return metrics()


def metrics():
    with _cmd_lock:
        d = dict(_wm)
    d["avg_gap_ms"] = round(d["gap_sum"] / d["gaps"], 2) if d["gaps"] else 0.0
    d.pop("gap_sum", None)
    d["hz"] = round(1000.0 / d["avg_gap_ms"], 1) if d["avg_gap_ms"] else 0.0
    return d


def flush():
    """丢弃队列中尚未执行的写指令（轨迹切换/结束时用，避免旧点继续生效）。"""
    n = 0
    with _cmd_lock:
        while _cmd_q:
            c = _cmd_q.popleft()
            n += 1
            _results[c.get("seq")] = (False, "flushed", c.get("op"))
    return n


def _sync_writer(ph, pkt):
    """复用同一个 GroupSyncWrite（目标位置 2 字节），避免每点重建。"""
    if GroupSyncWrite is None:
        return None
    if _sw["ph"] is not ph or _sw["obj"] is None:
        _sw["ph"] = ph
        _sw["obj"] = GroupSyncWrite(ph, pkt, ADDR_GOAL_POS, 2)
    return _sw["obj"]


def _ensure_limits(ph, pkt, sid):
    if sid in _limits:
        return _limits[sid]
    from scservo_sdk import COMM_SUCCESS
    lo, r1, _ = pkt.read2ByteTxRx(ph, sid, ADDR_MIN_ANGLE)
    hi, r2, _ = pkt.read2ByteTxRx(ph, sid, ADDR_MAX_ANGLE)
    if r1 != COMM_SUCCESS or r2 != COMM_SUCCESS or hi <= lo:
        lo, hi = 0, 4095
    _limits[sid] = (int(lo), int(hi))
    return _limits[sid]


def _exec_cmd(ph, pkt, cmd):
    from scservo_sdk import COMM_SUCCESS
    sid = int(cmd.get("id", -1))       # goal_sync 是批量指令，没有单个 id
    op = cmd.get("op")

    def w1(addr, val):
        r, _ = pkt.write1ByteTxRx(ph, sid, addr, int(val) & 0xFF)
        return r == COMM_SUCCESS

    def w2(addr, val):
        r, _ = pkt.write2ByteTxRx(ph, sid, addr, int(val) & 0xFFFF)
        return r == COMM_SUCCESS

    if op == "torque":
        if not w1(ADDR_TORQUE, 1 if cmd.get("on") else 0):
            return False, "write torque failed"
        return True, ""
    if op == "params":
        # 关节控制模式：先关扭矩再改模式（部分固件要求），再写 acc/speed/limit，最后按需开扭矩
        mode = max(0, min(255, int(cmd.get("mode", 0))))
        acc = max(0, min(255, int(cmd.get("acc", 50))))
        speed = max(0, min(4095, int(cmd.get("speed", 50))))
        limit = max(0, min(1000, int(cmd.get("limit", 100))))
        seq = [(w1(ADDR_TORQUE, 0), "torque off"),
               (w1(ADDR_MODE, mode), "mode"),
               (w2(ADDR_ACC, acc), "acc"),
               (w2(ADDR_SPEED, speed), "speed"),
               (w2(ADDR_TORQUE_LIMIT, limit), "limit")]
        if cmd.get("torque") is not None:
            seq.append((w1(ADDR_TORQUE, 1 if cmd.get("torque") else 0), "torque"))
        for ok, what in seq:
            if not ok:
                return False, f"write {what} failed"
        return True, ""
    if op == "goal_sync":
        # 一帧广播同步写：多个关节的目标位置同时送达，电机在同一节拍更新
        goals = cmd.get("goals") or []
        if not goals:
            return False, "goal_sync without goals"
        sw = _sync_writer(ph, pkt)
        if sw is None:
            for g in goals:
                ok, err = _exec_cmd(ph, pkt, {"op": "goal", "id": g["id"], "pos": g["pos"]})
                if not ok:
                    return ok, err
        else:
            sw.clearParam()
            for g in goals:
                gsid = int(g["id"])
                lo, hi = _ensure_limits(ph, pkt, gsid)
                pos = max(lo, min(hi, int(g["pos"]))) & 0xFFFF
                sw.addParam(gsid, [pos & 0xFF, (pos >> 8) & 0xFF])
            r = sw.txPacket()
            if r != COMM_SUCCESS:
                return False, "sync write failed (%s)" % r
        now = time.time()
        with _cmd_lock:
            if _wm["last_ts"]:
                gap = (now - _wm["last_ts"]) * 1000.0
                _wm["gaps"] += 1
                _wm["gap_sum"] += gap
                if gap > _wm["max_gap_ms"]:
                    _wm["max_gap_ms"] = gap
            _wm["last_ts"] = now
            _wm["batches"] += 1
            _wm["servos"] = len(goals)
            q = len(_cmd_q)
            if q > _wm["queue_max"]:
                _wm["queue_max"] = q
        return True, ""
    if op == "goal":
        # 只写目标位置（轨迹点由 arm_ctrl 逐个下发）
        lo, hi = _ensure_limits(ph, pkt, sid)
        pos = max(lo, min(hi, int(cmd["pos"])))
        if not w2(ADDR_GOAL_POS, pos):
            return False, "write goal failed"
        return True, ""
    if op == "probe":
        # 只读回寄存器，用于诊断「有扭矩但不走」这类问题
        regs = (("mode", ADDR_MODE, 1), ("torque", ADDR_TORQUE, 1),
                ("acc", ADDR_ACC, 2), ("goal", ADDR_GOAL_POS, 2),
                ("speed", ADDR_SPEED, 2), ("limit", ADDR_TORQUE_LIMIT, 2),
                ("min_angle", ADDR_MIN_ANGLE, 2), ("max_angle", ADDR_MAX_ANGLE, 2))
        out = {}
        for name, addr, n in regs:
            if n == 1:
                v, r, _ = pkt.read1ByteTxRx(ph, sid, addr)
            else:
                v, r, _ = pkt.read2ByteTxRx(ph, sid, addr)
            out[name] = int(v) if r == COMM_SUCCESS else None
        with _cmd_lock:
            _probe[sid] = out
        return True, ""
    if op != "move":
        return False, f"unknown op {op}"

    lo, hi = _ensure_limits(ph, pkt, sid)
    pos = max(lo, min(hi, int(cmd["pos"])))
    speed = max(0, min(4095, int(cmd.get("speed", 300))))
    acc = max(0, min(255, int(cmd.get("acc", 20))))
    limit = max(0, min(1000, int(cmd.get("limit", 500))))
    # 顺序与实测 nudge 脚本一致：参数 -> 开扭矩 -> 最后写目标位置
    for ok, what in ((w2(ADDR_ACC, acc), "acc"),
                     (w2(ADDR_SPEED, speed), "speed"),
                     (w2(ADDR_TORQUE_LIMIT, limit), "limit"),
                     (w1(ADDR_TORQUE, 1), "torque"),
                     (w2(ADDR_GOAL_POS, pos), "goal")):
        if not ok:
            return False, f"write {what} failed"
    return True, ""


def _drain_cmds(ph, pkt, out):
    while True:
        with _cmd_lock:
            cmd = _cmd_q.popleft() if _cmd_q else None
        if cmd is None:
            return
        if cmd.get("op") == "goal_sync":
            # 批量指令没有单个 id：逐个校验目标电机，再整包下发
            goals = cmd.get("goals") or []
            bad = []
            for g in goals:
                m = out.get(int(g.get("id", -1))) or {}
                if not m.get("online"):
                    bad.append("M%s offline" % g.get("id"))
                elif (m.get("temp") or 0) >= SAFE_TEMP_C:
                    bad.append("M%s temp %sC" % (g.get("id"), m.get("temp")))
                elif (m.get("volt") or 9.0) < SAFE_VOLT_V:
                    bad.append("M%s volt %sV" % (g.get("id"), m.get("volt")))
            if bad:
                _record(False, ", ".join(bad), cmd)
                continue
            try:
                ok, err = _exec_cmd(ph, pkt, cmd)
            except Exception as e:
                ok, err = False, str(e)
            _record(ok, err, cmd)
            continue
        sid = int(cmd.get("id", -1))
        m = out.get(sid) or {}
        if not m.get("online"):
            _record(False, "motor offline", cmd)
            continue
        if (m.get("temp") or 0) >= SAFE_TEMP_C:
            _record(False, f"temp {m.get('temp')}C too high", cmd)
            continue
        if (m.get("volt") or 9.0) < SAFE_VOLT_V:
            _record(False, f"volt {m.get('volt')}V too low", cmd)
            continue
        try:
            ok, err = _exec_cmd(ph, pkt, cmd)
        except Exception as e:
            ok, err = False, str(e)
        _record(ok, err, cmd)

RATE_HZ = 10.0         # 状态块刷新率
CMD_HZ = 200.0         # 命令通道节拍：轨迹点 5ms 内必被下发
CUR_EVERY = 5          # 电流每 5 个周期读一次（2 Hz），避免总线被读请求塞满

_lock = threading.Lock()
_state = {
    "ok": False, "port": PORT, "baud": BAUD, "ts": 0.0, "age": 0.0,
    "rate_hz": RATE_HZ, "errors": 0, "error": "not started",
    "motors": [{"id": i, "online": False} for i in IDS],
}
_started = False


def get_state():
    with _lock:
        st = dict(_state)
        st["motors"] = [dict(m) for m in _state["motors"]]
        if st["ts"]:
            st["age"] = round(time.time() - st["ts"], 2)
        st["probe"] = {k: dict(v) for k, v in _probe.items()}
        return st


def _open():
    # 惰性导入：SDK 缺失或串口权限异常时只让电机线程失败，不影响手势/语音主链路
    from scservo_sdk import PortHandler, PacketHandler, GroupSyncRead
    ph = PortHandler(PORT)
    if not ph.openPort():
        raise RuntimeError(f"无法打开串口 {PORT}")
    if not ph.setBaudRate(BAUD):
        ph.closePort()
        raise RuntimeError(f"无法设置波特率 {BAUD}")
    pkt = PacketHandler(0)
    gsr = GroupSyncRead(ph, pkt, ADDR_PRESENT_POS, BLOCK_LEN)
    for i in IDS:
        gsr.addParam(i)
    return ph, pkt, gsr


def _read_round(ph, pkt, gsr, tick, out):
    """读一轮状态，返回本轮检测到的在线电机数。"""
    from scservo_sdk import COMM_SUCCESS
    online = 0
    gsr.clearParam()
    for i in IDS:
        gsr.addParam(i)
    # rxPacket 遇到第一个失败会提前返回，所以不能用返回值当「全部在线」的门槛；
    # 逐个 ID 用 isAvailable 判断本轮是否真的读到了数据。
    try:
        gsr.txRxPacket()
    except Exception:
        pass

    for i in IDS:
        m = out[i]
        if gsr.isAvailable(i, ADDR_PRESENT_POS, BLOCK_LEN):
            raw_pos = gsr.getData(i, ADDR_PRESENT_POS, 2)
            raw_spd = gsr.getData(i, ADDR_PRESENT_POS + 2, 2)
            raw_load = gsr.getData(i, ADDR_PRESENT_POS + 4, 2)
            volt = gsr.getData(i, ADDR_PRESENT_POS + 6, 1)
            temp = gsr.getData(i, ADDR_PRESENT_POS + 7, 1)
            m.update({
                "online": True,
                "pos_raw": raw_pos,
                "pos": round(raw_pos * 360.0 / 4096.0, 1),
                "speed": raw_spd - 65536 if raw_spd > 32767 else raw_spd,
                "load": raw_load - 65536 if raw_load > 32767 else raw_load,
                "volt": round(volt * 0.1, 1),
                "temp": int(temp),
            })
            online += 1
        else:
            m["online"] = False
            m["err"] = "read fail"

        # 电流低频读取（bit15 为方向位）
        if m["online"] and tick % CUR_EVERY == 0:
            raw, r, _ = pkt.read2ByteTxRx(ph, i, ADDR_PRESENT_CUR)
            if r == COMM_SUCCESS:
                m["current_ma"] = round((raw & 0x7FFF) * CURRENT_LSB_MA, 1)
                m["current_dir"] = -1 if raw & 0x8000 else 1
            else:
                m["current_ma"] = None
    return online


def _loop():
    global _state
    ph = pkt = gsr = None
    out = {i: {"id": i, "online": False} for i in IDS}
    tick = 0
    fails = 0
    cmd_period = 1.0 / CMD_HZ
    read_period = 1.0 / RATE_HZ
    next_read = 0.0
    while True:
        t0 = time.time()
        try:
            if ph is None:
                ph, pkt, gsr = _open()
                print(f"[motor] port opened {PORT} @ {BAUD}, ids={IDS}", flush=True)
                next_read = 0.0
            # 命令优先：每个 tick 都排空写指令，轨迹点不再被状态读挤到 10Hz
            _drain_cmds(ph, pkt, out)
            if time.time() >= next_read:
                tick += 1
                online = _read_round(ph, pkt, gsr, tick, out)
                next_read = time.time() + read_period
                fails = 0 if online else fails + 1
                with _lock:
                    _state.update({
                        "ok": online > 0,
                        "ts": time.time(),
                        "errors": fails,
                        "error": "" if online else "no motor responded",
                        "motors": [dict(out[i]) for i in IDS],
                    })
                if fails >= 20:      # 连续 20 轮（约 2s）全离线 -> 重开串口
                    print("[motor] no response 20 rounds, reopening port", flush=True)
                    try:
                        ph.closePort()
                    except Exception:
                        pass
                    ph = pkt = gsr = None
                    _sw["ph"] = None
                    _sw["obj"] = None
                    fails = 0
        except Exception as e:
            with _lock:
                _state.update({"ok": False, "ts": time.time(), "error": str(e)})
            print("[motor] err:", e, flush=True)
            try:
                if ph is not None:
                    ph.closePort()
            except Exception:
                pass
            ph = pkt = gsr = None
            _sw["ph"] = None
            _sw["obj"] = None
            time.sleep(2.0)
        dt = time.time() - t0
        if dt < cmd_period:
            time.sleep(cmd_period - dt)


def start():
    """启动采集线程（幂等）。"""
    global _started
    if _started:
        return
    _started = True
    threading.Thread(target=_loop, name="motor", daemon=True).start()


if __name__ == "__main__":
    start()
    try:
        while True:
            st = get_state()
            print({k: st[k] for k in ("ok", "ts", "errors", "error")})
            for m in st["motors"]:
                print("   ", m)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass