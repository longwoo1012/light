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

PORT = os.environ.get("MOTOR_PORT", "/dev/ttyACM0")
BAUD = int(os.environ.get("MOTOR_BAUD", "1000000"))
IDS = [int(x) for x in os.environ.get("MOTOR_IDS", "1,2,3,4,5,6").split(",") if x.strip()]

ADDR_TORQUE = 40
ADDR_PRESENT_POS = 56
BLOCK_LEN = 8          # 56..63: pos(2) speed(2) load(2) volt(1) temp(1)
ADDR_PRESENT_CUR = 69
CURRENT_LSB_MA = 6.5

RATE_HZ = 10.0         # 状态块刷新率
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
    period = 1.0 / RATE_HZ
    while True:
        t0 = time.time()
        try:
            if ph is None:
                ph, pkt, gsr = _open()
                print(f"[motor] port opened {PORT} @ {BAUD}, ids={IDS}", flush=True)
            tick += 1
            online = _read_round(ph, pkt, gsr, tick, out)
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
            time.sleep(2.0)
        dt = time.time() - t0
        if dt < period:
            time.sleep(period - dt)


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