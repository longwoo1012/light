#!/usr/bin/env python3
# 手势检测（优化版）：渲染与推理解耦，三线程
#   reader   : 共享内存读帧 -> 720p 解码(显示) + 640x360 缩帧(推理)
#   inference: MediaPipe Hands lite (complexity=0) 后台尽力追，附带 21 点手势判据
#   render   : 独立 30fps 渲染编码，骨骼 EMA 平滑，显示不再被推理拖慢
# 端点: / 页面  /stream MJPEG  /snapshot 单帧  /stats JSON  /gestures JSON
import collections
import http.server
import json
import mimetypes
import mmap
import os
import signal
import socketserver
import struct
import sys
import threading
import time
from urllib.parse import unquote

import cv2
import numpy as np
import mediapipe as mp

import gesture_rules
import asr_worker
import motor_monitor
import gripper
import arm_ctrl
import voice_cmd
from PIL import Image, ImageDraw, ImageFont

cv2.setNumThreads(2)

SHM_PATH = "/dev/shm/orbbec_frame"
HDR      = struct.Struct("<IIQIIIII")   # magic, seq, ts_ns, jpeg_size, w, h, fps_x100, rsv
DATA_OFF = 64
MAGIC    = 0x4643424F
PORT     = 8080
INFER_W, INFER_H = 640, 360
RENDER_FPS = 30

# ---- URDF 关节 <- 飞特电机映射 ----
# 每个条目: joint=URDF 关节名, motor=电机 ID, offset=零位对应的 pos_raw(0..4095),
#           sign=方向(+1/-1), clamp=[下限, 上限]（度）
# offset 取当前静止姿态的 pos_raw，因此上电静止时模型即 URDF 零位；标定只需改这个文件。
# 飞特 HD1910M: 4096 计数 / 360°，即 1 计数 ≈ 0.0879°。
WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "light_urdf", "web")
JOINT_MAP_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "joint_map.json")

DEFAULT_JOINT_MAP = [
    {"joint": "Joint_1", "motor": 1, "sign": -1, "offset": 2048, "clamp": [-180, 180]},
    {"joint": "Joint_2", "motor": 2, "sign": -1, "offset": 2048, "clamp": [-180, 180]},
    {"joint": "Joint_3", "motor": 3, "sign": -1, "offset": 2048, "clamp": [-180, 180]},
    {"joint": "Joint_4", "motor": 4, "sign": -1, "offset": 2048, "clamp": [-180, 180]},
    {"joint": "Joint_5", "motor": 5, "sign": 1,  "offset": 2048, "clamp": [-180, 180]},
    {"joint": "Joint_6", "motor": 6, "sign": -1, "offset": 1593, "scale": 0.128505, "clamp": [-55, 0]},
    {"joint": "Joint_7", "motor": 6, "sign": 1,  "offset": 1593, "scale": 0.128505, "clamp": [0, 55]},
]


def _load_joint_map():
    try:
        with open(JOINT_MAP_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            data = data.get("joints") or []
        if isinstance(data, list) and data:
            return data
    except FileNotFoundError:
        pass
    except Exception as e:
        print(f"[joints] joint_map.json 读取失败，使用默认映射: {e}", flush=True)
    return DEFAULT_JOINT_MAP


JOINT_MAP = _load_joint_map()


def joint_state():
    st = motor_monitor.get_state()
    motors = st.get("motors", [])
    by_id = {m.get("id"): m for m in motors}
    joints = {}
    for item in JOINT_MAP:
        m = by_id.get(item.get("motor"))
        if not m or not m.get("online") or m.get("pos_raw") is None:
            continue
        # 默认 4096 计数 / 360°；夹爪等需要按实测行程缩放时在 joint_map.json 里给 scale
        scale = float(item.get("scale") or (360.0 / 4096.0))
        deg = (float(m["pos_raw"]) - float(item.get("offset", 0))) * scale
        deg *= float(item.get("sign", 1))
        lo, hi = item.get("clamp") or [-180, 180]
        joints[item["joint"]] = round(max(lo, min(hi, deg)), 2)
    return {
        "ok": bool(joints),
        "units": "deg",
        "source": "fute-hd1910m",
        "timestamp": time.time(),
        "joints": joints,
        "motors": [
            {
                "id": m.get("id"),
                "deg": round(float(m["pos"]), 1) if m.get("pos") is not None else None,
                "raw": m.get("pos_raw"),
                "current_ma": m.get("current_ma"),
                "temp": m.get("temp"),
                "online": m.get("online"),
            }
            for m in motors
        ],
        "motors_online": sum(1 for m in motors if m.get("online")),
        "motors_total": len(motors),
    }

HIST_LEN      = 7   # 时间滤波窗口（帧）
CONFIRM_VOTES = 4   # 窗口内达到该票数才确认手势

lock        = threading.Lock()
disp_frame  = None
disp_seq    = 0
infer_frame = None
infer_seq   = 0
landmarks   = []          # list of [(x,y,z)] normalized, per hand
gesture_state = []        # list of {"label","label_cn","raw","pinch",...}，与 landmarks 同序
latest_jpeg = b""
jpeg_seq    = 0
stats = {"grab_fps": 0.0, "infer_fps": 0.0, "render_fps": 0.0, "hands": 0,
         "latency_ms": 0.0, "gestures": []}

HAND_CONNECTIONS = mp.solutions.hands.HAND_CONNECTIONS
GREEN  = (80, 220, 80)
ORANGE = (60, 160, 255)
YELLOW = (0, 220, 255)

FRAME_LABEL = {"open_palm": "OPEN", "fist": "FIST", "v_sign": "V",
               "point": "POINT", "ok": "OK", "none": "--"}

# ---- ASR 字幕叠加：PIL 渲染中文，缓存避免每帧重排 ----
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
_font_cache = {}
_asr_cache = {"key": None, "bar": None, "y0": 0}


def _font(size):
    f = _font_cache.get(size)
    if f is None:
        f = ImageFont.truetype(FONT_PATH, size)
        _font_cache[size] = f
    return f


PAUSE_CHARS = "，。、！？；：,.!?;:"


def _wrap_lines(d, text, font, width, max_lines):
    """折行：优先在标点/停顿处断开，没有标点才按字符贪心。"""
    lines, cur, last_break = [], "", -1
    for ch in text:
        if d.textlength(cur + ch, font=font) <= width:
            cur += ch
            if ch in PAUSE_CHARS:
                last_break = len(cur)
        else:
            if not cur:
                cur = ch
                continue
            if 0 < last_break < len(cur):
                lines.append(cur[:last_break])
                cur = cur[last_break:] + ch
            else:
                lines.append(cur)
                cur = ch
            last_break = len(cur) if ch in PAUSE_CHARS else -1
            if len(lines) >= max_lines:
                return None
    if cur:
        lines.append(cur)
    return lines if len(lines) <= max_lines else None


def _fit_body(d, body, font, width, max_lines):
    """从尾部取尽可能多的文字；若被截断，首行加前省略号。"""
    if not body:
        return [""]
    lines = _wrap_lines(d, body, font, width, max_lines)
    if lines is not None:
        return lines
    for n in range(len(body) - 1, 0, -1):
        lines = _wrap_lines(d, body[-n:], font, width, max_lines)
        if lines is not None:
            lines[0] = "…" + lines[0]
            return lines
    return ["…"]


def _draw_asr(img, st):
    """底部字幕条：保留「语音:」前缀；长句折两行，超出从前省略。"""
    h, w = img.shape[:2]
    st = st or {}
    text = st.get("text") or ""
    prefix = "语音: "
    if text:
        body, color = text, (130, 255, 170)
    elif st.get("speaking"):
        body, color = "正在听…", (140, 150, 165)
    else:
        body, color = "等待说话…", (140, 150, 165)

    bh = max(84, int(h * 0.15))
    size = max(22, min(int(bh * 0.40), 40))
    key = (prefix, body, color, w, h, size)
    if _asr_cache["key"] != key:
        font = _font(size)
        line_h = size + 6
        bar = Image.new("RGB", (w, bh), (14, 16, 20))
        d = ImageDraw.Draw(bar)
        pw = d.textlength(prefix, font=font)
        max_lines = 2 if bh >= 2 * line_h + 16 else 1
        lines = _fit_body(d, body, font, w - 40 - pw, max_lines)
        total_h = len(lines) * line_h
        y = (bh - total_h) // 2 - 4
        d.text((20, y), prefix, font=font, fill=(120, 200, 155))
        for i, ln in enumerate(lines):
            d.text((20 + pw, y + i * line_h), ln, font=font, fill=color)
        _asr_cache["bar"] = cv2.cvtColor(np.array(bar), cv2.COLOR_RGB2BGR)
        _asr_cache["y0"] = h - bh
        _asr_cache["key"] = key
    # 淡出：超过 HOLD_SEC 后按 age 线性降不透明度，避免字幕突然消失
    age = float(st.get("age") or 0.0)
    fade = 1.0
    if text and age > asr_worker.HOLD_SEC:
        fade = 1.0 - (age - asr_worker.HOLD_SEC) / max(1e-3, asr_worker.FADE_SEC)
    fade = max(0.0, min(1.0, fade))
    if fade <= 0.02:
        return
    wbar = 0.75 * fade
    bar, y0 = _asr_cache["bar"], _asr_cache["y0"]
    roi = img[y0:h]
    cv2.addWeighted(roi, 1.0 - wbar, bar, wbar, 0, roi)


# ---- 电机状态面板（右上角）：飞特 HD1910M x N，只读遥测 ----
MOTOR_WARN_TEMP = 60.0
MOTOR_WARN_VOLT = 4.5


def _draw_motors(img, st):
    """右上角面板：每个电机一行 ID / 角度 / 电压 / 温度 / 电流，底部一行夹爪状态。"""
    motors = (st or {}).get("motors") or []
    if not motors:
        return
    try:
        g = gripper.get_state()
    except Exception:
        g = None
    extra = 26 if (g and g.get("enabled")) else 0
    h, w = img.shape[:2]
    rows = len(motors)
    pw, ph = 300, 46 + rows * 24 + 8 + extra
    x0, y0 = max(0, w - pw - 12), 12
    if y0 + ph > h:
        return
    roi = img[y0:y0 + ph, x0:x0 + pw]
    cv2.addWeighted(roi, 0.35, np.full_like(roi, (14, 16, 20)), 0.65, 0, roi)
    cv2.rectangle(img, (x0, y0), (x0 + pw, y0 + ph), (80, 84, 92), 1)
    online = sum(1 for m in motors if m.get("online"))
    head = f"MOTORS {online}/{rows}   pos    V   C   mA"
    hcol = (90, 220, 120) if online == rows else ((60, 170, 255) if online else (80, 80, 220))
    cv2.putText(img, head, (x0 + 10, y0 + 24), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, hcol, 1, cv2.LINE_AA)
    for i, m in enumerate(motors):
        yy = y0 + 48 + i * 24
        if not m.get("online"):
            cv2.putText(img, f"M{m.get('id', '?')}  offline", (x0 + 10, yy),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.46, (110, 110, 120), 1, cv2.LINE_AA)
            continue
        cur = m.get("current_ma")
        cur_s = f"{cur:5.0f}" if isinstance(cur, (int, float)) else " ----"
        txt = f"M{m['id']} {m['pos']:6.1f} {m['volt']:4.1f} {m['temp']:2d} {cur_s}"
        col = (205, 235, 205)
        if m["temp"] >= MOTOR_WARN_TEMP or m["volt"] < MOTOR_WARN_VOLT:
            col = (60, 165, 255)
        cv2.putText(img, txt, (x0 + 10, yy), cv2.FONT_HERSHEY_SIMPLEX,
                    0.46, col, 1, cv2.LINE_AA)
    if extra:
        yy = y0 + 48 + rows * 24 + 4
        gs_map = {"open": ("GRIP OPEN", (90, 220, 120)),
                  "close": ("GRIP CLOSE", (60, 170, 255)),
                  "idle": ("GRIP IDLE", (150, 150, 160))}
        name, col = gs_map.get(g.get("state"), ("GRIP ?", (150, 150, 160)))
        tgt = g.get("target_deg")
        tail = f" -> {tgt:.1f}" if isinstance(tgt, (int, float)) else ""
        inv = " INV" if g.get("invert") else ""
        err = " ERR" if g.get("error") else ""
        vs = ""
        try:
            v = voice_cmd.get_state()
            if v.get("mode") == "action":
                vs = " | VOICE %.0fs" % float(v.get("left_sec") or 0)
            elif v.get("hits"):
                vs = " | VOICE idle"
        except Exception:
            pass
        cv2.putText(img, f"{name}{tail}{inv}{err}{vs}", (x0 + 10, yy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.46, col, 1, cv2.LINE_AA)


def _track_gestures(lms, ema, hist, confirmed):
    """对每只手做归一化 EMA 平滑 + 判据 + 时间滤波，返回新的跟踪状态。"""
    new_ema, new_hist, new_conf, out = [], [], [], []
    for i, hand in enumerate(lms):
        cur = np.array([(x, y) for x, y, _ in hand], np.float32)
        if i < len(ema) and ema[i].shape == cur.shape:
            cur = ema[i] * 0.55 + cur * 0.45
        new_ema.append(cur)

        g = gesture_rules.classify(cur.tolist())
        h = hist[i] if i < len(hist) else collections.deque(maxlen=HIST_LEN)
        h.append(g["label"])
        label = confirmed[i] if i < len(confirmed) else "none"
        top, cnt = collections.Counter(h).most_common(1)[0]
        if cnt >= CONFIRM_VOTES:
            label = top
        new_hist.append(h)
        new_conf.append(label)
        out.append({"label": label,
                    "label_cn": gesture_rules.LABELS_CN.get(label, label),
                    "raw": g["label"],
                    "pinch": g["pinch"], "pinched": g["pinched"],
                    "fingers": g["fingers"], "thumb": g["thumb"]})
    return new_ema, new_hist, new_conf, out


def reader_loop():
    global disp_frame, disp_seq, infer_frame, infer_seq
    print("[reader] waiting for shm writer...", flush=True)
    while not os.path.exists(SHM_PATH):
        time.sleep(0.3)
    f  = open(SHM_PATH, "rb")
    mm = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
    print("[reader] shm attached", flush=True)
    last = 0
    while True:
        try:
            magic, seq, _ts, size, w, h, gfps, _r = HDR.unpack_from(mm, 0)
            if magic != MAGIC or seq == last:
                time.sleep(0.003)
                continue
            last = seq
            jpeg  = mm[DATA_OFF:DATA_OFF + size]
            frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                continue
            small = cv2.resize(frame, (INFER_W, INFER_H), interpolation=cv2.INTER_AREA)
            with lock:
                disp_frame, disp_seq   = frame, seq
                infer_frame, infer_seq = small, seq
                stats["grab_fps"] = gfps / 100.0
        except Exception as e:
            print("[reader] err:", e, flush=True)
            time.sleep(0.2)

def inference_loop():
    global landmarks, gesture_state
    hands = mp.solutions.hands.Hands(
        static_image_mode=False, model_complexity=0, max_num_hands=2,
        min_detection_confidence=0.5, min_tracking_confidence=0.5)
    print("[infer] hands model ready (lite, complexity=0) + gesture rules", flush=True)
    last = -1
    fps  = 0.0
    n    = 0
    ema, hist, confirmed = [], [], []
    while True:
        try:
            with lock:
                seq, img = infer_seq, infer_frame
            if img is None or seq == last:
                time.sleep(0.002)
                continue
            last = seq
            t1  = time.time()
            res = hands.process(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            dt_ms = (time.time() - t1) * 1000.0
            lms = []
            if res.multi_hand_landmarks:
                for hl in res.multi_hand_landmarks:
                    lms.append([(p.x, p.y, p.z) for p in hl.landmark])
            ema, hist, confirmed, gs = _track_gestures(lms, ema, hist, confirmed)
            try:
                gripper.update(gs)
            except Exception as e:
                print("[infer] gripper err:", e, flush=True)
            inst = 1000.0 / max(dt_ms, 1e-3)
            fps  = inst * 0.15 + fps * 0.85 if n > 3 else inst
            n   += 1
            with lock:
                landmarks = lms
                gesture_state = gs
                stats["hands"]      = len(lms)
                stats["latency_ms"] = round(dt_ms, 1)
                stats["infer_fps"]  = fps
                stats["gestures"]   = gs
        except Exception as e:
            print("[infer] err:", e, flush=True)
            time.sleep(0.2)

def render_loop():
    global latest_jpeg, jpeg_seq, stats
    period  = 1.0 / RENDER_FPS
    next_t  = time.time()
    prev_t  = time.time()
    fps     = 0.0
    n       = 0
    prev_pts = []   # EMA 平滑后的像素坐标（按手序号槽位）
    while True:
        now = time.time()
        if now < next_t:
            time.sleep(next_t - now)
            continue
        next_t = max(next_t + period, now)
        try:
            with lock:
                frame = disp_frame
                lms   = landmarks
                gs    = gesture_state
                st    = dict(stats)
            if frame is None:
                continue
            h, w  = frame.shape[:2]
            img   = frame.copy()
            # 骨骼 EMA 平滑：归一化坐标映射到全分辨率
            sm = []
            for i, hand in enumerate(lms):
                pts = np.array([(x * w, y * h) for x, y, _ in hand], np.float32)
                if i < len(prev_pts) and prev_pts[i].shape == pts.shape:
                    pts = prev_pts[i] * 0.55 + pts * 0.45
                sm.append(pts)
            prev_pts = sm
            for i, pts in enumerate(sm):
                for a, b in HAND_CONNECTIONS:
                    cv2.line(img, tuple(pts[a].astype(int)), tuple(pts[b].astype(int)),
                             GREEN, 2, cv2.LINE_AA)
                for j, p in enumerate(pts):
                    r = 4 if j in (4, 8, 12, 16, 20) else 3
                    cv2.circle(img, (int(p[0]), int(p[1])), r, ORANGE, -1, cv2.LINE_AA)
                # 该手的手势标签（ASCII，cv2 画不了中文）
                if i < len(gs):
                    g = gs[i]
                    txt = f"{FRAME_LABEL.get(g['label'], '?')} {g['pinch']:.2f}"
                    org = (max(0, int(pts[0][0]) - 40), min(h - 10, int(pts[0][1]) + 38))
                    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.85,
                                YELLOW, 2, cv2.LINE_AA)
            # render fps 统计
            dt   = time.time() - prev_t
            prev_t = now
            inst = 1.0 / max(dt, 1e-3)
            fps  = inst * 0.1 + fps * 0.9 if n > 3 else inst
            n   += 1
            cv2.rectangle(img, (0, 0), (460, 90), (0, 0, 0), -1)
            cv2.putText(img, f"infer {st['infer_fps']:.1f} | render {fps:.1f} | grab {st['grab_fps']:.1f} fps",
                        (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 1, cv2.LINE_AA)
            cv2.putText(img, f"hands {st['hands']} | latency {st['latency_ms']:.0f} ms",
                        (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.6, ORANGE, 1, cv2.LINE_AA)
            gtxt = " | ".join(FRAME_LABEL.get(g["label"], "?") for g in st.get("gestures", [])) or "-"
            cv2.putText(img, f"gesture {gtxt}", (10, 78),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, YELLOW, 1, cv2.LINE_AA)
            try:
                _draw_asr(img, asr_worker.get_state())
            except Exception as e:
                print("[render] asr overlay err:", e, flush=True)
            try:
                _draw_motors(img, motor_monitor.get_state())
            except Exception as e:
                print("[render] motor overlay err:", e, flush=True)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                with lock:
                    latest_jpeg = buf.tobytes()
                    jpeg_seq   += 1
                    stats["render_fps"] = fps
        except Exception as e:
            print("[render] err:", e, flush=True)
            time.sleep(0.05)

class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def _send(self, code, ctype, body):
        try:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)
        except Exception:
            pass

    def _serve_static(self, rel):
        rel = unquote(rel)
        root = os.path.normpath(WEB_DIR)
        full = os.path.normpath(os.path.join(root, rel))
        if full != root and not full.startswith(root + os.sep):
            self._send(404, "text/plain", b"404")
            return
        if os.path.isdir(full):
            full = os.path.join(full, "viewer.html")
        try:
            with open(full, "rb") as f:
                body = f.read()
        except OSError:
            self._send(404, "text/plain", b"not found")
            return
        ctype = mimetypes.guess_type(full)[0] or "application/octet-stream"
        if ctype.startswith("text/") or ctype.endswith("javascript"):
            ctype += "; charset=utf-8"
        self._send(200, ctype, body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            sent = 0
            try:
                while True:
                    with lock:
                        jpeg, seq = latest_jpeg, jpeg_seq
                    if seq != sent and jpeg:
                        sent = seq
                        hdr = (f"--frame\r\nContent-Type: image/jpeg\r\n"
                               f"Content-Length: {len(jpeg)}\r\n\r\n").encode()
                        self.wfile.write(hdr + jpeg + b"\r\n")
                    else:
                        time.sleep(0.004)
            except Exception:
                pass
        elif path == "/snapshot":
            with lock:
                jpeg = latest_jpeg
            self._send(200 if jpeg else 503, "image/jpeg", jpeg or b"no frame")
        elif path == "/stats":
            with lock:
                st = dict(stats)
            try:
                ms = motor_monitor.get_state()
                st["motors_online"] = sum(1 for m in ms["motors"] if m.get("online"))
                st["motors_total"] = len(ms["motors"])
            except Exception:
                pass
            self._send(200, "application/json", json.dumps(st).encode())
        elif path == "/gestures":
            with lock:
                gs = list(gesture_state)
            self._send(200, "application/json",
                       json.dumps({"hands": gs}, ensure_ascii=False).encode())
        elif path == "/asr":
            self._send(200, "application/json",
                       json.dumps(asr_worker.get_state(), ensure_ascii=False).encode())
        elif path == "/motors":
            self._send(200, "application/json",
                       json.dumps(motor_monitor.get_state(), ensure_ascii=False).encode())
        elif path in ("/joints", "/api/joints"):
            self._send(200, "application/json",
                       json.dumps(joint_state(), ensure_ascii=False).encode())
        elif path == "/arm" or path.startswith("/arm/"):
            rel = path[len("/arm"):].lstrip("/") or "viewer.html"
            self._serve_static(rel)
        elif path == "/gripper":
            self._send(200, "application/json",
                       json.dumps(gripper.get_state(), ensure_ascii=False).encode())
        elif path == "/arm_ctrl/state":
            self._send(200, "application/json",
                       json.dumps({**arm_ctrl.get_state(), "task": arm_ctrl.task_state()},
                                  ensure_ascii=False).encode())
        elif path == "/arm_ctrl/tasks":
            lt = arm_ctrl.load_tasks()
            self._send(200, "application/json", json.dumps(
                {"ok": lt.get("ok"), "error": lt.get("error"),
                 "tasks": lt.get("tasks") or {}, "state": arm_ctrl.task_state()},
                ensure_ascii=False).encode())
        elif path == "/arm_ctrl/home":
            nm = "home"
            if "?" in self.path:
                for kv in self.path.split("?", 1)[1].split("&"):
                    if kv.startswith("name="):
                        nm = kv[5:] or "home"
            self._send(200, "application/json",
                       json.dumps(arm_ctrl.load_home(nm), ensure_ascii=False).encode())
        elif path == "/gripper/flip":
            ok, cfg = gripper.flip()
            self._send(200, "application/json",
                       json.dumps({"ok": ok, "cfg": cfg}, ensure_ascii=False).encode())
        elif path == "/voice":
            self._send(200, "application/json",
                       json.dumps(voice_cmd.get_state(), ensure_ascii=False).encode())
        elif path == "/voice/say":
            from urllib.parse import unquote
            q = self.path.split("?", 1)[1] if "?" in self.path else ""
            txt = ""
            for kv in q.split("&"):
                if kv.startswith("text="):
                    txt = unquote(kv[5:])
            fired = voice_cmd.say(txt)
            self._send(200, "application/json",
                       json.dumps({"fired": fired, "voice": voice_cmd.get_state(),
                                   "gripper": gripper.get_state()},
                                  ensure_ascii=False).encode())
        elif path == "/gripper/command":
            q = self.path.split("?", 1)[1] if "?" in self.path else ""
            kind = ""
            for kv in q.split("&"):
                if kv.startswith("kind="):
                    kind = kv[5:]
            ok, err = gripper.command(kind, source="http")
            self._send(200, "application/json",
                       json.dumps({"ok": ok, "err": err, "gripper": gripper.get_state()},
                                  ensure_ascii=False).encode())
        elif path == "/gripper/set":
            q = self.path.split("?", 1)[1] if "?" in self.path else ""
            alias = {"open": "open_counts", "close": "close_counts",
                     "base": "base_counts", "travel": "max_travel_counts",
                     "speed": "speed", "acc": "acc", "limit": "torque_limit",
                     "enabled": "enabled", "invert": "invert"}
            kw = {}
            try:
                for kv in q.split("&"):
                    if "=" not in kv:
                        continue
                    k, v = kv.split("=", 1)
                    if k in alias:
                        kw[alias[k]] = v
                ok, cfg = gripper.set_config(**kw)
            except Exception as e:
                ok, cfg = False, {"error": str(e)}
            self._send(200, "application/json",
                       json.dumps({"ok": ok, "cfg": cfg}, ensure_ascii=False).encode())
        elif path in ("/", "/index.html"):
            self._send(200, "text/html; charset=utf-8", PAGE.encode())
        else:
            self._send(404, "text/plain", b"404")

    def do_POST(self):
        path = self.path.split("?")[0]
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            n = 0
        raw = self.rfile.read(n) if n > 0 else b""
        try:
            data = json.loads(raw.decode("utf-8") or "{}")
            if not isinstance(data, dict):
                data = {}
        except Exception:
            data = {}
        try:
            if path == "/arm_ctrl/enable":
                ids = data.get("ids") or [1, 2, 3, 4, 5]
                if isinstance(ids, (int, float)):
                    ids = [ids]
                res = arm_ctrl.enable(ids, bool(data.get("on", True)))
            elif path == "/arm_ctrl/move":
                res = arm_ctrl.move(data.get("joint"), data.get("deg"))
            elif path == "/arm_ctrl/move_all":
                res = arm_ctrl.move_all(data.get("targets") or [], data.get("limit"))
            elif path == "/arm_ctrl/home":
                act = str(data.get("action") or "record")
                if act == "load":
                    res = arm_ctrl.load_home(data.get("name") or "home")
                else:
                    res = arm_ctrl.record_home(data.get("name") or "home")
            elif path == "/arm_ctrl/task":
                nm = data.get("name") or ""
                if bool(data.get("dry_run", False)):
                    res = arm_ctrl.preview_task(nm)
                else:
                    res = arm_ctrl.run_task(nm)
            elif path == "/arm_ctrl/movej":
                res = arm_ctrl.movej(data.get("targets"), data.get("limit"),
                                     data.get("name"), bool(data.get("dry_run", False)))
            elif path == "/arm_ctrl/probe":
                res = arm_ctrl.probe(data.get("ids"))
            elif path == "/arm_ctrl/trajectory":
                res = arm_ctrl.run_trajectory(data.get("name") or "", data.get("limit"))
            elif path == "/trajectories":
                res = {"ok": True, "trajectories": arm_ctrl.load_trajectories()}
            elif path == "/arm_ctrl/stop":
                res = arm_ctrl.stop()
            elif path == "/arm_ctrl/state":
                res = arm_ctrl.get_state()
            else:
                self._send(404, "text/plain", b"404")
                return
        except Exception as e:
            res = {"ok": False, "error": str(e)}
        self._send(200, "application/json", json.dumps(res, ensure_ascii=False).encode())

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gemini 335 手势检测</title>
<style>body{margin:0;background:#0b0d10;height:100vh;display:flex;align-items:center;
justify-content:center;overflow:hidden;font-family:system-ui,sans-serif}
img{max-width:100%;max-height:100vh;display:block}
.hud{position:fixed;top:12px;left:12px;color:#7CFC9A;background:rgba(0,0,0,.55);
padding:6px 10px;border-radius:8px;font:12px/1.6 ui-monospace,monospace}
.gest{position:fixed;top:12px;right:12px;color:#0b0d10;background:#FFD64D;
padding:8px 14px;border-radius:10px;font:600 18px/1.4 system-ui,sans-serif}
.asr{position:fixed;left:0;right:0;bottom:0;background:rgba(10,12,15,.82);color:#8CFFB0;padding:10px 16px;font:600 20px/1.5 system-ui,sans-serif;text-align:center;letter-spacing:.5px}.dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:#2ecc71;
margin-right:6px;animation:p 1.2s infinite}@keyframes p{50%{opacity:.25}}</style></head>
<body><img src="/stream" alt="stream">
<div class="hud"><span class="dot"></span>Gemini 335 手势检测 · SDK 抓流 + MediaPipe Lite<br>
<span id="s">--</span></div>
<div class="gest" id="g">—</div>
<div class="asr" id="a">语音: 等待说话…</div>
<script>setInterval(async()=>{try{const r=await fetch('/stats');const j=await r.json();
document.getElementById('s').textContent=
`推理 ${j.infer_fps.toFixed(1)} fps | 渲染 ${j.render_fps.toFixed(1)} fps | 抓流 ${j.grab_fps.toFixed(1)} fps | 手 ${j.hands} | 骨骼延迟 ${j.latency_ms} ms`;
const gs=j.gestures||[];
document.getElementById('g').textContent=gs.length
 ? gs.map(x=>x.label_cn+(x.pinched?' 捏合':'')).join(' · ') : '—';}
catch(e){}},1000);</script><script>setInterval(async()=>{try{const r=await fetch('/asr');const j=await r.json();const t=j.text||'';const a=document.getElementById('a');a.textContent=t?('语音: '+t):(j.speaking?'语音: 正在听…':'语音: 等待说话…');a.style.color=t?'#8CFFB0':'#98A2B3';}catch(e){}},700);</script></body></html>"""

class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

def main():
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    # 先占端口：失败就立刻退出，不启动 asr/相机线程，避免孤儿 arecord 与假启动
    try:
        srv = Server(("0.0.0.0", PORT), Handler)
    except OSError as e:
        print(f"[main] 端口 {PORT} 绑定失败，未启动任何工作线程: {e}", flush=True)
        sys.exit(3)
    print(f"HTTP server listening on 0.0.0.0:{PORT}", flush=True)
    asr_worker.start()
    print("[main] asr worker started", flush=True)
    motor_monitor.start()
    print("[main] motor monitor started", flush=True)
    gripper.start()
    print("[main] gripper controller started", flush=True)
    voice_cmd.start()
    print("[main] voice action mode started", flush=True)
    for fn in (reader_loop, inference_loop, render_loop):
        threading.Thread(target=fn, daemon=True).start()
    try:
        srv.serve_forever()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        print("[main] 关闭中", flush=True)
        try:
            srv.server_close()
        except Exception:
            pass

if __name__ == "__main__":
    main()