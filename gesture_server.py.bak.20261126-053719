#!/usr/bin/env python3
# 手势检测（优化版）：渲染与推理解耦，三线程
#   reader   : 共享内存读帧 -> 720p 解码(显示) + 640x360 缩帧(推理)
#   inference: MediaPipe Hands lite (complexity=0) 后台尽力追
#   render   : 独立 30fps 渲染编码，骨骼 EMA 平滑，显示不再被推理拖慢
# 端点: / 页面  /stream MJPEG  /snapshot 单帧  /stats JSON
import http.server
import json
import mmap
import os
import signal
import socketserver
import struct
import sys
import threading
import time

import cv2
import numpy as np
import mediapipe as mp

cv2.setNumThreads(2)

SHM_PATH = "/dev/shm/orbbec_frame"
HDR      = struct.Struct("<IIQIIIII")   # magic, seq, ts_ns, jpeg_size, w, h, fps_x100, rsv
DATA_OFF = 64
MAGIC    = 0x4643424F
PORT     = 8080
INFER_W, INFER_H = 640, 360
RENDER_FPS = 30

lock        = threading.Lock()
disp_frame  = None
disp_seq    = 0
infer_frame = None
infer_seq   = 0
landmarks   = []          # list of [(x,y,z)] normalized, per hand
latest_jpeg = b""
jpeg_seq    = 0
stats = {"grab_fps": 0.0, "infer_fps": 0.0, "render_fps": 0.0, "hands": 0, "latency_ms": 0.0}

HAND_CONNECTIONS = mp.solutions.hands.HAND_CONNECTIONS
GREEN  = (80, 220, 80)
ORANGE = (60, 160, 255)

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
    global landmarks, lm_seq
    hands = mp.solutions.hands.Hands(
        static_image_mode=False, model_complexity=0, max_num_hands=2,
        min_detection_confidence=0.5, min_tracking_confidence=0.5)
    print("[infer] hands model ready (lite, complexity=0)", flush=True)
    last = -1
    fps  = 0.0
    n    = 0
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
            inst = 1000.0 / max(dt_ms, 1e-3)
            fps  = inst * 0.15 + fps * 0.85 if n > 3 else inst
            n   += 1
            with lock:
                landmarks = lms
                stats["hands"]      = len(lms)
                stats["latency_ms"] = round(dt_ms, 1)
                stats["infer_fps"]  = fps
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
                st    = dict(stats)
            if frame is None:
                continue
            h, w  = frame.shape[:2]
            img   = frame.copy()
            # 骨骼 EMA 平滑：归一化坐标映射到全分辨率
            sm = []
            for i, hand in enumerate(lms):
                pts = np.array([(x * w, y * h) for x, y, _ in hand], np.float32)
                if i < len(prev_pts):
                    pts = prev_pts[i] * 0.55 + pts * 0.45
                sm.append(pts)
            prev_pts = sm
            for pts in sm:
                for a, b in HAND_CONNECTIONS:
                    cv2.line(img, tuple(pts[a].astype(int)), tuple(pts[b].astype(int)),
                             GREEN, 2, cv2.LINE_AA)
                for j, p in enumerate(pts):
                    r = 4 if j in (4, 8, 12, 16, 20) else 3
                    cv2.circle(img, (int(p[0]), int(p[1])), r, ORANGE, -1, cv2.LINE_AA)
            # render fps 统计
            dt   = time.time() - prev_t
            prev_t = now
            inst = 1.0 / max(dt, 1e-3)
            fps  = inst * 0.1 + fps * 0.9 if n > 3 else inst
            n   += 1
            cv2.rectangle(img, (0, 0), (420, 64), (0, 0, 0), -1)
            cv2.putText(img, f"infer {st['infer_fps']:.1f} | render {fps:.1f} | grab {st['grab_fps']:.1f} fps",
                        (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 1, cv2.LINE_AA)
            cv2.putText(img, f"hands {st['hands']} | latency {st['latency_ms']:.0f} ms",
                        (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.6, ORANGE, 1, cv2.LINE_AA)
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
            self.end_headers()
            self.wfile.write(body)
        except Exception:
            pass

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
            self._send(200, "application/json", json.dumps(st).encode())
        elif path in ("/", "/index.html"):
            self._send(200, "text/html; charset=utf-8", PAGE.encode())
        else:
            self._send(404, "text/plain", b"404")

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gemini 335 手势检测</title>
<style>body{margin:0;background:#0b0d10;height:100vh;display:flex;align-items:center;
justify-content:center;overflow:hidden;font-family:system-ui,sans-serif}
img{max-width:100%;max-height:100vh;display:block}
.hud{position:fixed;top:12px;left:12px;color:#7CFC9A;background:rgba(0,0,0,.55);
padding:6px 10px;border-radius:8px;font:12px/1.6 ui-monospace,monospace}
.dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:#2ecc71;
margin-right:6px;animation:p 1.2s infinite}@keyframes p{50%{opacity:.25}}</style></head>
<body><img src="/stream" alt="stream">
<div class="hud"><span class="dot"></span>Gemini 335 手势检测 · SDK 抓流 + MediaPipe Lite<br>
<span id="s">--</span></div>
<script>setInterval(async()=>{try{const r=await fetch('/stats');const j=await r.json();
document.getElementById('s').textContent=
`推理 ${j.infer_fps.toFixed(1)} fps | 渲染 ${j.render_fps.toFixed(1)} fps | 抓流 ${j.grab_fps.toFixed(1)} fps | 手 ${j.hands} | 骨骼延迟 ${j.latency_ms} ms`;}
catch(e){}},1000);</script></body></html>"""

class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

def main():
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    for fn in (reader_loop, inference_loop, render_loop):
        threading.Thread(target=fn, daemon=True).start()
    srv = Server(("0.0.0.0", PORT), Handler)
    print(f"HTTP server listening on 0.0.0.0:{PORT}", flush=True)
    srv.serve_forever()

if __name__ == "__main__":
    main()