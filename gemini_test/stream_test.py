#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Orbbec Gemini 335 (UVC) 实时视频流测试程序

功能:
  1. V4L2 采集 (彩色 YUYV / 深度 Z16 / 红外 GREY)
  2. 实时指标: 实际帧率、帧间隔抖动、迟帧、丢帧、read 阻塞时延、JPEG 编码耗时
  3. 内置 MJPEG 预览服务: http://<board-ip>:8080/  ( /stream /snapshot /stats )
  4. 可选录制 mp4

用法:
  python3 stream_test.py                              # 彩色 640x480@30, 网页 :8080
  python3 stream_test.py --duration 10                # 测 10 秒后自动退出并打印 SUMMARY
  python3 stream_test.py --device /dev/video0 --depth --fourcc Z16
  python3 stream_test.py --record /root/gemini_test/demo.mp4 --duration 10
  python3 stream_test.py --no-server --duration 5     # 纯指标模式
"""
import argparse
import json
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np


class App:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.frame = None          # 最新原始帧
        self.jpeg = None           # 最新编码帧
        self.seq = 0
        self.stop_evt = threading.Event()
        self.intervals = deque(maxlen=6000)   # 帧间隔(s)
        self.read_ms = deque(maxlen=6000)     # cap.read() 阻塞耗时
        self.frames = 0
        self.errors = 0
        self.late = 0
        self.enc_ms = 0.0
        self.t0 = None
        self.prev_t = None
        self.actual_w = 0
        self.actual_h = 0
        self.actual_fps = 0.0
        self.actual_fourcc = ""
        self.cap = None
        self.writer = None
        self.cap_thread = None

    # ---------- 相机 ----------
    def open_camera(self):
        a = self.args
        cap = cv2.VideoCapture(a.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError("无法打开 %s (V4L2)" % a.device)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*a.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        cap.set(cv2.CAP_PROP_FPS, a.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # 只保留 1 帧, 降低排队时延
        self.cap = cap
        self.actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.actual_fps = cap.get(cv2.CAP_PROP_FPS)
        fc = int(cap.get(cv2.CAP_PROP_FOURCC))
        self.actual_fourcc = "".join([chr((fc >> 8 * i) & 0xFF) for i in range(4)])
        if a.record:
            self.writer = cv2.VideoWriter(
                a.record, cv2.VideoWriter_fourcc(*"mp4v"),
                self.actual_fps if self.actual_fps > 0 else a.fps,
                (self.actual_w, self.actual_h))

    def depth_colorize(self, frm):
        if frm is not None and frm.ndim == 2 and frm.dtype == np.uint16:
            v = np.clip(frm.astype(np.float32), 200, 6000)
            v = ((v - 200) / (6000 - 200) * 255).astype(np.uint8)
            return cv2.applyColorMap(v, cv2.COLORMAP_JET)
        return frm

    # ---------- 采集线程 ----------
    def capture_loop(self):
        target_period = 1.0 / max(self.args.fps, 1)
        while not self.stop_evt.is_set():
            t0 = time.perf_counter()
            ok, frm = self.cap.read()
            t1 = time.perf_counter()
            if not ok:
                if self.stop_evt.is_set():
                    break
                self.errors += 1
                time.sleep(0.005)
                continue
            if self.t0 is None:
                self.t0 = t1
            self.read_ms.append((t1 - t0) * 1000.0)
            if self.prev_t is not None:
                dt = t1 - self.prev_t
                self.intervals.append(dt)
                if dt > target_period * 1.5:
                    self.late += 1
            self.prev_t = t1
            self.frames += 1
            if self.args.depth:
                frm = self.depth_colorize(frm)
            if self.writer is not None and frm is not None and frm.ndim == 3:
                self.writer.write(frm)
            with self.lock:
                self.frame = frm
                self.seq += 1

    # ---------- 编码线程 ----------
    def encode_loop(self):
        last = -1
        while not self.stop_evt.is_set():
            with self.lock:
                frm = self.frame
                sq = self.seq
            if frm is not None and sq != last:
                last = sq
                t = time.perf_counter()
                ok, buf = cv2.imencode(".jpg", frm,
                                       [int(cv2.IMWRITE_JPEG_QUALITY), self.args.jpeg_quality])
                self.enc_ms = (time.perf_counter() - t) * 1000.0
                if ok:
                    with self.lock:
                        self.jpeg = buf.tobytes()
            time.sleep(1.0 / max(self.args.stream_fps, 1))

    # ---------- 指标 ----------
    def snapshot(self):
        with self.lock:
            frames = self.frames
        iv = list(self.intervals)
        rm = list(self.read_ms)
        up = 0.0 if self.t0 is None else (time.perf_counter() - self.t0)
        out = {
            "device": self.args.device,
            "resolution": "%dx%d" % (self.actual_w, self.actual_h),
            "fourcc": self.actual_fourcc,
            "target_fps": self.args.fps,
            "negotiated_fps": round(self.actual_fps, 2),
            "frames": frames,
            "errors": self.errors,
            "uptime_s": round(up, 2),
        }
        if iv:
            a = np.asarray(iv) * 1000.0
            s = float(sum(iv))
            out.update({
                "fps_actual": round(len(iv) / s, 2) if s > 0 else 0.0,
                "interval_ms": {
                    "mean": round(float(a.mean()), 2),
                    "p50": round(float(np.percentile(a, 50)), 2),
                    "p99": round(float(np.percentile(a, 99)), 2),
                    "max": round(float(a.max()), 2),
                    "jitter_std": round(float(a.std()), 2),
                },
                "late_frames": self.late,
                "late_ratio": round(self.late / float(len(iv)), 4),
            })
        if rm:
            out["read_block_ms"] = round(float(np.mean(rm)), 2)
        out["encode_ms"] = round(self.enc_ms, 2)
        return out

    def close(self):
        self.stop_evt.set()
        if self.cap_thread is not None:
            self.cap_thread.join(timeout=2.0)   # 先等采集线程退出 read(), 再 release
        if self.cap is not None:
            self.cap.release()
        if self.writer is not None:
            self.writer.release()


class Handler(BaseHTTPRequestHandler):
    app = None

    def log_message(self, *a):
        pass

    def do_GET(self):
        app = Handler.app
        if self.path == "/":
            html = """<!doctype html><html><head><meta charset="utf-8">
<title>Gemini 335 Live</title>
<style>body{background:#111;color:#ddd;font-family:monospace;text-align:center}
img{max-width:100%;border:1px solid #333}</style></head><body>
<h3>Gemini 335 &middot; UVC Live</h3><img src="/stream">
<p id="s"></p><script>
setInterval(async()=>{const r=await fetch('/stats');const j=await r.json();
document.getElementById('s').textContent =
`${j.resolution} ${j.fourcc} | fps ${j.fps_actual||0}/${j.target_fps} | p99 ${j.interval_ms?j.interval_ms.p99:0}ms | max ${j.interval_ms?j.interval_ms.max:0}ms | late ${j.late_frames||0} | err ${j.errors}`;},1000);
</script></body></html>"""
            body = html.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/stats":
            body = json.dumps(app.snapshot(), ensure_ascii=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/snapshot":
            with app.lock:
                j = app.jpeg
            if not j:
                self.send_error(503, "no frame yet")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(j)))
            self.end_headers()
            self.wfile.write(j)
        elif self.path in ("/stream", "/stream.mjpg"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            try:
                while not app.stop_evt.is_set():
                    with app.lock:
                        j = app.jpeg
                    if j:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(b"Content-Length: " + str(len(j)).encode() + b"\r\n\r\n")
                        self.wfile.write(j)
                        self.wfile.write(b"\r\n")
                    time.sleep(1.0 / max(app.args.stream_fps, 1))
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--device", default="/dev/video6")
    p.add_argument("--fourcc", default="YUYV")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--stream-fps", type=int, default=25)
    p.add_argument("--jpeg-quality", type=int, default=80)
    p.add_argument("--duration", type=float, default=0, help="秒; 0=一直跑")
    p.add_argument("--record", default="")
    p.add_argument("--depth", action="store_true", help="16bit 深度图上色")
    p.add_argument("--no-server", action="store_true")
    args = p.parse_args()

    app = App(args)
    try:
        app.open_camera()
    except Exception as e:
        print("ERROR: %s" % e, file=sys.stderr)
        return 2

    print("open %s -> %dx%d @ %.1ffps fourcc=%s" % (
        args.device, app.actual_w, app.actual_h, app.actual_fps, app.actual_fourcc), flush=True)

    app.cap_thread = threading.Thread(target=app.capture_loop, daemon=True)
    app.cap_thread.start()
    srv = None
    if not args.no_server:
        threading.Thread(target=app.encode_loop, daemon=True).start()
        Handler.app = app
        srv = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        print("MJPEG: http://<board-ip>:%d/  (/stream /snapshot /stats)" % args.port, flush=True)

    t_start = time.perf_counter()
    rc = 0
    try:
        while True:
            remain = args.duration - (time.perf_counter() - t_start) if args.duration else 1.0
            if args.duration and remain <= 0:
                break
            time.sleep(min(1.0, remain) if args.duration else 1.0)
            print(json.dumps(app.snapshot(), ensure_ascii=False), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        app.close()
        if srv is not None:
            srv.shutdown()

    s = app.snapshot()
    print("SUMMARY " + json.dumps(s, ensure_ascii=False), flush=True)
    fps = s.get("fps_actual", 0.0)
    if s["errors"] > 0 or fps < args.fps * 0.9:
        rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main())