#!/usr/bin/env python3
"""给 gesture_server.py 打 ASR 字幕补丁（幂等：已打过则跳过）。"""
import io
import sys

P = "/userdata/rdkstudio/projects/gemini335-gesture/gesture_server.py"
src = io.open(P, encoding="utf-8").read()

if "import asr_worker" in src:
    print("ALREADY_PATCHED")
    sys.exit(0)

n = 0


def rep(old, new, tag):
    global src, n
    c = src.count(old)
    if c != 1:
        print(f"FAIL {tag}: matched {c}")
        sys.exit(2)
    src = src.replace(old, new)
    n += 1
    print(f"OK {tag}")


# 1) 导入
rep("import gesture_rules\n",
    "import gesture_rules\nimport asr_worker\n"
    "from PIL import Image, ImageDraw, ImageFont\n",
    "imports")

# 2) 叠加函数
HELPERS = '''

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


def _draw_asr(img, st):
    h, w = img.shape[:2]
    st = st or {}
    text = st.get("text") or ""
    if text:
        label = "语音: " + text
    elif st.get("speaking"):
        label = "语音: 正在听…"
    else:
        label = "语音: 等待说话…"
    key = (label, w, h)
    if _asr_cache["key"] != key:
        bh = max(64, int(h * 0.12))
        size = max(26, int(bh * 0.5))
        font = _font(size)
        bar = Image.new("RGB", (w, bh), (14, 16, 20))
        d = ImageDraw.Draw(bar)
        while d.textlength(label, font=font) > w - 40 and len(label) > 6:
            label = "…" + label[2:]
        color = (130, 255, 170) if text else (140, 150, 165)
        d.text((20, (bh - size) // 2 - 6), label, font=font, fill=color)
        _asr_cache["bar"] = cv2.cvtColor(np.array(bar), cv2.COLOR_RGB2BGR)
        _asr_cache["y0"] = h - bh
        _asr_cache["key"] = key
    bar, y0 = _asr_cache["bar"], _asr_cache["y0"]
    roi = img[y0:h]
    cv2.addWeighted(roi, 0.25, bar, 0.75, 0, roi)
'''
rep('"point": "POINT", "ok": "OK", "none": "--"}',
    '"point": "POINT", "ok": "OK", "none": "--"}' + HELPERS,
    "helpers")

# 3) 渲染时叠加
rep('            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])',
    "            try:\n"
    "                _draw_asr(img, asr_worker.get_state())\n"
    "            except Exception as e:\n"
    '                print("[render] asr overlay err:", e, flush=True)\n'
    '            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])',
    "render_overlay")

# 4) /asr 端点
rep('        elif path in ("/", "/index.html"):',
    '        elif path == "/asr":\n'
    "            self._send(200, \"application/json\",\n"
    "                       json.dumps(asr_worker.get_state(), ensure_ascii=False).encode())\n"
    '        elif path in ("/", "/index.html"):',
    "endpoint")

# 5) 启动线程
rep("    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))",
    "    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))\n"
    "    asr_worker.start()\n"
    '    print("[main] asr worker started", flush=True)',
    "start_thread")

# 6) 网页字幕条
rep(".dot{display:inline-block",
    ".asr{position:fixed;left:0;right:0;bottom:0;background:rgba(10,12,15,.82);"
    "color:#8CFFB0;padding:10px 16px;font:600 20px/1.5 system-ui,sans-serif;"
    "text-align:center;letter-spacing:.5px}"
    ".dot{display:inline-block",
    "page_css")

rep('<div class="gest" id="g">—</div>',
    '<div class="gest" id="g">—</div>\n<div class="asr" id="a">语音: 等待说话…</div>',
    "page_html")

rep("</script></body></html>",
    "</script><script>setInterval(async()=>{try{const r=await fetch('/asr');const j=await r.json();"
    "const t=j.text||'';const a=document.getElementById('a');"
    "a.textContent=t?('语音: '+t):(j.speaking?'语音: 正在听…':'语音: 等待说话…');"
    "a.style.color=t?'#8CFFB0':'#98A2B3';}catch(e){}},700);</script></body></html>",
    "page_js")

io.open(P, "w", encoding="utf-8").write(src)
print(f"DONE patches={n}")