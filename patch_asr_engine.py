#!/usr/bin/env python3
"""给 asr_worker.py 加引擎切换：paraformer（默认）/ hbm。

幂等：已打过则跳过。
"""
import io
import sys

P = "/userdata/rdkstudio/projects/gemini335-gesture/asr_worker.py"
src = io.open(P, encoding="utf-8").read()

if "_build_engine" in src:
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


rep("import json\nimport subprocess",
    "import json\nimport os\nimport subprocess\nimport sys",
    "imports")

rep('MODEL = "/opt/hobot/model/s600/basic/asr.hbm"',
    'PROJ = os.path.dirname(os.path.abspath(__file__))\n'
    'sys.path.insert(0, os.path.join(PROJ, "third_party", "shims"))\n\n'
    '# paraformer: Paraformer ONNX/CPU（方案B，默认） | hbm: 官方 asr.hbm（BPU，v0.2 行为）\n'
    'ENGINE = os.environ.get("ASR_ENGINE", "paraformer")\n'
    'PARA_DIR = os.environ.get("ASR_PARA_DIR", "/opt/models/paraformer-zh")\n'
    'MODEL = "/opt/hobot/model/s600/basic/asr.hbm"',
    "engine_const")

rep('_state = {\n    "text": "", "raw": "", "ts": 0.0, "rms": 0.0, "speaking": False,',
    '_state = {\n    "engine": ENGINE,\n'
    '    "text": "", "raw": "", "ts": 0.0, "rms": 0.0, "speaking": False,',
    "state_engine")

PARA_CLS = '''class _ParaEngine:
    """Paraformer (ONNX/CPU)，与 _Engine 同接口：transcribe(x) -> 文本。

    直接吃整段 16k 单声道 float32，模型内部处理分帧与 LFR；
    实测 RTF 约 0.03~0.05，3s 音频约 0.1~0.2s。
    """

    def __init__(self):
        from funasr_onnx import Paraformer
        self.m = Paraformer(PARA_DIR, batch_size=1, quantize=True)

    def transcribe(self, x):
        out = self.m(np.asarray(x, dtype=np.float32))
        if isinstance(out, list) and out and isinstance(out[0], dict):
            preds = out[0].get("preds")
            if isinstance(preds, (list, tuple)):
                return str(preds[0]).strip()
            return str(preds or "").strip()
        return str(out).strip()


def _build_engine():
    return _Engine() if ENGINE == "hbm" else _ParaEngine()


class _Engine:'''
rep("class _Engine:", PARA_CLS, "para_class")

rep("            if eng is None:\n                eng = _Engine()",
    "            if eng is None:\n                eng = _build_engine()\n"
    '                print(f"[asr] engine={ENGINE}", flush=True)',
    "engine_build")

io.open(P, "w", encoding="utf-8").write(src)
print(f"DONE patches={n}")