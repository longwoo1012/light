#!/usr/bin/env python3
"""基于 MediaPipe Hands 21 点的手势几何判据。

输入：单手 21 个归一化坐标 [(x, y[, z]), ...]（图像坐标系，原点左上）
输出：{'label', 'label_cn', 'fingers', 'thumb', 'pinch', 'pinched'}

设计要点
- 伸直判定用夹角 + 指尖相对腕部的远近双重条件（纯坐标比较手一旋转就误判）
- 所有距离除以掌长 dist(手腕0, 中指根9)，手离远靠近不影响
- 只做几何规则，不训练模型；接摄像头后靠时间滤波稳定

自测：python3 gesture_rules.py
"""
import math

WRIST = 0
FINGERS = (
    ("index", (5, 6, 7, 8)),
    ("middle", (9, 10, 11, 12)),
    ("ring", (13, 14, 15, 16)),
    ("pinky", (17, 18, 19, 20)),
)

LABELS_CN = {
    "open_palm": "张开手掌",
    "fist": "握拳",
    "v_sign": "剪刀手",
    "point": "食指",
    "ok": "OK",
    "none": "—",
}

MIN_POINTS = 21
STRAIGHT_DEG = 155.0   # 手指伸直：∠(MCP, PIP, TIP)
THUMB_STRAIGHT_DEG = 150.0
PINCH_RATIO = 0.28     # 拇指尖-食指尖距离 / 掌长 小于此值视为捏合


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _angle(a, b, c):
    """∠abc，单位为度；退化输入返回 0。"""
    v1 = (a[0] - b[0], a[1] - b[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    n1 = math.hypot(v1[0], v1[1])
    n2 = math.hypot(v2[0], v2[1])
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    cos = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def valid(pts):
    if not pts or len(pts) < MIN_POINTS:
        return False
    for p in pts[:MIN_POINTS]:
        if p is None or len(p) < 2:
            return False
        x, y = float(p[0]), float(p[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            return False
        if not (-2.0 <= x <= 3.0 and -2.0 <= y <= 3.0):
            return False
    return True


def palm_size(pts):
    d = _dist(pts[WRIST], pts[9])
    return d if d > 1e-9 else 1e-9


def finger_extended(pts, mcp, pip, dip, tip):
    ang = _angle(pts[mcp], pts[pip], pts[tip])
    far = _dist(pts[tip], pts[WRIST]) > _dist(pts[pip], pts[WRIST]) * 1.05
    return ang > STRAIGHT_DEG and far


def thumb_extended(pts):
    ang = _angle(pts[2], pts[3], pts[4])
    away = _dist(pts[4], pts[5]) > palm_size(pts) * 0.8
    return ang > THUMB_STRAIGHT_DEG and away


def classify(pts):
    """返回单手判据结果；输入不合法时 label='none'。"""
    empty = {"label": "none", "label_cn": LABELS_CN["none"],
             "fingers": [False, False, False, False], "thumb": False,
             "pinch": 0.0, "pinched": False, "confidence": 0.0}
    if not valid(pts):
        return empty

    p = palm_size(pts)
    f = [finger_extended(pts, *lm) for _, lm in FINGERS]
    t = thumb_extended(pts)
    ratio = _dist(pts[4], pts[8]) / p
    pinched = ratio < PINCH_RATIO

    # 优先级：OK（有捏合）> 张开 > 剪刀手 > 食指 > 握拳
    if pinched and f[1] and f[2] and f[3]:
        label = "ok"
    elif all(f):
        label = "open_palm"
    elif f[0] and f[1] and not f[2] and not f[3]:
        label = "v_sign"
    elif f[0] and not f[1] and not f[2] and not f[3]:
        label = "point"
    elif not any(f) and not t:
        label = "fist"
    else:
        label = "none"

    return {"label": label, "label_cn": LABELS_CN[label],
            "fingers": f, "thumb": t,
            "pinch": round(ratio, 3), "pinched": pinched,
            "confidence": 1.0 if label != "none" else 0.0}


# ---------------- 自测：合成手型 ----------------
def _build(flags, thumb=True):
    """按伸直/弯曲标志生成一副近似手型（仅用于回归自测）。"""
    wrist = (0.50, 0.85)
    mcp = {5: (0.44, 0.60), 9: (0.50, 0.58), 13: (0.56, 0.60), 17: (0.615, 0.64)}
    pts = [wrist] * 21
    for (_, lm), up in zip(FINGERS, flags):
        base = mcp[lm[0]]
        pts[lm[0]] = base
        if up:
            pts[lm[1]] = (base[0], base[1] - 0.12)
            pts[lm[2]] = (base[0], base[1] - 0.20)
            pts[lm[3]] = (base[0], base[1] - 0.27)
        else:
            pts[lm[1]] = (base[0] + 0.02, base[1] - 0.03)
            pts[lm[2]] = (base[0] + 0.05, base[1] + 0.03)
            pts[lm[3]] = (base[0] + 0.03, base[1] + 0.09)
    if thumb:
        pts[1], pts[2], pts[3], pts[4] = (0.44, 0.82), (0.37, 0.78), (0.28, 0.72), (0.20, 0.66)
    else:
        pts[1], pts[2], pts[3], pts[4] = (0.45, 0.82), (0.40, 0.78), (0.42, 0.74), (0.50, 0.74)
    return pts


def _selftest():
    cases = [
        ("open_palm", _build([True, True, True, True], True)),
        ("fist", _build([False, False, False, False], False)),
        ("v_sign", _build([True, True, False, False], False)),
        ("point", _build([True, False, False, False], False)),
    ]
    ok_pose = _build([False, True, True, True], True)
    ok_pose[4] = (0.30, 0.50)
    ok_pose[8] = (0.30, 0.50)
    cases.append(("ok", ok_pose))

    failed = 0
    # 掌长归一化必须落在合理量级，防止 MCP 未赋值这类测试数据错误蒙混过关
    r0 = classify(cases[0][1])["pinch"]
    if not (0.1 < r0 < 5.0):
        print(f"[FAIL] 掌长归一化异常: pinch={r0}")
        failed += 1
    for want, pts in cases:
        got = classify(pts)
        flag = "PASS" if got["label"] == want else "FAIL"
        failed += got["label"] != want
        print(f"[{flag}] want={want:10s} got={got['label']:10s} pinch={got['pinch']:.3f} fingers={got['fingers']}")

    # 拇指伸出、四指弯曲（竖大拇指）：本 demo 不收录，应为 none
    thumbs_up = _build([False, False, False, False], True)
    got = classify(thumbs_up)
    flag = "PASS" if got["label"] == "none" else "FAIL"
    failed += got["label"] != "none"
    print(f"[{flag}] want=none       got={got['label']:10s} （竖大拇指不在五种手势内）")

    # 非法输入
    bad = [
        ("空输入", []),
        ("点数不足", [(0.5, 0.5)] * 20),
        ("NaN", [(float('nan'), 0.5)] * 21),
        ("越界", [(5.0, 0.5)] * 21),
    ]
    for name, pts in bad:
        got = classify(pts)
        flag = "PASS" if got["label"] == "none" else "FAIL"
        failed += got["label"] != "none"
        print(f"[{flag}] {name:8s} -> {got['label']}")

    print("== 自测 %s ==" % ("全部通过" if failed == 0 else f"{failed} 项失败"))
    return failed


if __name__ == "__main__":
    raise SystemExit(1 if _selftest() else 0)