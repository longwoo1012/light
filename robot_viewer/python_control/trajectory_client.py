"""Small dependency-free publisher shared by trajectory_1..trajectory_5."""

from __future__ import annotations

import json
import time
from math import pi
from urllib.request import Request, urlopen


SERVER_URL = "http://127.0.0.1:8765/pose"
JOINT_NAMES = tuple(f"Joint_{index}" for index in range(1, 8))


def pose(values: list[float]) -> dict[str, float]:
    if len(values) != len(JOINT_NAMES):
        raise ValueError("a pose must contain 7 joint values")
    return dict(zip(JOINT_NAMES, values))


def publish(joints: dict[str, float], trajectory: str, sequence: int, time_s: float) -> None:
    body = json.dumps({
        "type": "pose",
        "trajectory": trajectory,
        "sequence": sequence,
        "time": time_s,
        "unit": "rad",
        "joints": joints,
    }).encode("utf-8")
    request = Request(SERVER_URL, data=body, headers={
        "Content-Type": "application/json",
        "Connection": "close",
    })
    with urlopen(request, timeout=2) as response:
        if response.status >= 300:
            raise RuntimeError(f"trajectory server returned HTTP {response.status}")


def run_waypoints(name: str, waypoints: list[tuple[list[float], float]], hz: float = 30.0, loops: int = 1) -> None:
    """Smoothly publish all waypoint segments. Values are radians."""
    if len(waypoints) < 2:
        raise ValueError("at least two waypoints are required")
    period = 1.0 / hz
    sequence = 0
    for _ in range(loops):
        for (start, _), (target, duration) in zip(waypoints, waypoints[1:]):
            steps = max(1, round(duration * hz))
            for step in range(steps + 1):
                linear = step / steps
                smooth = linear * linear * (3.0 - 2.0 * linear)
                values = [a + (b - a) * smooth for a, b in zip(start, target)]
                publish(pose(values), name, sequence, sequence * period)
                sequence += 1
                time.sleep(period)


HOME = [0.0] * 7
LIMIT = pi / 2.0
