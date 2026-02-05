# utils/math_utils.py
import math
from typing import Iterable
def normalize_angle_deg(angle_deg: float) -> float:
    a = angle_deg % 360.0
    if a < 0:
        a += 360.0
    return a
def closest_target(current_deg: float, targets: Iterable[float]) -> float:
    targ = list(targets)
    if not targ:
        raise ValueError("targets empty")
    diffs = [(abs(((current_deg - t + 180) % 360) - 180), t) for t in targ]
    return min(diffs, key=lambda x: x[0])[1]
def clamp(x: float, low: float, high: float) -> float:
    return max(low, min(high, x))
def deg_to_rad(d: float) -> float:
    return math.radians(d)
