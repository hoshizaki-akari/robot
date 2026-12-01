"""Orientation trend and local interpolation of measured zero-load force."""

import json
import math
from pathlib import Path


def rotate(q, vector):
    x, y, z, w = q
    vx, vy, vz = vector
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def _vector(values, length):
    if len(values) != length or not all(math.isfinite(value) for value in values):
        raise ValueError("Invalid pose force profile vector")
    return tuple(values)


class PoseWrenchCompensation:
    def __init__(self, path):
        profile = json.loads(Path(path).read_text(encoding="utf-8"))
        if profile.get("schema_version") != 1 or not profile.get("samples"):
            raise ValueError("Invalid pose force profile")
        self.offset = _vector(profile["offset_n"], 3)
        self.rotating = _vector(profile["rotating_force_n"], 3)
        self.samples = []
        for sample in profile["samples"]:
            position = _vector(sample["position_m"], 3)
            q = _vector(sample["orientation_xyzw"], 4)
            if abs(math.hypot(*q) - 1.0) > 1e-5:
                raise ValueError("Invalid pose force profile orientation")
            self.samples.append((position, q, _vector(sample["residual_n"], 3)))

    def estimate(self, position, q):
        trend = tuple(a + b for a, b in zip(self.offset, rotate(q, self.rotating)))
        nearest = math.inf
        total = 0.0
        residual = [0.0, 0.0, 0.0]
        for center, orientation, value in self.samples:
            dot = min(1.0, abs(sum(a * b for a, b in zip(q, orientation))))
            angle = 2.0 * math.acos(dot)
            distance_m = math.dist(position, center)
            nearest = min(nearest, math.hypot(angle / 0.30, distance_m / 0.22))
            weight = math.exp(-0.5 * ((angle / 0.10) ** 2 + (distance_m / 0.18) ** 2))
            total += weight
            for axis in range(3):
                residual[axis] += weight * value[axis]
        # Fade the local empirical correction into the orientation trend.
        # The coverage flag distinguishes local calibration from extrapolation.
        scale = min(1.0, max(0.0, (1.30 - nearest) / 0.45))
        fade = scale * scale * (3.0 - 2.0 * scale)
        if total > 0.0:
            trend = tuple(value + fade * delta / total for value, delta in zip(trend, residual))
        return trend, nearest <= 1.0
