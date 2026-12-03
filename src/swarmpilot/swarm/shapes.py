"""Drone light-show shape generators & arc-length resampling for custom drawn paths."""

from __future__ import annotations

import math
from typing import List, Tuple

from swarmpilot.models import ShowShape, Vec3

RECOMMENDED_SHAPE_COUNTS = {
    ShowShape.STAR: 15,
    ShowShape.HEART: 16,
    ShowShape.CRESCENT_STAR: 20,
    ShowShape.SPIRAL: 18,
    ShowShape.CUSTOM: 16,
}


def _hsv_to_hex(h: float, s: float = 0.85, v: float = 1.0) -> str:
    h = h % 1.0
    i = int(h * 6.0)
    f = h * 6.0 - i
    p = v * (1.0 - s)
    q = v * (1.0 - f * s)
    t = v * (1.0 - (1.0 - f) * s)
    r, g, b = [
        (v, t, p),
        (q, v, p),
        (p, v, t),
        (p, q, v),
        (t, p, v),
        (v, p, q),
    ][i % 6]
    return f"#{int(r * 255):02x}{int(g * 255):02x}{int(b * 255):02x}"


def resample_polyline(
    points: List[Tuple[float, float]],
    count: int,
) -> List[Tuple[float, float]]:
    """Resample an arbitrary polyline into `count` evenly spaced points along arc length."""
    if count <= 0:
        return []
    if not points:
        return [(0.0, 0.0)] * count
    if len(points) == 1 or count == 1:
        return [points[0]] * count

    # Cumulative arc lengths
    cum = [0.0]
    for i in range(1, len(points)):
        d = math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        cum.append(cum[-1] + d)

    total_len = cum[-1]
    if total_len < 1e-6:
        return [points[0]] * count

    result: List[Tuple[float, float]] = []
    seg_idx = 0
    for k in range(count):
        target_d = (k / max(count - 1, 1)) * total_len
        while seg_idx < len(cum) - 2 and cum[seg_idx + 1] < target_d:
            seg_idx += 1
        d0, d1 = cum[seg_idx], cum[seg_idx + 1]
        frac = (target_d - d0) / max(d1 - d0, 1e-9)
        x = points[seg_idx][0] + (points[seg_idx + 1][0] - points[seg_idx][0]) * frac
        y = points[seg_idx][1] + (points[seg_idx + 1][1] - points[seg_idx][1]) * frac
        result.append((x, y))
    return result


def compute_show_slots(
    center: Vec3,
    count: int,
    shape: ShowShape,
    scale: float = 95.0,
    custom_points: List[Tuple[float, float]] | None = None,
    base_altitude: float = 25.0,
    altitude_layering: bool = False,
    altitude_step: float = 3.0,
) -> Tuple[List[Vec3], List[str]]:
    """Return (world_slots, led_hex_colors) for a drone light-show figure."""
    if count <= 0:
        return [], []

    pts: List[Tuple[float, float]] = []
    colors: List[str] = []

    if shape == ShowShape.CUSTOM and custom_points and len(custom_points) >= 2:
        pts = resample_polyline(custom_points, count)
        colors = [_hsv_to_hex(i / max(count, 1)) for i in range(count)]
        # Custom points are already in world coordinates
        slots = [
            Vec3(
                x=x,
                y=y,
                z=base_altitude + (i * altitude_step if altitude_layering else 0.0),
            )
            for i, (x, y) in enumerate(pts)
        ]
        return slots, colors

    if shape == ShowShape.STAR:
        # 5-pointed star vertices (outer/inner alternating)
        verts: List[Tuple[float, float]] = []
        for k in range(11):
            ang = math.pi / 2.0 + (k * math.pi) / 5.0
            r = scale if k % 2 == 0 else scale * 0.42
            verts.append((r * math.cos(ang), r * math.sin(ang)))
        pts = resample_polyline(verts, count + 1)[:-1]
        colors = ["#fbbf24" if i % 2 == 0 else "#fef08a" for i in range(count)]

    elif shape == ShowShape.HEART:
        # Classic parametric heart curve
        raw: List[Tuple[float, float]] = []
        for step in range(90):
            t = (2.0 * math.pi * step) / 89.0
            hx = 16.0 * (math.sin(t) ** 3)
            hy = 13.0 * math.cos(t) - 5.0 * math.cos(2 * t) - 2.0 * math.cos(3 * t) - math.cos(4 * t)
            raw.append((hx * (scale / 17.5), hy * (scale / 17.5)))
        pts = resample_polyline(raw, count + 1)[:-1]
        colors = ["#f43f5e" if i % 2 == 0 else "#fb7185" for i in range(count)]

    elif shape == ShowShape.CRESCENT_STAR:
        # Ay-Yildiz: ~68% form the crescent arc, ~32% form the 5-pointed star
        n_star = max(1, min(count - 1, max(5, round(count * 0.32)))) if count >= 4 else 0
        n_crescent = count - n_star

        crescent_raw: List[Tuple[float, float]] = []
        for step in range(50):
            ang = math.radians(42.0) + (step / 49.0) * math.radians(276.0)
            crescent_raw.append((-scale * 0.25 + scale * 0.68 * math.cos(ang), scale * 0.68 * math.sin(ang)))
        c_pts = resample_polyline(crescent_raw, n_crescent)

        s_pts: List[Tuple[float, float]] = []
        if n_star > 0:
            star_cx = scale * 0.48
            star_r = scale * 0.28
            if n_star == 5:
                for k in range(5):
                    ang = math.pi + (2.0 * math.pi * k) / 5.0
                    s_pts.append((star_cx + star_r * math.cos(ang), star_r * math.sin(ang)))
            else:
                verts = []
                for k in range(11):
                    ang = math.pi + (k * math.pi) / 5.0
                    r = star_r if k % 2 == 0 else star_r * 0.42
                    verts.append((star_cx + r * math.cos(ang), r * math.sin(ang)))
                s_pts = resample_polyline(verts, n_star + 1)[:-1]

        pts = c_pts + s_pts
        colors = ["#ffffff"] * len(c_pts) + ["#ef4444"] * len(s_pts)

    else:  # SPIRAL (or fallback)
        for i in range(count):
            frac = i / max(count - 1, 1)
            ang = frac * 4.0 * math.pi
            r = scale * (0.15 + 0.85 * frac)
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        colors = [_hsv_to_hex(i / max(count, 1)) for i in range(count)]

    slots = [
        Vec3(
            x=center.x + lx,
            y=center.y + ly,
            z=base_altitude + (i * altitude_step if altitude_layering else 0.0),
        )
        for i, (lx, ly) in enumerate(pts)
    ]
    return slots, colors
