"""
A simulated room for the demo mode of the map server and the tests: walls (segments) and
round objects, seen by the forward ToF scan of the node (8 sectors, like the firmware).
"""

import math

import obstacle_map as om

MAX_RANGE = 3.5


def ray_hit(px, py, a, segs, circles):
    """Distance along the ray from (px, py) at angle a to the nearest segment / circle."""
    dx, dy = math.cos(a), math.sin(a)
    best = None
    for (x1, y1, x2, y2) in segs:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            continue
        t = ((x1 - px) * ey - (y1 - py) * ex) / den
        u = ((x1 - px) * dy - (y1 - py) * dx) / den
        if t > 0 and 0 <= u <= 1 and (best is None or t < best):
            best = t
    for (cx, cy, r) in circles:
        fx, fy = px - cx, py - cy
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc >= 0:
            t = -b - math.sqrt(disc)
            if t > 0 and (best is None or t < best):
                best = t
    return best


def scan(px, py, heading, segs, circles, rng, noise=0.02):
    """8 sectors (obstacle_m, free_m) as the firmware sends them; 0 = none."""
    out = []
    for k in range(om.SECTORS):
        c = heading + math.radians(om.sector_bearing_deg(k))
        dists = []
        for i in range(-1, 2):  # three zone columns per sector
            a = c + math.radians(om.SECTOR_DEG / 3) * i
            d = ray_hit(px, py, a, segs, circles)
            if d is not None and d <= MAX_RANGE:
                dists.append(d + rng.gauss(0, noise))
        out.append((min(dists), min(dists)) if dists else (0.0, MAX_RANGE))
    return out
