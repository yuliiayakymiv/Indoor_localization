"""
Obstacle map from the forward ToF scans ($TOF) of the mobile node: an occupancy grid per
vehicle, with every obstacle marked as STATIC (furniture, walls) or MOVING (people, the other
vehicle).

How a scan is used
------------------
A $TOF line has the position of the node and 8 sectors (7.5 deg each, +30 .. -30 deg around the
heading): the nearest obstacle in the sector and how far the sector is free.

  * every sector is a fan of rays; cells along the rays up to the free distance (minus a margin
    for the position noise) get a "free" vote, the cells at the obstacle distance get a "hit";
  * the votes are log-odds, so a cell needs several consistent scans before it shows up and
    several free looks before it disappears (one bad BLE position does not draw a wall);
  * a cell that has been occupied for STATIC_AFTER_S seconds is STATIC;
  * hits are also clustered per scan and tracked from scan to scan. A cluster is MOVING when
    it moves consistently (more than MOVING_MIN_M within MOVING_WINDOW_S, well above the
    +-0.2 m noise of the BLE position) AND it shows up in cells that were seen free before.
    The second rule keeps walls static: driving along a wall shifts the visible part of it
    (its centre "moves"), but a wall never appears in space that was looked through. For the
    same reason a cluster that moves together with the vehicle (a surface sliding through
    the view) is not MOVING.
    Moving cells are not promoted to static, and when the object goes away its old cells
    are cleared by the free rays of later scans.

Heading of the scan
-------------------
  drone: the compass yaw of the flight controller (yaw_cdeg in $TOF) and the compass bearing
         of the beacon x axis ($CFG / BLE POS): heading = bearing - yaw (counter-clockwise from x)
  car:   no flight controller -> the driving direction from the last positions (the car drives
         forward); until the car has moved, its scans are not used.

Pure Python, no dependencies; tested by test_obstacle_map.py.
"""

import math
import time

CELL_M = 0.10
SECTORS = 8
FOV_DEG = 60.0
SECTOR_DEG = FOV_DEG / SECTORS

L_HIT = 0.85         # log-odds added by a hit
L_FREE = -0.40       # ... by a free ray
L_MIN, L_MAX = -2.0, 3.5
L_OCCUPIED = 0.6     # shown as an obstacle above this
FREE_MARGIN_M = 0.30 # free rays stop this much before the obstacle / free end (position noise)
SEEN_FREE_L = -1.0   # a cell counts as "seen free" below this (3 free looks) ...
SEEN_FREE_NO_HIT_S = 5.0  # ... without a hit for this long (walls at a grazing angle get
                          # free looks from the position noise, but also regular hits) ...
SEEN_FREE_RECENT_S = 3.0  # ... and looked through within this time
FREE_FAN = 0.6            # free rays only over the inner part of a sector (no grazing rays)
NEAR_STATIC_M = 0.30      # a cluster this close to a static cell is part of it (a wall seen at
                          # a grazing angle jitters along the ray with the position noise)
SLIDE_TOL_MPS = 0.25 # a cluster moving like the vehicle (within this) is a sliding surface
STATIC_AFTER_S = 3.0
MOVING_WINDOW_S = 2.5
MOVING_MIN_M = 0.5
TRACK_GATE_M = 0.6   # a cluster belongs to a track within this distance
TRACK_TIMEOUT_S = 2.0

STATE_TENTATIVE, STATE_STATIC, STATE_MOVING = 1, 2, 3


def sector_bearing_deg(k):
    """Center of sector k, degrees, left positive (+26.25 ... -26.25)."""
    return FOV_DEG / 2 - SECTOR_DEG * (k + 0.5)


def heading_from_compass(yaw_deg, frame_bearing_deg):
    """Heading in the beacon frame (radians, counter-clockwise from the x axis) from a compass
    yaw (degrees clockwise from north) and the compass bearing of the x axis."""
    return math.radians(frame_bearing_deg - yaw_deg)


class HeadingFromTrack:
    """Driving direction of the car from its positions (it drives forward)."""

    def __init__(self, min_move_m=0.5, window_s=6.0, smooth=0.5):
        self.min_move_m = min_move_m
        self.window_s = window_s
        self.smooth = smooth
        self.points = []      # (t, x, y)
        self.heading = None   # radians

    def add(self, t, x, y):
        self.points.append((t, x, y))
        self.points = [p for p in self.points if t - p[0] <= self.window_s]
        # newest point against the newest older one that is far enough
        for (t0, x0, y0) in reversed(self.points[:-1]):
            if math.hypot(x - x0, y - y0) >= self.min_move_m:
                h = math.atan2(y - y0, x - x0)
                if self.heading is None:
                    self.heading = h
                else:  # circular smoothing
                    d = math.atan2(math.sin(h - self.heading), math.cos(h - self.heading))
                    self.heading += self.smooth * d
                break
        return self.heading


class Cell:
    __slots__ = ("l", "occ_since", "moving_until", "last_hit", "last_free")

    def __init__(self):
        self.l = 0.0
        self.occ_since = None
        self.moving_until = 0.0
        self.last_hit = -1e9
        self.last_free = -1e9


class Track:
    _next_id = 1

    def __init__(self, t, x, y):
        self.id = Track._next_id
        Track._next_id += 1
        self.hist = [(t, x, y)]
        self.moving = False
        self.into_free_t = -1e9
        self.into_free_n = 0

    @property
    def x(self):
        return self.hist[-1][1]

    @property
    def y(self):
        return self.hist[-1][2]

    @property
    def last_t(self):
        return self.hist[-1][0]

    def add(self, t, x, y, into_free=False):
        """into_free: the cluster lies (mostly) in cells that were seen free before."""
        self.hist.append((t, x, y))
        if into_free:
            self.into_free_n += 1
            self.into_free_t = t
        self.hist = [h for h in self.hist if t - h[0] <= MOVING_WINDOW_S * 2]
        old = [h for h in self.hist if t - h[0] >= MOVING_WINDOW_S * 0.6]
        if old:
            # displacement between the averages of the oldest and the newest samples
            n = max(1, len(old) // 2)
            ox = sum(h[1] for h in old[:n]) / n
            oy = sum(h[2] for h in old[:n]) / n
            recent = self.hist[-3:]
            nx = sum(h[1] for h in recent) / len(recent)
            ny = sum(h[2] for h in recent) / len(recent)
            if (math.hypot(nx - ox, ny - oy) >= MOVING_MIN_M
                    and self.into_free_n >= 2 and t - self.into_free_t <= MOVING_WINDOW_S):
                self.moving = True
        return self.moving

    def velocity(self):
        if len(self.hist) < 2:
            return 0.0, 0.0
        t0, x0, y0 = self.hist[0]
        t1, x1, y1 = self.hist[-1]
        dt = t1 - t0
        return ((x1 - x0) / dt, (y1 - y0) / dt) if dt > 0.2 else (0.0, 0.0)


class ObstacleGrid:
    def __init__(self, cell_m=CELL_M):
        self.cell = cell_m
        self.cells = {}       # (i, j) -> Cell
        self.tracks = []
        self.last_scan = None # for the live fan on the page
        self.scans = 0
        self.origins = []     # (t, x, y) of the vehicle, for its velocity

    # ---- geometry ----
    def key(self, x, y):
        return (int(math.floor(x / self.cell)), int(math.floor(y / self.cell)))

    def center(self, k):
        return ((k[0] + 0.5) * self.cell, (k[1] + 0.5) * self.cell)

    def _cell(self, k):
        c = self.cells.get(k)
        if c is None:
            c = self.cells[k] = Cell()
        return c

    def _vote(self, k, dl, t, hit):
        c = self._cell(k)
        was = c.l > L_OCCUPIED
        c.l = min(L_MAX, max(L_MIN, c.l + dl))
        now = c.l > L_OCCUPIED
        if hit:
            c.last_hit = t
        else:
            c.last_free = t
        if now and not was:
            c.occ_since = t
        elif not now:
            c.occ_since = None

    # ---- one scan ----
    def add_scan(self, t, x, y, heading, sectors):
        """sectors: list of 8 (obstacle_m, free_m), 0 = none / unknown. Positions in meters."""
        self.scans += 1
        self.origins.append((t, x, y))
        self.origins = [o for o in self.origins if t - o[0] <= MOVING_WINDOW_S * 2]
        hits = []          # (k, x, y, was_free) of hit cells this scan, for the clustering
        hit_keys = set()
        free_keys = set()
        for k, (obs, free) in enumerate(sectors):
            if obs <= 0 and free <= 0:
                continue
            c = heading + math.radians(sector_bearing_deg(k))
            half = math.radians(SECTOR_DEG / 2)
            reach = max(obs, free)
            # rays across the sector, about one per cell at the far end
            n = max(2, int(math.ceil(2 * half * reach / self.cell)) + 1)
            angles = [c - half + 2 * half * i / (n - 1) for i in range(n)]
            free_end = (obs if obs > 0 else free) - FREE_MARGIN_M
            for a in angles:
                ca, sa = math.cos(a), math.sin(a)
                r = 0.0
                if abs(a - c) <= half * FREE_FAN:
                    while r < free_end:
                        free_keys.add(self.key(x + r * ca, y + r * sa))
                        r += self.cell * 0.7
                if obs > 0:
                    hk = self.key(x + obs * ca, y + obs * sa)
                    if hk not in hit_keys:
                        hit_keys.add(hk)
                        hx, hy = self.center(hk)
                        prior = self.cells.get(hk)
                        seen_free = (prior is not None and prior.l <= SEEN_FREE_L
                                     and t - prior.last_hit > SEEN_FREE_NO_HIT_S
                                     and t - prior.last_free <= SEEN_FREE_RECENT_S)
                        hits.append((k, hx, hy, seen_free))
        free_keys -= hit_keys
        for fk in free_keys:
            self._vote(fk, L_FREE, t, False)
        for hk in hit_keys:
            self._vote(hk, L_HIT, t, True)

        self._track(t, hits)
        self.last_scan = {"t": t, "x": x, "y": y, "heading": heading,
                          "sectors": [[round(o, 3), round(f, 3)] for o, f in sectors]}

    # ---- moving objects ----
    def _clusters(self, hits, t):
        """Hits of neighbouring sectors that are close to each other form one object."""
        clusters = []
        for h in sorted(hits):
            k, hx, hy = h[0], h[1], h[2]
            for cl in clusters:
                if any(abs(k - c[0]) <= 1 and math.hypot(hx - c[1], hy - c[2]) < 0.35
                       for c in cl):
                    cl.append(h)
                    break
            else:
                clusters.append([h])
        out = []
        for cl in clusters:
            keys = [self.key(p[1], p[2]) for p in cl]
            into_free = (sum(1 for p in cl if p[3]) / len(cl) >= 0.5
                         and not self._near_static(keys, t))
            out.append((sum(p[1] for p in cl) / len(cl), sum(p[2] for p in cl) / len(cl),
                        keys, into_free))
        return out

    def _near_static(self, keys, t):
        r = int(math.ceil(NEAR_STATIC_M / self.cell))
        own = set(keys)
        for (i, j) in keys:
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    k = (i + di, j + dj)
                    if k in own:
                        continue
                    c = self.cells.get(k)
                    if c is not None and self.cell_state(c, t) == STATE_STATIC:
                        return True
        return False

    def _track(self, t, hits):
        self.tracks = [tr for tr in self.tracks if t - tr.last_t <= TRACK_TIMEOUT_S]
        for (cx, cy, keys, into_free) in self._clusters(hits, t):
            best, best_d = None, TRACK_GATE_M
            for tr in self.tracks:
                if tr.last_t == t:
                    continue  # already matched in this scan
                d = math.hypot(tr.x - cx, tr.y - cy)
                if d < best_d:
                    best, best_d = tr, d
            if best is None:
                best = Track(t, cx, cy)
                if into_free:
                    best.into_free_t = t
                    best.into_free_n = 1
                self.tracks.append(best)
            elif best.add(t, cx, cy, into_free):
                if self._slides_with_vehicle(best):
                    best.moving = False
                    continue
                for k in keys:
                    self._cell(k).moving_until = t + MOVING_WINDOW_S

    def _vehicle_velocity(self):
        if len(self.origins) < 2:
            return 0.0, 0.0
        t0, x0, y0 = self.origins[0]
        t1, x1, y1 = self.origins[-1]
        dt = t1 - t0
        return ((x1 - x0) / dt, (y1 - y0) / dt) if dt > 0.5 else (0.0, 0.0)

    def _slides_with_vehicle(self, tr):
        vx, vy = self._vehicle_velocity()
        if math.hypot(vx, vy) < 0.15:
            return False
        tx, ty = tr.velocity()
        return math.hypot(tx - vx, ty - vy) < SLIDE_TOL_MPS

    # ---- output ----
    def cell_state(self, c, t):
        if c.l <= L_OCCUPIED:
            return 0
        if c.moving_until > t:
            return STATE_MOVING
        if c.occ_since is not None and t - c.occ_since >= STATIC_AFTER_S:
            return STATE_STATIC
        return STATE_TENTATIVE

    def export(self, t=None):
        t = time.time() if t is None else t
        cells = []
        for (i, j), c in self.cells.items():
            st = self.cell_state(c, t)
            if st:
                cells.append([i, j, st])
        moving = []
        for tr in self.tracks:
            if tr.moving and t - tr.last_t <= TRACK_TIMEOUT_S:
                vx, vy = tr.velocity()
                moving.append({"id": tr.id, "x": round(tr.x, 3), "y": round(tr.y, 3),
                               "vx": round(vx, 2), "vy": round(vy, 2)})
        return {"cell_m": self.cell, "cells": cells, "moving": moving,
                "last_scan": self.last_scan}

    def counts(self, t=None):
        t = time.time() if t is None else t
        n = {STATE_TENTATIVE: 0, STATE_STATIC: 0, STATE_MOVING: 0}
        for c in self.cells.values():
            st = self.cell_state(c, t)
            if st:
                n[st] += 1
        return n

    # ---- saving ----
    def to_json(self, t=None):
        """Only the confident static part is saved (the map of the room)."""
        t = time.time() if t is None else t
        return {"cell_m": self.cell,
                "static": [[i, j, round(c.l, 2)] for (i, j), c in self.cells.items()
                           if self.cell_state(c, t) == STATE_STATIC]}

    def load_json(self, d):
        self.cell = d.get("cell_m", self.cell)
        t = time.time()
        for i, j, l in d.get("static", []):
            c = self._cell((int(i), int(j)))
            c.l = float(l)
            c.occ_since = t - STATIC_AFTER_S - 1  # static right away

    def clear(self):
        self.cells.clear()
        self.tracks.clear()
        self.last_scan = None
