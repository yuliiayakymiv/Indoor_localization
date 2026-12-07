#!/usr/bin/env python3
"""
Tests of the obstacle map (no board, no Bluetooth needed):
    python3 test_obstacle_map.py

A simulated room seen by the forward ToF scan of the car / drone, with the real error sources:
BLE position noise (0.15 m, 1-sigma), compass / driving-direction noise (5 deg), 5 scans per
second, positions every ~1.5 s (the node keeps the last one between them).
"""

import math
import random
import sys
import unittest

import obstacle_map as om
import ble_receiver as br

from sim_room import scan  # noqa: E402  (ray-cast ToF scan, also used by the demo)


ROOM = [(0, 0, 6, 0), (6, 0, 6, 4), (6, 4, 0, 4), (0, 4, 0, 0)]   # 6 x 4 m
BOX = (3.0, 3.0, 0.25)                                           # round box (x, y, r)


class TestGeometry(unittest.TestCase):
    def test_sector_bearings(self):
        self.assertAlmostEqual(om.sector_bearing_deg(0), 26.25)
        self.assertAlmostEqual(om.sector_bearing_deg(7), -26.25)

    def test_heading_from_compass(self):
        # x axis points east (90): a drone heading east (yaw 90) looks along +x
        self.assertAlmostEqual(om.heading_from_compass(90, 90), 0.0)
        # heading north (yaw 0) -> along +y (90 deg counter-clockwise from x)
        self.assertAlmostEqual(om.heading_from_compass(0, 90), math.pi / 2)

    def test_heading_from_track(self):
        h = om.HeadingFromTrack(min_move_m=0.5)
        self.assertIsNone(h.add(0, 1.0, 1.0))
        self.assertIsNone(h.add(1, 1.2, 1.0))           # moved 0.2 m: not enough yet
        self.assertAlmostEqual(h.add(2, 1.6, 1.0), 0.0, places=3)
        for t in range(3, 10):                          # turns to +y
            h.add(t, 1.6, 1.0 + 0.6 * (t - 2))
        self.assertGreater(h.heading, math.radians(70))


class TestObstacleMap(unittest.TestCase):
    def run_drive(self, with_person, seed=1, seconds=30.0):
        rng = random.Random(seed)
        self.moving_scans = 0
        g = om.ObstacleGrid()
        track = om.HeadingFromTrack()
        dt = 0.2
        t = 0.0
        ble = None
        next_ble = 0.0
        bias = 0.0
        self.true_moving = self.false_moving = 0
        person = None
        while t < seconds:
            # car drives a loop along the room, 0.3 m/s
            s = (0.3 * t) % 16.0
            if s < 5:
                x, y, hd = 0.5 + s, 0.6, 0.0
            elif s < 8:
                x, y, hd = 5.5, 0.6 + (s - 5), math.pi / 2
            elif s < 13:
                x, y, hd = 5.5 - (s - 8), 3.6, math.pi
            else:
                x, y, hd = 0.5, 3.6 - (s - 13), -math.pi / 2
            circles = [BOX]
            if with_person:
                # a person walks across the room in front of the car, 0.8 m/s, back and forth
                py = 0.4 + (0.8 * t) % 3.2 if int(0.8 * t / 3.2) % 2 == 0 else 3.6 - (0.8 * t) % 3.2
                circles.append((4.6, py, 0.2))
                person = (4.6, py)
            sec = scan(x, y, hd, ROOM, circles, rng)
            if t >= next_ble:                    # BLE position every ~1.5 s, noisy
                ble = (x + rng.gauss(0, 0.15), y + rng.gauss(0, 0.15))
                next_ble = t + 1.5
                track.add(t, *ble)
            # compass / driving-direction error: a slowly changing bias of a few degrees
            bias = 0.9 * bias + 0.1 * rng.gauss(0, 5)
            heading = hd + math.radians(bias)
            g.add_scan(t, ble[0], ble[1], heading, sec)
            mv = [tr for tr in g.tracks if tr.moving and tr.last_t == t]
            if mv:
                self.moving_scans += 1
            for tr in mv:
                if person and math.hypot(tr.x - person[0], tr.y - person[1]) < 0.6:
                    self.true_moving += 1
                else:
                    self.false_moving += 1
            t += dt
        self.scans = g.scans
        return g, t

    def static_cells_near(self, g, t, x, y, r):
        n = 0
        for (i, j), c in g.cells.items():
            cx, cy = g.center((i, j))
            if math.hypot(cx - x, cy - y) <= r and g.cell_state(c, t) == om.STATE_STATIC:
                n += 1
        return n

    def test_static_room(self):
        g, t = self.run_drive(with_person=False, seconds=60.0)
        n = g.counts(t)
        print(f"\n  static room: {n}, false moving detections: {self.false_moving} "
              f"of {self.scans} scans")
        self.assertGreater(self.static_cells_near(g, t, *BOX[:2], 0.6), 2, "box is static")
        self.assertGreater(n[om.STATE_STATIC], 40, "walls are static")
        # with 0.15 m BLE noise and a few degrees of heading error a wall can now and then look
        # like it moves; it must stay rare (below 10 % of the scans)
        self.assertLess(self.false_moving, 0.1 * self.scans, "false moving objects are rare")
        # nothing in the middle of the free floor
        self.assertEqual(self.static_cells_near(g, t, 2.0, 2.0, 0.5), 0)

    def test_person_is_moving(self):
        g, t = self.run_drive(with_person=True, seconds=60.0)
        n = g.counts(t)
        print(f"\n  with a person: {n}, person seen moving in {self.true_moving} scans, "
              f"false {self.false_moving} of {self.scans}")
        # the person's lane (x = 4.6) must not become a static wall
        lane_static = self.static_cells_near(g, t, 4.6, 2.0, 0.25)
        self.assertGreater(self.true_moving, 0, "the person was seen moving")
        self.assertLessEqual(lane_static, 2, "the walking lane is not a wall")
        self.assertGreater(self.static_cells_near(g, t, *BOX[:2], 0.6), 2, "box still static")

    def test_save_load(self):
        g, t = self.run_drive(with_person=False, seconds=60.0)
        d = g.to_json(t)
        g2 = om.ObstacleGrid()
        g2.load_json(d)
        self.assertEqual(len(d["static"]), g2.counts()[om.STATE_STATIC])


class TestBleFrames(unittest.TestCase):
    """The BLE frames (src/il_telem.h) decode to the same lines as the USB text."""

    def test_pos(self):
        import struct
        payload = b"IL" + bytes([1, 7]) + struct.pack("<IhhhBBBHH", 123456, 1500, -250, 1200,
                                                         0, 1, 2, 830, 95)
        lines = br.decode(payload)
        self.assertTrue(lines[0].startswith("$MOD,DRONE,*"))
        self.assertTrue(lines[1].startswith("$CFG,95,"))
        self.assertTrue(lines[2].startswith("$POS,7,123456,1500,-250,1200,0*"))
        self.assertTrue(lines[3].startswith("$HGT,123456,830,370,2,1200*"))

    def test_tof(self):
        import struct
        sec = []
        for k in range(8):
            sec += [k * 10, 100]
        payload = b"IL" + bytes([3, 9]) + struct.pack("<hhh", 2000, 1000, 9000) + bytes(sec)
        line = br.decode(payload)[0]
        f = line[1:line.index("*")].split(",")
        self.assertEqual(f[0], "TOF")
        self.assertEqual(f[3:8], ["2000", "1000", "", "9000", "1"])
        self.assertEqual(f[8:10], ["0", "2000"])        # sector 0: none / free 2.0 m
        self.assertEqual(f[10:12], ["200", "2000"])     # sector 1: 0.2 m

    def test_obs_and_foreign(self):
        import struct
        payload = b"IL" + bytes([2, 1]) + struct.pack("<IhhH", 5000, 100, 200, 700)
        self.assertTrue(br.decode(payload)[0].startswith("$OBS,1,5000,100,200,700*"))
        self.assertEqual(br.decode(bytes([2, 0x10, 0x27])), [])   # beacon layout entry
        self.assertEqual(br.decode(b"XX\x01\x00"), [])

    def test_checksums(self):
        import struct
        payload = b"IL" + bytes([2, 1]) + struct.pack("<IhhH", 5000, 100, 200, 700)
        for line in br.decode(payload):
            body, cs = line[1:].split("*")
            x = 0
            for ch in body:
                x ^= ord(ch)
            self.assertEqual(int(cs, 16), x)


if __name__ == "__main__":
    sys.exit(0 if unittest.main(verbosity=2, exit=False).result.wasSuccessful() else 1)
