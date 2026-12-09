#!/usr/bin/env python3
"""
Live map of the mobile node (drone / car) for the indoor localization demo.

Reads the text output of the mobile node (USB serial, 115200 baud) and serves a web page
with the beacons and the current position. Open it from any device in the same network
(laptop, tablet, phone): http://<ip of this computer>:8000

What it reads from the serial output:
    I: Beacon IL_B<n> at x=<mm> y=<mm> z=<mm> mm      beacon positions (built at boot)
    $BCN,<beacon>,<x_mm>,<y_mm>,<z_mm>*<XX>             the same, repeated every 5 rounds
    E: Beacon layout: <reason>                          layout failed (also repeated)
    $RNG,<seq>,<t_ms>,<beacon>,<dist_mm>,<status>*<XX>       distance to one beacon
    $POS,<seq>,<t_ms>,<x_mm>,<y_mm>,<z_mm>,<status>*<XX>     position
    $MOD,<CAR|DRONE>,<beacons used>*<XX>                     current mode
    $HGT,<t_ms>,<laser_h_mm>,<surface_mm>,<surface>,<z_mm>*<XX>   laser height (drone)
    $OBS,<seq>,<t_ms>,<x_mm>,<y_mm>,<h_mm>*<XX>              obstacle under the drone
    $CFG,<x_bearing_deg>,<tof>,<ble>*<XX>                    compass bearing of the x axis
    $TOF,<seq>,<t>,<x>,<y>,<z>,<yaw_cdeg|->,<pos_ok>,<o0>,<f0>,...,<o7>,<f7>*<XX>
                                                             forward ToF scan (8 sectors)
    $RAT,<pos/s x10>,<turns>,<ok>,<timeouts>,<procedures>,<aborted>,<ms/turn>*<XX>
                                                             ranging speed, every 5 s
Lines with a wrong checksum are ignored. A "*** Booting" line (board restart) clears the map
(the obstacles are kept: they are a map of the room, not of one run).

Two vehicles, two maps: the positions, trails and obstacles of the car and of the drone are
kept apart (the page shows "Машинка", "Дрон" or both). The forward ToF scans build an obstacle
grid per vehicle (obstacle_map.py): obstacles are marked static or moving, and the static
ones are saved to --map-file, so the map of the room survives a restart.

Sources: the USB serial port of the node on the car (--port) and / or the BLE telemetry of
the node on the drone (--ble, ble_receiver.py, the Pi's own Bluetooth). Both can run at once.

Mode (car / drone): the page has a switch; the server sends "$MODE,CAR" / "$MODE,DRONE" to
the board and repeats it if the board restarts with another mode. CAR ignores the 4th beacon.

Usage:
    pip install pyserial
    python map_server.py                       # finds the board's serial port by itself
    python map_server.py --port COM24          # Windows
    python map_server.py --port /dev/ttyACM0   # Raspberry Pi
    python map_server.py --replay run.log      # play back a saved log (no board needed)
    python map_server.py --demo                # made-up data (no board needed)
    python map_server.py --log logs            # + save the lines to logs/run_<date>_<time>.log
    python map_server.py --port /dev/ttyACM0 --tcp 5000   # + the text of pi_receiver.py on :5000
    python map_server.py --ble                 # drone: BLE telemetry only (Pi on the ground)
    python map_server.py --port /dev/ttyACM0 --ble        # car on USB + drone over BLE

Only one program can open the serial port at a time: close other serial terminals first.
"""

import argparse
import json
import math
import os
import queue
import random
import re
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import obstacle_map as om

HERE = os.path.dirname(os.path.abspath(__file__))
BAUD = 115200
TRAIL_LEN = 200

POS_STATUS = {0: "ok", 1: "мало маяків", 2: "погана геометрія / розкладка"}
SURFACE = {0: "невідомо", 1: "підлога", 2: "перешкода"}
MAX_OBSTACLES = 2000
VEHICLES = ("car", "drone")
DEFAULT_MAP_FILE = os.path.join(os.path.expanduser("~"), ".il_map", "obstacles.json")
RNG_STATUS = {0: "ok", 1: "немає оцінки", 2: "таймаут", 3: "не підключений"}

RE_BEACON = re.compile(r"Beacon IL_B(\d+) at x=(-?\d+) y=(-?\d+) z=(-?\d+) mm")
RE_LAYOUT_BAD = re.compile(r"Beacon layout: (.*)")
RE_DISTANCES = re.compile(r"Beacon distances: (.*)")
RE_LOG_TIME = re.compile(r"^\d\d:\d\d:\d\d\.\d{3} ")  # time at the start of a --log line


# --------------------------------------------------------------------------------------
# Shared state + broadcast to the browsers (Server-Sent Events)
# --------------------------------------------------------------------------------------

class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []          # one queue per open page
        self.obstacles = []        # [{x, y, h, t, v}] in mm; kept across board restarts
        self.desired_mode = None   # "car" / "drone" chosen on the page
        # per vehicle, kept across board restarts: obstacle grid, last position, trail, heading
        self.grids = {v: om.ObstacleGrid() for v in VEHICLES}
        self.veh = {v: {"pos": None, "trail": [], "heading": None} for v in VEHICLES}
        self.heading_track = {v: om.HeadingFromTrack() for v in VEHICLES}
        self.grid_dirty = set()
        self.frame_bearing = None        # from $CFG
        self.frame_bearing_override = None  # --x-bearing
        self.src_mode = {}               # "usb" / "ble" -> "car" / "drone"
        self.tof_skipped = {v: 0 for v in VEHICLES}
        self.ble_status = None
        self.rate = None                 # last $RAT (ranging speed)
        self.reset()

    def reset(self):
        self.beacons = {}          # id -> {x, y, z} in mm
        self.layout_error = None
        self.layout_info = None
        self.pos = None            # last $POS
        self.trail = []            # [[x, y], ...] of OK positions
        self.ranges = {}           # id -> last $RNG
        self.source = ""
        self.last_line_time = None
        self.mode = None           # mode reported by the board ($MOD): "car" / "drone"
        self.mode_beacons = None   # beacons that mode uses
        self.height = None         # last $HGT

    def snapshot(self):
        return {
            "type": "snapshot",
            "beacons": self.beacons,
            "layout_error": self.layout_error,
            "layout_info": self.layout_info,
            "pos": self.pos,
            "trail": self.trail,
            "ranges": self.ranges,
            "source": self.source,
            "mode": self.mode,
            "mode_beacons": self.mode_beacons,
            "desired_mode": self.desired_mode,
            "height": self.height,
            "obstacles": self.obstacles,
            "vehicles": self.veh,
            "grids": {v: g.export() for v, g in self.grids.items()},
            "frame_bearing": self.bearing(),
            "ble_status": self.ble_status,
            "rate": self.rate,
            "can_send": SERIAL.connected() or DEMO_MODE[0] is not None,
            "server_time": time.time(),
        }

    def bearing(self):
        if self.frame_bearing_override is not None:
            return self.frame_bearing_override
        return self.frame_bearing

    def publish(self, msg):
        data = json.dumps(msg, ensure_ascii=False)
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass  # a stuck browser: skip it, it gets a snapshot on reconnect


STATE = State()


class SerialOut:
    """The open serial port of the board, for the $MODE command (written from HTTP threads)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.ser = None
        self.last_mode_sent = 0.0

    def connected(self):
        return self.ser is not None

    def send(self, body):
        cs = 0
        for ch in body:
            cs ^= ord(ch)
        line = f"${body}*{cs:02X}\r\n".encode()
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write(line)
                self.ser.flush()
                return True
            except Exception as e:  # unplugged
                print(f"Serial write failed: {e}")
                return False


SERIAL = SerialOut()
DEMO_MODE = [None]  # --demo: the mode of the simulated board


def request_mode(mode):
    """Page asked for a mode: remember it and send it to the board (or the demo)."""
    with STATE.lock:
        STATE.desired_mode = mode
    STATE.publish({"type": "desired_mode", "mode": mode})
    if DEMO_MODE[0] is not None:
        DEMO_MODE[0] = mode
        return True
    SERIAL.last_mode_sent = time.time()
    return SERIAL.send(f"MODE,{mode.upper()}")


def resend_mode_if_needed():
    """The board reports another mode than chosen (e.g. it restarted): ask again, every 3 s."""
    with STATE.lock:
        want, have = STATE.desired_mode, STATE.mode
    if want and have and want != have and time.time() - SERIAL.last_mode_sent > 3:
        SERIAL.last_mode_sent = time.time()
        SERIAL.send(f"MODE,{want.upper()}")


# --------------------------------------------------------------------------------------
# Optional text output on a TCP port (--tcp), same lines as pi_receiver.py --rng --raw,
# so a "Serial WiFi Terminal" on the tablet keeps working next to the map
# --------------------------------------------------------------------------------------

class TcpText:
    def __init__(self, port):
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("0.0.0.0", port))
        self.server.listen(4)
        self.clients = []
        self.lock = threading.Lock()
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            client, _ = self.server.accept()
            client.setblocking(False)
            with self.lock:
                self.clients.append(client)

    def send(self, text):
        data = (text + "\r\n").encode()
        with self.lock:
            for client in self.clients[:]:
                try:
                    client.send(data)
                except BlockingIOError:
                    pass  # slow client: skip this line
                except OSError:
                    self.clients.remove(client)
                    client.close()


TCP = None  # TcpText when --tcp is given


def tcp_text(kind, rec=None, line=None):
    """Format like pi_receiver.py: positions, distances, and '# ' + other lines."""
    if TCP is None:
        return
    if kind == "pos":
        if rec["status"] != 0:
            TCP.send(f"X=   ---   Y=   ---   [{POS_STATUS_TCP.get(rec['status'], rec['status'])}]"
                     f"  t={rec['t_ms']} ms  #{rec['seq']}")
        else:
            TCP.send(f"X={rec['x']:7.1f}  Y={rec['y']:7.1f}  Z={rec['z']:5.1f}  "
                     f"t={rec['t_ms']} ms  #{rec['seq']}")
    elif kind == "rng":
        if rec["status"] != 0:
            TCP.send(f"    B{rec['beacon']}: [{RNG_STATUS.get(rec['status'], rec['status'])}]")
        else:
            TCP.send(f"    B{rec['beacon']}: {rec['dist'] / 1000:.2f} m")
    elif kind == "raw" and line:
        TCP.send(f"# {line}")


POS_STATUS_TCP = {0: "OK", 1: "мало маяків", 2: "погана геометрія"}  # pi_receiver wording


# --------------------------------------------------------------------------------------
# Optional log of the raw lines (--log), in the format --replay plays back
# --------------------------------------------------------------------------------------

class RunLog:
    """Writes every line from the board to <folder>/run_<date>_<time>.log, as it came.

    Each line starts with the computer's time ("14:05:12.348 "), so a test spot noted by
    the clock can be found in the log (tools/accuracy.py). Lines that came over BLE (--ble)
    get a "[ble] " tag after the time, so --replay gives them back to the drone and not to
    the USB vehicle. Example: "14:05:12.348 [ble] $POS,...".
    """

    def __init__(self, folder):
        os.makedirs(folder, exist_ok=True)
        name = time.strftime("run_%Y-%m-%d_%H-%M-%S.log")
        self.path = os.path.join(folder, name)
        self.lock = threading.Lock()  # USB and BLE lines come from two threads
        # line buffering: every line reaches the disk at once (Ctrl+C or a crash loses nothing)
        self.fh = open(self.path, "a", encoding="utf-8", buffering=1, newline="\n")

    def write(self, line, src="usb"):
        now = time.time()
        stamp = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now % 1 * 1000):03d}"
        if src != "usb":
            line = f"[{src}] {line}"
        line = f"{stamp} {line}"
        try:
            with self.lock:
                self.fh.write(line + "\n")
        except OSError as e:  # disk full, USB stick removed, ...
            print(f"Log write failed ({self.path}): {e}. Logging stopped")
            global RUN_LOG
            RUN_LOG = None


RUN_LOG = None  # RunLog when --log is given


def nmea_ok(line):
    """True if the $...*XX checksum matches (XOR of everything between $ and *)."""
    if "*" not in line:
        return False
    body, cs = line[1:].rsplit("*", 1)
    try:
        want = int(cs[:2], 16)
    except ValueError:
        return False
    got = 0
    for ch in body:
        got ^= ord(ch)
    return got == want


def vehicle_of(src):
    """Which vehicle a line belongs to: the mode its source reported last."""
    with STATE.lock:
        return STATE.src_mode.get(src) or STATE.mode or STATE.desired_mode or "car"


def handle_tof(f, src):
    """$TOF,seq,t,x,y,z,yaw|-,pos_ok,o0,f0,...,o7,f7 -> obstacle grid of that vehicle."""
    if len(f) < 8 + 2 * om.SECTORS:
        return
    v = vehicle_of(src)
    x, y = int(f[3]) / 1000.0, int(f[4]) / 1000.0
    yaw = None if f[6] in ("", "-") else int(f[6]) / 100.0
    pos_ok = f[7] == "1"
    sectors = [(int(f[8 + 2 * k]) / 1000.0, int(f[9 + 2 * k]) / 1000.0)
               for k in range(om.SECTORS)]
    now = time.time()
    with STATE.lock:
        bearing = STATE.bearing()
        if not pos_ok:
            STATE.tof_skipped[v] += 1
            return
        if yaw is not None and bearing is not None:
            heading = om.heading_from_compass(yaw, bearing)
        else:
            heading = STATE.heading_track[v].heading  # car: driving direction
        if heading is None:
            STATE.tof_skipped[v] += 1
            return
        STATE.veh[v]["heading"] = heading
        STATE.grids[v].add_scan(now, x, y, heading, sectors)
        STATE.grid_dirty.add(v)


def handle_line(line, src="usb"):
    line = line.strip()
    if not line:
        return
    if RUN_LOG is not None:
        RUN_LOG.write(line, src)
    STATE.last_line_time = time.time()

    if "*** Booting" in line and src == "usb":
        tcp_text("raw", line=line)
        with STATE.lock:
            src = STATE.source
            STATE.reset()
            STATE.source = src
        STATE.publish({"type": "reset"})
        SERIAL.last_mode_sent = 0.0  # the board restarted: send the chosen mode at its $MOD
        return

    # A log line can be glued in front of a message: take the last '$'
    start = line.rfind("$")
    if start >= 0 and "*" in line[start:] and nmea_ok(line[start:]):
        msg = line[start:]
        f = msg[1:].split("*", 1)[0].split(",")
        try:
            if f[0] == "POS" and len(f) >= 7:
                pos = {"seq": int(f[1]), "t_ms": int(f[2]), "x": int(f[3]), "y": int(f[4]),
                       "z": int(f[5]), "status": int(f[6]),
                       "status_text": POS_STATUS.get(int(f[6]), "?"), "rx": time.time()}
                v = vehicle_of(src)
                pos["vehicle"] = v
                with STATE.lock:
                    STATE.pos = pos
                    veh = STATE.veh[v]
                    veh["pos"] = pos
                    if pos["status"] == 0:
                        STATE.trail.append([pos["x"], pos["y"]])
                        del STATE.trail[:-TRAIL_LEN]
                        veh["trail"].append([pos["x"], pos["y"]])
                        del veh["trail"][:-TRAIL_LEN * 3]
                        STATE.heading_track[v].add(time.time(), pos["x"] / 1000.0,
                                                   pos["y"] / 1000.0)
                STATE.publish({"type": "pos", "pos": pos})
                tcp_text("pos", pos)
            elif f[0] == "RNG" and len(f) >= 6:
                rng = {"seq": int(f[1]), "t_ms": int(f[2]), "beacon": int(f[3]),
                       "dist": int(f[4]), "status": int(f[5]),
                       "status_text": RNG_STATUS.get(int(f[5]), "?"), "rx": time.time()}
                with STATE.lock:
                    STATE.ranges[str(rng["beacon"])] = rng
                STATE.publish({"type": "rng", "rng": rng})
                tcp_text("rng", rng)
            elif f[0] == "MOD" and len(f) >= 2:
                mode = f[1].lower()
                used = int(f[2]) if len(f) >= 3 and f[2] else None
                with STATE.lock:
                    STATE.src_mode[src] = mode
                if src != "usb" and SERIAL.connected():
                    return  # the switch on the page belongs to the board on USB
                with STATE.lock:
                    changed = STATE.mode != mode or STATE.mode_beacons != used
                    STATE.mode, STATE.mode_beacons = mode, used
                    if mode == "car":
                        STATE.height = None
                if changed:
                    STATE.publish({"type": "mode", "mode": mode, "beacons": used})
                    tcp_text("raw", line=f"MODE {mode.upper()}")
                resend_mode_if_needed()
            elif f[0] == "HGT" and len(f) >= 6:
                hgt = {"t_ms": int(f[1]), "laser_h": int(f[2]), "surface_h": int(f[3]),
                       "surface": int(f[4]), "surface_text": SURFACE.get(int(f[4]), "?"),
                       "z": int(f[5]), "rx": time.time()}
                with STATE.lock:
                    STATE.height = hgt
                STATE.publish({"type": "height", "height": hgt})
            elif f[0] == "TOF":
                handle_tof(f, src)
            elif f[0] == "RAT" and len(f) >= 8:
                # positions/s x10, turns, ok, timeouts, procedures, aborted, ms per turn
                rate = {"pos_hz": int(f[1]) / 10.0, "turns": int(f[2]), "ok": int(f[3]),
                        "timeouts": int(f[4]), "procedures": int(f[5]),
                        "aborted": int(f[6]), "turn_ms": int(f[7])}
                with STATE.lock:
                    STATE.rate = rate
                STATE.publish({"type": "rate", "rate": rate})
            elif f[0] == "CFG" and len(f) >= 2:
                bearing = int(f[1])
                with STATE.lock:
                    changed = STATE.frame_bearing != bearing
                    STATE.frame_bearing = bearing
                if changed:
                    STATE.publish({"type": "cfg", "frame_bearing": STATE.bearing()})
            elif f[0] == "OBS" and len(f) >= 6:
                obs = {"x": int(f[3]), "y": int(f[4]), "h": int(f[5]), "t": time.time(),
                       "v": vehicle_of(src)}
                with STATE.lock:
                    STATE.obstacles.append(obs)
                    del STATE.obstacles[:-MAX_OBSTACLES]
                STATE.publish({"type": "obstacle", "obstacle": obs})
                tcp_text("raw", line=f"OBSTACLE h={obs['h'] / 1000:.2f} m at "
                                     f"x={obs['x'] / 1000:.2f} y={obs['y'] / 1000:.2f}")
            elif f[0] == "BCN" and len(f) >= 5:
                bid = str(int(f[1]))
                beacon = {"x": int(f[2]), "y": int(f[3]), "z": int(f[4])}
                with STATE.lock:
                    changed = STATE.beacons.get(bid) != beacon or STATE.layout_error
                    STATE.beacons[bid] = beacon
                    STATE.layout_error = None
                if changed:
                    STATE.publish({"type": "beacon", "id": bid, "beacon": beacon})
        except (ValueError, IndexError):
            pass
        return

    tcp_text("raw", line=line)  # log lines and broken messages, like pi_receiver --raw

    m = RE_BEACON.search(line)
    if m:
        bid, x, y, z = m.group(1), int(m.group(2)), int(m.group(3)), int(m.group(4))
        with STATE.lock:
            STATE.beacons[bid] = {"x": x, "y": y, "z": z}
            STATE.layout_error = None
        STATE.publish({"type": "beacon", "id": bid, "beacon": STATE.beacons[bid]})
        return

    m = RE_DISTANCES.search(line)
    if m:
        with STATE.lock:
            STATE.layout_info = m.group(1)
        STATE.publish({"type": "layout_info", "text": m.group(1)})
        return

    m = RE_LAYOUT_BAD.search(line)
    if m:
        with STATE.lock:
            STATE.layout_error = m.group(1)
        STATE.publish({"type": "layout_error", "text": m.group(1)})


# --------------------------------------------------------------------------------------
# Obstacle grids: publish to the pages, save to disk
# --------------------------------------------------------------------------------------

MAP_FILE = [None]


def load_map(path):
    try:
        with open(path, encoding="utf-8") as fh:
            d = json.load(fh)
    except FileNotFoundError:
        return
    except (OSError, ValueError) as e:
        print(f"Map file {path}: {e} (starting with an empty map)")
        return
    with STATE.lock:
        for v in VEHICLES:
            if v in d.get("grids", {}):
                STATE.grids[v].load_json(d["grids"][v])
        STATE.obstacles = d.get("laser_obstacles", [])[-MAX_OBSTACLES:]
    n = {v: len(d.get("grids", {}).get(v, {}).get("static", [])) for v in VEHICLES}
    print(f"Loaded the saved map {path}: static cells {n}, "
          f"{len(STATE.obstacles)} laser obstacles")


def save_map(path):
    with STATE.lock:
        d = {"saved": time.strftime("%Y-%m-%d %H:%M:%S"),
             "grids": {v: g.to_json() for v, g in STATE.grids.items()},
             "laser_obstacles": STATE.obstacles}
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(d, fh)
    os.replace(tmp, path)  # never a half-written file


def grid_loop():
    """Every 0.5 s: send the changed grids to the pages; every 10 s: save the map."""
    last_save = time.time()
    while True:
        time.sleep(0.5)
        with STATE.lock:
            dirty, STATE.grid_dirty = STATE.grid_dirty, set()
            msgs = [{"type": "grid", "vehicle": v, "grid": STATE.grids[v].export(),
                     "heading": STATE.veh[v]["heading"], "skipped": STATE.tof_skipped[v]}
                    for v in dirty]
        for m in msgs:
            STATE.publish(m)
        if MAP_FILE[0] and time.time() - last_save > 10:
            last_save = time.time()
            try:
                save_map(MAP_FILE[0])
            except OSError as e:
                print(f"Saving the map failed: {e}")


def run_ble(adapter):
    import ble_receiver

    def status(text):
        with STATE.lock:
            STATE.ble_status = text
        STATE.publish({"type": "ble_status", "text": text})

    ble_receiver.run(lambda line: handle_line(line, src="ble"), adapter, status)


# --------------------------------------------------------------------------------------
# Data sources
# --------------------------------------------------------------------------------------

def find_port():
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    seeed = [p for p in ports if p.vid == 0x2886 or "XIAO" in (p.description or "")
             or "CMSIS-DAP" in (p.description or "")]
    if len(seeed) == 1:
        return seeed[0].device
    print("Choose the port of the mobile node with --port. Serial ports found:")
    for p in ports:
        print(f"  {p.device:12} {p.description}")
    if len(seeed) > 1:
        print("Several XIAO boards are plugged in; the mobile node is the one that prints "
              "'multi-beacon CS initiator' at boot.")
    sys.exit(1)


def run_serial(port):
    import serial
    STATE.source = f"serial {port}"
    while True:
        try:
            with serial.Serial(port, BAUD, timeout=1) as ser:
                print(f"Reading {port} at {BAUD} baud")
                with SERIAL.lock:
                    SERIAL.ser = ser
                SERIAL.last_mode_sent = 0.0  # a (re)opened port: send the chosen mode again
                buf = b""
                while True:
                    chunk = ser.read(ser.in_waiting or 1)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        handle_line(raw.decode("utf-8", errors="replace"))
        except Exception as e:  # unplugged board, port busy, ...
            with SERIAL.lock:
                SERIAL.ser = None
            print(f"Serial port {port}: {e}. Retrying in 2 s")
            STATE.publish({"type": "error", "text": f"{port}: {e}"})
            time.sleep(2)


def run_replay(path, speed):
    STATE.source = f"replay {os.path.basename(path)}"
    while True:
        with open(path, encoding="utf-8", errors="replace") as fh:
            lines = fh.read().splitlines()
        last_t = None
        for line in lines:
            src = "usb"
            line = RE_LOG_TIME.sub("", line, count=1)  # "14:05:12.348 " from --log
            tagged = re.match(r"\[(\w+)\] (.*)", line)  # "[ble] ..." from --log
            if tagged:
                src, line = tagged.group(1), tagged.group(2)
            m = re.match(r"\$(POS|RNG|OBS),\d+,(\d+),", line)
            if m and speed > 0:
                t = int(m.group(2)) / 1000.0
                if last_t is not None and 0 < t - last_t < 10:
                    time.sleep((t - last_t) / speed)
                last_t = t
            handle_line(line, src)
        print("Replay finished, starting again in 3 s")
        time.sleep(3)
        handle_line("*** Booting (replay restart) ***")


def run_demo():
    """Made-up board: 4 beacons (B4 high), CAR / DRONE switch, laser height and a box."""
    STATE.source = "demo"

    def nmea(body):
        cs = 0
        for ch in body:
            cs ^= ord(ch)
        return f"${body}*{cs:02X}"

    import sim_room

    beacons = {1: (0, 0, 300), 2: (2500, 0, 300), 3: (1478, 1575, 300), 4: (1250, 600, 2300)}
    box = (900, 300, 1500, 800, 700)  # x0, y0, x1, y1, height (mm)
    # the room around the beacons (m) and the box as a wall-less block for the ToF
    room = [(-1.2, -1.0, 3.8, -1.0), (3.8, -1.0, 3.8, 2.6), (3.8, 2.6, -1.2, 2.6),
            (-1.2, 2.6, -1.2, -1.0)]
    bx0, by0, bx1, by1 = (v / 1000 for v in box[:4])
    box_segs = [(bx0, by0, bx1, by0), (bx1, by0, bx1, by1), (bx1, by1, bx0, by1),
                (bx0, by1, bx0, by0)]
    rng = random.Random(3)
    tof_seq = 0
    bearing = 30  # demo: the x axis points 30 deg east of north
    handle_line(nmea(f"CFG,{bearing},1,0"))
    for bid, (x, y, z) in beacons.items():
        handle_line(f"I: Beacon IL_B{bid} at x={x} y={y} z={z} mm")
    seq = pos_seq = obs_seq = 0
    t0 = time.time()
    mode_reported = None
    while True:
        mode = DEMO_MODE[0]
        if mode != mode_reported:
            used = 3 if mode == "car" else 4
            handle_line(nmea(f"MOD,{mode.upper()},{used}"))
            mode_reported = mode
        t = time.time() - t0
        x = 1300 + 700 * math.cos(t / 6)
        y = 700 + 450 * math.sin(t / 4)
        z = 100 if mode == "car" else 1200 + 200 * math.sin(t / 5)
        ids = [1, 2, 3] if mode == "car" else [1, 2, 3, 4]
        for bid in ids:
            bx, by, bz = beacons[bid]
            if random.random() < 0.1:
                handle_line(nmea(f"RNG,{seq},{int(t * 1000)},{bid},-1,2"))
            else:
                d = math.dist((x, y, z), (bx, by, bz)) + random.gauss(0, 60)
                handle_line(nmea(f"RNG,{seq},{int(t * 1000)},{bid},{int(d)},0"))
            seq += 1
            jx, jy = random.gauss(0, 50), random.gauss(0, 50)
            jz = 0 if mode == "car" else random.gauss(0, 20)
            handle_line(nmea(f"POS,{pos_seq},{int(t * 1000)},{int(x + jx)},{int(y + jy)},"
                             f"{int(z + jz)},0"))
            pos_seq += 1
            if mode == "drone":
                over = box[0] < x < box[2] and box[1] < y < box[3]
                below = box[4] if over else 0
                laser = z - below + random.gauss(0, 10)
                surface = 2 if over else 1
                handle_line(nmea(f"HGT,{int(t * 1000)},{int(laser)},{int(z - laser)},"
                                 f"{surface},{int(z)}"))
                if over:
                    handle_line(nmea(f"OBS,{obs_seq},{int(t * 1000)},{int(x)},{int(y)},"
                                     f"{int(below + random.gauss(0, 20))}"))
                    obs_seq += 1
            # forward ToF: heading = direction of motion; a person walks across the room
            if True:
                hd = math.atan2(450 / 4 * math.cos(t / 4), -700 / 6 * math.sin(t / 6))
                person_y = 1.0 + 1.4 * math.sin(t / 3.0)
                circles = [(3.2, person_y, 0.2)]
                sec = sim_room.scan(x / 1000, y / 1000, hd, room + box_segs, circles, rng)
                if mode == "drone":
                    yaw = int(round((bearing - math.degrees(hd)) * 100)) % 36000
                    yaw_txt = str(yaw)
                else:
                    yaw_txt = "-"  # car: the server takes the driving direction
                body = (f"TOF,{tof_seq},{int(t * 1000)},{int(x + jx)},{int(y + jy)},{int(z)},"
                        f"{yaw_txt},1")
                for o, fr in sec:
                    body += f",{int(o * 1000)},{int(fr * 1000)}"
                handle_line(nmea(body))
                tof_seq += 1
            time.sleep(0.5)


# --------------------------------------------------------------------------------------
# HTTP server
# --------------------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # keep the console readable

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as fh:
                body = fh.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/state":
            with STATE.lock:
                body = json.dumps(STATE.snapshot(), ensure_ascii=False).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/events":
            self.events()
        else:
            self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            body = {}
        if self.path == "/mode":
            mode = str(body.get("mode", "")).lower()
            if mode not in ("car", "drone"):
                self.send_error(400, "mode must be car or drone")
                return
            sent = request_mode(mode)
            self.reply_json({"ok": True, "sent": sent})
        elif self.path == "/obstacles/clear":
            which = body.get("vehicle")
            vs = [which] if which in VEHICLES else list(VEHICLES)
            with STATE.lock:
                STATE.obstacles = [o for o in STATE.obstacles if o.get("v") not in vs]
                for v in vs:
                    STATE.grids[v].clear()
                    STATE.grid_dirty.add(v)
            if MAP_FILE[0]:
                try:
                    save_map(MAP_FILE[0])
                except OSError:
                    pass
            STATE.publish({"type": "obstacles_cleared", "vehicles": vs})
            self.reply_json({"ok": True})
        else:
            self.send_error(404)

    def reply_json(self, obj):
        data = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def events(self):
        q = queue.Queue(maxsize=500)
        with STATE.lock:
            STATE.clients.append(q)
            first = json.dumps(STATE.snapshot(), ensure_ascii=False)
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            self.wfile.write(f"data: {first}\n\n".encode())
            self.wfile.flush()
            while True:
                try:
                    data = q.get(timeout=15)
                    self.wfile.write(f"data: {data}\n\n".encode())
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")  # keeps proxies / tablets awake
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            with STATE.lock:
                if q in STATE.clients:
                    STATE.clients.remove(q)


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if isinstance(sys.exc_info()[1], ConnectionError):
            return  # a browser closed the page / tablet went to sleep: nothing to report
        super().handle_error(request, client_address)


def lan_ips():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))  # no packet is sent; only picks the LAN interface
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def main():
    ap = argparse.ArgumentParser(description="Live map of the indoor localization mobile node")
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--port", help="serial port of the mobile node (COM24, /dev/ttyACM0, ...)")
    src.add_argument("--replay", metavar="LOG", help="play back a saved serial log")
    src.add_argument("--demo", action="store_true", help="made-up data, no board needed")
    ap.add_argument("--ble", action="store_true",
                    help="also receive the drone's BLE telemetry with this computer's Bluetooth "
                         "(pip install bleak); alone: no serial port is opened")
    ap.add_argument("--ble-adapter", help="Bluetooth adapter for --ble (default: hci0)")
    ap.add_argument("--x-bearing", type=float, metavar="DEG",
                    help="compass bearing of the beacon x axis (B1 -> B2), overrides the "
                         "firmware's CONFIG_IL_FRAME_X_BEARING_DEG")
    ap.add_argument("--map-file", default=DEFAULT_MAP_FILE,
                    help=f"where the obstacle map is saved (default {DEFAULT_MAP_FILE}); "
                         "'' = do not save")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed (0 = no delays)")
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--tcp", type=int, metavar="PORT",
                    help="also send the text lines of pi_receiver.py (--rng --raw) on this TCP "
                         "port, e.g. 5000, for a serial terminal app on the tablet")
    ap.add_argument("--log", metavar="FOLDER",
                    help="save every line from the board to FOLDER/run_<date>_<time>.log "
                         "(play it back later with --replay)")
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)  # show the URLs at once, also when piped
    if args.log and args.replay:
        ap.error("--log saves live data; it makes no sense with --replay")

    global TCP, RUN_LOG
    if args.tcp:
        TCP = TcpText(args.tcp)
    if args.log:
        RUN_LOG = RunLog(args.log)
        print(f"Logging to {RUN_LOG.path}")

    if args.x_bearing is not None:
        STATE.frame_bearing_override = args.x_bearing
    if args.map_file and not args.demo and not args.replay:
        MAP_FILE[0] = args.map_file
        load_map(args.map_file)

    if args.demo:
        DEMO_MODE[0] = "car"
        STATE.desired_mode = "car"
        target, targs = run_demo, ()
    elif args.replay:
        target, targs = run_replay, (args.replay, args.speed)
    elif args.ble and not args.port:
        target = None  # drone only: no serial port
        STATE.source = "BLE"
        STATE.desired_mode = "drone"
    else:
        target, targs = run_serial, (args.port or find_port(),)
    if target:
        threading.Thread(target=target, args=targs, daemon=True).start()
    if args.ble:
        threading.Thread(target=run_ble, args=(args.ble_adapter,), daemon=True).start()
        if target:
            STATE.source += " + BLE"
    threading.Thread(target=grid_loop, daemon=True).start()

    server = Server(("0.0.0.0", args.http_port), Handler)
    print(f"Map: http://localhost:{args.http_port}")
    for ip in lan_ips():
        print(f"     http://{ip}:{args.http_port}   (from a tablet / phone in the same Wi-Fi)")
    if args.tcp:
        print(f"Text lines (like pi_receiver.py) on TCP port {args.tcp}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
