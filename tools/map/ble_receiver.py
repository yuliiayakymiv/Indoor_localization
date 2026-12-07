"""
Receives the BLE telemetry of the mobile node (firmware CONFIG_IL_BLE_TELEMETRY, the drone)
with the Raspberry Pi's own Bluetooth and turns it into the same text lines the node prints
on USB ($POS, $MOD, $CFG, $HGT, $OBS, $TOF), so the map server handles both the same way.

Frame format (src/il_telem.h): manufacturer data, company id 0xFFFF, then
    'I' 'L' <type> <seq> <payload, little endian>
    1 POS: t_ms u32, x i16, y i16, z i16 (mm), status u8, mode u8, surface u8, laser_h u16 (mm),
           bearing of the x axis u16 (deg)
    2 OBS: t_ms u32, x i16, y i16, h u16 (mm)
    3 TOF: x i16, y i16 (mm), yaw i16 (centideg, -32768 = unknown), 8 x (obstacle, free) u8 (2 cm)

The beacons also advertise with company id 0xFFFF (their layout entries); those do not start
with 'IL' and are ignored.

Needs: pip install bleak   (BlueZ on the Raspberry Pi; the Pi 5's built-in Bluetooth works)
"""

import asyncio
import struct
import time

COMPANY_ID = 0xFFFF
MAGIC = b"IL"


def nmea(body):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


def decode(data):
    """Manufacturer data (without the company id) -> list of text lines; [] if not ours."""
    if len(data) < 4 or data[:2] != MAGIC:
        return []
    ftype, seq, p = data[2], data[3], data[4:]
    try:
        if ftype == 1:
            t, x, y, z, status, mode, surface, laser_h, bearing = struct.unpack_from(
                "<IhhhBBBHH", p)
            mode_txt = "DRONE" if mode == 1 else "CAR"
            lines = [nmea(f"MOD,{mode_txt},"), nmea(f"CFG,{bearing},1,1"),
                     nmea(f"POS,{seq},{t},{x},{y},{z},{status}")]
            if mode == 1 and laser_h > 0:
                lines.append(nmea(f"HGT,{t},{laser_h},{z - laser_h},{surface},{z}"))
            return lines
        if ftype == 2:
            t, x, y, h = struct.unpack_from("<IhhH", p)
            return [nmea(f"OBS,{seq},{t},{x},{y},{h}")]
        if ftype == 3:
            x, y, yaw = struct.unpack_from("<hhh", p)
            sec = p[6:22]
            if len(sec) < 16:
                return []
            yaw_txt = "-" if yaw == -32768 else str(yaw)
            t = int(time.monotonic() * 1000) & 0xFFFFFFFF
            body = f"TOF,{seq},{t},{x},{y},,{yaw_txt},1"
            for k in range(8):
                body += f",{sec[2 * k] * 20},{sec[2 * k + 1] * 20}"
            return [nmea(body)]
    except struct.error:
        return []
    return []


class Dedup:
    """The same frame comes in several advertising events: pass it on once."""

    def __init__(self, hold_s=2.0):
        self.hold_s = hold_s
        self.seen = {}

    def new(self, data):
        now = time.monotonic()
        key = bytes(data[:4])  # magic, type, seq
        last = self.seen.get(key)
        self.seen[key] = (now, bytes(data))
        if len(self.seen) > 256:
            self.seen = {k: v for k, v in self.seen.items() if now - v[0] < self.hold_s}
        return last is None or now - last[0] > self.hold_s or last[1] != bytes(data)


async def _scan(on_line, adapter=None, on_status=None):
    from bleak import BleakScanner

    dedup = Dedup()
    stats = {"frames": 0, "last": None}

    def cb(device, adv):
        data = adv.manufacturer_data.get(COMPANY_ID)
        if not data or data[:2] != MAGIC or not dedup.new(data):
            return
        stats["frames"] += 1
        stats["last"] = time.time()
        for line in decode(data):
            on_line(line)

    kwargs = {"detection_callback": cb}
    if adapter:
        kwargs["adapter"] = adapter
    try:  # BlueZ: report every advertisement, not only changes (newer bleak versions)
        from bleak.backends.bluezdbus.scanner import BlueZScannerArgs
        kwargs["bluez"] = BlueZScannerArgs(filters={"DuplicateData": True})
    except Exception:
        pass
    async with BleakScanner(**kwargs):
        if on_status:
            on_status("BLE: scanning for the drone's telemetry")
        while True:
            await asyncio.sleep(5)
            if on_status:
                age = time.time() - stats["last"] if stats["last"] else None
                on_status(f"BLE: {stats['frames']} frames" +
                          (f", last {age:.0f} s ago" if age is not None else ", none yet"))


def run(on_line, adapter=None, on_status=None):
    """Blocking: scan forever (restarts after errors, e.g. Bluetooth switched off)."""
    while True:
        try:
            asyncio.run(_scan(on_line, adapter, on_status))
        except Exception as e:  # noqa: BLE001 - keep the map server running
            if on_status:
                on_status(f"BLE error: {e}. Retrying in 5 s")
            time.sleep(5)


if __name__ == "__main__":
    # Stand-alone check on the Pi: prints the decoded lines
    run(print, on_status=print)
