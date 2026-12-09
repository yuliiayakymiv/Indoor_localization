# Indoor_localization

Indoor positioning of a small drone / toy car with **Bluetooth Channel Sounding** (CS) on
Seeed Studio **XIAO nRF54L15** boards (nRF Connect SDK v3.4.2, Zephyr).

Fixed beacons (3, or 4 for 3D) and one mobile board, the "sensor head", that is moved between
a toy car and a drone. The beacons measure the distances between each other at boot, so the
coordinate plane builds itself (no beacon coordinates are entered by hand). The mobile board
measures its distance to every beacon, filters the distances, computes its position
(2D on the car, 3D with a laser height on the drone) and sends it out:

- as text (`$RNG`, `$POS`, `$BCN`, ...) on USB, read by a Raspberry Pi that shows a live map on a
  tablet over Wi-Fi (car);
- in BLE advertisements, received by the Raspberry Pi's own Bluetooth (drone: no cable);
- as MAVLink (`HEARTBEAT`, `VISION_POSITION_ESTIMATE`, the EKF origin) on UART pins D6/D7 to an
  ArduPilot flight controller, which sends back its attitude and the downward laser.

The sensor head also carries a forward **VL53L7CX** 8x8 ToF sensor. Its frames become a level
8-sector scan, and the map server builds an **obstacle map per vehicle**, with every obstacle
marked **static** or **moving**, saved across restarts. Under the drone a **SEN0648 laser**
finds the obstacles it flies over (and their height).

```
 Beacons IL_B1 IL_B2 IL_B3 (+ IL_B4 higher)
            ▲  Channel Sounding
            ▼
 Sensor head: XIAO nRF54L15 + VL53L7CX (forward)
     │                                   │
  [CAR]                               [DRONE]
  USB → Raspberry Pi 5                D6/D7 ↔ StellarH7V2 (ArduPilot)
                                        ├─ SEN0648 laser down, MTF-02 optical flow
                                        └─ compass, RC receiver
                                      BLE → Raspberry Pi 5 (on the ground)
            Raspberry Pi 5 ──Wi-Fi──► tablet: http://<Pi>:8000  (car / drone / both)
```

Wiring and parts: [`docs/hardware.md`](docs/hardware.md). Drone bring-up:
[`docs/drone_setup.md`](docs/drone_setup.md).

## Repository layout

| Folder | What it is |
|---|---|
| [`cs/cs_multi_initiator`](cs/cs_multi_initiator/README.md) | **Main firmware.** Mobile node and, with `beacon.conf`, the beacons. Message formats, the coordinate plane, filtering, MAVLink, all options. |
| [`cs/cs_initiator`](cs/cs_initiator/README.md) | Single-beacon CS initiator (Nordic `ras_initiator` + our calibration). Where the calibration constants come from. |
| [`cs/cs_reflector`](cs/cs_reflector/README.md) | Older beacon firmware (does not measure the other beacons). |
| `trilateration/` | Position math: 2D / 3D trilateration, the position tracker, the laser height logic (`height_fusion.cpp`); `test_tracker.cpp` runs on a PC. |
| `tof/` | Forward ToF scan: 8x8 VL53L7CX frame → level 8-sector scan (attitude, floor / ceiling rejection); `test_tof_scan.cpp` runs on a PC. |
| `lib/vl53l7cx_uld` | ST's VL53L7CX ULD driver 2.0.0 (BSD-3) with our Zephyr platform layer. |
| [`docs/`](docs/hardware.md) | Hardware, wiring, mounting, on-site measurements; drone bring-up. |
| `ardupilot/` | ArduCopter parameter file for the drone (StellarH7V2). |
| `mavlink/` | Packs the position into MAVLink (`VISION_POSITION_ESTIMATE`, heartbeat); `test_mavlink_packer.cpp` runs on a PC. |
| `lib/mavlink` | MAVLink C library (git submodule, header-only). |
| `uart/`, `uart_test/` | UART sender and its hardware test app. |
| `CMakeLists.txt` (root) | Zephyr app that builds trilateration + MAVLink + UART together. |
| `nRF54L15_files/` | Early test app (trilateration on the board). |
| [`tools/map/`](tools/map/README.md) | **Live map** server (laptop or Raspberry Pi, opens on a tablet): car on USB, drone over BLE, obstacle map (static / moving), systemd unit for the Pi, Pi setup; `test_obstacle_map.py` runs on a PC. |
| `tools/mavlink_check.py` | Checks the MAVLink output of pin D6 (on the Pi's UART or a USB-UART adapter): finds the frames, verifies checksums, decodes them. |
| `tools/laptop_receiver.py` | Old serial reader from the RSSI stage. |

After cloning, fetch the submodule:

    git submodule update --init

## Build and flash

Requirements: nRF Connect SDK **v3.4.2** with its toolchain, board target
`xiao_nrf54l15/nrf54l15/cpuapp`, and **pyOCD** for flashing (`west flash` with the Seeed
OpenOCD runner can leave the image incomplete; see the header of `cs/cs_multi_initiator/flash.ps1`).
On Windows build from a path without spaces or non-ASCII characters (e.g. `C:\dev\...`).

From an "nRF Connect SDK v3.4.2" terminal in `cs/cs_multi_initiator`:

    # beacons, one per board (id 1, 2, 3)
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_b1 --pristine -- "-DEXTRA_CONF_FILE=beacon.conf" -DCONFIG_IL_BEACON_ID=1

    # mobile node on the car (text over USB to the Pi, forward ToF)
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_car --pristine -- -DEXTRA_CONF_FILE=car.conf

    # mobile node on the drone (DRONE mode, BLE telemetry, MAVLink to the flight controller);
    # the bearing of the x axis is measured on site (docs/hardware.md)
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_drone --pristine -- -DEXTRA_CONF_FILE=drone.conf -DCONFIG_IL_FRAME_X_BEARING_DEG=<deg>

    # faster position (3-4 per second instead of ~0.7): add fast.conf, e.g.
    #   -DEXTRA_CONF_FILE="drone.conf;fast.conf"   (cs_multi_initiator/README.md, "Fast ranging profile")

    # (with 4 beacons add -DCONFIG_IL_NUM_BEACONS=4 to every build, beacons included)

    # flash
    .\flash.ps1 -List
    .\flash.ps1 -Probe <ID> -Hex build_b1\cs_multi_initiator\zephyr\zephyr.hex   # beacon 1
    .\flash.ps1 -Probe <ID>                                                       # mobile node

If pyOCD says "Target not detected", retry with `-f 1000000`; a beacon that only answers
(B3) sometimes needs a few tries or a reset-button press during the attempt.

## Running a test

1. **Raspberry Pi** (once): copy `tools/` and install the `il-map` service, see
   [`tools/map/README.md`](tools/map/README.md). Plug the mobile XIAO into the Pi by USB.
2. **Beacons:** a triangle with sides of **2–3 m**, close to equilateral, B1 → B2 → B3
   **counter-clockwise** seen from above (otherwise the map is mirrored). All on the **same
   height** (e.g. on boxes), antennas **vertical**, facing the middle of the triangle,
   0.5–1 m away from walls, metal and laptops, nothing between any two beacons.
3. Power the beacons on in the order **B3, B2, B1**, then (re)start the mobile node
   (re-plug its USB). The beacons measure each other for 1–4 minutes (LED blinks fast),
   then the mobile node connects to all three and starts ranging.
4. Open `http://<Pi IP>:8000` on the tablet (same Wi-Fi). The old text view is still on
   TCP port 5000.
5. On the car / drone: the mobile node's antenna **vertical and above** the Pi, the power
   bank and the frame. A shielded antenna shows as RSSI around -95 in the log and many
   timeouts.

## Tests on a PC (no hardware)

    cd trilateration && g++ -std=c++17 -O2 -I. test_tracker.cpp tracker.cpp trilateration.cpp height_fusion.cpp -o test_tracker && ./test_tracker
    cd tof && g++ -std=c++17 -O2 -I. test_tof_scan.cpp tof_scan.cpp -o test_tof_scan && ./test_tof_scan
    g++ -std=c++17 -Itrilateration -Imavlink -Ilib/mavlink -Wno-address-of-packed-member mavlink/test_mavlink_packer.cpp mavlink/mavlink_packer.cpp -o test_mavlink && ./test_mavlink
    cd tools/map && python3 test_obstacle_map.py
    cd tools/map && python3 map_server.py --demo     # the whole map with simulated car + drone

## Added 7 December 2026 (built and tested on a PC, not yet on the hardware)

- **Forward obstacles:** VL53L7CX driver (ST ULD on Zephyr), level 8-sector scan with the
  drone's roll / pitch, `$TOF` line; per-vehicle obstacle grid on the Pi with static / new /
  moving cells, the sensor's live view, saved to `~/.il_map/obstacles.json`.
- **Drone without a cable:** BLE telemetry (`CONFIG_IL_BLE_TELEMETRY`, `drone.conf`), received
  by the Pi's Bluetooth (`map_server.py --ble`); car (USB) and drone (BLE) at the same time.
- **Map:** car / drone / both, separate trails and obstacles, heading arrows.
- **MAVLink:** the position is turned to North/East/Down with the compass bearing of the beacon
  x axis (`CONFIG_IL_FRAME_X_BEARING_DEG`), which ArduPilot's EKF needs with a compass;
  the EKF origin is sent (`SET_GPS_GLOBAL_ORIGIN`); ATTITUDE (with yaw) and DISTANCE_SENSOR
  are requested if their streams are not set and taken only from the autopilot (not from
  the MTF-02 forwarded by it).
- **Drone setup:** wiring, ArduPilot parameter file, bring-up steps (optical flow for holding
  position, beacons against drift).

- **Fast ranging profile** (`fast.conf`, 9 December): 1 estimate per beacon, 30 ms links in
  7 ms slots, a procedure every 3 events, every 2nd CS channel; aim 3-4 positions per second.
  `$RAT` line and the map show the real rate and the share of aborted measurements.

To check on the hardware first: the ToF zone orientation (`CONFIG_IL_TOF_FLIP_H/V`, see
docs/hardware.md), BLE telemetry next to ranging (radio time), MAVLink with the flight
controller in Mission Planner.

## Status (19 November 2026)

Done and tested on hardware (tasks 1, 2, 3 in 2D, 5):

- Ranging to 3 beacons, self-built coordinate plane, distance filter, 2D position, live map
  on a tablet from a Raspberry Pi on the car, without a laptop.
- **Distance accuracy** (mobile node to beacon, antennas vertical, nobody close by):
  ±0.10–0.26 m at 1–3 m. Single spots with strong reflections gave up to +0.9 m; turning
  the car by 90° changed the distance by ~0.25 m; people or a laptop next to a board moved
  it by ~0.5 m.
- **Beacon layout** (beacon to beacon): with the beacons on equal boxes and a free line of
  sight the sides came out 0.22–0.35 m short (2.20 / 2.16 / 2.11 m for 2.50 / 2.38 / 2.46 m);
  on a bad placement one side was 1.2 m short.

MAVLink (task 4): HEARTBEAT and VISION_POSITION_ESTIMATE leave pin D6 and decode with a
valid checksum on the Pi's UART (`tools/mavlink_check.py`). Not tested with a flight
controller yet.

Known problems:

- After lost links the mobile node can get stuck with one beacon: `CS enable failed
  (err -13)`, `opcode 0x2094 status 0x0c` and many `Failed to allocate new reassembly
  buffer`. Re-plugging the mobile node clears it; the firmware should disable CS and retry
  instead.
- If two beacons cannot measure each other, the higher one keeps re-measuring (and is not
  visible) until it gives up after 4 minutes and reboots to retry; move the beacons or
  clear the line of sight.
- MAVLink over jumper wires to the Pi: part of the frames had bad checksums (likely a loose
  GND); re-seat the wires, expect `HEARTBEAT: 5 (1.0/s); bad CRC 0` per 5 s.
- One position per round (~4.5–5 s, 0.2 Hz) is slow for a flight controller's EKF.

Next (3D and drone): a 4th beacon at another height and `calculate_3d_position`; MAVLink
y axis / component id fixes and a test in Mission Planner; a higher update rate; the drone
demo (beacons at the room's edges: a vertical antenna is weak straight up).
