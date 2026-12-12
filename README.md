# Indoor Localization with Bluetooth Channel Sounding

Indoor positioning of a toy car and a drone with **Bluetooth 6.0 Channel Sounding** on
Seeed Studio **XIAO nRF54L15** boards (Zephyr, nRF Connect SDK v3.4.2). The position goes to an
**ArduPilot** flight controller over **MAVLink** and to a **live map** on a tablet, together with
a map of the obstacles around the vehicle.

Team project of the POK-2026 course at the Ukrainian Catholic University (UCU).

## Team

| | |
|---|---|
| **Students** | Sophia Gosedlo · Yuliia Yakymiv · Kateryna Rudenko · Artem Yakymashchenko |
| **Mentors** | Taras Glek · Petro Hentosh |

## The task

Zephyr-based C++ firmware for indoor 3D localization of a vehicle with Bluetooth 6.0 Channel
Sounding, with the position sent to a flight controller over UART.

| # | Requirement | Result |
|---|---|---|
| 1 | Channel Sounding between nRF54L15 modules | ✅ Stable CS with 3–4 beacons, automatic recovery after lost links |
| 2 | Distances to several fixed anchors | ✅ ±0.10–0.26 m at 1–3 m (car test), median filter, calibration |
| 3 | 3D position by multilateration | ✅ 2D on the car; 3D on the drone with a 4th beacon and a laser height |
| 4 | Position to ArduPilot / PX4 over MAVLink on UART | ✅ ArduPilot, checked in Mission Planner |
| 5 | Validation on a ground vehicle | ✅ Car with the live map (test of 19.11.2026) |
| 6 | Indoor localization and navigation on a drone | ✅ Indoor flight in a ~10 m zone, position and obstacles on the map |

## How it works

```
 Beacons IL_B1 IL_B2 IL_B3 (+ IL_B4 higher, for 3D)
            ▲  Channel Sounding, one beacon at a time
            ▼
 Sensor head: XIAO nRF54L15 + VL53L7CX ToF (forward)
     │                                   │
  [CAR]                               [DRONE]
  USB → Raspberry Pi 5                D6/D7 ↔ StellarH7V2 (ArduPilot)
                                        ├─ SEN0648 laser down, MTF-02 optical flow
                                        └─ compass, RC receiver
                                      BLE → Raspberry Pi 5 (on the ground)
            Raspberry Pi 5 ──Wi-Fi──► tablet: http://<Pi>:8000  (car / drone / both)
```

1. **Beacons.** 3–4 XIAO nRF54L15 boards in 3D-printed cases. At boot they measure the
   distances between each other, so the coordinate plane builds itself: no coordinates are
   entered by hand.
2. **Channel Sounding.** The mobile board (the "sensor head") ranges to the beacons one after
   another (CS always works as a pair). The phase of the signal on tens of channels gives the
   distance to every beacon.
3. **Multilateration.** A median filter and a position tracker drop the spikes and smooth the
   distances. The tracker computes 2D (car) or 3D (drone) position. On the drone a
   downward laser gives the height.
4. **Output.**
   - Text lines (`$POS`, `$RNG`, `$BCN`, `$TOF`, ...) on USB to a Raspberry Pi on the car.
   - BLE advertisements to a Raspberry Pi on the ground from the drone (no cable).
   - MAVLink (`HEARTBEAT`, `VISION_POSITION_ESTIMATE`, EKF origin) on UART to ArduPilot. The position is turned to
     North/East/Down by the compass bearing of the beacon x axis.

### Beyond the task

- **Live map on a tablet.** The Raspberry Pi serves a web page over Wi-Fi with the position,
  trail and distances to the beacons. It has car, drone and "both" views. Every run can be
  logged and replayed without hardware, and a demo mode simulates a room with both vehicles.
- **Obstacles ahead.** A forward VL53L7CX 8×8 ToF sensor (60° field of view, up to 3.5 m)
  becomes a level 8-sector scan, corrected for the drone's roll and pitch. The Pi keeps a 10 cm
  obstacle grid per vehicle in beacon coordinates. Obstacles are marked **static** (seen
  for 3+ s) or **moving**, and static ones are saved across restarts.
- **Height and obstacles below the drone.** The SEN0648 laser (±3 cm) sets the drone's height.
  When it reads less than the Bluetooth height, an obstacle of that height is put on the map.
- **Fast ranging profile** (`fast.conf`): 3–4 positions per second instead of ~0.7.
- **3D-printed cases** for the beacons (18650 battery drawer, ON-OFF button, antenna mast)
  and an antenna mast for the drone.
- **IMU-assisted navigation** (`CONFIG_IL_IMU_FROM_FC`, on in `drone.conf`). A Kalman filter
  fills the gaps between Bluetooth fixes with the flight controller's IMU (`SCALED_IMU` +
  `ATTITUDE`) and puts IMU-predicted positions on the map 5 times a second. Only the real
  Bluetooth fixes go to ArduPilot.

## Results

- **Distance accuracy** (mobile node to beacon, antennas vertical, nobody close by):
  **±0.10–0.26 m at 1–3 m**.
- Spots with strong reflections gave up to +0.9 m. People or a laptop next to a board moved
  the distance by ~0.5 m, and turning the car by 90° by ~0.25 m. This is why the beacons go at
  the edges of the room, antennas vertical, and the tracker rejects jumps.
- **Beacon layout** (beacon to beacon): on a good placement the sides came out 0.22–0.35 m
  short. On a bad placement one side was up to 1.2 m short.
- **Update rate:** ~0.7 positions/s by default, 3–4 positions/s with `fast.conf`.
- **MAVLink:** frames decode with valid checksums and the position is accepted by ArduPilot
  (Mission Planner).
- **Drone:** indoor flight in a ~10 m zone between the beacons, with position and obstacles
  on the live map.

## Repository layout

| Folder | What it is |
|---|---|
| [`cs/cs_multi_initiator`](cs/cs_multi_initiator/README.md) | **Firmware.** Mobile node and, with `beacon.conf`, the beacons. Message formats, the coordinate plane, filtering, calibration, MAVLink, all options. |
| `trilateration/` | Position math: 2D / 3D trilateration, the position tracker, the laser height logic, IMU-assisted navigation (`imu_nav.cpp`). |
| `tof/` | Forward ToF scan: 8×8 VL53L7CX frame → level 8-sector scan. |
| `mavlink/` | Packs the position into MAVLink (`VISION_POSITION_ESTIMATE`, heartbeat). |
| `lib/mavlink` | MAVLink C library (git submodule, header-only). |
| `lib/vl53l7cx_uld` | ST's VL53L7CX ULD driver 2.0.0 (BSD-3) with our Zephyr platform layer. |
| [`tools/map/`](tools/map/README.md) | Live map server (Raspberry Pi or laptop): USB and BLE input, obstacle map, log / replay / demo, systemd unit. |
| `tools/mavlink_check.py` | Checks the MAVLink output of pin D6: finds frames, verifies checksums, decodes them. |
| [`docs/`](docs/hardware.md) | Hardware, wiring, mounting, on-site measurements; [drone bring-up](docs/drone_setup.md). |
| `ardupilot/` | ArduCopter parameter files for the drone (StellarH7V2): `drone_stellarh7v2.param` (with optical flow), `drone_stellarh7v2_imu.param` (IMU + beacons, no optical flow). |
| [`enclosures/`](enclosures/README.md) | 3D-printable beacon case and drone antenna mast (STL). |

After cloning, fetch the submodule:

    git submodule update --init

## Build and flash

Requirements: nRF Connect SDK **v3.4.2** with its toolchain, board target
`xiao_nrf54l15/nrf54l15/cpuapp`, and **pyOCD** for flashing (`west flash` with the Seeed
OpenOCD runner can leave the image incomplete; see the header of `cs/cs_multi_initiator/flash.ps1`).
On Windows, build from a path without spaces or non-ASCII characters (e.g. `C:\dev\...`).

From an "nRF Connect SDK v3.4.2" terminal in `cs/cs_multi_initiator`:

    # beacons, one per board: car (3 beacons, id 1..3)
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_b1 --pristine -- "-DEXTRA_CONF_FILE=beacon.conf" -DCONFIG_IL_BEACON_ID=1
    # beacons for the drone (4 beacons, id 1..4): every beacon needs IL_NUM_BEACONS=4
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_b1 --pristine -- "-DEXTRA_CONF_FILE=beacon.conf" -DCONFIG_IL_BEACON_ID=1 -DCONFIG_IL_NUM_BEACONS=4

    # mobile node on the car (text over USB to the Pi, forward ToF)
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_car --pristine -- -DEXTRA_CONF_FILE=car.conf

    # mobile node on the drone (BLE telemetry, MAVLink to the flight controller, fast profile);
    # the bearing of the x axis is measured on site (docs/hardware.md)
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_drone --pristine -- "-DEXTRA_CONF_FILE=drone.conf;fast.conf" -DCONFIG_IL_NUM_BEACONS=4 -DCONFIG_IL_FRAME_X_BEARING_DEG=<deg>

    # IL_NUM_BEACONS must be the same on the mobile node and on all beacons

    # flash
    .\flash.ps1 -List
    .\flash.ps1 -Probe <ID> -Hex build_b1\cs_multi_initiator\zephyr\zephyr.hex   # beacon 1
    .\flash.ps1 -Probe <ID>                                                       # mobile node

If pyOCD says "Target not detected", retry with `-f 1000000`. A beacon sometimes needs a few
tries or a reset-button press during the attempt.

## Running a test

1. **Raspberry Pi** (once): copy `tools/` and install the `il-map` service, see
   [`tools/map/README.md`](tools/map/README.md). On the car, plug the mobile XIAO into the Pi by
   USB. For the drone, start the server with `--ble`.
2. **Beacons:** a triangle with sides of **2–3 m** (car) or at the edges of the room (drone),
   close to equilateral, B1 → B2 → B3 **counter-clockwise** seen from above (otherwise the map
   is mirrored). B1–B3 on the **same height**, B4 higher. Antennas **vertical**, 0.5–1 m away from
   walls, metal and laptops, nothing between any two beacons.
3. Power the beacons on in the order **(B4,) B3, B2, B1**, then (re)start the mobile node. The
   beacons measure each other for 1–4 minutes (LED blinks fast), then the mobile node connects
   to all of them and starts ranging.
4. Open `http://<Pi IP>:8000` on the tablet (same Wi-Fi).
5. Keep the mobile node's antenna **vertical and above** everything else on the vehicle. An
   RSSI around -95 in the log and many timeouts mean the antenna is shielded.

## Tests on a PC (no hardware)

    cd trilateration && g++ -std=c++17 -O2 -I. test_tracker.cpp tracker.cpp trilateration.cpp height_fusion.cpp -o test_tracker && ./test_tracker
    cd trilateration && g++ -std=c++17 -O2 -I. test_imu_nav.cpp imu_nav.cpp -o test_imu_nav && ./test_imu_nav
    cd tof && g++ -std=c++17 -O2 -I. test_tof_scan.cpp tof_scan.cpp -o test_tof_scan && ./test_tof_scan
    g++ -std=c++17 -Itrilateration -Imavlink -Ilib/mavlink -Wno-address-of-packed-member mavlink/test_mavlink_packer.cpp mavlink/mavlink_packer.cpp -o test_mavlink && ./test_mavlink
    cd tools/map && python3 test_obstacle_map.py
    cd tools/map && python3 map_server.py --demo     # the whole map with a simulated car + drone

## Challenges and solutions

| Problem | Solution |
|---|---|
| Measurements failed with several beacons connected | Ranging one beacon at a time; a different connection interval for every beacon (40/45/50/55 ms) |
| The mobile node got stuck on one beacon after lost links (`CS enable failed`) | CS is disabled and re-enabled automatically, with retries |
| Reflections and people nearby change the distance | Median filter, a tracker that rejects jumps, beacons at the edges of the room |
| One position every ~1.5 s is too slow for the flight controller | Fast profile: 3–4 positions per second |

## Known limitations

- Two beacons that cannot measure each other keep re-measuring for up to 4 minutes, then
  reboot and retry. Move them or clear the line of sight.
- The beacons stand at about the same height, so the Bluetooth height is the weakest
  coordinate. On the drone it comes from the laser.
- A vertical antenna is weak straight up, so the drone should not fly right above a beacon.
- Calibration is specific to these boards and antennas. To redo it, see
  [`cs/cs_multi_initiator/README.md`](cs/cs_multi_initiator/README.md#status).
- Once (16.11) the SoftDevice Controller asserted (`135, 301`) while switching beacons. The
  board rebooted, and the cause is unknown.
