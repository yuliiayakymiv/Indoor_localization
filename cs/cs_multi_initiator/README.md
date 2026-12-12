# cs_multi_initiator (Seeed XIAO nRF54L15, NCS 3.4.2)

Mobile node (the "sensor head" on the car or the drone) of the indoor localization system.
Connects to several Channel Sounding beacons at once and measures the distance to them
**one at a time** (round-robin), then prints one measurement line per beacon and the computed X/Y on the UART.

Based on Nordic's `ras_initiator` sample (NCS 3.4.2) with our calibration (see "Status").
The **beacon** firmware is built from the same sources (`CONFIG_IL_BEACON_ID` = 1..4, see
Build); its reflector part is based on Nordic's `ras_reflector` sample.

## How it works
1. Scans for beacons advertising the name `IL_B1`, `IL_B2`, ... `IL_B<N>` and keeps one
   connection to each (N = `CONFIG_IL_NUM_BEACONS`, default 3). Waits up to ~15 s at
   startup, then starts ranging with whatever is connected and keeps trying to
   (re)connect missing beacons between rounds.
2. For each beacon in turn: enable CS → collect `CONFIG_IL_SAMPLES_PER_TURN` estimates
   (default 3) or stop after `CONFIG_IL_TURN_TIMEOUT_MS` (default 1500 ms) → disable CS.
   Only one CS session runs at a time (Nordic's recommendation: concurrent CS on several
   links is not reliably scheduled).
3. Distance = calibrated median of the last 5 estimates of that beacon
   (calibration constants at the top of `src/main.c`).
4. The LED is on as soon as the board runs and blinks (1 Hz) when all beacons are connected
   and set up (see "Status LED" below).

5. After every turn (not once per round) the distance goes into the position tracker
   (`../../trilateration/tracker.cpp`, through `src/trilat_bridge.cpp`). Per beacon it drops
   a single spike (more than 0.35 m off while standing still, e.g. a reflection), takes two
   jumps in a row as real movement, and keeps the last distance for a while when a turn
   times out, so one missed turn does not lose the position. The `$RNG` lines stay
   unfiltered.
6. Position with Sofia's trilateration (`Trilateration::calculate_2d_position` /
   `calculate_3d_position`), two modes (`CONFIG_IL_DEFAULT_MODE_DRONE`, switched at run time
   with `$MODE,CAR` / `$MODE,DRONE`):
   - **CAR:** 2D with IL_B1..IL_B3 (IL_B4 is not ranged). The 3D CS distance is first reduced
     to the floor plane with the beacon / antenna heights.
   - **DRONE:** 3D with every beacon; z is refined with the downward laser (from the flight
     controller over MAVLink, or `$LSR` lines), obstacles under the drone are sent as `$OBS`.
7. MAVLink (`CONFIG_IL_MAVLINK`, on by default for the mobile node): MAVLink v2 on pins
   D6 (TX) / D7 (RX), 115200 baud, made by `../../mavlink/mavlink_packer.cpp`
   (`src/mavlink_bridge.cpp`): HEARTBEAT once a second, VISION_POSITION_ESTIMATE (turned to
   North/East/Down, with covariance) after every position, the EKF origin. The text output
   stays on USB. Needs the submodule: `git submodule update --init lib/mavlink`. Details in
   "MAVLink with the flight controller" below.

## Beacon layout and coordinate plane
The coordinate plane is built from the distances **between** the beacons:

- `IL_B1` = (0, 0), the origin;
- `IL_B2` = (D12, 0), so the x axis goes from `IL_B1` through `IL_B2`;
- `IL_B3` = (x3, y3) with y3 > 0.

Seen from above, `IL_B1` → `IL_B2` → `IL_B3` must go counter-clockwise, otherwise y is mirrored.

**Automatic (default, `CONFIG_IL_AUTO_LAYOUT=y`).** At boot every beacon measures the distance
to each beacon with a higher id (B1 → B2, B3; B2 → B3), one at a time, LED blinking. The
distances to one peer are pooled over several separate connections (one per ranging turn,
up to 40); it stops when it has 20 with a spread (interquartile range) of at most 0.3 m, and
the result is the median. It then puts the results in its advertisement (manufacturer data,
company id 0xFFFF, entries `<peer id><distance mm, 2 bytes LE>`, see `src/il_beacon.h`) and
becomes a normal CS reflector. The mobile node only scans until it has all distances, logs
`Beacon distances: ...` and the beacon coordinates, and then connects. While it waits it logs
every 5 s which pairs are still missing and which beacons it hears. Start order: reset the
beacons, then the mobile node. After moving a beacon, reset all boards.

One bad link does not block the system forever:
- a peer that was connected 4 times without enough distances is given up;
- after 4 minutes the beacon advertises what it has measured (so the lower-id beacons can
  measure it), and if a distance is missing it reboots 90 s later to measure again;
- if the measurement hangs, a timer reboots the beacon;
- a reflector checks every 2 s that it advertises (a single failed restart after a
  disconnect used to leave a beacon invisible until it was power-cycled).

**Manual (`-DCONFIG_IL_AUTO_LAYOUT=n`, mobile node only).** The distances are
`BEACON_D12_MM`, `BEACON_D13_MM`, `BEACON_D23_MM` at the top of `src/main.c` (tape measure).

Heights: IL_B1..IL_B3 stand on one level (z = 0); IL_B4 is placed from its distances, its
height from the tape (`CONFIG_IL_BEACON4_Z_MM`) or from d14. The car antenna height above the
beacon level is `CONFIG_IL_CAR_ANTENNA_Z_MM` (`car.conf`).

## Position message
Once per round:

    $POS,<seq>,<t_ms>,<x_mm>,<y_mm>,<z_mm>,<status>*<XX>

`z_mm` is 0 in CAR mode (2D). `status`: `0` OK, `1` fewer than 3 fresh distances,
`2` beacons on one line, the beacon distances do not form a triangle, or the calculation
failed (then x, y are 0).

## Beacon layout message
Right after the layout is built and then every 5 rounds (~25 s), one line per beacon, so a
reader started later (the map, `../../tools/map`) still gets the beacon coordinates:

    $BCN,<beacon_id>,<x_mm>,<y_mm>,<z_mm>*<XX>

If the layout could not be built, `E: Beacon layout: <reason>` is repeated instead.

## Measurement message
One line per beacon per round, NMEA-style:

    $RNG,<seq>,<t_ms>,<beacon_id>,<dist_mm>,<status>*<XX>

| Field | Meaning |
|---|---|
| `seq` | message counter (gaps = lost lines) |
| `t_ms` | time since boot of the mobile node, ms |
| `beacon_id` | 1..N (from the beacon name `IL_B<id>`) |
| `dist_mm` | calibrated distance in mm, `-1` if not valid |
| `status` | `0` OK, `1` CS ran but no usable estimate, `2` timeout (no result this turn), `3` beacon not connected |
| `XX` | checksum: XOR of all characters between `$` and `*`, 2 hex digits |

Example: `$RNG,42,15320,2,1875,0*4D`

With `-DCONFIG_IL_RAW_OUTPUT=y` every OK `$RNG` line is followed by the uncalibrated
estimates, for calibration (`-1` = not available):

    $RAW,<seq of the $RNG line>,<beacon_id>,<ifft_mm>,<phase_slope_mm>,<rtt_mm>*<XX>

Normal Zephyr log lines (`I: ...`) are printed on the same UART; a parser should only take
lines that start with `$RNG` / `$POS`.

## Build
Beacons, in this folder, one build folder per board (change the id):

    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_b1 --pristine -- -DEXTRA_CONF_FILE=beacon.conf -DCONFIG_IL_BEACON_ID=1

Output: `build_b1\cs_multi_initiator\zephyr\zephyr.hex`.

A beacon build has no serial output (`CONFIG_SERIAL=n` in `beacon.conf`), so the beacons can
run on a battery without USB. Check a beacon by its LED (see "Status LED" below). To see its
log for debugging (on USB only, not on the battery), add `log_on.conf`:

    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d b1log --pristine -- "-DEXTRA_CONF_FILE=beacon.conf;log_on.conf" -DCONFIG_IL_BEACON_ID=1

### Status LED

The user LED is on as soon as the firmware runs, so a dark LED means no power (or no firmware).

| Board  | LED                              | Meaning                                         |
|--------|----------------------------------|-------------------------------------------------|
| both   | steady on                        | running; beacon: advertising, waiting           |
| beacon | fast blink (5 Hz)                | measuring the other beacons at boot             |
| beacon | short flash once a second        | something is connected (the mobile node, or a beacon measuring it) |
| mobile | blink (1 Hz)                     | all beacons connected and set up                |

The charge LED next to it is driven by the charger chip, not by the firmware: it is only lit
while the battery charges from USB.

### Sleep button

A button between **D0** and **GND** (pin set in `boards/xiao_nrf54l15_nrf54l15_cpuapp.overlay`).
Press and release: the LED goes off and the board sleeps (System OFF, a few uA). Press again:
the board wakes up and starts from the beginning, like after power-on (a beacon measures the
other beacons again). Works on every build (beacons and mobile node); without a button nothing
happens. Turn it off with `-DCONFIG_IL_SLEEP_BUTTON=n`.

Mobile node:

    west build -b xiao_nrf54l15/nrf54l15/cpuapp --pristine

Mobile node on a battery WITHOUT a flight controller (no USB): the text output goes to the
pins instead of the USB port, D6 = TX, D7 = RX, 115200 baud, 3.3 V logic (see
`uart_pins.overlay`). **Not for the drone with a flight controller:** there D6/D7 carry
MAVLink, so use `drone.conf` (below), which keeps the text on USB and sends the data to the
Raspberry Pi over BLE.

    west build -b xiao_nrf54l15/nrf54l15/cpuapp --pristine -- -DEXTRA_DTC_OVERLAY_FILE=uart_pins.overlay

Wiring: D6 (TX) -> RX of the Raspberry Pi / flight controller, D7 (RX) -> its TX, GND -> GND.
With this build nothing comes out of the USB port; flashing over USB still works.

Antenna: by default the boards use the **external** FPC antenna on the U.FL connector
(`CONFIG_IL_EXTERNAL_ANTENNA=y`, see `src/antenna.c`). Plug the antenna in before powering the
board. For the onboard ceramic antenna add `-DCONFIG_IL_EXTERNAL_ANTENNA=n`. Use the same
antenna on all boards and recalibrate after switching (the constants were fitted with onboard antennas).

To use 4 beacons later: add `-- -DCONFIG_IL_NUM_BEACONS=4` (or change the default in `Kconfig`).

Output: `build\cs_multi_initiator\zephyr\zephyr.hex`

Distance estimation uses a 2048-point FFT (`CONFIG_BT_CS_DE_2048_NFFT`): with 512 points the
distance came in steps of about 22.5 cm.

## Car and drone builds

    # car: text over USB to the Raspberry Pi on the car; car.conf has the antenna / ToF heights
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_car --pristine -- -DEXTRA_CONF_FILE=car.conf

    # drone: DRONE mode at start, BLE telemetry, ToF tilted up 8 deg; MAVLink on D6/D7
    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_drone --pristine -- -DEXTRA_CONF_FILE=drone.conf -DCONFIG_IL_FRAME_X_BEARING_DEG=<deg>

Both were built with NCS 3.4.2 / Zephyr SDK 1.0.1 (mobile ~440-460 KB flash, ~123 KB RAM).

## Fast ranging profile (fast.conf)

The beacons are ranged one after another (Channel Sounding always measures one pair), so the
position rate is set by the time per beacon. Default: 3 estimates per beacon, a CS procedure
every 5 events of a 40-55 ms connection, all 72 channels: ~1-1.5 s per beacon, a position
every ~1.5 s, 1-2 s late. `fast.conf` (add it to car.conf / drone.conf):

    west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_drone --pristine -- -DEXTRA_CONF_FILE="drone.conf;fast.conf" -DCONFIG_IL_NUM_BEACONS=4 -DCONFIG_IL_FRAME_X_BEARING_DEG=<deg>

| Setting | Default | fast.conf | Why |
|---|---|---|---|
| `IL_SAMPLES_PER_TURN` | 3 | 1 | the tracker smooths anyway |
| `IL_TURN_TIMEOUT_MS` | 1500 | 500 | a beacon that does not answer costs less |
| `IL_ACL_INTERVAL` / `_STEP` | 40 ms / +5 ms | 30 ms / +2.5 ms | procedures and ranging data come faster |
| `BT_CTLR_SDC_CENTRAL_ACL_EVENT_SPACING_DEFAULT` | 13 ms | 7 ms | 4 links x 7 ms fit into 30 ms; each link's 6 ms CS subevent fits into its own slot |
| `IL_CS_PROCEDURE_INTERVAL` | 5 events | 3 events | |
| `IL_CS_CHANNEL_STEP` | all 72 | every 2nd (36) | half the steps and data, same bandwidth = same resolution |
| `IL_FAST_RECONNECT_SPARSE` | n | y | a missing beacon is searched every 5th round, not every round |

Aim: ~0.25-0.3 s per beacon, 3-4 positions per second, ~0.3-0.5 s latency. **Not measured on
the hardware yet.** The node prints every 5 s

    $RAT,<positions/s x10>,<turns>,<ok>,<timeouts>,<CS procedures>,<aborted>,<ms per turn>*<XX>

(the map shows it under the layout). If `aborted` or `timeouts` grow a lot: first
`-DCONFIG_IL_CS_PROCEDURE_INTERVAL=4`, then `-DCONFIG_IL_CS_CHANNEL_STEP=1`.
With every 2nd channel the IFFT has a copy of the peak 75 m further; `cs_de` takes the
shortest strong path, so indoors it is never chosen. Check the calibration (IFFT offset /
slope) once with the fast profile against tape measurements. The beacons need no new firmware.

## Forward ToF sensor (CONFIG_IL_TOF, on by default for the mobile node)

Pololu VL53L7CX carrier: VIN = **3V3**, GND, SDA = D4, SCL = D5 (docs/hardware.md). A thread
(`src/il_tof.cpp`) loads the sensor's firmware (a few seconds), ranges 8x8 at
`CONFIG_IL_TOF_HZ` and turns every frame into a level 8-sector scan (`../../tof/tof_scan.cpp`:
the mounting tilt, the drone's roll / pitch from ATTITUDE, floor and ceiling returns are not
obstacles). Output, `CONFIG_IL_TOF_OUTPUT_HZ` times a second:

    $TOF,<seq>,<t_ms>,<x_mm>,<y_mm>,<z_mm>,<yaw_cdeg|->,<pos_ok>,<o0>,<f0>,...,<o7>,<f7>*<XX>

`o<k>` / `f<k>`: sector k (0 = leftmost, +26.25 deg ... 7 = rightmost, -26.25 deg, 7.5 deg
each): horizontal distance to the nearest obstacle / free up to, mm, 0 = none / unknown.
`yaw_cdeg`: compass yaw of the flight controller, `-` without one (car). In DRONE mode frames
are skipped while there is no ATTITUDE (without the tilt the floor would look like a wall).
Without a sensor the node logs a warning every minute and works as before.

Options: `CONFIG_IL_TOF_MOUNT_PITCH_DEG`, `CONFIG_IL_TOF_DZ_MM` (sensor height minus antenna
height), `CONFIG_IL_TOF_MIN_HEIGHT_MM` / `MAX_HEIGHT_MM` (floor / ceiling), `CONFIG_IL_TOF_FLIP_H`
/ `FLIP_V` (zone orientation, check once after mounting, docs/hardware.md).

## Configuration line

With the mode (`$MOD`) the node prints

    $CFG,<x_bearing_deg>,<tof 0/1>,<ble 0/1>*<XX>

`x_bearing_deg` = `CONFIG_IL_FRAME_X_BEARING_DEG`, the compass bearing of the x axis
(IL_B1 → IL_B2). The MAVLink position is turned to North/East/Down with it, and the map server
uses it to turn the drone's ToF scans.

## BLE telemetry (CONFIG_IL_BLE_TELEMETRY, drone.conf)

Non-connectable advertisements every 50-60 ms, one frame each (manufacturer data, company id
0xFFFF, `'I' 'L' <type> <seq>`): POS (with mode, laser height, surface), OBS, TOF. Format in
`src/il_telem.h`; the Raspberry Pi decodes them in `../../tools/map/ble_receiver.py` into the
same text lines.

## MAVLink with the flight controller

Besides `HEARTBEAT` and `VISION_POSITION_ESTIMATE` (turned to North/East/Down with
`CONFIG_IL_FRAME_X_BEARING_DEG`) the node:

- sends `SET_GPS_GLOBAL_ORIGIN` (`CONFIG_IL_ORIGIN_LAT_E7` / `LON_E7` / `ALT_MM`) every 10 s
  for 2 minutes after the flight controller appears (ArduPilot needs an EKF origin without GPS);
- asks for `ATTITUDE` and `DISTANCE_SENSOR` at 20 Hz (`MAV_CMD_SET_MESSAGE_INTERVAL`) while
  they do not come;
- takes these messages only from the autopilot (component 1), not from other MAVLink devices
  the flight controller forwards (the MTF-02 flow sensor has its own lidar).

**IMU between Bluetooth fixes** (`CONFIG_IL_IMU_FROM_FC`, on in `drone.conf`): the node also
asks for `SCALED_IMU` and `ATTITUDE` at 20 Hz and runs a Kalman filter per axis (position,
velocity, accelerometer bias; `../../trilateration/imu_nav.cpp`). Between fixes it prints
IMU-predicted `$POS` lines and BLE telemetry (`CONFIG_IL_IMU_POS_HZ`, default 5 Hz); these are
never sent back to ArduPilot. If the Bluetooth fixes stop for more than 5 s, it stops
integrating.

ArduPilot parameters: `../../ardupilot/drone_stellarh7v2.param` (with optical flow) or
`../../ardupilot/drone_stellarh7v2_imu.param` (IMU + beacons, no optical flow).

## Flash
Use pyOCD (`.\flash.ps1 -List`, then `.\flash.ps1 -Probe <ID>`), not `west flash`: the
OpenOCD runner of `west flash` can leave the end of the image unprogrammed (`MPU FAULT` right
after boot; re-flash with `-Erase` once). If flashing fails with "Examination failed", unplug
the board and any battery, wait 10 s, plug it straight into the PC and use `-Erase`. For a beacon pass its hex:
`.\flash.ps1 -Probe <ID> -Hex build_b1\cs_multi_initiator\zephyr\zephyr.hex`.

## Status
Compiles on NCS 3.4.2 for `xiao_nrf54l15/nrf54l15/cpuapp` (mobile node and beacons).
Tested on hardware (final results in the [top-level README](../../README.md#results)):
- car, 3 beacons (19.11.2026): automatic layout, ranging, filter, `$POS` and the live map
  work end to end with the mobile node on a car with a Raspberry Pi;
- drone, 4 beacons (December 2026): 3D position with the laser height, MAVLink to ArduPilot
  (checked in Mission Planner), BLE telemetry to the map, indoor flight in a ~10 m zone;
- mobile-to-beacon distances ±0.10–0.26 m at 1–3 m with vertical antennas and nobody close by
  (re-checked 19.11 at 1 / 1.5 / 2 / 2.5 / 3 m; the constants were left unchanged);
- beacon-to-beacon distances 0.22–0.35 m short on a good placement, up to 1.2 m on a bad one;
- after lost links one beacon could get stuck with `CS enable failed (err -13)` /
  `status 0x0c`; fixed: `ranging_turn()` now disables CS and retries;
- once `SoftDevice Controller ASSERT: 135, 301` (controller crash, the board reboots) after
  ~110 s, while switching CS from B1 to B2 (16.11); cause unknown.

For calibration: build the mobile node with `-DCONFIG_IL_RAW_OUTPUT=y -DCONFIG_IL_AUTO_LAYOUT=n`
(prints `$RAW` and does not wait for the beacon layout), put it at known distances from one
beacon, keep people and laptops away, and fit `IFFT_SLOPE` / `IFFT_OFFSET_M` to the raw IFFT.

Multi-link scheduling notes (all subevents aborted, subevent abort reason `0x3`):
- each beacon gets its own connection interval (40/45/50/55 ms for B1..B4), so the
  ACL events of the links drift against each other instead of always colliding with
  the CS subevents of the active beacon;
- CS subevent length 6 ms, `CONFIG_BT_CTLR_SDC_CENTRAL_ACL_EVENT_SPACING_DEFAULT=13000`.

If one beacon is never found again after the mobile node restarts, check its power
supply (a power bank may switch off at the low current of the board).
