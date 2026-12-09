# Drone bring-up, step by step

From a bare flight controller to an indoor flight with the beacon position on the map. Each
step has a check; do not go on before it passes. Wiring: [`hardware.md`](hardware.md).

How the drone navigates:

| What | Source | Rate | Role in the EKF |
|---|---|---|---|
| horizontal velocity | MTF-02 optical flow | 50 Hz | keeps the drone in place (`EK3_SRC1_VELXY=5`) |
| horizontal position | beacons (BLE CS) → XIAO → `VISION_POSITION_ESTIMATE` | ~0.7 Hz and 1–2 s late; fast.conf aims at 3–4 Hz, ~0.3–0.5 s | removes the slow flow drift (`EK3_SRC1_POSXY=6`) |
| height | barometer + SEN0648 surface tracking | 100 Hz | `EK3_SRC1_POSZ=1` |
| yaw | external compass | | `EK3_SRC1_YAW=1` |

The BLE position alone is too slow and too late to hold a drone in the air; the optical flow
does that, the beacons keep it from drifting away. Flown by hand (Stabilize / AltHold) the
position is only drawn on the map and the flow is not needed.

## 1. Sensors on the bench (CP2102 USB-UART adapter, 3.3 V)

**SEN0648.** Wire it to the CP2102 (red 5V, black GND, green TX → adapter RX, blue RX →
adapter TX; check the colours with a multimeter first). In DFRobot's NAssistant (default 921600
baud) set *Interface: UART*, *Mode: Active*, *Baudrate: 230400*, write, re-plug.
*Check:* NAssistant shows the distance to the ceiling / a wall, ±3 cm.

**MTF-02.** In MicoAssistant set the protocol to ArduPilot (MAVLink) — or bridge the protocol
jumper — and change **mav_id to 200** (ArduPilot 4.5+ does not accept it with id 1).
*Check:* MicoAssistant shows flow values when you move a textured sheet under it.

## 2. Flight controller

1. ArduCopter 4.5 / 4.6 for StellarH7V2 (firmware.ardupilot.org); check in its
   `features.txt` that optical flow, MAVLink rangefinder and visual odometry are in.
2. Wire everything (hardware.md), load [`ardupilot/drone_stellarh7v2.param`](../ardupilot/drone_stellarh7v2.param),
   write, reboot. Parameter names differ between 4.5 and 4.6 (`GPS_TYPE` / `GPS1_TYPE`,
   `RNGFND1_MIN_CM` / `RNGFND1_MIN`): Mission Planner reports the ones it did not find.
3. Usual setup: frame, accelerometer calibration, radio, flight modes (Stabilize, AltHold,
   Loiter), failsafes, motor test.
4. **Compass calibration in the room where you fly**, then `COMPASS_MOT` if you can.
   *Check:* carry the drone slowly around the flying area; the heading in Mission Planner must
   not jump near radiators, tables, cable ducts. Keep away from places where it does.

*Checks in Mission Planner → Status:* `rangefinder1` shows the height (SEN0648); `opt_qua` is
above ~100 over a textured floor; `opt_m_x/y` change when the drone is moved by hand.

## 3. Optical flow calibration

Follow ArduPilot's "Optical Flow Sensor Testing and Setup": hold the drone at ~1 m, roll and
pitch it by hand, compare flow and gyro in the log, set `FLOW_FXSCALER` / `FLOW_FYSCALER` and,
if the signs are reversed, `FLOW_ORIENT_YAW`.

The floor must have texture (carpet, tape crosses on a plain floor) and light (> 60 lux).

## 4. Sensor head on the drone

1. Measure the compass bearing of the beacon x axis (hardware.md, "On-site measurements").
2. Build and flash the drone firmware:

       west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build_drone --pristine -- -DEXTRA_CONF_FILE="drone.conf;fast.conf" -DCONFIG_IL_FRAME_X_BEARING_DEG=<bearing> -DCONFIG_IL_NUM_BEACONS=4

   (`fast.conf`: the fast ranging profile. Check the `$RAT` numbers on the map: positions per
   second and aborted measurements; see cs/cs_multi_initiator/README.md.)

3. Mount it, wire D6/D7 to TX1/RX1, power from the BEC.

*Checks* (Mission Planner → Ctrl+F → MAVLink Inspector):
- `VISION_POSITION_ESTIMATE` arrives (~1 per 1.5 s) from component 197;
- the Messages tab shows "EKF3 IMU0 origin set" (the XIAO sends the EKF origin,
  `CONFIG_IL_ORIGIN_*`, when it sees the flight controller);
- on the Raspberry Pi map (`--ble`, see tools/map/README.md) the drone moves when you carry it,
  the "Висота (лазер)" panel shows the SEN0648 height and "підлога";
- carrying the drone straight along the x axis (B1 → B2), Mission Planner's map shows it moving
  in the direction of that bearing (if it moves the wrong way, the bearing is wrong).

## 5. First flights

1. **Stabilize / AltHold, by hand**, 0.5–1.5 m. The map shows the drone's path, the obstacles
   under it (flying over a box) and in front of it.
2. **Loiter** only after the EKF reports a good position (Mission Planner: no "EKF variance",
   the drone icon steady). Switch to Loiter at ~1 m in the middle of the beacons, ready to
   switch back to AltHold. Expect it to hold within ~0.3–0.5 m; it slowly corrects towards the
   beacon position.
3. If the beacon position is lost (a beacon off, a reboot of the XIAO), `FS_EKF_ACTION=1` lands.

## Limits to know before the demo

- Beacon position: ±0.1–0.3 m standing, worse near metal, people and walls; one position
  every ~1.5 s (one beacon at a time). Loiter relies on the flow between the updates.
- Flow: needs light and floor texture, 0.08–~3 m height. Over a glossy one-colour floor
  Loiter drifts.
- Compass indoors: calibrate in place, keep away from steel; a wrong heading turns the
  forward ToF obstacles around the drone on the map.
- VL53L7CX: 3.5 m on bright targets, less on dark ones; glass and mirrors are not seen.
