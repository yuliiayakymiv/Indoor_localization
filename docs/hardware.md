# Hardware, wiring and mounting

Everything that has to be soldered, and to what, for the full system: 4 beacons, the mobile
node ("sensor head") that moves between the car and the drone, the drone's flight controller
and sensors, and the Raspberry Pi.

```
 Beacons IL_B1 IL_B2 IL_B3 (same height) + IL_B4 (>= 1 m higher)
            ▲  Bluetooth Channel Sounding
            ▼
 Sensor head: XIAO nRF54L15 + VL53L7CX (forward)
     │                                   │
  [CAR]                               [DRONE]
  USB → Raspberry Pi 5                D6/D7 ↔ StellarH7V2 (ArduPilot)
  (map server on the car)               ├─ SEN0648 laser, down      (UART3)
                                        ├─ MicoAir MTF-02 flow, down (UART2)
                                        ├─ Matek CAN-L4-3100 compass (CAN)
                                        └─ RC receiver              (UART4)
                                      BLE advertisements → Raspberry Pi
               Raspberry Pi 5 ──Wi-Fi──► tablet / phone: http://<Pi>:8000
```

## Parts

| Part | Qty | Where |
|---|---|---|
| Seeed XIAO nRF54L15 + FPC antenna | 6 | 4 beacons, 1 sensor head, 1 spare |
| Pololu VL53L7CX carrier (#3418), 8x8 ToF, 60° x 60°, 3.5 m | 1 | sensor head, looking forward |
| DFRobot SEN0648 (TOFSense F2P), 50 m laser | 1 | drone, looking down |
| MicoAir MTF-02 optical flow (PMW3901 + short lidar) | 1 | drone, looking down |
| StellarH7V2 flight controller (ArduCopter) | 1 | drone |
| Matek CAN-L4-3100 compass (DroneCAN) | 1 | drone, on a short mast |
| Matek Micro BEC 12S | 1 | drone: 5 V for the sensor head |
| Raspberry Pi 5 + USB-C PD power bank (5 V / 3 A) | 1 | car, or on the ground for the drone |
| CP2102 USB-UART adapter (3.3 V) | 1 | one-time setup of SEN0648 / MTF-02 |
| 18650 cells for the beacons (BAT pads) | 4 | beacons |

Not used: AJ-SR04M ultrasonic (both vehicles are driven by hand; the ToF covers obstacles).

## General rules

- **3.3 V logic everywhere.** XIAO, flight controller UARTs and the Pi GPIO are 3.3 V. Never put
  a 5 V signal on any of their pins.
- **UART is crossed:** TX of one side to RX of the other. **GND is common** to everything that
  talks to each other (BEC, XIAO, flight controller, sensors).
- **Never USB and 5 V at the same time** on a XIAO: its 5V pin is the USB VBUS. Unplug the BEC
  (or the 5V wire) before flashing over USB on the drone.
- **VL53L7CX only from 3V3.** On the Pololu carrier the I2C level follows VIN: at VIN = 5 V the
  I2C lines would be 5 V and damage the nRF54L15.
- **SEN0648 wire colours:** new lot red = VCC, black = GND, blue = RX/SDA, green = TX/SCL; an
  older lot has red and black swapped. **Check with a multimeter before powering.**

## XIAO nRF54L15 pins used

| XIAO pin | nRF pin | Used for |
|---|---|---|
| D0 | P1.04 | sleep button to GND (all boards) |
| D1 | P1.05 | VL53L7CX INT (optional, not needed by the firmware) |
| D4 | P1.10 | I2C SDA → VL53L7CX |
| D5 | P1.11 | I2C SCL → VL53L7CX |
| D6 | P2.08 | UART TX → flight controller RX (MAVLink) |
| D7 | P2.07 | UART RX ← flight controller TX (MAVLink) |
| 5V | VBUS | power in from the BEC (drone) |
| 3V3 | out | VL53L7CX VIN |
| U.FL | — | FPC antenna, vertical (`CONFIG_IL_EXTERNAL_ANTENNA=y`) |

## Sensor head (XIAO + VL53L7CX), the same on both vehicles

| VL53L7CX carrier | XIAO |
|---|---|
| VIN | 3V3 |
| GND | GND |
| SDA | D4 |
| SCL | D5 |
| LPn | not connected (pulled up on the carrier) |
| INT | not connected (or D1) |

Mount the XIAO and the VL53L7CX on one small plate with the antenna vertical and above
everything else, so the head can be moved from the car to the drone with two screws.
Remove the protective film from the VL53L7CX.

## Car

| From | To |
|---|---|
| sensor head XIAO USB-C | Raspberry Pi 5 USB (power + text, `/dev/ttyACM0`) |
| power bank USB-C PD | Raspberry Pi 5 USB-C |

- VL53L7CX at the front, level (`CONFIG_IL_TOF_MOUNT_PITCH_DEG=0`), measure its height and the
  antenna height above the floor and put them into `cs/cs_multi_initiator/car.conf`
  (`CONFIG_IL_CAR_ANTENNA_Z_MM`, `CONFIG_IL_TOF_DZ_MM` = sensor height − antenna height).
- The car has no flight controller, so the map server takes the car's heading from its driving
  direction (it drives forward). Until the car has moved ~0.5 m, its scans are not drawn.

## Drone (StellarH7V2)

| Flight controller | Device | ArduPilot |
|---|---|---|
| TX1 / RX1 (SERIAL1) | XIAO D7 / D6 | `SERIAL1_PROTOCOL=2`, `SERIAL1_BAUD=115` |
| TX2 / RX2 (SERIAL2) | MTF-02 RX / TX | `SERIAL2_PROTOCOL=2`, `FLOW_TYPE=5` |
| TX3 / RX3 (SERIAL3) | SEN0648 blue (RX) / green (TX) | `SERIAL3_PROTOCOL=9`, `RNGFND1_TYPE=37` |
| RX4 (SERIAL4) | RC receiver | default |
| CAN1 port | Matek CAN-L4-3100 compass (power over the CAN cable) | `CAN_P1_DRIVER=1`, `CAN_D1_PROTOCOL=1`, `COMPASS_ENABLE=1` |
| 5V / GND pads | SEN0648 red / black, MTF-02 5V / GND | |
| — | UART6 (SERIAL5), UART7 (SERIAL6) free | |

Sensor head power on the drone:

```
drone battery ─► Matek Micro BEC IN+ / IN-
BEC OUT 5V   ─► XIAO 5V
BEC GND      ─► XIAO GND ─► flight controller GND
```

(The flight controller's 5 V / 2 A BEC can also feed the XIAO; the Micro BEC keeps it
separate.) Total 5 V load of the added parts: about 0.4 A.

The complete parameter file is [`ardupilot/drone_stellarh7v2.param`](../ardupilot/drone_stellarh7v2.param),
the bring-up steps are in [`drone_setup.md`](drone_setup.md).

Mounting on the drone:

- **SEN0648 and MTF-02** under the frame, looking straight down, nothing in their view (legs,
  battery strap). MTF-02 arrow towards the nose (`FLOW_ORIENT_YAW=0`).
- **VL53L7CX** at the front, tilted up by about 8° (`drone.conf`: the drone pitches forward
  when it flies forward). Propellers or the frame in its 60° view show as zones closer than
  8 cm and are ignored, but keep them out if you can.
- **Compass** on a short mast, away from the battery, power wires and ESCs.
- **XIAO antenna** vertical, on top.

## Raspberry Pi 5

Nothing to solder. On the car the sensor head is plugged in by USB; for the drone the Pi can
stay on the ground (its own Bluetooth receives the drone's BLE telemetry; range indoors ~10 m).
Setup: [`tools/map/README.md`](../tools/map/README.md).

## Beacons

XIAO + FPC antenna + 18650 cell on the BAT pads, nothing else.

- **B1, B2, B3 at the same height** (equal boxes or stands), enter the height as
  `CONFIG_IL_BEACON_BASE_Z_MM`; **B4 at least 1 m higher** (on a shelf / the wall), its height
  measured with a tape as `CONFIG_IL_BEACON4_Z_MM`.
- B1 → B2 → B3 counter-clockwise seen from above, 2–4 m apart, at the edges of the flying
  area (a vertical antenna sees badly straight up).
- Antennas vertical, 0.5–1 m away from walls, metal and laptops, free line of sight.

## On-site measurements (once per room)

1. **Compass bearing of the x axis:** stand at IL_B1, point a phone compass (magnetic north) at
   IL_B2, read the bearing (0–359°). Build the mobile node with
   `-DCONFIG_IL_FRAME_X_BEARING_DEG=<bearing>` (or give `--x-bearing` to the map server).
   ArduPilot gets the position turned to north with it; the map turns the drone's scans with it.
2. **ToF orientation check** (once after mounting, on the car): hold a hand 30 cm in front of
   the **left** half of the sensor. The `$TOF` line (serial terminal) must show it in o0..o3
   (left sectors) and the map must show it on the left of the car. If it is on the right, build
   with `CONFIG_IL_TOF_FLIP_H=y`. With nothing in front, the floor must not show as obstacles;
   if it does, build with `CONFIG_IL_TOF_FLIP_V=y`.
