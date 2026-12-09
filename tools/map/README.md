# Live map

A small web server that reads the mobile node's serial output and shows the beacons and the
current position on a map. It runs on a laptop or a Raspberry Pi; the map opens in a browser
on any device in the same network (laptop, tablet, phone).

Python 3 with `pyserial` (USB) and `bleak` (BLE, only for the drone):
`pip install -r ../requirements.txt` (on the Pi: `sudo apt install -y python3-serial python3-bleak`).

    python map_server.py                       # finds the mobile node's port by itself
    python map_server.py --port COM24          # Windows
    python map_server.py --port /dev/ttyACM0   # Raspberry Pi
    python map_server.py --ble                 # drone: BLE telemetry only (Pi on the ground)
    python map_server.py --port /dev/ttyACM0 --ble   # car on USB and drone over BLE
    python map_server.py --replay run.log      # play back a saved serial log
    python map_server.py --demo                # made-up data (both vehicles, ToF), no board needed

Options: `--x-bearing <deg>` (compass bearing of the beacon x axis, if the firmware was built
without it), `--map-file <path>` (where the obstacle map is saved, default
`~/.il_map/obstacles.json`; `--map-file ''` = do not save), `--ble-adapter hci1`.

It prints the addresses to open, for example `http://192.168.1.23:8000`. Change the port with
`--http-port`.

## Two vehicles, obstacles

- **Машинка / Дрон** switches the board's mode (USB) and the map; **разом** shows both vehicles
  on one map. Positions, trails and obstacles of the car and the drone are kept apart.
- **Obstacles under the drone** (laser, `$OBS`): orange squares with their height.
- **Obstacles in front** (VL53L7CX, `$TOF`): an occupancy grid per vehicle, 10 cm cells
  (`obstacle_map.py`):
  - brown = **static** (seen for 3 s or more: walls, furniture),
  - light orange = **new**, still being checked,
  - red = **moving** (an object that moves and shows up in space that was seen free a moment
    ago; with the arrow of its direction).
  The green fan is what the sensor sees right now. Static cells are saved every 10 s and
  loaded at start: the map of the room is kept. "Очистити перешкоди" deletes it (for the
  vehicle(s) shown).
- The heading of a scan: the drone's compass (needs the bearing of the x axis, `$CFG`); the car
  has no compass, so its driving direction is used (it drives forward). Its scans start to be
  drawn after the car has moved ~0.5 m.

Limits (tested in `test_obstacle_map.py` with the real error sizes: 0.15 m BLE noise, a few
degrees of heading error): walls and boxes come out static; a person crossing open space is
found as moving; next to a wall a moving object is taken as part of the wall, and now and then
a wall seen at a grazing angle flickers as moving (below 10 % of the scans).

    python3 test_obstacle_map.py     # obstacle map + BLE frame tests, no hardware

## Saving a run (`--log`)

    python map_server.py --port COM10 --log logs

saves every line from the board to `logs/run_<date>_<time>.log` (the folder is created if
needed; one new file per start). The lines are written as they come, so nothing is lost on
Ctrl+C. Each line starts with the computer's time, so a test spot noted by the clock can be
found later (`../accuracy.py`):

    14:05:12.348 $POS,41,183220,1520,870,0,0*4A

Play the run back later without a board (logs without the time play back too):

    python map_server.py --replay logs/run_2026-11-30_14-05-12.log

`--log` also works with `--demo` (handy for a test); it cannot be combined with `--replay`.
With `--ble`, the lines that came over BLE get a `[ble] ` tag after the time, so the replay
gives them back to the drone, not to the vehicle on USB.

## What the map shows
- beacons `B1..B3` at the coordinates the mobile node prints at boot (`Beacon IL_B<n> at x=...`)
  and repeats every 5 rounds (`$BCN`), so the map can be opened at any time;
- the current position from `$POS` (green; grey when there was no new position for 12 s)
  and its trail;
- a circle around each beacon with its last distance from `$RNG` (can be turned off);
- a banner when the beacon layout failed ("the distances do not form a triangle").

The server reads the text console, so the mobile node must print it on the port the server
opens (USB by default). Only one program can open a serial port: close other serial
terminals first. The beacons appear within ~25 s after the server starts (next `$BCN`).

## Raspberry Pi (on the car, or on the ground for the drone)

On the car the mobile node is plugged into the Pi by USB (`/dev/ttyACM0`, text + power). For
the drone the Pi receives the BLE telemetry with its own Bluetooth (`--ble`); it can stay on
the ground (indoor range ~10 m). The service below does both: it reads USB when the node is
plugged in and listens for the drone at the same time. The Pi runs the server at boot; the
tablet opens `http://<Pi IP>:8000`. `--tcp 5000` also sends the same text
lines as the old `pi_receiver.py`, so a "Serial WiFi Terminal" app on `<Pi IP>:5000` still works
(only one program can read `/dev/ttyACM0`, so do not run `pi_receiver.py` next to it).

    scp -r tools pi@<Pi IP>:~/tools
    ssh pi@<Pi IP>
    sudo apt install -y python3-serial python3-bleak
    sudo cp ~/tools/map/il-map.service /etc/systemd/system/
    sudo systemctl daemon-reload && sudo systemctl enable --now il-map
    journalctl -u il-map -f          # its log

### MAVLink on the Pi's UART (pins 8/10), optional

To check the MAVLink output of the nRF on the Pi: XIAO D6 (TX) -> Pi pin 10 (GPIO15, RX),
XIAO GND -> Pi pin 6 (GND); then `python3 ~/tools/mavlink_check.py --port /dev/ttyAMA0`.

On a Pi 5 this UART must be enabled, and **the Linux console must be moved off it first**,
otherwise the bytes from the nRF arrive at a login console during boot and the Pi may not
come up (it did not join the Wi-Fi in our test):

    sudo cp /boot/firmware/cmdline.txt /boot/firmware/cmdline.txt.bak
    sudo sed -i 's/console=serial0,115200 //' /boot/firmware/cmdline.txt   # keep console=tty1
    sudo systemctl mask serial-getty@ttyAMA0.service serial-getty@serial0.service
    echo 'dtparam=uart0=on' | sudo tee -a /boot/firmware/config.txt
    sudo reboot

On a Pi 5 `/dev/serial0` stays on the separate debug connector (`ttyAMA10`); the pins are
`/dev/ttyAMA0`. To undo, restore `cmdline.txt` and remove the `dtparam=uart0=on` line (the SD
card's `bootfs` partition can be edited on any computer).

Network notes:
- Windows asks whether Python may accept connections: allow it for private networks.
- Some university / public Wi-Fi networks block traffic between devices. Then use a phone
  hotspot, or the Raspberry Pi's own access point.
