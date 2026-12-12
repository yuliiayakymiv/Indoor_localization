# 3D-printable enclosures

The STL files are already oriented the way they go on the print bed.
Print: PLA or PETG (**not** carbon-filled or metallic: they block 2.4 GHz), 0.2 mm layers,
15–20 % infill, no supports.

## Beacon (`beacon/`): 4 identical sets

![Beacon](beacon/beacon_preview.png)

| File | What it is |
|---|---|
| `1_base.stl` | trapezoid base: battery drawer at the bottom, the XIAO on the second floor, USB-C opening |
| `2_drawer.stl` | drawer for the 18650 holder (BL18650-PC2) with a finger notch |
| `3_lid_upside_down.stl` | lid with sockets for the ON-OFF button and the mast (print upside down) |
| `4_mast_lying.stl` | 200 mm mast for the 35×12 mm FPC antenna sticker (print lying down) |

The base has a ~25 mm bridge under the second floor. If your printer bridges poorly, add
supports there only. Total height with the mast is ~265 mm; the antenna centre is ~240 mm
above the bottom.

Wiring inside: battery → ON-OFF button → XIAO (no perfboard).

## Drone mast (`drone_mast/`)

![Drone mast](drone_mast/drone_mast_preview.png)

| File | What it is |
|---|---|
| `drone_mast_print.stl` | 150 mm mast on a foot with 4 slots for cable ties, for the 35×12 mm FPC antenna sticker (print lying down) |
