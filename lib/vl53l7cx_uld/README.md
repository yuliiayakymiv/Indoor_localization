# VL53L7CX ULD (Ultra Lite Driver)

`vl53l7cx_api.c`, `vl53l7cx_api.h`, `vl53l7cx_buffers.h` and `LICENSE.md` are STMicroelectronics'
VL53L7CX ULD **2.0.0**, unchanged, taken from
[STMicroelectronics/x-cube-tof1](https://github.com/STMicroelectronics/x-cube-tof1)
(`Drivers/BSP/Components/vl53l7cx/modules`). BSD-3-Clause, see `LICENSE.md`.

`platform.h` / `platform.c` are our Zephyr port of ST's porting layer (I2C with 16-bit register
addresses, `k_msleep`). Only distance, target status and the number of targets are read out
(see the `VL53L7CX_DISABLE_*` defines in `platform.h`), one target per zone.

Used by `cs/cs_multi_initiator/src/il_tof.c` (`CONFIG_IL_TOF`).
