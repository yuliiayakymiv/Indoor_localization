#pragma once

/*
 * Forward ToF sensor of the mobile node (CONFIG_IL_TOF): Pololu VL53L7CX carrier on the XIAO
 * I2C pins (D4 = SDA, D5 = SCL, VIN = 3V3). A thread reads the 8x8 frames, turns them into a
 * level 8-sector scan (../../tof/tof_scan.cpp) and prints
 *
 *   $TOF,<seq>,<t_ms>,<x_mm>,<y_mm>,<z_mm>,<yaw_cdeg|->,<pos_ok>,<o0>,<f0>,...,<o7>,<f7>*XX
 *
 *   x, y, z    position of the node at that moment (beacon frame)
 *   yaw_cdeg   compass yaw of the flight controller (ATTITUDE), centidegrees clockwise from
 *              north; "-" if there is none (car without a flight controller: the map server
 *              takes the driving direction instead)
 *   pos_ok     1 if the position is valid
 *   o<k>, f<k> sector k (k = 0 is the leftmost, +26.25 deg ... k = 7 rightmost, -26.25 deg,
 *              7.5 deg each): nearest obstacle / free up to, horizontal mm, 0 = none / unknown
 *
 * and, with CONFIG_IL_BLE_TELEMETRY, the same scan in a TOF advertisement.
 * Without a sensor the thread logs a warning and retries every 10 s; nothing else changes.
 */

#ifdef __cplusplus
extern "C" {
#endif

#if defined(CONFIG_IL_TOF)
void il_tof_start(void);
#else
static inline void il_tof_start(void) {}
#endif

#ifdef __cplusplus
}
#endif
