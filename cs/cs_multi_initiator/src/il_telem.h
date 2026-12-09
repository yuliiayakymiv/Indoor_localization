#pragma once

/*
 * BLE telemetry of the mobile node (CONFIG_IL_BLE_TELEMETRY): the drone has no USB cable to
 * the Raspberry Pi, so the position, the obstacles and the ToF scan are broadcast in
 * non-connectable advertisements, which the Pi's own Bluetooth receives
 * (tools/map/ble_receiver.py). The text lines on the console stay as they are.
 *
 * Advertisement: one "manufacturer specific data" field, company id 0xFFFF (test id, the
 * beacons use it too), then:
 *
 *   'I' 'L' <type> <seq>  <payload, little endian>
 *
 *   type 1 POS  (17 bytes): t_ms u32, x_mm i16, y_mm i16, z_mm i16, status u8, mode u8,
 *                           surface u8, laser_h_mm u16, frame_bearing_deg u16
 *   type 2 OBS  (10 bytes): t_ms u32, x_mm i16, y_mm i16, h_mm u16
 *   type 3 TOF  (22 bytes): x_mm i16, y_mm i16, yaw_cdeg i16 (-32768 = unknown),
 *                           then 8 x (obstacle u8, free u8) in units of 2 cm (0 = none / unknown)
 *
 * seq counts the frames of each type (u8, wraps). The longest frame (TOF) is 4 + 22 = 26
 * bytes; with the 4-byte field header it fills 30 of the 31 bytes of a legacy advertisement.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IL_TELEM_YAW_UNKNOWN INT16_MIN

enum il_telem_type {
	IL_TELEM_POS = 1,
	IL_TELEM_OBS = 2,
	IL_TELEM_TOF = 3,
};

#if defined(CONFIG_IL_BLE_TELEMETRY)

/* Starts the advertising (after bt_enable()). */
void il_telem_start(void);

void il_telem_pos(uint32_t t_ms, int32_t x_mm, int32_t y_mm, int32_t z_mm, uint8_t status,
		  uint8_t mode, uint8_t surface, int32_t laser_h_mm);
void il_telem_obs(uint32_t t_ms, int32_t x_mm, int32_t y_mm, int32_t h_mm);
/* obstacle_mm / free_mm: 8 sectors, 0 = none / unknown */
void il_telem_tof(int32_t x_mm, int32_t y_mm, int16_t yaw_cdeg, const int32_t obstacle_mm[8],
		  const int32_t free_mm[8]);

#else

static inline void il_telem_start(void) {}
static inline void il_telem_pos(uint32_t t_ms, int32_t x_mm, int32_t y_mm, int32_t z_mm,
				uint8_t status, uint8_t mode, uint8_t surface, int32_t laser_h_mm)
{
	(void)t_ms; (void)x_mm; (void)y_mm; (void)z_mm; (void)status; (void)mode;
	(void)surface; (void)laser_h_mm;
}
static inline void il_telem_obs(uint32_t t_ms, int32_t x_mm, int32_t y_mm, int32_t h_mm)
{
	(void)t_ms; (void)x_mm; (void)y_mm; (void)h_mm;
}
static inline void il_telem_tof(int32_t x_mm, int32_t y_mm, int16_t yaw_cdeg,
				const int32_t obstacle_mm[8], const int32_t free_mm[8])
{
	(void)x_mm; (void)y_mm; (void)yaw_cdeg; (void)obstacle_mm; (void)free_mm;
}

#endif

#ifdef __cplusplus
}
#endif
