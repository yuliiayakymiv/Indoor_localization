#pragma once

/*
 * MAVLink link of the mobile node (CONFIG_IL_MAVLINK).
 *
 * TX: binary MAVLink v2 on its own UART (uart21 = pins D6 TX / D7 RX, 115200 baud); the text
 * output ($RNG, $POS, log) stays on the console (USB). Packets are made by the team's
 * ../../mavlink/mavlink_packer.cpp:
 *   - HEARTBEAT once a second (from its own thread),
 *   - VISION_POSITION_ESTIMATE after every computed position (with its uncertainty).
 *
 * RX (CONFIG_IL_LASER_FROM_FC): bytes from the flight controller (fed by il_cmd.c, which
 * owns the UART receive interrupts) are parsed; ATTITUDE and a downward DISTANCE_SENSOR
 * give the laser samples for the height (il_on_laser_sample() in main.c).
 */

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/devicetree.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(CONFIG_IL_MAVLINK)

/* The UART for MAVLink: the "il,mavlink-uart" chosen node if an overlay sets one,
 * otherwise uart21 (XIAO pins D6 = TX, D7 = RX).
 */
#if DT_HAS_CHOSEN(il_mavlink_uart)
#define IL_MAVLINK_UART DT_CHOSEN(il_mavlink_uart)
#else
#define IL_MAVLINK_UART DT_NODELABEL(uart21)
#endif

/* Starts the output (and the heartbeat). false if the UART is not ready. */
bool il_mavlink_init(void);

/* Compass bearing of the beacon x axis (IL_B1 -> IL_B2), degrees clockwise from north: the
 * position is turned to North / East / Down with it (CONFIG_IL_FRAME_X_BEARING_DEG). */
void il_mavlink_set_frame_bearing(int deg);

/* Position in meters, beacon frame (z up), and its 1-sigma uncertainty. */
void il_mavlink_send_position(float x_m, float y_m, float z_m, float sigma_xy_m,
			      float sigma_z_m);

/* One received byte from the flight controller. */
void il_mavlink_rx_byte(uint8_t c);

/* Latest ATTITUDE of the flight controller (radians; yaw from the compass, 0 = north,
 * clockwise). true if it is fresh (younger than 500 ms). */
bool il_mavlink_attitude(float *roll_rad, float *pitch_rad, float *yaw_rad, int64_t *age_ms);

#else

static inline bool il_mavlink_init(void) { return true; }
static inline void il_mavlink_send_position(float x_m, float y_m, float z_m, float sigma_xy_m,
					    float sigma_z_m)
{
	(void)x_m; (void)y_m; (void)z_m; (void)sigma_xy_m; (void)sigma_z_m;
}
static inline void il_mavlink_rx_byte(uint8_t c) { (void)c; }
static inline bool il_mavlink_attitude(float *roll_rad, float *pitch_rad, float *yaw_rad,
				       int64_t *age_ms)
{
	*roll_rad = *pitch_rad = *yaw_rad = 0.0f;
	*age_ms = INT64_MAX;
	return false;
}

#endif

/* Implemented in main.c: one laser sample (range along the beam, attitude in radians). */
void il_on_laser_sample(float range_m, float roll_rad, float pitch_rad);

/* Implemented in main.c: one IMU sample from the flight controller (body m/s^2, rad). */
void il_on_imu_sample(float ax_b_ms2, float ay_b_ms2, float az_b_ms2,
		      float roll_rad, float pitch_rad, float yaw_rad);

#ifdef __cplusplus
}
#endif
