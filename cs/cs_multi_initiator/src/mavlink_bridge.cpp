/*
 * Bridge between main.c and the team's MAVLink packer (../../../mavlink/mavlink_packer.cpp).
 * See mavlink_bridge.h.
 */

#include "mavlink_bridge.h"

#if defined(CONFIG_IL_MAVLINK)

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>

#include <common/mavlink.h>
#include "mavlink_packer.hpp"

LOG_MODULE_REGISTER(il_mavlink, LOG_LEVEL_INF);

#if DT_SAME_NODE(IL_MAVLINK_UART, DT_CHOSEN(zephyr_console))
#warning "MAVLink and the text console share one UART: the packets are mixed with the text"
#endif

namespace {

const struct device *const uart_dev = DEVICE_DT_GET(IL_MAVLINK_UART);
bool ready;
K_MUTEX_DEFINE(tx_lock); /* heartbeat thread and main thread must not interleave packets */

void send(const uint8_t *buf, uint16_t len)
{
	k_mutex_lock(&tx_lock, K_FOREVER);
	for (uint16_t i = 0; i < len; i++) {
		uart_poll_out(uart_dev, buf[i]);
	}
	k_mutex_unlock(&tx_lock);
}

/* Attitude from the flight controller (ATTITUDE, #30). Written by the UART thread, read by
 * the main thread (laser) and the ToF thread: guarded by a spinlock. */
struct k_spinlock att_lock;
float att_roll, att_pitch, att_yaw;
int64_t att_time_ms = -100000;
int64_t imu_time_ms = -100000;
uint32_t laser_samples, laser_no_attitude;
int64_t fc_seen_ms = -100000; /* last HEARTBEAT of the autopilot */

#if defined(CONFIG_IL_LASER_FROM_FC) || defined(CONFIG_IL_IMU_FROM_FC)
int64_t attitude_age_ms(void)
{
	k_spinlock_key_t key = k_spin_lock(&att_lock);
	const int64_t age = k_uptime_get() - att_time_ms;

	k_spin_unlock(&att_lock, key);
	return age;
}

int64_t imu_age_ms(void)
{
	k_spinlock_key_t key = k_spin_lock(&att_lock);
	const int64_t age = k_uptime_get() - imu_time_ms;

	k_spin_unlock(&att_lock, key);
	return age;
}

/* Ask the flight controller for a message at a fixed rate (MAV_CMD_SET_MESSAGE_INTERVAL), so
 * the link works even if its SRx_* stream rates are not set. */
void request_interval(uint8_t *buf, uint32_t msg_id, float hz)
{
	mavlink_message_t msg;

	mavlink_msg_command_long_pack(1, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, &msg, 1,
				      MAV_COMP_ID_AUTOPILOT1, MAV_CMD_SET_MESSAGE_INTERVAL, 0,
				      (float)msg_id, 1e6f / hz, 0, 0, 0, 0, 0);
	send(buf, mavlink_msg_to_send_buffer(buf, &msg));
}

/* SET_GPS_GLOBAL_ORIGIN: where the beacon frame is on the Earth. Non-GPS navigation in
 * ArduPilot needs an EKF origin; any fixed point works (CONFIG_IL_ORIGIN_*). */
void send_origin(uint8_t *buf)
{
	mavlink_message_t msg;

	mavlink_msg_set_gps_global_origin_pack(1, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, &msg, 1,
					       CONFIG_IL_ORIGIN_LAT_E7, CONFIG_IL_ORIGIN_LON_E7,
					       CONFIG_IL_ORIGIN_ALT_MM, 0);
	send(buf, mavlink_msg_to_send_buffer(buf, &msg));
}

/* Once a second, after the heartbeat */
void fc_housekeeping(uint8_t *buf, uint32_t n)
{
	static int64_t fc_first_ms = -1;
	const int64_t now = k_uptime_get();

	/* the EKF origin: every 10 s during the first 2 minutes after the flight controller
	 * appears (ArduPilot takes the first one; a rebooted flight controller gets it again) */
	if (now - fc_seen_ms < 3000) {
		if (fc_first_ms < 0) {
			fc_first_ms = now;
		}
		if (now - fc_first_ms < 120000 && (n % 10) == 0) {
			send_origin(buf);
		}
	} else {
		fc_first_ms = -1;
	}
	/* no ATTITUDE for 2 s: (re)request ATTITUDE (and DISTANCE_SENSOR / SCALED_IMU) every 5 s */
	if (attitude_age_ms() > 2000 && (n % 5) == 0) {
		request_interval(buf, MAVLINK_MSG_ID_ATTITUDE, 20.0f);
#if defined(CONFIG_IL_LASER_FROM_FC)
		request_interval(buf, MAVLINK_MSG_ID_DISTANCE_SENSOR, 20.0f);
#endif
	}
#if defined(CONFIG_IL_IMU_FROM_FC)
	if (imu_age_ms() > 2000 && (n % 5) == 0) {
		request_interval(buf, MAVLINK_MSG_ID_SCALED_IMU, 20.0f);
	}
#endif
}
#endif

void heartbeat_thread(void *, void *, void *)
{
	uint8_t buf[MavlinkPacker::MAVLINK_PACKET_MAX];

	for (uint32_t n = 0;; n++) {
		k_sleep(K_MSEC(1000));
		if (!ready) {
			continue;
		}
		send(buf, MavlinkPacker::pack_heartbeat(buf));
#if defined(CONFIG_IL_LASER_FROM_FC) || defined(CONFIG_IL_IMU_FROM_FC)
		fc_housekeeping(buf, n);
#endif
	}
}

} // namespace

K_THREAD_DEFINE(il_mavlink_hb, 2048, heartbeat_thread, NULL, NULL, NULL, 7, 0, 0);

extern "C" bool il_mavlink_init(void)
{
	if (!device_is_ready(uart_dev)) {
		LOG_ERR("MAVLink UART %s is not ready", uart_dev->name);
		return false;
	}
	ready = true;
	LOG_INF("MAVLink output on %s", uart_dev->name);
	return true;
}

extern "C" void il_mavlink_set_frame_bearing(int deg)
{
	MavlinkPacker::set_frame_bearing_deg((float)deg);
	LOG_INF("Beacon x axis points to %d deg (compass): position sent as North/East/Down", deg);
}

extern "C" void il_mavlink_send_position(float x_m, float y_m, float z_m, float sigma_xy_m,
					 float sigma_z_m)
{
	if (!ready) {
		return;
	}

	uint8_t buf[MavlinkPacker::MAVLINK_PACKET_MAX];
	const Point3D p = {x_m, y_m, z_m};
	uint64_t time_usec = (uint64_t)k_uptime_get() * 1000ULL; /* time since boot */

	send(buf, MavlinkPacker::pack_vision_position(p, time_usec, sigma_xy_m, sigma_z_m, buf));
}

extern "C" bool il_mavlink_attitude(float *roll_rad, float *pitch_rad, float *yaw_rad,
				    int64_t *age_ms)
{
#if defined(CONFIG_IL_LASER_FROM_FC) || defined(CONFIG_IL_IMU_FROM_FC)
	k_spinlock_key_t key = k_spin_lock(&att_lock);

	*roll_rad = att_roll;
	*pitch_rad = att_pitch;
	*yaw_rad = att_yaw;
	*age_ms = k_uptime_get() - att_time_ms;
	k_spin_unlock(&att_lock, key);
	return *age_ms < 500;
#else
	*roll_rad = *pitch_rad = *yaw_rad = 0.0f;
	*age_ms = INT64_MAX;
	return false;
#endif
}

extern "C" void il_mavlink_rx_byte(uint8_t c)
{
#if defined(CONFIG_IL_LASER_FROM_FC) || defined(CONFIG_IL_IMU_FROM_FC)
	static mavlink_message_t msg;
	static mavlink_status_t status;

	if (!mavlink_parse_char(MAVLINK_COMM_1, c, &msg, &status)) {
		return;
	}
	/* Only the autopilot itself: the flight controller also forwards the messages of other
	 * MAVLink devices on its ports (the MTF-02 flow sensor sends its own DISTANCE_SENSOR
	 * from its short-range lidar; that one must not be taken for the SEN0648). */
	if (msg.compid != MAV_COMP_ID_AUTOPILOT1) {
		return;
	}
	if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
		fc_seen_ms = k_uptime_get();
	}

	switch (msg.msgid) {
	case MAVLINK_MSG_ID_ATTITUDE: {
		mavlink_attitude_t a;

		mavlink_msg_attitude_decode(&msg, &a);
		k_spinlock_key_t key = k_spin_lock(&att_lock);

		att_roll = a.roll;
		att_pitch = a.pitch;
		att_yaw = a.yaw;
		att_time_ms = k_uptime_get();
		k_spin_unlock(&att_lock, key);
		break;
	}
#if defined(CONFIG_IL_LASER_FROM_FC)
	case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
		mavlink_distance_sensor_t d;

		mavlink_msg_distance_sensor_decode(&msg, &d);
		if (d.orientation != MAV_SENSOR_ROTATION_PITCH_270) {
			break; /* not looking down */
		}
		if (d.current_distance < d.min_distance || d.current_distance > d.max_distance) {
			break; /* out of range: no surface seen */
		}
		float roll, pitch;
		int64_t age;
		{
			k_spinlock_key_t key = k_spin_lock(&att_lock);

			roll = att_roll;
			pitch = att_pitch;
			age = k_uptime_get() - att_time_ms;
			k_spin_unlock(&att_lock, key);
		}
		if (age > 500) {
			/* no fresh attitude: the tilt is unknown, do not guess */
			if ((laser_no_attitude++ % 100) == 0) {
				LOG_WRN("Laser samples without ATTITUDE from the flight controller "
					"(stream SRx_EXTRA1)");
			}
			break;
		}
		laser_samples++;
		il_on_laser_sample(d.current_distance / 100.0f, roll, pitch);
		break;
	}
#endif
#if defined(CONFIG_IL_IMU_FROM_FC)
	case MAVLINK_MSG_ID_SCALED_IMU: {
		mavlink_scaled_imu_t imu;
		constexpr float MG_TO_MS2 = 9.80665f / 1000.0f;

		mavlink_msg_scaled_imu_decode(&msg, &imu);
		const int64_t now = k_uptime_get();
		float roll, pitch, yaw;
		int64_t att_age;
		{
			k_spinlock_key_t key = k_spin_lock(&att_lock);

			imu_time_ms = now;
			roll = att_roll;
			pitch = att_pitch;
			yaw = att_yaw;
			att_age = now - att_time_ms;
			k_spin_unlock(&att_lock, key);
		}
		if (att_age > 500) {
			break;
		}
		il_on_imu_sample(imu.xacc * MG_TO_MS2, imu.yacc * MG_TO_MS2, imu.zacc * MG_TO_MS2,
				 roll, pitch, yaw);
		break;
	}
#endif
	default:
		break;
	}
#else
	(void)c;
#endif
}

#endif /* CONFIG_IL_MAVLINK */
