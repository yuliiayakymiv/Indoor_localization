/*
 * Forward ToF sensor (VL53L7CX), see il_tof.h.
 */

#include "il_tof.h"

#if defined(CONFIG_IL_TOF)

#include <math.h>
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

extern "C" {
#include "vl53l7cx_api.h"
}

#include "tof_scan.hpp"
#include "il_app.h"
#include "il_telem.h"
#include "mavlink_bridge.h"

LOG_MODULE_REGISTER(il_tof, LOG_LEVEL_INF);

namespace {

/* XIAO D4 / D5 (i2c22) */
const struct device *const i2c_dev = DEVICE_DT_GET(DT_NODELABEL(xiao_i2c));

VL53L7CX_Configuration sensor;
VL53L7CX_ResultsData results;
TofScan::Config cfg;

bool sensor_start()
{
	uint8_t alive = 0;

	sensor.platform.address = VL53L7CX_DEFAULT_I2C_ADDRESS;
	sensor.platform.i2c = i2c_dev;

	if (vl53l7cx_is_alive(&sensor, &alive) != VL53L7CX_STATUS_OK || !alive) {
		return false;
	}
	LOG_INF("VL53L7CX found, loading its firmware (a few seconds)");
	if (vl53l7cx_init(&sensor) != VL53L7CX_STATUS_OK) {
		LOG_ERR("VL53L7CX init failed");
		return false;
	}
	uint8_t st = 0;

	st |= vl53l7cx_set_resolution(&sensor, VL53L7CX_RESOLUTION_8X8);
	st |= vl53l7cx_set_ranging_frequency_hz(&sensor, CONFIG_IL_TOF_HZ);
	st |= vl53l7cx_set_target_order(&sensor, VL53L7CX_TARGET_ORDER_CLOSEST);
	st |= vl53l7cx_set_ranging_mode(&sensor, VL53L7CX_RANGING_MODE_CONTINUOUS);
	st |= vl53l7cx_start_ranging(&sensor);
	if (st != VL53L7CX_STATUS_OK) {
		LOG_ERR("VL53L7CX configuration failed (status %u)", st);
		return false;
	}
	LOG_INF("VL53L7CX ranging: 8x8 zones, %d Hz, mount tilt %d deg, %d mm above the antenna",
		CONFIG_IL_TOF_HZ, CONFIG_IL_TOF_MOUNT_PITCH_DEG, CONFIG_IL_TOF_DZ_MM);
	return true;
}

void output(uint32_t seq, const struct il_pose &pose, bool have_yaw, float yaw_rad,
	    const TofScan::Scan &scan)
{
	char body[200];
	int32_t obs_mm[TofScan::SECTORS], free_mm[TofScan::SECTORS];
	const int32_t x_mm = (int32_t)lroundf(pose.x_m * 1000.0f);
	const int32_t y_mm = (int32_t)lroundf(pose.y_m * 1000.0f);
	const int32_t z_mm = (int32_t)lroundf(pose.z_m * 1000.0f);
	int16_t yaw_cdeg = IL_TELEM_YAW_UNKNOWN;
	char yaw_txt[8] = "-";

	if (have_yaw) {
		float deg = yaw_rad * 180.0f / 3.14159265f;

		while (deg < 0.0f) {
			deg += 360.0f;
		}
		while (deg >= 360.0f) {
			deg -= 360.0f;
		}
		yaw_cdeg = (int16_t)lroundf(deg * 100.0f) % 36000;
		snprintf(yaw_txt, sizeof(yaw_txt), "%d", yaw_cdeg);
	}

	int n = snprintf(body, sizeof(body), "TOF,%u,%u,%d,%d,%d,%s,%d", seq, k_uptime_get_32(),
			 x_mm, y_mm, z_mm, yaw_txt, pose.valid ? 1 : 0);

	for (int k = 0; k < TofScan::SECTORS && n > 0 && n < (int)sizeof(body); k++) {
		obs_mm[k] = (int32_t)lroundf(scan.obstacle_m[k] * 1000.0f);
		free_mm[k] = (int32_t)lroundf(scan.free_m[k] * 1000.0f);
		n += snprintf(body + n, sizeof(body) - n, ",%d,%d", obs_mm[k], free_mm[k]);
	}
	il_print_nmea(body);
	il_telem_tof(x_mm, y_mm, yaw_cdeg, obs_mm, free_mm);
}

void tof_thread(void *, void *, void *)
{
	TofScan::Zone zones[TofScan::ZONES];
	TofScan::Scan scan;
	uint32_t seq = 0, errors = 0, no_attitude = 0;
	int64_t last_out = 0;
	const int64_t out_period_ms = 1000 / CONFIG_IL_TOF_OUTPUT_HZ;

	cfg.mount_pitch_deg = CONFIG_IL_TOF_MOUNT_PITCH_DEG;
	cfg.sensor_dz_m = CONFIG_IL_TOF_DZ_MM / 1000.0f;
	cfg.min_height_m = CONFIG_IL_TOF_MIN_HEIGHT_MM / 1000.0f;
	cfg.max_height_m = CONFIG_IL_TOF_MAX_HEIGHT_MM / 1000.0f;
	cfg.flip_h = IS_ENABLED(CONFIG_IL_TOF_FLIP_H);
	cfg.flip_v = IS_ENABLED(CONFIG_IL_TOF_FLIP_V);

	if (!device_is_ready(i2c_dev)) {
		LOG_ERR("I2C bus for the VL53L7CX is not ready");
		return;
	}

	for (uint32_t tries = 0; !sensor_start(); tries++) {
		if (tries % 6 == 0) {
			LOG_WRN("No VL53L7CX on D4/D5 (VIN = 3V3, GND, SDA = D4, SCL = D5); "
				"retrying every 10 s");
		}
		k_sleep(K_SECONDS(10));
	}

	while (true) {
		uint8_t ready = 0;

		if (vl53l7cx_check_data_ready(&sensor, &ready) != VL53L7CX_STATUS_OK) {
			if (++errors >= 20) {
				LOG_WRN("VL53L7CX does not answer, restarting it");
				while (!sensor_start()) {
					k_sleep(K_SECONDS(10));
				}
				errors = 0;
			}
			k_msleep(50);
			continue;
		}
		if (!ready) {
			k_msleep(5);
			continue;
		}
		if (vl53l7cx_get_ranging_data(&sensor, &results) != VL53L7CX_STATUS_OK) {
			errors++;
			continue;
		}
		errors = 0;

		const int64_t now = k_uptime_get();

		if (now - last_out < out_period_ms) {
			continue;
		}

		struct il_pose pose;
		float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
		int64_t att_age;

		il_pose_get(&pose);
		const bool att = il_mavlink_attitude(&roll, &pitch, &yaw, &att_age);

		if (pose.mode == IL_MODE_DRONE) {
			if (!att) {
				/* without the tilt the floor looks like a wall: skip the frame */
				if ((no_attitude++ % 50) == 0) {
					LOG_WRN("ToF: no ATTITUDE from the flight controller, frames "
						"skipped");
				}
				continue;
			}
			if (!pose.valid) {
				continue; /* height unknown */
			}
		} else if (!att) {
			roll = pitch = 0.0f; /* car on a flat floor */
		}
		if (!pose.valid) {
			pose.z_m = CONFIG_IL_CAR_ANTENNA_Z_MM / 1000.0f;
		}

		for (int i = 0; i < TofScan::ZONES; i++) {
			zones[i].distance_mm = results.distance_mm[i];
			zones[i].status = results.target_status[i];
			zones[i].nb_targets = results.nb_target_detected[i];
		}
		TofScan::process(cfg, zones, pose.z_m, roll, pitch, &scan);
		output(seq++, pose, att, yaw, scan);
		last_out = now;
	}
}

K_THREAD_STACK_DEFINE(tof_stack, 4096);
struct k_thread tof_thread_data;
bool started;

} // namespace

extern "C" void il_tof_start(void)
{
	if (started) {
		return;
	}
	started = true;
	k_thread_create(&tof_thread_data, tof_stack, K_THREAD_STACK_SIZEOF(tof_stack), tof_thread,
			NULL, NULL, NULL, 8, 0, K_NO_WAIT);
	k_thread_name_set(&tof_thread_data, "il_tof");
}

#endif /* CONFIG_IL_TOF */
