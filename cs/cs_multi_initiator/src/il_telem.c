/*
 * BLE telemetry of the mobile node, see il_telem.h.
 */

#include "il_telem.h"

#if defined(CONFIG_IL_BLE_TELEMETRY)

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/logging/log.h>

#include "il_app.h"

LOG_MODULE_REGISTER(il_telem, LOG_LEVEL_INF);

#define HDR_LEN   4   /* 'I' 'L' type seq */
#define MAX_FRAME 26
#define COMPANY_ID 0xFFFF

struct frame {
	uint8_t len; /* 0 = nothing to send */
	uint8_t data[MAX_FRAME];
};

static K_MUTEX_DEFINE(lock);
static struct frame pos_frame, tof_frame, obs_frame;
static uint8_t seq[4];
static bool started;

/* advertisement payload: company id + frame */
static uint8_t mfg[2 + MAX_FRAME];
static struct bt_data ad[] = {
	BT_DATA(BT_DATA_MANUFACTURER_DATA, mfg, 0),
};

static void put_header(struct frame *f, enum il_telem_type type)
{
	f->data[0] = 'I';
	f->data[1] = 'L';
	f->data[2] = (uint8_t)type;
	f->data[3] = seq[type]++;
}

static uint8_t to_2cm(int32_t mm)
{
	if (mm <= 0) {
		return 0;
	}
	return (uint8_t)CLAMP((mm + 10) / 20, 1, 255);
}

void il_telem_pos(uint32_t t_ms, int32_t x_mm, int32_t y_mm, int32_t z_mm, uint8_t status,
		  uint8_t mode, uint8_t surface, int32_t laser_h_mm)
{
	k_mutex_lock(&lock, K_FOREVER);
	struct frame *f = &pos_frame;
	uint8_t *p = &f->data[HDR_LEN];

	put_header(f, IL_TELEM_POS);
	sys_put_le32(t_ms, p);
	sys_put_le16((uint16_t)(int16_t)CLAMP(x_mm, INT16_MIN, INT16_MAX), p + 4);
	sys_put_le16((uint16_t)(int16_t)CLAMP(y_mm, INT16_MIN, INT16_MAX), p + 6);
	sys_put_le16((uint16_t)(int16_t)CLAMP(z_mm, INT16_MIN, INT16_MAX), p + 8);
	p[10] = status;
	p[11] = mode;
	p[12] = surface;
	sys_put_le16((uint16_t)CLAMP(laser_h_mm, 0, UINT16_MAX), p + 13);
	sys_put_le16((uint16_t)il_frame_bearing_deg(), p + 15);
	f->len = HDR_LEN + 17;
	k_mutex_unlock(&lock);
}

void il_telem_obs(uint32_t t_ms, int32_t x_mm, int32_t y_mm, int32_t h_mm)
{
	k_mutex_lock(&lock, K_FOREVER);
	struct frame *f = &obs_frame;
	uint8_t *p = &f->data[HDR_LEN];

	put_header(f, IL_TELEM_OBS);
	sys_put_le32(t_ms, p);
	sys_put_le16((uint16_t)(int16_t)CLAMP(x_mm, INT16_MIN, INT16_MAX), p + 4);
	sys_put_le16((uint16_t)(int16_t)CLAMP(y_mm, INT16_MIN, INT16_MAX), p + 6);
	sys_put_le16((uint16_t)CLAMP(h_mm, 0, UINT16_MAX), p + 8);
	f->len = HDR_LEN + 10;
	k_mutex_unlock(&lock);
}

void il_telem_tof(int32_t x_mm, int32_t y_mm, int16_t yaw_cdeg, const int32_t obstacle_mm[8],
		  const int32_t free_mm[8])
{
	k_mutex_lock(&lock, K_FOREVER);
	struct frame *f = &tof_frame;
	uint8_t *p = &f->data[HDR_LEN];

	put_header(f, IL_TELEM_TOF);
	sys_put_le16((uint16_t)(int16_t)CLAMP(x_mm, INT16_MIN, INT16_MAX), p);
	sys_put_le16((uint16_t)(int16_t)CLAMP(y_mm, INT16_MIN, INT16_MAX), p + 2);
	sys_put_le16((uint16_t)yaw_cdeg, p + 4);
	for (int k = 0; k < 8; k++) {
		p[6 + 2 * k] = to_2cm(obstacle_mm[k]);
		p[7 + 2 * k] = to_2cm(free_mm[k]);
	}
	f->len = HDR_LEN + 22;
	k_mutex_unlock(&lock);
}

/* Every 100 ms the next frame goes into the advertisement: POS, TOF, POS, OBS (if an obstacle
 * was reported in the last 3 s) ... An advertising event every 50-60 ms carries each frame at
 * least once; the Pi does not need every frame (the newest one wins). */
static void rotate(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(rotate_work, rotate);

static void rotate(struct k_work *work)
{
	static uint32_t step;
	static int64_t obs_until;
	static uint8_t last_obs_seq = 0xFF;
	struct frame f = {0};

	ARG_UNUSED(work);
	k_mutex_lock(&lock, K_FOREVER);
	if (obs_frame.len && obs_frame.data[3] != last_obs_seq) {
		last_obs_seq = obs_frame.data[3];
		obs_until = k_uptime_get() + 3000;
	}
	switch (step++ % 4) {
	case 0:
	case 2:
		f = pos_frame;
		break;
	case 1:
		f = tof_frame;
		break;
	case 3:
		f = (k_uptime_get() < obs_until) ? obs_frame : tof_frame;
		break;
	}
	if (f.len == 0) {
		f = pos_frame;
	}
	k_mutex_unlock(&lock);

	if (f.len > 0) {
		sys_put_le16(COMPANY_ID, mfg);
		memcpy(&mfg[2], f.data, f.len);
		ad[0].data_len = 2 + f.len;
		int err = bt_le_adv_update_data(ad, ARRAY_SIZE(ad), NULL, 0);

		if (err) {
			LOG_WRN("adv update failed (err %d)", err);
		}
	}
	k_work_schedule(&rotate_work, K_MSEC(100));
}

void il_telem_start(void)
{
	/* non-connectable, non-scannable, 50..60 ms */
	static const struct bt_le_adv_param param =
		BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_NONE, 80, 96, NULL);
	int err;

	if (started) {
		return;
	}
	sys_put_le16(COMPANY_ID, mfg);
	mfg[2] = 'I';
	mfg[3] = 'L';
	mfg[4] = 0;
	mfg[5] = 0;
	ad[0].data_len = 6;

	err = bt_le_adv_start(&param, ad, ARRAY_SIZE(ad), NULL, 0);
	if (err) {
		LOG_ERR("BLE telemetry: advertising failed (err %d)", err);
		return;
	}
	started = true;
	k_work_schedule(&rotate_work, K_MSEC(100));
	LOG_INF("BLE telemetry on (position, obstacles, ToF scan for the Raspberry Pi)");
}

#endif /* CONFIG_IL_BLE_TELEMETRY */
