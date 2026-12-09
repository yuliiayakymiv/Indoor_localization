#pragma once

/*
 * State of the mobile node shared between the main thread (ranging, position) and the
 * helper threads (ToF sensor, BLE telemetry). Implemented in main.c.
 */

#include <stdbool.h>
#include <stdint.h>

#include "trilat_bridge.h"

#ifdef __cplusplus
extern "C" {
#endif

struct il_pose {
	bool valid;          /* last position was OK */
	float x_m, y_m, z_m; /* beacon frame, z above the floor */
	int64_t t_ms;        /* uptime of that position */
	enum il_mode mode;
};

/* Latest position (thread safe copy). */
void il_pose_get(struct il_pose *out);

/* Prints "$<body>*<checksum>" on the console, whole lines (thread safe). */
void il_print_nmea(const char *body);

/* Compass bearing of the beacon x axis (IL_B1 -> IL_B2), degrees clockwise from north. */
int il_frame_bearing_deg(void);

#ifdef __cplusplus
}
#endif
