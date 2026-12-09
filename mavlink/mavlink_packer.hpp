#pragma once

#include <math.h>
#include <stdint.h>
#include "trilateration.hpp"

// Input: our beacon frame (x from IL_B1 to IL_B2, y counter-clockwise, z up = right-handed).
// Output: MAVLink local NED-style frame, also right-handed: (x, -y, -z).
// (Only negating z would give a left-handed frame, which the flight controller's EKF cannot
// align with its own axes.)
namespace MavlinkPacker {

constexpr uint16_t MAVLINK_PACKET_MAX = 280;

uint16_t pack_heartbeat(uint8_t* buf);
uint16_t pack_vision_position(const Point3D& p, uint64_t time_usec, uint8_t* buf);
// Same, with the position uncertainty (1-sigma, meters) in the covariance; the attitude part
// is marked as unknown (we do not measure it).
uint16_t pack_vision_position(const Point3D& p, uint64_t time_usec, float sigma_xy_m,
                              float sigma_z_m, uint8_t* buf);
uint16_t pack_local_position(const Point3D& p, uint32_t time_boot_ms, uint8_t* buf);

// Compass bearing of our x axis (IL_B1 -> IL_B2), degrees clockwise from (magnetic) north.
// ArduPilot's EKF takes VISION_POSITION_ESTIMATE as North / East / Down when the yaw comes
// from the compass, so the beacon frame must be turned to north. 0 = x points north
// (the old behaviour: N = x, E = -y). Measure it with a phone compass along B1 -> B2.
void set_frame_bearing_deg(float deg);
float frame_bearing_deg();

// Our frame -> NED with a given bearing of our x axis.
//   x axis -> bearing B:      (cos B, sin B) in (N, E)
//   y axis -> bearing B - 90: (sin B, -cos B)
inline Point3D to_ned(const Point3D& p, float bearing_deg) {
    const float b = bearing_deg * 3.14159265f / 180.0f;
    const float c = cosf(b), s = sinf(b);
    return {c * p.x + s * p.y, s * p.x - c * p.y, -p.z};
}

// Our frame -> NED with the bearing set by set_frame_bearing_deg() (0 by default).
inline Point3D to_ned(const Point3D& p) { return to_ned(p, frame_bearing_deg()); }

}
