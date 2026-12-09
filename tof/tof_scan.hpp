#pragma once

/*
 * Forward obstacle scan from a VL53L7CX (8x8 zones, 60 x 60 deg field of view).
 *
 * One frame of 64 distances becomes a horizontal "scan" of 8 sectors, 7.5 deg each, from
 * +30 deg (left) to -30 deg (right) of the vehicle's heading:
 *
 *   obstacle_m[k]  horizontal distance to the nearest obstacle in sector k, 0 = none seen
 *   free_m[k]      the sector is free up to this horizontal distance, 0 = unknown
 *
 * Every zone is a ray from the sensor. The ray is turned by the mounting tilt of the sensor
 * and by the roll / pitch of the vehicle (drone; 0 for the car), so the scan is level with
 * the floor. A return is an obstacle only if its height above the floor is between
 * min_height_m and max_height_m: the floor (a drone that pitches forward sees it in the
 * lower rows; a low car sees it at a few meters) and the ceiling are not obstacles, they
 * only tell that the ray was free up to there. A zone without a target means: free up to
 * the range limit (or to where the ray leaves the height band).
 *
 * The heading (yaw) is NOT applied here: the scan is relative to the vehicle. The map
 * server turns it with the yaw of the drone (flight controller) or the driving direction
 * of the car.
 *
 * Frames (right-handed): x forward, y left, z up. Roll > 0 = right side down, pitch > 0 =
 * nose up (ArduPilot ATTITUDE convention).
 *
 * Portable C++ (no Zephyr), tested on a PC: test_tof_scan.cpp.
 */

#include <stdint.h>

namespace TofScan {

constexpr int RES = 8;              // zones per row / column
constexpr int ZONES = RES * RES;    // 64
constexpr int SECTORS = 8;
constexpr float FOV_DEG = 60.0f;    // VL53L7CX: 60 x 60 deg (90 deg diagonal)
constexpr float SECTOR_DEG = FOV_DEG / SECTORS;

struct Config {
    float mount_pitch_deg = 0.0f;   // sensor tilted up (> 0) or down (< 0) on the frame
    float sensor_dz_m = 0.0f;       // sensor height minus the height of the position (antenna)
    float min_height_m = 0.12f;     // returns lower than this above the floor = floor
    float max_height_m = 2.20f;     // returns higher than this = ceiling / lamps
    float min_range_m = 0.08f;      // closer returns = own frame / propellers: ignored
    float max_range_m = 3.5f;       // VL53L7CX limit (less on dark targets)
    bool flip_h = false;            // zone columns mirrored (left <-> right)
    bool flip_v = false;            // zone rows mirrored (up <-> down)
    bool radial = true;             // distance along the ray (true) or along the axis (false)
};

/* One zone from the ULD driver. */
struct Zone {
    int16_t distance_mm;
    uint8_t status;      // target_status, 5 and 9 = valid
    uint8_t nb_targets;  // 0 = no target in this zone
};

struct Scan {
    float obstacle_m[SECTORS];
    float free_m[SECTORS];
    int obstacle_zones;  // zones that were obstacles (all sectors)
    int floor_zones;     // zones that hit the floor
    int valid_zones;     // zones with a usable answer (target or clear)
};

/* Bearing of the center of sector k, degrees, left positive (+26.25 ... -26.25). */
float sector_bearing_deg(int k);

/* Zone index i = row * 8 + col as delivered by the driver -> direction in the sensor frame
 * (unit vector, x along the sensor axis). Applies flip_h / flip_v. */
void zone_direction(const Config& cfg, int i, float out[3]);

/*
 * @param z_m       height of the position (antenna) above the floor
 * @param roll_rad, pitch_rad  attitude of the vehicle (0, 0 for the car)
 */
void process(const Config& cfg, const Zone zones[ZONES], float z_m, float roll_rad,
             float pitch_rad, Scan* out);

inline bool target_valid(uint8_t status) { return status == 5 || status == 9; }

} // namespace TofScan
