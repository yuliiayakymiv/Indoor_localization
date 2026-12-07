#include "tof_scan.hpp"

#include <math.h>

namespace TofScan {

namespace {

constexpr float DEG = 3.14159265f / 180.0f;

/* v = Ry(-pitch) * Rx(roll) * v  (body -> level frame, x forward, y left, z up).
 * Rx(+roll) lifts the left side (y towards z) = right side down; Ry(-pitch) lifts x. */
void body_to_level(float roll, float pitch, const float v[3], float out[3]) {
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    // Rx(roll)
    const float x1 = v[0];
    const float y1 = cr * v[1] - sr * v[2];
    const float z1 = sr * v[1] + cr * v[2];
    // Ry(-pitch): x' = cos*x - sin(-p)*... written out for angle a = -pitch:
    //   x' =  cos(a) x + sin(a) z,  z' = -sin(a) x + cos(a) z
    out[0] = cp * x1 - sp * z1;
    out[1] = y1;
    out[2] = sp * x1 + cp * z1;
}

} // namespace

float sector_bearing_deg(int k) {
    return FOV_DEG / 2.0f - SECTOR_DEG * (k + 0.5f);
}

void zone_direction(const Config& cfg, int i, float out[3]) {
    int row = i / RES;
    int col = i % RES;
    if (cfg.flip_h) col = RES - 1 - col;
    if (cfg.flip_v) row = RES - 1 - row;
    const float zone_deg = FOV_DEG / RES;
    const float az = (3.5f - col) * zone_deg * DEG;  // col 0 = left
    const float el = (3.5f - row) * zone_deg * DEG;  // row 0 = up
    const float x = 1.0f, y = tanf(az), z = tanf(el);
    const float n = sqrtf(x * x + y * y + z * z);
    out[0] = x / n;
    out[1] = y / n;
    out[2] = z / n;
}

void process(const Config& cfg, const Zone zones[ZONES], float z_m, float roll_rad,
             float pitch_rad, Scan* out) {
    for (int k = 0; k < SECTORS; k++) {
        out->obstacle_m[k] = 0.0f;
        out->free_m[k] = 0.0f;
    }
    out->obstacle_zones = 0;
    out->floor_zones = 0;
    out->valid_zones = 0;

    const float h0 = z_m + cfg.sensor_dz_m;  // sensor height above the floor
    const float tilt = cfg.mount_pitch_deg * DEG;

    for (int i = 0; i < ZONES; i++) {
        float d_sensor[3], d_body[3], d[3];
        zone_direction(cfg, i, d_sensor);
        // mounting tilt: the sensor is pitched up by `tilt` on the frame
        body_to_level(0.0f, tilt, d_sensor, d_body);
        body_to_level(roll_rad, pitch_rad, d_body, d);

        const float horiz = sqrtf(d[0] * d[0] + d[1] * d[1]);
        if (horiz < 0.2f) {
            continue;  // looking (almost) straight up or down: no horizontal information
        }
        const float bearing = atan2f(d[1], d[0]) / DEG;
        int k = (int)floorf((FOV_DEG / 2.0f - bearing) / SECTOR_DEG);
        if (k < 0 || k >= SECTORS) {
            continue;  // turned out of the 60 deg window by a large roll
        }

        const Zone& zn = zones[i];
        const bool has_target = zn.nb_targets > 0 && target_valid(zn.status);

        if (has_target) {
            float t = zn.distance_mm / 1000.0f;
            if (!cfg.radial) {
                t = t / d_sensor[0];  // distance along the axis -> along the ray
            }
            if (t < cfg.min_range_m) {
                continue;  // own frame / propellers
            }
            if (t > cfg.max_range_m) {
                continue;
            }
            out->valid_zones++;
            const float h = h0 + t * d[2];
            const float r = t * horiz;
            if (h < cfg.min_height_m || h > cfg.max_height_m) {
                // floor or ceiling: the ray was free up to there
                if (h < cfg.min_height_m) out->floor_zones++;
                if (r > out->free_m[k]) out->free_m[k] = r;
            } else {
                out->obstacle_zones++;
                if (out->obstacle_m[k] == 0.0f || r < out->obstacle_m[k]) {
                    out->obstacle_m[k] = r;
                }
            }
        } else if (zn.nb_targets == 0) {
            // nothing within range: free along the ray until the range limit, or until the
            // ray leaves the height band (it would have seen the floor / ceiling there)
            out->valid_zones++;
            float t = cfg.max_range_m;
            if (d[2] < -1e-3f) {
                const float t_floor = (h0 - cfg.min_height_m) / -d[2];
                if (t_floor < t) t = t_floor;
            } else if (d[2] > 1e-3f) {
                const float t_ceil = (cfg.max_height_m - h0) / d[2];
                if (t_ceil < t) t = t_ceil;
            }
            if (t > 0.0f) {
                const float r = t * horiz;
                if (r > out->free_m[k]) out->free_m[k] = r;
            }
        }
        // a target with a bad status: no information
    }

    // free space ends at the nearest obstacle of the sector
    for (int k = 0; k < SECTORS; k++) {
        if (out->obstacle_m[k] > 0.0f) {
            out->free_m[k] = out->obstacle_m[k];
        }
    }
}

} // namespace TofScan
