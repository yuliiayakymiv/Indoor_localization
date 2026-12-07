// PC test of the forward ToF scan (no board needed):
//   g++ -std=c++17 -O2 -I. test_tof_scan.cpp tof_scan.cpp -o test_tof_scan && ./test_tof_scan
//
// A small simulated room: floor at z = 0, ceiling at 2.6 m, boxes standing on the floor.
// The VL53L7CX is ray-cast zone by zone (with noise and a range limit), the frame goes
// through TofScan::process(), and the sectors are compared with the truth.

#include <math.h>
#include <stdio.h>
#include <random>
#include <vector>

#include "tof_scan.hpp"

using namespace TofScan;

static int failures = 0;
static void check(bool ok, const char* what) {
    printf("  [%s] %s\n", ok ? " OK " : "FAIL", what);
    if (!ok) failures++;
}

static std::mt19937 rng(7);
static float gauss(float s) { std::normal_distribution<float> n(0.0f, s); return n(rng); }

struct Box { float x0, x1, y0, y1, z0, z1; };  // axis-aligned, vehicle frame (x fwd, y left)

struct World {
    float ceiling = 2.6f;
    std::vector<Box> boxes;
};

constexpr float DEG = 3.14159265f / 180.0f;

static void rot_level(float roll, float pitch, const float v[3], float o[3]) {
    const float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
    const float y1 = cr * v[1] - sr * v[2], z1 = sr * v[1] + cr * v[2];
    o[0] = cp * v[0] - sp * z1;
    o[1] = y1;
    o[2] = sp * v[0] + cp * z1;
}

// distance along the ray from p in direction d (level frame) to the first surface
static float raycast(const World& w, const float p[3], const float d[3]) {
    float best = 1e9f;
    if (d[2] < -1e-6f) best = std::min(best, -p[2] / d[2]);                 // floor
    if (d[2] > 1e-6f) best = std::min(best, (w.ceiling - p[2]) / d[2]);     // ceiling
    for (const Box& b : w.boxes) {
        float tmin = 0.0f, tmax = 1e9f;
        const float lo[3] = {b.x0, b.y0, b.z0}, hi[3] = {b.x1, b.y1, b.z1};
        bool hit = true;
        for (int a = 0; a < 3 && hit; a++) {
            if (fabsf(d[a]) < 1e-9f) {
                if (p[a] < lo[a] || p[a] > hi[a]) hit = false;
                continue;
            }
            float t0 = (lo[a] - p[a]) / d[a], t1 = (hi[a] - p[a]) / d[a];
            if (t0 > t1) std::swap(t0, t1);
            tmin = std::max(tmin, t0);
            tmax = std::min(tmax, t1);
            if (tmin > tmax) hit = false;
        }
        if (hit && tmin > 0.0f) best = std::min(best, tmin);
    }
    return best;
}

// Simulated sensor frame. The sensor is at height z + cfg.sensor_dz_m.
static void simulate(const Config& cfg, const World& w, float z, float roll, float pitch,
                     Zone zones[ZONES], float noise = 0.02f) {
    const float p[3] = {0.0f, 0.0f, z + cfg.sensor_dz_m};
    for (int i = 0; i < ZONES; i++) {
        float ds[3], db[3], d[3];
        zone_direction(cfg, i, ds);
        rot_level(0.0f, cfg.mount_pitch_deg * DEG, ds, db);
        rot_level(roll, pitch, db, d);
        float t = raycast(w, p, d);
        if (t > 3.5f) {  // out of range: no target
            zones[i] = {0, 255, 0};
        } else {
            float meas = t + gauss(noise);
            if (!cfg.radial) meas *= ds[0];
            zones[i] = {(int16_t)lroundf(meas * 1000.0f), 5, 1};
        }
    }
}

// a flat wall at distance `wall` across the whole view: the horizontal distance in a sector
// is wall / cos(bearing), so compare the forward component
static bool sees_wall(const Scan& s, float wall, float tol) {
    for (int k = 0; k < SECTORS; k++) {
        const float fwd = s.obstacle_m[k] * cosf(sector_bearing_deg(k) * DEG);
        if (s.obstacle_m[k] == 0.0f || fabsf(fwd - wall) > tol) return false;
    }
    return true;
}

static void print_scan(const Scan& s) {
    printf("     sector:  ");
    for (int k = 0; k < SECTORS; k++) printf("%+6.1f ", sector_bearing_deg(k));
    printf("\n     obstacle:");
    for (int k = 0; k < SECTORS; k++) printf("%6.2f ", s.obstacle_m[k]);
    printf("\n     free:    ");
    for (int k = 0; k < SECTORS; k++) printf("%6.2f ", s.free_m[k]);
    printf("\n");
}

int main() {
    Scan s;
    Zone z[ZONES];

    printf("1. Car (sensor 0.20 m above the floor), wall 2.0 m ahead\n");
    {
        Config cfg;
        cfg.sensor_dz_m = 0.0f;
        World w;
        w.boxes.push_back({2.0f, 2.3f, -5.0f, 5.0f, 0.0f, 2.6f});
        simulate(cfg, w, 0.20f, 0.0f, 0.0f, z);
        process(cfg, z, 0.20f, 0.0f, 0.0f, &s);
        print_scan(s);
        check(sees_wall(s, 2.0f, 0.12f), "every sector sees the wall at 2.0 m");
        check(s.floor_zones > 0, "the lower rows hit the floor and are not obstacles");
    }

    printf("2. Car, empty room ahead (nothing within 3.5 m)\n");
    {
        Config cfg;
        World w;
        simulate(cfg, w, 0.20f, 0.0f, 0.0f, z);
        process(cfg, z, 0.20f, 0.0f, 0.0f, &s);
        print_scan(s);
        bool none = true, free = true;
        for (int k = 0; k < SECTORS; k++) {
            none = none && s.obstacle_m[k] == 0.0f;
            free = free && s.free_m[k] > 0.4f;
        }
        check(none, "no obstacles (floor and ceiling are not obstacles)");
        check(free, "every sector is known to be free for some distance");
    }

    printf("3. Car, box 0.4 m high on the left at 1.2 m\n");
    {
        Config cfg;
        World w;
        w.boxes.push_back({1.2f, 1.6f, 0.15f, 0.9f, 0.0f, 0.4f});
        simulate(cfg, w, 0.20f, 0.0f, 0.0f, z);
        process(cfg, z, 0.20f, 0.0f, 0.0f, &s);
        print_scan(s);
        // the box spans bearings atan(0.15/1.2)=7 deg .. atan(0.9/1.2)=37 deg -> left sectors
        check(s.obstacle_m[0] > 0.0f && fabsf(s.obstacle_m[0] - 1.25f) < 0.25f,
              "leftmost sector: box at ~1.2 m");
        check(s.obstacle_m[2] > 0.0f, "sector +11 deg: box");
        bool right_clear = true;
        for (int k = 4; k < SECTORS; k++) right_clear = right_clear && s.obstacle_m[k] == 0.0f;
        check(right_clear, "right half: no obstacle");
    }

    printf("4. Drone at 1.2 m pitched 15 deg nose down (flying forward), wall at 2.5 m\n");
    {
        Config cfg;
        World w;
        w.boxes.push_back({2.5f, 2.8f, -5.0f, 5.0f, 0.0f, 2.6f});
        const float pitch = -15.0f * DEG;
        simulate(cfg, w, 1.2f, 0.0f, pitch, z);
        process(cfg, z, 1.2f, 0.0f, pitch, &s);
        print_scan(s);
        check(sees_wall(s, 2.5f, 0.15f), "wall at 2.5 m in every sector, despite the pitch");
        check(s.floor_zones > 0, "floor seen in the lower rows, not reported as an obstacle");
    }

    printf("5. Same drone but the pitch is NOT compensated (shows why the attitude is needed)\n");
    {
        Config cfg;
        World w;  // empty room
        const float pitch = -25.0f * DEG;
        simulate(cfg, w, 1.0f, 0.0f, pitch, z);
        Scan wrong;
        process(cfg, z, 1.0f, 0.0f, 0.0f, &wrong);
        process(cfg, z, 1.0f, 0.0f, pitch, &s);
        int wrong_obs = 0, right_obs = 0;
        for (int k = 0; k < SECTORS; k++) {
            wrong_obs += wrong.obstacle_m[k] > 0.0f;
            right_obs += s.obstacle_m[k] > 0.0f;
        }
        printf("     sectors with a (false) obstacle: uncompensated %d, compensated %d\n",
               wrong_obs, right_obs);
        check(wrong_obs > 0 && right_obs == 0, "attitude compensation removes the floor");
    }

    printf("6. Drone rolled 20 deg right, pole 0.3 m wide 1.5 m ahead, slightly right\n");
    {
        Config cfg;
        World w;
        w.boxes.push_back({1.5f, 1.8f, -0.45f, -0.15f, 0.0f, 2.6f});
        const float roll = 20.0f * DEG;
        simulate(cfg, w, 1.0f, roll, 0.0f, z);
        process(cfg, z, 1.0f, roll, 0.0f, &s);
        print_scan(s);
        // pole at bearings -5.7 .. -16.7 deg -> sectors 4 (-3.75) .. 5/6
        check(s.obstacle_m[5] > 0.0f && fabsf(s.obstacle_m[5] - 1.55f) < 0.2f,
              "pole in sector -11 deg at ~1.5 m");
        check(s.obstacle_m[0] == 0.0f && s.obstacle_m[1] == 0.0f, "left side clear");
    }

    printf("7. Sensor tilted up 10 deg on the car (mounting), wall at 1.5 m\n");
    {
        Config cfg;
        cfg.mount_pitch_deg = 10.0f;
        World w;
        w.boxes.push_back({1.5f, 1.8f, -5.0f, 5.0f, 0.0f, 2.6f});
        simulate(cfg, w, 0.15f, 0.0f, 0.0f, z);
        process(cfg, z, 0.15f, 0.0f, 0.0f, &s);
        print_scan(s);
        check(sees_wall(s, 1.5f, 0.12f), "wall at 1.5 m with the mounting tilt");
    }

    printf("8. Axis (not radial) distances, wall at 2.0 m\n");
    {
        Config cfg;
        cfg.radial = false;
        World w;
        w.boxes.push_back({2.0f, 2.3f, -5.0f, 5.0f, 0.0f, 2.6f});
        simulate(cfg, w, 0.3f, 0.0f, 0.0f, z);
        process(cfg, z, 0.3f, 0.0f, 0.0f, &s);
        print_scan(s);
        check(sees_wall(s, 2.0f, 0.12f), "wall at 2.0 m");
    }

    printf("9. Propeller in the corner zones (5 cm) is ignored\n");
    {
        Config cfg;
        World w;
        simulate(cfg, w, 1.0f, 0.0f, 0.0f, z);
        z[0] = {50, 5, 1};
        z[7] = {40, 5, 1};
        process(cfg, z, 1.0f, 0.0f, 0.0f, &s);
        bool none = true;
        for (int k = 0; k < SECTORS; k++) none = none && s.obstacle_m[k] == 0.0f;
        check(none, "no obstacle from the propeller zones");
    }

    printf("10. Invalid statuses give no information\n");
    {
        Config cfg;
        for (int i = 0; i < ZONES; i++) z[i] = {1500, 4, 1};
        process(cfg, z, 1.0f, 0.0f, 0.0f, &s);
        bool unknown = true;
        for (int k = 0; k < SECTORS; k++)
            unknown = unknown && s.obstacle_m[k] == 0.0f && s.free_m[k] == 0.0f;
        check(unknown && s.valid_zones == 0, "all sectors unknown");
    }

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures,
           failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
