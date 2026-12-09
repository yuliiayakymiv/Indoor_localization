// PC unit test for ImuNav::Filter (no Zephyr needed):
//   g++ -std=c++17 -O2 -Wall -Wextra -I. test_imu_nav.cpp imu_nav.cpp -o test_imu_nav
//   ./test_imu_nav

#include <math.h>
#include <stdio.h>
#include <random>

#include "imu_nav.hpp"

static int failures = 0;

static void check(bool ok, const char* what) {
    printf("  [%s] %s\n", ok ? " OK " : "FAIL", what);
    if (!ok) failures++;
}

static constexpr float DEG2RAD = 3.14159265f / 180.0f;

// Convert world NED linear acceleration (a_n, a_e, a_d) into specific force in body (FRD) frame.
static void ned_accel_to_body_force(float a_n, float a_e, float a_d,
                                    float roll, float pitch, float yaw,
                                    float& ax_b, float& ay_b, float& az_b) {
    // Specific force in NED = a_ned - [0, 0, g]
    const float fn = a_n;
    const float fe = a_e;
    const float fd = a_d - ImuNav::GRAVITY_MS2;

    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw), sy = sinf(yaw);

    // Transpose of body_accel_to_ned rotation matrix (R_n^b = (R_b^n)^T)
    ax_b = (cp * cy) * fn + (cp * sy) * fe + (-sp) * fd;
    ay_b = (sr * sp * cy - cr * sy) * fn + (sr * sp * sy + cr * cy) * fe + (sr * cp) * fd;
    az_b = (cr * sp * cy + sr * sy) * fn + (cr * sp * sy - sr * cy) * fe + (cr * cp) * fd;
}

int main() {
    printf("Testing ImuNav...\n");

    // 1. Gravity cancellation at various attitudes
    {
        struct Pose { float r_deg, p_deg, y_deg; const char* name; };
        const Pose poses[] = {
            {  0.0f,  0.0f,   0.0f, "level"},
            {  0.0f, 20.0f,   0.0f, "pitch +20"},
            {-25.0f,  0.0f,   0.0f, "roll -25"},
            {  0.0f,  0.0f, 135.0f, "yaw 135"},
            {-18.0f, 14.0f, 230.0f, "combined tilt"},
        };
        float max_err = 0.0f;
        for (const auto& p : poses) {
            float ax_b, ay_b, az_b;
            ned_accel_to_body_force(0.0f, 0.0f, 0.0f,
                                    p.r_deg * DEG2RAD, p.p_deg * DEG2RAD, p.y_deg * DEG2RAD,
                                    ax_b, ay_b, az_b);
            float an, ae, ad;
            ImuNav::body_accel_to_ned(ax_b, ay_b, az_b,
                                      p.r_deg * DEG2RAD, p.p_deg * DEG2RAD, p.y_deg * DEG2RAD,
                                      an, ae, ad);
            float err = sqrtf(an * an + ae * ae + ad * ad);
            if (err > max_err) max_err = err;
        }
        printf("    max gravity cancellation residual = %.6f m/s^2\n", max_err);
        check(max_err < 1e-4f, "1. gravity cancellation < 1e-4 m/s^2 across attitudes");
    }

    // 2. ned_to_beacon roundtrip against MavlinkPacker::to_ned
    {
        const float bearings[] = {0.0f, 37.0f, 90.0f, 215.0f};
        const Point3D pts[] = {{1.2f, 2.3f, 1.4f}, {-0.5f, 3.1f, 0.2f}, {0.0f, 0.0f, 0.0f}};
        float max_err = 0.0f;
        for (float brg : bearings) {
            const float b = brg * DEG2RAD;
            const float c = cosf(b), s = sinf(b);
            for (const auto& pt : pts) {
                const float n = c * pt.x + s * pt.y;
                const float e = s * pt.x - c * pt.y;
                const float d = -pt.z;
                float rx, ry, rz;
                ImuNav::ned_to_beacon(n, e, d, brg, rx, ry, rz);
                float err = sqrtf((rx - pt.x) * (rx - pt.x) +
                                  (ry - pt.y) * (ry - pt.y) +
                                  (rz - pt.z) * (rz - pt.z));
                if (err > max_err) max_err = err;
            }
        }
        printf("    max ned_to_beacon roundtrip error = %.6f m\n", max_err);
        check(max_err < 1e-5f, "2. ned_to_beacon roundtrip < 1e-5 m");
    }

    // 3. Passthrough without IMU
    {
        ImuNav::Filter f;
        f.set_bearing_deg(42.0f);
        Point3D p1 = {1.25f, 2.40f, 1.10f};
        f.update_ble(p1, 0.12f, 1.0);
        ImuNav::State s1 = f.state(1.0);
        Point3D p2 = {1.65f, 2.10f, 1.20f};
        f.update_ble(p2, 0.15f, 2.5);
        ImuNav::State s2 = f.state(2.5);
        bool ok = s1.valid && !s1.imu_fresh &&
                  fabsf(s1.pos.x - p1.x) < 1e-5f && fabsf(s1.pos.y - p1.y) < 1e-5f &&
                  s2.valid && fabsf(s2.pos.x - p2.x) < 1e-5f && fabsf(s2.pos.y - p2.y) < 1e-5f;
        check(ok, "3. passthrough without IMU returns exact BLE position");
    }

    // 4. Moving trajectory (20 Hz IMU + 1.5 s BLE fixes vs sample-and-hold BLE)
    {
        ImuNav::Filter f;
        f.set_bearing_deg(30.0f);
        const float b = 30.0f * DEG2RAD;
        const float cb = cosf(b), sb = sinf(b);

        std::mt19937 rng(123);
        std::normal_distribution<float> ble_noise(0.0f, 0.08f);
        std::normal_distribution<float> imu_noise(0.0f, 0.04f);

        const float w = 0.5f;
        const float rx = 0.8f, ry = 0.6f;
        auto truth_pos = [&](double t) -> Point3D {
            return {1.5f + rx * sinf(w * (float)t),
                    1.5f + ry * cosf(w * (float)t),
                    1.2f};
        };
        auto truth_acc_beacon = [&](double t) -> Point3D {
            return {-rx * w * w * sinf(w * (float)t),
                    -ry * w * w * cosf(w * (float)t),
                    0.0f};
        };

        Point3D ble_hold = truth_pos(0.0);
        double se_imu = 0.0, se_hold = 0.0;
        int n = 0;

        for (int step = 0; step <= 800; ++step) {
            const double t = step * 0.05; // 20 Hz
            const Point3D p_true = truth_pos(t);
            const Point3D a_bcn = truth_acc_beacon(t);

            // Beacon -> NED accel (self-inverse of to_ned)
            const float an = cb * a_bcn.x + sb * a_bcn.y;
            const float ae = sb * a_bcn.x - cb * a_bcn.y;
            const float ad = -a_bcn.z;

            const float roll = 0.1f * sinf(0.5f * (float)t);
            const float pitch = -0.1f * cosf(0.5f * (float)t);
            const float yaw = 0.5f + 0.3f * sinf(0.2f * (float)t);

            float ax_b, ay_b, az_b;
            ned_accel_to_body_force(an, ae, ad, roll, pitch, yaw, ax_b, ay_b, az_b);
            f.predict_imu(ax_b + imu_noise(rng), ay_b + imu_noise(rng), az_b + imu_noise(rng),
                          roll, pitch, yaw, t);

            if (step % 30 == 0) { // every 1.5 s
                Point3D p_meas = {p_true.x + ble_noise(rng), p_true.y + ble_noise(rng), p_true.z};
                ble_hold = p_meas;
                f.update_ble(p_meas, 0.10f, t);
            }

            if (step >= 90) { // after initial 4.5 s settle
                ImuNav::State st = f.state(t);
                float dx_i = st.pos.x - p_true.x, dy_i = st.pos.y - p_true.y;
                float dx_h = ble_hold.x - p_true.x, dy_h = ble_hold.y - p_true.y;
                se_imu += dx_i * dx_i + dy_i * dy_i;
                se_hold += dx_h * dx_h + dy_h * dy_h;
                n++;
            }
        }
        const float rms_imu = sqrtf((float)(se_imu / n));
        const float rms_hold = sqrtf((float)(se_hold / n));
        printf("    moving RMS: IMU-fused = %.3f m vs sample-and-hold BLE = %.3f m\n",
               rms_imu, rms_hold);
        check(rms_imu < rms_hold,
              "4. moving trajectory: IMU-fused RMS is lower than BLE hold");
    }

    // 5. Accelerometer bias convergence (+0.3 m/s^2 constant X bias, stationary)
    {
        ImuNav::Filter f;
        f.set_bearing_deg(0.0f);
        const Point3D p_true = {1.0f, 1.0f, 1.0f};
        float max_late_err = 0.0f;

        for (int step = 0; step <= 2400; ++step) { // 120 s at 20 Hz
            const double t = step * 0.05;
            // Level yaw=0 -> NED accel = (+0.3, 0, 0), body force = (+0.3, 0, -g)
            f.predict_imu(0.3f, 0.0f, -ImuNav::GRAVITY_MS2, 0.0f, 0.0f, 0.0f, t);
            if (step % 30 == 0) {
                f.update_ble(p_true, 0.10f, t);
            }
            if (step >= 1800) {
                ImuNav::State st = f.state(t);
                float err = hypotf(st.pos.x - p_true.x, st.pos.y - p_true.y);
                if (err > max_late_err) max_late_err = err;
            }
        }
        ImuNav::State st = f.state(120.0);
        printf("    bias est ax_bias = %.3f m/s^2 (true 0.300), late max pos err = %.3f m\n",
               st.ax_bias, max_late_err);
        check(fabsf(st.ax_bias - 0.30f) < 0.08f && max_late_err < 0.25f,
              "5. accelerometer bias converges and position error stays < 0.25 m");
    }

    // 6. Coast timeout: after > 5 s without BLE, velocity decays and position stabilizes
    {
        ImuNav::Filter f;
        f.set_bearing_deg(0.0f);
        const Point3D p0 = {1.0f, 1.0f, 1.0f};
        f.predict_imu(0.0f, 0.0f, -ImuNav::GRAVITY_MS2, 0.0f, 0.0f, 0.0f, 0.0);
        f.update_ble(p0, 0.10f, 0.0);

        for (int step = 1; step <= 160; ++step) { // 8 s at 20 Hz with constant 0.5 m/s^2 accel
            const double t = step * 0.05;
            f.predict_imu(0.5f, 0.0f, -ImuNav::GRAVITY_MS2, 0.0f, 0.0f, 0.0f, t);
        }
        ImuNav::State st8 = f.state(8.0);
        for (int step = 161; step <= 200; ++step) { // 2 more seconds
            const double t = step * 0.05;
            f.predict_imu(0.5f, 0.0f, -ImuNav::GRAVITY_MS2, 0.0f, 0.0f, 0.0f, t);
        }
        ImuNav::State st10 = f.state(10.0);
        const float speed10 = hypotf(st10.vel.x, st10.vel.y);
        const float delta8_10 = hypotf(st10.pos.x - st8.pos.x, st10.pos.y - st8.pos.y);
        printf("    after coast timeout: speed(10s) = %.4f m/s, drift(8->10s) = %.4f m\n",
               speed10, delta8_10);
        check(speed10 < 0.05f && delta8_10 < 0.05f,
              "6. coast timeout bounds drift and damps velocity");
    }

    printf("%s\n", failures == 0 ? "all checks passed" : "SOME CHECKS FAILED");
    return failures == 0 ? 0 : 1;
}
