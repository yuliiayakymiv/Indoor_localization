#include "imu_nav.hpp"

#include <math.h>

namespace ImuNav {

namespace {

inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

} // namespace

void AxisKF::init(float pos) {
    p = pos;
    v = 0.0f;
    b = 0.0f;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P[i][j] = 0.0f;
        }
    }
    P[0][0] = 0.09f; // 0.3^2 m^2
    P[1][1] = 0.25f; // 0.5^2 (m/s)^2
    P[2][2] = 0.16f; // 0.4^2 (m/s^2)^2
}

void AxisKF::predict(float a_meas, float dt, const Config& cfg) {
    const float a = clampf(a_meas - b, -cfg.max_accel_ms2, cfg.max_accel_ms2);
    p += v * dt + 0.5f * a * dt * dt;
    v = clampf(v + a * dt, -cfg.max_speed_ms, cfg.max_speed_ms);

    const float dt2 = dt * dt;
    const float hdt2 = -0.5f * dt2;
    const float F[3][3] = {
        {1.0f, dt,   hdt2},
        {0.0f, 1.0f, -dt},
        {0.0f, 0.0f, 1.0f}
    };

    float FP[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];
        }
    }

    float P_new[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P_new[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
        }
    }

    const float qa = cfg.accel_sigma_ms2 * cfg.accel_sigma_ms2;
    const float qb = cfg.bias_walk_ms2 * cfg.bias_walk_ms2;
    const float dt3 = dt2 * dt;
    const float dt4 = dt2 * dt2;

    P_new[0][0] += 0.25f * qa * dt4;
    P_new[0][1] += 0.5f * qa * dt3;
    P_new[1][0] += 0.5f * qa * dt3;
    P_new[1][1] += qa * dt2;
    P_new[2][2] += qb * dt;

    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            const float sym = 0.5f * (P_new[i][j] + P_new[j][i]);
            P[i][j] = P[j][i] = sym;
        }
    }
}

void AxisKF::update(float z_meas, float sigma_m, const Config& cfg) {
    const float r = sigma_m * sigma_m;
    const float S = P[0][0] + r;
    if (!(S > 1e-9f)) {
        return;
    }
    const float y = z_meas - p;
    const float K[3] = {P[0][0] / S, P[1][0] / S, P[2][0] / S};

    p += K[0] * y;
    v = clampf(v + K[1] * y, -cfg.max_speed_ms, cfg.max_speed_ms);
    b = clampf(b + K[2] * y, -cfg.max_bias_ms2, cfg.max_bias_ms2);

    const float p0[3] = {P[0][0], P[0][1], P[0][2]};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            P[i][j] -= K[i] * p0[j];
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            const float sym = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = P[j][i] = sym;
        }
        if (P[i][i] < 1e-6f) {
            P[i][i] = 1e-6f;
        }
    }
}

void body_accel_to_ned(float ax_b, float ay_b, float az_b,
                       float roll_rad, float pitch_rad, float yaw_rad,
                       float& a_n, float& a_e, float& a_d) {
    const float cr = cosf(roll_rad), sr = sinf(roll_rad);
    const float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
    const float cy = cosf(yaw_rad), sy = sinf(yaw_rad);

    a_n = (cp * cy) * ax_b + (sr * sp * cy - cr * sy) * ay_b + (cr * sp * cy + sr * sy) * az_b;
    a_e = (cp * sy) * ax_b + (sr * sp * sy + cr * cy) * ay_b + (cr * sp * sy - sr * cy) * az_b;
    a_d = (-sp) * ax_b     + (sr * cp) * ay_b                + (cr * cp) * az_b + GRAVITY_MS2;
}

void ned_to_beacon(float n, float e, float d, float bearing_deg,
                   float& bx, float& by, float& bz) {
    const float b = bearing_deg * 3.14159265f / 180.0f;
    const float c = cosf(b), s = sinf(b);
    bx = c * n + s * e;
    by = s * n - c * e;
    bz = -d;
}

Filter::Filter() {
    reset();
}

void Filter::configure(const Config& cfg) {
    cfg_ = cfg;
    reset();
}

void Filter::reset() {
    initialized_ = false;
    ax_.init(0.0f);
    ay_.init(0.0f);
    az_.init(0.0f);
    last_imu_t_ = -1e9;
    last_ble_t_ = -1e9;
}

bool Filter::imu_active(double t_s, double max_age_s) const {
    return (last_imu_t_ > -1e8) && (t_s - last_imu_t_ <= max_age_s);
}

bool Filter::predict_imu(float ax_b_ms2, float ay_b_ms2, float az_b_ms2,
                         float roll_rad, float pitch_rad, float yaw_rad, double t_s) {
    if (!isfinite(ax_b_ms2) || !isfinite(ay_b_ms2) || !isfinite(az_b_ms2) ||
        !isfinite(roll_rad) || !isfinite(pitch_rad) || !isfinite(yaw_rad) || !isfinite(t_s)) {
        return initialized_;
    }

    float a_n, a_e, a_d;
    body_accel_to_ned(ax_b_ms2, ay_b_ms2, az_b_ms2, roll_rad, pitch_rad, yaw_rad, a_n, a_e, a_d);

    float ax, ay, az;
    ned_to_beacon(a_n, a_e, a_d, bearing_deg_, ax, ay, az);

    const double prev_t = last_imu_t_;
    last_imu_t_ = t_s;

    if (!initialized_) {
        return false;
    }

    const float dt = (float)(t_s - prev_t);
    if (!(dt > 0.0f) || dt > 0.25f) {
        return true;
    }

    if (t_s - last_ble_t_ > (double)cfg_.max_coast_s) {
        // BLE lost too long: damp velocity strongly and stop integrating accel to prevent drift
        const float damp = expf(-dt / 0.3f);
        ax_.v *= damp;
        ay_.v *= damp;
        az_.v *= damp;
        return true;
    }

    ax_.predict(ax, dt, cfg_);
    ay_.predict(ay, dt, cfg_);
    az_.predict(az, dt, cfg_);

    return true;
}

void Filter::update_ble(const Point3D& ble_pos, float residual_m, double t_s) {
    if (!isfinite(ble_pos.x) || !isfinite(ble_pos.y) || !isfinite(ble_pos.z) || !isfinite(t_s)) {
        return;
    }

    if (!initialized_ || (t_s - last_ble_t_) > 10.0 || !imu_active(t_s)) {
        ax_.init(ble_pos.x);
        ay_.init(ble_pos.y);
        az_.init(ble_pos.z);
        initialized_ = true;
        last_ble_t_ = t_s;
        return;
    }

    const float sig_xy = fmaxf(cfg_.ble_sigma_min_m, residual_m);
    const float sig_z = fmaxf(0.25f, 1.5f * residual_m);

    ax_.update(ble_pos.x, sig_xy, cfg_);
    ay_.update(ble_pos.y, sig_xy, cfg_);
    az_.update(ble_pos.z, sig_z, cfg_);

    last_ble_t_ = t_s;
}

void Filter::update_height(float z_m, double t_s) {
    (void)t_s;
    if (initialized_ && isfinite(z_m)) {
        az_.update(z_m, cfg_.laser_sigma_m, cfg_);
    }
}

State Filter::state(double t_s) const {
    State s = {};
    s.valid = initialized_;
    s.pos = {ax_.p, ay_.p, az_.p};
    s.vel = {ax_.v, ay_.v, az_.v};
    s.ax_bias = ax_.b;
    s.ay_bias = ay_.b;
    s.az_bias = az_.b;
    s.imu_fresh = imu_active(t_s);
    return s;
}

} // namespace ImuNav
