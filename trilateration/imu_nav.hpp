#pragma once

/*
 * Portable IMU-assisted 3-state Kalman filter per axis [p, v, b] (no Zephyr, no Eigen).
 *
 * Bridges the ~1.5 s gaps between Bluetooth Channel Sounding position fixes using the
 * flight controller's onboard IMU (MAVLink SCALED_IMU + ATTITUDE):
 *   1. Rotates body-frame (FRD) accelerometer specific force into NED via roll/pitch/yaw
 *      and removes gravity (+9.80665 m/s^2 on Down).
 *   2. Transforms NED acceleration into the local beacon coordinate frame (x = B1 -> B2,
 *      z up) using the inverse of MavlinkPacker::to_ned().
 *   3. Runs an exact 3-state Kalman filter [position, velocity, accel_bias] per axis
 *      driven by IMU acceleration, with velocity damping if BLE fixes are lost.
 */

#include <stdint.h>
#include "trilateration.hpp"

namespace ImuNav {

constexpr float GRAVITY_MS2 = 9.80665f;

struct Config {
    float accel_sigma_ms2 = 0.35f; // accelerometer process noise (1-sigma, m/s^2)
    float bias_walk_ms2 = 0.04f;   // bias random walk (m/s^2 / sqrt(s))
    float ble_sigma_min_m = 0.12f; // minimum 1-sigma noise of a BLE position fix (m)
    float laser_sigma_m = 0.05f;   // 1-sigma noise of downward laser height (m)
    float max_accel_ms2 = 15.0f;   // clamp linear accel magnitude per axis
    float max_speed_ms = 5.0f;     // clamp velocity per axis
    float max_bias_ms2 = 1.5f;     // clamp estimated accelerometer bias per axis
    float max_coast_s = 5.0f;      // stop integrating accel if BLE lost longer
};

struct State {
    bool valid;
    Point3D pos;
    Point3D vel;
    float ax_bias, ay_bias, az_bias;
    bool imu_fresh;
};

struct AxisKF {
    float p = 0.0f;
    float v = 0.0f;
    float b = 0.0f;
    float P[3][3] = {{0.0f}};

    void init(float pos);
    void predict(float a_meas, float dt, const Config& cfg);
    void update(float z_meas, float sigma_m, const Config& cfg);
};

/**
 * Rotate body-frame specific force (m/s^2, FRD) into NED linear acceleration (m/s^2),
 * removing gravity (+g on Down).
 */
void body_accel_to_ned(float ax_b, float ay_b, float az_b,
                       float roll_rad, float pitch_rad, float yaw_rad,
                       float& a_n, float& a_e, float& a_d);

/**
 * Convert NED coordinates or acceleration into the local beacon frame (z up) for a given
 * compass bearing of the beacon +x axis (degrees clockwise from magnetic north).
 */
void ned_to_beacon(float n, float e, float d, float bearing_deg,
                   float& bx, float& by, float& bz);

class Filter {
public:
    Filter();

    void configure(const Config& cfg);
    const Config& config() const { return cfg_; }

    void set_bearing_deg(float deg) { bearing_deg_ = deg; }
    float bearing_deg() const { return bearing_deg_; }

    void reset();
    bool initialized() const { return initialized_; }
    bool imu_active(double t_s, double max_age_s = 0.5) const;

    /** Integrate one IMU sample (body specific force in m/s^2, attitude in rad, time in s). */
    bool predict_imu(float ax_b_ms2, float ay_b_ms2, float az_b_ms2,
                     float roll_rad, float pitch_rad, float yaw_rad, double t_s);

    /** Fuse one BLE position fix (in local beacon frame, z up). */
    void update_ble(const Point3D& ble_pos, float residual_m, double t_s);

    /** Fuse a downward laser height measurement (z above floor, m). */
    void update_height(float z_m, double t_s);

    State state(double t_s) const;

private:
    Config cfg_;
    float bearing_deg_ = 0.0f;
    bool initialized_ = false;
    AxisKF ax_, ay_, az_;
    double last_imu_t_ = -1e9;
    double last_ble_t_ = -1e9;
};

} // namespace ImuNav
