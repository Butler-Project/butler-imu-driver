#pragma once

#include <array>
#include <cmath>

// Simple Scalar/Vector math helpers
struct Vec3 {
  float x, y, z;
  Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  float norm() const { return std::sqrt(x * x + y * y + z * z); }
  void normalize() {
    float n = norm();
    if (n > 1e-6f) {
      x /= n;
      y /= n;
      z /= n;
    }
  }
};

struct Quat {
  float w, x, y, z;
  void normalize() {
    float n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n < 1e-6f) {
      w = 1.0f;
      x = y = z = 0.0f;
      return;
    }
    float inv = 1.0f / n;
    w *= inv;
    x *= inv;
    y *= inv;
    z *= inv;
  }
};

class EkfEstimator {
public:
  EkfEstimator(float sampleRate = 200.0f) : dt_(1.0f / sampleRate) {
    // Initial State
    q_ = {1.0f, 0.0f, 0.0f, 0.0f};
    bias_ = {0.0f, 0.0f, 0.0f};

    // Initial Covariance (P) - Diagonals
    for (int i = 0; i < 6; i++)
      P_[i] = 1e-2f;

    // Tuning Parameters (QMI8658 approximation)
    gyro_noise_var_ = 1e-5f;
    bias_noise_var_ = 1e-7f;
    accel_noise_var_ = 5e-2f;
  }

  void update(float ax, float ay, float az, float gx, float gy, float gz) {
    // 1. Prediction (Gyroscope)
    Vec3 omega = {gx - bias_.x, gy - bias_.y, gz - bias_.z};

    float hdt = 0.5f * dt_;
    float qw = q_.w, qx = q_.x, qy = q_.y, qz = q_.z;

    q_.w += hdt * (-qx * omega.x - qy * omega.y - qz * omega.z);
    q_.x += hdt * (qw * omega.x - qz * omega.y + qy * omega.z);
    q_.y += hdt * (qw * omega.y + qz * omega.x - qx * omega.z);
    q_.z += hdt * (qw * omega.z - qy * omega.x + qx * omega.y);
    q_.normalize();

    // Propagate Covariance (Simplified Diagonal)
    for (int i = 0; i < 3; i++)
      P_[i] += (gyro_noise_var_ + P_[i + 3]) * dt_ * dt_;
    for (int i = 3; i < 6; i++)
      P_[i] += bias_noise_var_ * dt_;

    // 2. Correction (Accelerometer)
    Vec3 accel = {ax, ay, az};
    float accelNorm = accel.norm();
    accel.normalize();

    // Estimated Gravity (Body Frame)
    float gw = q_.w, gx0 = q_.x, gy0 = q_.y, gz0 = q_.z;
    float g_est_x = 2.0f * (gx0 * gz0 - gw * gy0);
    float g_est_y = 2.0f * (gy0 * gz0 + gw * gx0);
    float g_est_z = 1.0f - 2.0f * (gx0 * gx0 + gy0 * gy0);

    // Innovation (Error Vector)
    float v_err_x = accel.y * g_est_z - accel.z * g_est_y;
    float v_err_y = accel.z * g_est_x - accel.x * g_est_z;
    float v_err_z = accel.x * g_est_y - accel.y * g_est_x;

    Vec3 curr_err = {v_err_x, v_err_y, v_err_z};

    // Kalman Gain
    float S = P_[0] + accel_noise_var_;
    float K_angle = P_[0] / S;

    // Update Covariance
    P_[0] -= K_angle * P_[0];
    P_[1] -= K_angle * P_[1];
    P_[2] -= K_angle * P_[2];

    // Apply Angle Correction to Quaternion
    Vec3 angle_corr = curr_err * K_angle;
    float hq_x = 0.5f * angle_corr.x;
    float hq_y = 0.5f * angle_corr.y;
    float hq_z = 0.5f * angle_corr.z;

    float t_w = q_.w - q_.x * hq_x - q_.y * hq_y - q_.z * hq_z;
    float t_x = q_.x + q_.w * hq_x - q_.z * hq_y + q_.y * hq_z;
    float t_y = q_.y + q_.z * hq_x + q_.w * hq_y - q_.x * hq_z;
    float t_z = q_.z - q_.y * hq_x + q_.x * hq_y + q_.w * hq_z;
    q_ = {t_w, t_x, t_y, t_z};
    q_.normalize();

    // 3. Bias Update (Stationary / ZUPT Only)
    bool is_stationary =
        (std::abs(accelNorm - 9.81f) < 1.5f) &&
        (std::abs(gx) < 0.15f && std::abs(gy) < 0.15f && std::abs(gz) < 0.15f);

    if (is_stationary) {
      bias_.x -= 0.005f * curr_err.x * dt_;
      bias_.y -= 0.005f * curr_err.y * dt_;
      bias_.z -= 0.005f * curr_err.z * dt_;
    }

    // Update stored filtered values
    angular_velocity_filtered_ = omega;
    gravity_vector_est_ = {g_est_x, g_est_y, g_est_z};
  }

  std::array<float, 4> getQuaternion() const {
    return {q_.w, q_.x, q_.y, q_.z};
  }
  std::array<float, 3> getAngularVelocity() const {
    return {angular_velocity_filtered_.x, angular_velocity_filtered_.y,
            angular_velocity_filtered_.z};
  }
  std::array<float, 3> getGravityVector() const {
    return {gravity_vector_est_.x, gravity_vector_est_.y,
            gravity_vector_est_.z};
  }

private:
  Quat q_;
  Vec3 bias_;
  float dt_;

  float P_[6];

  float gyro_noise_var_;
  float bias_noise_var_;
  float accel_noise_var_;

  Vec3 angular_velocity_filtered_;
  Vec3 gravity_vector_est_;
};
