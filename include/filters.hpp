#ifndef IMU_SYNC_FILTERS_HPP
#define IMU_SYNC_FILTERS_HPP

#include <cmath>
#include <cstdint>
#include <algorithm>

namespace filters {

// ------------------------------ math helpers ------------------------------ //
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;

inline double clamp(double x, double lo, double hi) {
    return std::max(lo, std::min(hi, x));
}

// Safe atan2 versions to avoid accidental 0/0 during startup
inline double atan2_safe(double y, double x, double eps = 1e-9) {
    if (std::abs(x) < eps) x = (x >= 0.0) ? eps : -eps;
    return std::atan2(y, x);
}

// ------------------------------ first-order low-pass ------------------------------ //
// Simple 1st-order low-pass: y(k) = y(k-1) + beta * (x - y(k-1)), beta in (0,1]
struct LowPass1 {
    double y{0.0};
    bool   primed{false};

    // If unprimed, snap to first sample
    inline double update(double x, double beta) {
        beta = clamp(beta, 0.0, 1.0);
        if (!primed) { y = x; primed = true; return y; }
        y += beta * (x - y);
        return y;
    }

    inline void reset(double v = 0.0, bool p=false) { y = v; primed = p; }
};

// ------------------------------ accel tilt helper ------------------------------ //
// Inputs: ax, ay, az in g. Outputs roll (phi) and pitch (theta) in radians.
// roll  = atan2( ay,  az )
// pitch = atan2(-ax, sqrt(ay^2 + az^2))
inline void accel_to_roll_pitch(double ax_g, double ay_g, double az_g,
                                double& roll_rad, double& pitch_rad) {
    const double eps = 1e-9;
    const double az_safe = (std::abs(az_g) < eps) ? ((az_g >= 0.0) ? eps : -eps) : az_g;
    const double denom = std::sqrt(ay_g*ay_g + az_g*az_g) + eps;

    roll_rad  = std::atan2(ay_g, az_safe);
    pitch_rad = std::atan2(-ax_g, denom);
}

// ------------------------------ complementary filter (RPY) ------------------------------ //
// LVL1: roll/pitch = complementary (gyro-integrated + accel tilt), yaw = gyro-integrated only.
// - Accel in g
// - Gyro in dps (converted internally to rad/s)
// - Returns roll, pitch, yaw in radians (right-handed aerospace convention)
class ComplementaryRPY {
public:
    explicit ComplementaryRPY(double alpha = 0.98)
    : alpha_(alpha) {}

    // Set/peek alpha (0..1). Larger alpha -> trust gyro more.
    inline void set_alpha(double a) { alpha_ = clamp(a, 0.0, 1.0); }
    inline double alpha() const { return alpha_; }

    inline void reset(double roll_rad = 0.0, double pitch_rad = 0.0, double yaw_rad = 0.0) {
        roll_ = roll_rad; pitch_ = pitch_rad; yaw_ = yaw_rad; primed_ = true;
    }

    // One update step.
    // ax,ay,az in g; gx,gy,gz in dps; dt in seconds.
    inline void update(double ax_g, double ay_g, double az_g,
                       double gx_dps, double gy_dps, double gz_dps,
                       double dt_s) {
        const double p = gx_dps * kDeg2Rad;  // rad/s
        const double q = gy_dps * kDeg2Rad;
        const double r = gz_dps * kDeg2Rad;

        // Predict with gyro integration
        double roll_pred  = roll_  + p * dt_s;
        double pitch_pred = pitch_ + q * dt_s;
        double yaw_pred   = yaw_   + r * dt_s; // LVL1: accumulate yaw (will drift)

        // Accel-only tilt
        double roll_acc, pitch_acc;
        accel_to_roll_pitch(ax_g, ay_g, az_g, roll_acc, pitch_acc);

        // Blend (classic comp filter)
        const double a = alpha_;
        roll_  = a * roll_pred  + (1.0 - a) * roll_acc;
        pitch_ = a * pitch_pred + (1.0 - a) * pitch_acc;
        yaw_   = yaw_pred;

        primed_ = true;
    }

    inline void get(double& roll_rad, double& pitch_rad, double& yaw_rad) const {
        roll_rad = roll_; pitch_rad = pitch_; yaw_rad = yaw_;
    }

    inline bool primed() const { return primed_; }

private:
    double alpha_{0.98};
    double roll_{0.0}, pitch_{0.0}, yaw_{0.0};
    bool primed_{false};
};

// ------------------------------ simple finite-difference rate ------------------------------ //
// Utility for numerical derivative of a (potentially noisy) scalar signal, with optional LPF on result.
struct Diff1 {
    double prev{0.0};
    bool   have_prev{false};
    LowPass1 lpf;

    // Returns dy/dt (optionally low-passed with beta in [0,1])
    inline double update(double y, double dt_s, double beta_lpf = 0.0) {
        if (!have_prev || dt_s <= 0.0) {
            have_prev = true; prev = y; lpf.reset(0.0, false);
            return 0.0;
        }
        const double dydt = (y - prev) / dt_s;
        prev = y;
        if (beta_lpf > 0.0) return lpf.update(dydt, clamp(beta_lpf, 0.0, 1.0));
        return dydt;
    }

    inline void reset() { have_prev = false; prev = 0.0; lpf.reset(); }
};

} // namespace filters

#endif // IMU_SYNC_FILTERS_HPP
