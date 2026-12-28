#pragma once

#include "sensor/kalman_filter.hpp"
#include "sensor/types.hpp"

#include <optional>

namespace sensor {

struct TrackerConfig {
    // Process noise: how hard the vehicle may accelerate, unmodelled (1 sigma, m/s^2).
    // Higher values follow manoeuvres more closely but smooth noise less.
    double accel_noise = 6.0;
    // Must match the sensor's real noise, or NIS-based gating is miscalibrated.
    double position_noise_m = 2.0;
    double velocity_noise_mps = 0.5;
};

// 2-D constant-velocity Kalman tracker.
//   state       x = [px, py, vx, vy]
//   measurement z = [px, py, vx, vy]   (H = I)
// Heading is not a filter state: it is derived as atan2(vy, vx), which avoids
// angle wrap-around inside the filter.
class ConstantVelocityTracker {
public:
    using Filter = KalmanFilter<4, 4>;
    using Innovation = Filter::Innovation;

    explicit ConstantVelocityTracker(TrackerConfig config = {});

    [[nodiscard]] bool initialized() const noexcept { return filter_.has_value(); }

    // (Re)start the track from a single measurement.
    void initialize(const Measurement& z);
    void predict(double dt_s);
    [[nodiscard]] std::optional<Innovation> innovate(const Measurement& z) const;
    void correct(const Innovation& innovation);

    [[nodiscard]] std::optional<Measurement> estimate() const;

private:
    TrackerConfig config_;
    std::optional<Filter> filter_; // empty until the first measurement arrives
};

} // namespace sensor
