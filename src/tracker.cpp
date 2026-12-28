#include "sensor/tracker.hpp"

#include <cmath>

namespace sensor {

namespace {

using Filter = ConstantVelocityTracker::Filter;

Filter::Meas to_vector(const Measurement& z) {
    return Filter::Meas{z.position.x, z.position.y, z.velocity.x, z.velocity.y};
}

} // namespace

ConstantVelocityTracker::ConstantVelocityTracker(TrackerConfig config) : config_(config) {}

void ConstantVelocityTracker::initialize(const Measurement& z) {
    const double p2 = config_.position_noise_m * config_.position_noise_m;
    const double v2 = config_.velocity_noise_mps * config_.velocity_noise_mps;
    const auto r = Filter::MeasCov::diagonal({p2, p2, v2, v2});
    // The first measurement is the best guess we have; its uncertainty is the sensor noise.
    filter_.emplace(to_vector(z), r, Filter::MeasModel::identity(), r);
}

void ConstantVelocityTracker::predict(double dt) {
    if (!filter_ || dt <= 0.0) return;

    auto f = Filter::StateCov::identity();
    f(0, 2) = dt;
    f(1, 3) = dt;

    // Discrete white-noise acceleration model, per axis:
    //   Q = q * [dt^4/4  dt^3/2]
    //           [dt^3/2  dt^2  ]
    const double q = config_.accel_noise * config_.accel_noise;
    const double q_pp = q * dt * dt * dt * dt / 4.0;
    const double q_pv = q * dt * dt * dt / 2.0;
    const double q_vv = q * dt * dt;
    Filter::StateCov qm{q_pp, 0.0,  q_pv, 0.0,
                        0.0,  q_pp, 0.0,  q_pv,
                        q_pv, 0.0,  q_vv, 0.0,
                        0.0,  q_pv, 0.0,  q_vv};
    filter_->predict(f, qm);
}

std::optional<ConstantVelocityTracker::Innovation> ConstantVelocityTracker::innovate(const Measurement& z) const {
    if (!filter_) return std::nullopt;
    return filter_->innovate(to_vector(z));
}

void ConstantVelocityTracker::correct(const Innovation& innovation) {
    if (filter_) filter_->correct(innovation);
}

std::optional<Measurement> ConstantVelocityTracker::estimate() const {
    if (!filter_) return std::nullopt;
    const auto& x = filter_->state();
    Measurement m;
    m.position = {x(0, 0), x(1, 0)};
    m.velocity = {x(2, 0), x(3, 0)};
    m.heading_rad = wrap_angle(std::atan2(m.velocity.y, m.velocity.x));
    return m;
}

} // namespace sensor
