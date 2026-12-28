#include "sensor/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace sensor {

SensorSimulator::SensorSimulator(SimulatorConfig config) : config_(std::move(config)), rng_(config_.seed) {
    if (config_.rate_hz <= 0.0) throw std::invalid_argument("SensorSimulator: rate_hz must be > 0");
    if (config_.orbit_radius_m <= 0.0) throw std::invalid_argument("SensorSimulator: orbit_radius_m must be > 0");
    if (config_.dropout_min_len == 0 || config_.dropout_min_len > config_.dropout_max_len) {
        throw std::invalid_argument("SensorSimulator: invalid dropout length range");
    }
}

Measurement SensorSimulator::truth_at(double t_s) const {
    const double omega = config_.speed_mps / config_.orbit_radius_m; // rad/s, counter-clockwise
    const double angle = omega * t_s;
    const double r = config_.orbit_radius_m;
    const double v = config_.speed_mps;
    Measurement m;
    m.position = {r * std::cos(angle), r * std::sin(angle)};
    m.velocity = {-v * std::sin(angle), v * std::cos(angle)};
    m.heading_rad = wrap_angle(std::atan2(m.velocity.y, m.velocity.x));
    return m;
}

bool SensorSimulator::in_dropout(std::uint64_t seq) {
    if (dropout_remaining_ > 0) {
        --dropout_remaining_;
        return true;
    }
    const auto scheduled = std::find_if(config_.dropouts.begin(), config_.dropouts.end(),
                                        [seq](const DropoutEvent& d) { return d.start_seq == seq && d.length > 0; });
    if (scheduled != config_.dropouts.end()) {
        dropout_remaining_ = scheduled->length - 1;
        return true;
    }
    if (config_.dropout_start_prob > 0.0 && unit_uniform_(rng_) < config_.dropout_start_prob) {
        std::uniform_int_distribution<std::uint64_t> len(config_.dropout_min_len, config_.dropout_max_len);
        dropout_remaining_ = len(rng_) - 1;
        return true;
    }
    return false;
}

Vec2 SensorSimulator::position_bias(std::uint64_t seq) {
    Vec2 bias;
    if (config_.drift && seq >= config_.drift->start_seq) {
        const double elapsed_s = static_cast<double>(seq - config_.drift->start_seq) / config_.rate_hz;
        bias += config_.drift->rate * elapsed_s;
    }
    for (const auto& spike : config_.spikes) {
        if (spike.seq == seq) bias += spike.offset;
    }
    if (config_.spike_prob > 0.0 && unit_uniform_(rng_) < config_.spike_prob) {
        std::uniform_real_distribution<double> dir(-std::numbers::pi, std::numbers::pi);
        const double a = dir(rng_);
        bias += Vec2{std::cos(a), std::sin(a)} * config_.spike_magnitude_m;
    }
    return bias;
}

std::optional<SensorSample> SensorSimulator::next() {
    if (config_.max_samples != 0 && seq_ >= config_.max_samples) return std::nullopt;

    const std::uint64_t seq = seq_++;
    const double t_s = static_cast<double>(seq) / config_.rate_hz;

    SensorSample sample;
    sample.seq = seq;
    sample.t = std::chrono::round<Timestamp>(std::chrono::duration<double>(t_s));
    sample.truth = truth_at(t_s);

    if (in_dropout(seq)) return sample; // measurement stays nullopt

    auto noise = [this](double sigma) { return sigma * unit_normal_(rng_); };
    Measurement m = sample.truth;
    m.position += Vec2{noise(config_.position_noise_m), noise(config_.position_noise_m)} + position_bias(seq);
    m.velocity += Vec2{noise(config_.velocity_noise_mps), noise(config_.velocity_noise_mps)};
    m.heading_rad = wrap_angle(m.heading_rad + noise(config_.heading_noise_rad));
    sample.measurement = m;
    return sample;
}

} // namespace sensor
