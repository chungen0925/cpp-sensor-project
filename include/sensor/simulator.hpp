#pragma once

#include "sensor/types.hpp"

#include <cstdint>
#include <optional>
#include <random>
#include <vector>

namespace sensor {

// Anything that yields samples: the simulator today, a log replay or a real
// driver tomorrow. The pipeline owns one through std::unique_ptr.
class ISensorSource {
public:
    virtual ~ISensorSource() = default;
    // nullopt = end of stream.
    virtual std::optional<SensorSample> next() = 0;
    [[nodiscard]] virtual double rate_hz() const = 0;
};

// Scheduled faults, so tests can inject them at known sample numbers.
struct SpikeEvent {
    std::uint64_t seq{};
    Vec2 offset; // m, added to the position of that one sample
};

struct DropoutEvent {
    std::uint64_t start_seq{};
    std::uint64_t length{}; // samples
};

struct DriftEvent {
    std::uint64_t start_seq{};
    Vec2 rate; // m/s: position bias grows linearly from start_seq
};

struct SimulatorConfig {
    double rate_hz = 100.0;
    std::uint64_t max_samples = 0; // 0 = unbounded

    // Truth: the vehicle flies a circular loiter orbit around the origin.
    double speed_mps = 20.0;
    double orbit_radius_m = 400.0;

    // Measurement noise (1 sigma).
    double position_noise_m = 2.0;
    double velocity_noise_mps = 0.5;
    double heading_noise_rad = 0.02;

    // Random faults.
    double dropout_start_prob = 0.0; // per sample
    std::uint64_t dropout_min_len = 1;
    std::uint64_t dropout_max_len = 20;
    double spike_prob = 0.0; // per sample
    double spike_magnitude_m = 60.0;

    // Scheduled faults.
    std::vector<SpikeEvent> spikes;
    std::vector<DropoutEvent> dropouts;
    std::optional<DriftEvent> drift;

    std::uint64_t seed = 42; // same seed, same stream
};

class SensorSimulator final : public ISensorSource {
public:
    explicit SensorSimulator(SimulatorConfig config);

    std::optional<SensorSample> next() override;
    [[nodiscard]] double rate_hz() const override { return config_.rate_hz; }

    [[nodiscard]] Measurement truth_at(double t_s) const;

private:
    [[nodiscard]] bool in_dropout(std::uint64_t seq);
    [[nodiscard]] Vec2 position_bias(std::uint64_t seq);

    SimulatorConfig config_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> unit_normal_{0.0, 1.0};
    std::uniform_real_distribution<double> unit_uniform_{0.0, 1.0};
    std::uint64_t seq_ = 0;
    std::uint64_t dropout_remaining_ = 0;
};

} // namespace sensor
