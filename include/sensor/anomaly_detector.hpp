#pragma once

#include "sensor/tracker.hpp"
#include "sensor/types.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace sensor {

struct AnomalyConfig {
    // Spike: reject a measurement whose NIS exceeds this value.
    // chi-square, 4 degrees of freedom, p = 0.9999 -> 23.51. A clean stream
    // trips it about once every 10,000 samples.
    double spike_nis_threshold = 23.51;
    // After this many rejections in a row, assume the track was lost (not a
    // spike) and re-initialise. Otherwise one large jump would lock the filter out for good.
    std::uint32_t max_consecutive_rejects = 5;

    // Dropout: no good measurement for at least this long.
    Timestamp dropout_gap = std::chrono::milliseconds(50);

    // Drift: mean of the normalised innovation over a sliding window. For a
    // consistent filter each component is ~N(0,1) and white, so the window mean
    // has a standard deviation of 1/sqrt(window). The threshold is drift_sigma of those.
    std::size_t drift_window = 200;
    double drift_sigma = 6.0;
};

// Decides what to do with each measurement. Pure logic: no threads, no clock,
// no I/O. That is why every case can be unit-tested with hand-made input.
class AnomalyDetector {
public:
    enum class Action { Accept, Reject, Reinitialize };

    struct Assessment {
        Action action = Action::Accept;
        std::optional<SpikeAnomaly> spike;
        std::optional<DriftAnomaly> drift;
    };

    explicit AnomalyDetector(AnomalyConfig config = {});

    // Called for a sample with no measurement.
    std::optional<DropoutAnomaly> on_missing(std::uint64_t seq, Timestamp t);
    // Called for a sample with a measurement. This also catches gaps from
    // samples that never arrived (e.g. evicted by the ring buffer).
    std::optional<DropoutAnomaly> on_present(std::uint64_t seq, Timestamp t);
    // Called with the filter innovation for a measurement.
    Assessment assess(std::uint64_t seq, Timestamp t, const ConstantVelocityTracker::Innovation& inn);
    // Track was re-initialised: the old drift statistics no longer apply.
    void reset_drift_window();

    [[nodiscard]] double drift_threshold() const noexcept { return drift_threshold_; }
    [[nodiscard]] bool in_drift() const noexcept { return in_drift_; }

private:
    using Normalized = std::array<double, 4>;

    std::optional<DriftAnomaly> update_drift(std::uint64_t seq, Timestamp t, const Normalized& v);

    AnomalyConfig config_;
    double drift_threshold_;

    std::optional<Timestamp> last_good_;
    bool in_dropout_ = false;
    std::uint32_t consecutive_rejects_ = 0;

    // Sliding window with running sums: O(1) per sample, allocated once.
    std::vector<Normalized> window_;
    std::size_t window_next_ = 0;
    std::size_t window_count_ = 0;
    Normalized window_sum_{};
    bool in_drift_ = false;
};

} // namespace sensor
