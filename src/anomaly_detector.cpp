#include "sensor/anomaly_detector.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace sensor {

AnomalyDetector::AnomalyDetector(AnomalyConfig config)
    : config_(config),
      drift_threshold_(config.drift_sigma / std::sqrt(static_cast<double>(config.drift_window))),
      window_(config.drift_window) {
    if (config_.drift_window == 0) throw std::invalid_argument("AnomalyDetector: drift_window must be > 0");
}

std::optional<DropoutAnomaly> AnomalyDetector::on_missing(std::uint64_t seq, Timestamp t) {
    if (!last_good_) last_good_ = t; // stream started without a measurement: count from here
    const Timestamp gap = t - *last_good_;
    if (!in_dropout_ && gap >= config_.dropout_gap) {
        in_dropout_ = true;
        return DropoutAnomaly{seq, t, gap};
    }
    return std::nullopt;
}

std::optional<DropoutAnomaly> AnomalyDetector::on_present(std::uint64_t seq, Timestamp t) {
    std::optional<DropoutAnomaly> result;
    // A gap with no missing samples in it: the samples were lost before they reached us.
    if (last_good_ && !in_dropout_ && t - *last_good_ > config_.dropout_gap) {
        result = DropoutAnomaly{seq, t, t - *last_good_};
    }
    last_good_ = t;
    in_dropout_ = false;
    return result;
}

AnomalyDetector::Assessment AnomalyDetector::assess(std::uint64_t seq, Timestamp t,
                                                    const ConstantVelocityTracker::Innovation& inn) {
    Assessment out;

    if (inn.nis > config_.spike_nis_threshold) {
        out.spike = SpikeAnomaly{seq, t, inn.nis};
        if (++consecutive_rejects_ >= config_.max_consecutive_rejects) {
            consecutive_rejects_ = 0;
            reset_drift_window();
            out.action = Action::Reinitialize;
        } else {
            out.action = Action::Reject;
        }
        return out; // an outlier must not pollute the drift statistics
    }
    consecutive_rejects_ = 0;

    Normalized v{};
    for (std::size_t i = 0; i < v.size(); ++i) {
        v[i] = inn.residual(i, 0) / std::sqrt(inn.covariance(i, i));
    }
    out.drift = update_drift(seq, t, v);
    return out;
}

void AnomalyDetector::reset_drift_window() {
    window_next_ = 0;
    window_count_ = 0;
    window_sum_ = {};
    in_drift_ = false;
}

std::optional<DriftAnomaly> AnomalyDetector::update_drift(std::uint64_t seq, Timestamp t, const Normalized& v) {
    if (window_count_ == window_.size()) {
        std::transform(window_sum_.begin(), window_sum_.end(), window_[window_next_].begin(), window_sum_.begin(),
                       std::minus<>{});
    } else {
        ++window_count_;
    }
    window_[window_next_] = v;
    std::transform(window_sum_.begin(), window_sum_.end(), v.begin(), window_sum_.begin(), std::plus<>{});
    window_next_ = (window_next_ + 1) % window_.size();

    if (window_count_ < window_.size()) return std::nullopt; // not enough evidence yet

    const double n = static_cast<double>(window_count_);
    const double score = std::abs(*std::max_element(window_sum_.begin(), window_sum_.end(),
                                                    [](double a, double b) { return std::abs(a) < std::abs(b); })) / n;

    // Hysteresis: raise above the threshold, clear only below half of it, so one drift is reported once.
    if (!in_drift_ && score > drift_threshold_) {
        in_drift_ = true;
        return DriftAnomaly{seq, t, score};
    }
    if (in_drift_ && score < drift_threshold_ / 2.0) in_drift_ = false;
    return std::nullopt;
}

} // namespace sensor
