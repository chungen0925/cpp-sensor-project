#include "sensor/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

namespace sensor {

namespace {

// Fixed 1 us buckets up to 100 ms, allocated once: exact percentiles with no
// per-sample allocation, unlike collecting every latency in a vector.
class LatencyHistogram {
public:
    void record(Clock::duration d) {
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(d).count();
        const auto bucket = static_cast<std::size_t>(std::clamp<long long>(us, 0, kBuckets - 1));
        ++counts_[bucket];
        ++total_;
        max_us_ = std::max(max_us_, static_cast<double>(us));
    }

    [[nodiscard]] LatencySummary summary() const {
        return {percentile(0.50), percentile(0.99), max_us_};
    }

private:
    static constexpr long long kBuckets = 100'000;

    [[nodiscard]] double percentile(double p) const {
        if (total_ == 0) return 0.0;
        const auto target = static_cast<std::uint64_t>(std::ceil(p * static_cast<double>(total_)));
        std::uint64_t seen = 0;
        for (std::size_t i = 0; i < counts_.size(); ++i) {
            seen += counts_[i];
            if (seen >= target) return static_cast<double>(i);
        }
        return static_cast<double>(counts_.size() - 1);
    }

    std::vector<std::uint64_t> counts_ = std::vector<std::uint64_t>(kBuckets, 0);
    std::uint64_t total_ = 0;
    double max_us_ = 0.0;
};

double squared_error(Vec2 a, Vec2 b) {
    const Vec2 d = a - b;
    return d.x * d.x + d.y * d.y;
}

} // namespace

Pipeline::Pipeline(std::unique_ptr<ISensorSource> source, ProcessorConfig processor_config,
                   PipelineConfig pipeline_config)
    : source_(std::move(source)), processor_(processor_config), config_(pipeline_config) {
    if (!source_) throw std::invalid_argument("Pipeline: source must not be null");
}

PipelineStats Pipeline::run() {
    // shared_ptr: both worker threads hold the buffer, and neither outlives the other in a way we
    // want to encode by hand.
    auto buffer = std::make_shared<Buffer>(config_.buffer_capacity, config_.overflow_policy);
    PipelineStats stats;
    const auto start = Clock::now();

    {
        // Destruction runs bottom-up: join the producer, close the buffer, join the consumer.
        // If starting the producer throws, the buffer is still closed, so the consumer cannot hang.
        JoiningThread consumer([this, buffer, &stats] { consume(*buffer, stats); });
        struct CloseOnExit {
            Buffer& b;
            ~CloseOnExit() { b.close(); }
        } close_guard{*buffer};
        JoiningThread producer([this, buffer] { produce(*buffer); });
    }

    stats.wall_time = Clock::now() - start;
    stats.produced = produced_.load();
    stats.buffer_overwrites = buffer->overwritten();
    return stats;
}

void Pipeline::produce(Buffer& buffer) {
    const std::chrono::duration<double> period{1.0 / source_->rate_hz()};
    const auto start = Clock::now();

    while (!stop_requested_.load(std::memory_order_relaxed)) {
        auto sample = source_->next();
        if (!sample) break;
        if (config_.realtime) {
            // sleep_until an absolute deadline, not sleep_for: per-tick jitter does not accumulate as drift.
            std::this_thread::sleep_until(
                start + std::chrono::duration_cast<Clock::duration>(period * static_cast<double>(sample->seq)));
        }
        sample->produced_at = Clock::now();
        if (buffer.push(std::move(*sample)) == PushResult::Closed) break;
        produced_.fetch_add(1, std::memory_order_relaxed);
    }
    buffer.close(); // tell the consumer: nothing more is coming
}

void Pipeline::consume(Buffer& buffer, PipelineStats& stats) {
    LatencyHistogram latency;
    double raw_sq = 0.0;
    double filtered_sq = 0.0;
    std::uint64_t filtered_n = 0;
    std::optional<std::uint64_t> last_seq;

    while (auto sample = buffer.pop()) {
        ProcessResult result = processor_.process(*sample);
        latency.record(Clock::now() - sample->produced_at);
        consumed_.fetch_add(1, std::memory_order_relaxed);

        ++stats.consumed;
        if (last_seq && sample->seq > *last_seq + 1) stats.transport_lost += sample->seq - *last_seq - 1;
        last_seq = sample->seq;

        if (sample->measurement) {
            ++stats.measurements;
            raw_sq += squared_error(sample->measurement->position, sample->truth.position);
        } else {
            ++stats.missing_measurements;
        }
        if (result.estimate) {
            ++filtered_n;
            filtered_sq += squared_error(result.estimate->position, sample->truth.position);
        }

        for (auto& anomaly : result.anomalies) {
            std::visit(Overloaded{
                           [&](const SpikeAnomaly&) { ++stats.spikes; },
                           [&](const DropoutAnomaly&) { ++stats.dropouts; },
                           [&](const DriftAnomaly&) { ++stats.drifts; },
                       },
                       anomaly);
            stats.anomalies.push_back(std::move(anomaly));
        }
    }

    stats.raw_rmse_m = stats.measurements ? std::sqrt(raw_sq / static_cast<double>(stats.measurements)) : 0.0;
    stats.filtered_rmse_m = filtered_n ? std::sqrt(filtered_sq / static_cast<double>(filtered_n)) : 0.0;
    stats.latency = latency.summary();
}

} // namespace sensor
