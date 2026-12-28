#include "sensor/pipeline.hpp"
#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

using namespace sensor;
using namespace std::chrono_literals;

namespace {

PipelineConfig fast(OverflowPolicy policy, std::size_t capacity = 64) {
    PipelineConfig c;
    c.realtime = false;
    c.overflow_policy = policy;
    c.buffer_capacity = capacity;
    return c;
}

// A source other than the simulator: the pipeline depends only on the interface.
class ScriptedSource final : public ISensorSource {
public:
    explicit ScriptedSource(std::vector<SensorSample> samples) : samples_(std::move(samples)) {}
    std::optional<SensorSample> next() override {
        if (i_ >= samples_.size()) return std::nullopt;
        return samples_[i_++];
    }
    [[nodiscard]] double rate_hz() const override { return 100.0; }

private:
    std::vector<SensorSample> samples_;
    std::size_t i_ = 0;
};

} // namespace

TEST(Pipeline, BlockPolicyIsLosslessAtFullSpeed) {
    Pipeline p(std::make_unique<SensorSimulator>(test::clean_config(20'000)), {}, fast(OverflowPolicy::Block, 8));
    const auto stats = p.run();
    EXPECT_EQ(stats.produced, 20'000u);
    EXPECT_EQ(stats.consumed, 20'000u);
    EXPECT_EQ(stats.buffer_overwrites, 0u);
    EXPECT_EQ(stats.transport_lost, 0u);
    EXPECT_LT(stats.filtered_rmse_m, stats.raw_rmse_m * 0.2);
}

TEST(Pipeline, DropOldestCountsEveryLostSample) {
    Pipeline p(std::make_unique<SensorSimulator>(test::clean_config(50'000)), {},
               fast(OverflowPolicy::DropOldest, 4));
    const auto stats = p.run();
    EXPECT_EQ(stats.produced, 50'000u);
    EXPECT_EQ(stats.consumed + stats.buffer_overwrites, stats.produced);
    EXPECT_LE(stats.transport_lost, stats.buffer_overwrites);
}

TEST(Pipeline, MatchesOfflineProcessingExactly) {
    // Threading must not change results: the pipeline equals a single-threaded run.
    auto cfg = test::clean_config(5'000);
    cfg.spike_prob = 0.01;
    cfg.dropout_start_prob = 0.01;
    cfg.drift = DriftEvent{3'000, {1.0, 1.0}};
    const auto offline = test::run_offline(cfg);

    Pipeline p(std::make_unique<SensorSimulator>(cfg), {}, fast(OverflowPolicy::Block));
    const auto stats = p.run();
    EXPECT_EQ(stats.anomalies.size(), offline.anomalies().size());
    EXPECT_EQ(stats.spikes, offline.of_type<SpikeAnomaly>().size());
    EXPECT_EQ(stats.dropouts, offline.of_type<DropoutAnomaly>().size());
    EXPECT_EQ(stats.drifts, offline.of_type<DriftAnomaly>().size());
}

TEST(Pipeline, RealtimePacingFollowsSensorRate) {
    PipelineConfig pc;
    pc.realtime = true;
    Pipeline p(std::make_unique<SensorSimulator>(test::clean_config(30)), {}, pc);
    const auto stats = p.run();
    EXPECT_EQ(stats.consumed, 30u);
    EXPECT_GE(stats.wall_time, 280ms); // 29 periods of 10 ms
    EXPECT_LT(stats.wall_time, 2s);
}

TEST(Pipeline, RequestStopEndsAnUnboundedStream) {
    PipelineConfig pc;
    pc.realtime = true;
    Pipeline p(std::make_unique<SensorSimulator>(test::clean_config(0)), {}, pc); // 0 = never ends
    std::thread stopper([&] {
        std::this_thread::sleep_for(100ms);
        p.request_stop();
    });
    const auto stats = p.run();
    stopper.join();
    EXPECT_GT(stats.consumed, 0u);
    EXPECT_EQ(stats.consumed, stats.produced);
}

TEST(Pipeline, AcceptsAnySensorSource) {
    std::vector<SensorSample> samples(3);
    for (std::uint64_t i = 0; i < 3; ++i) {
        samples[i].seq = i;
        samples[i].t = std::chrono::milliseconds(10 * i);
    }
    Pipeline p(std::make_unique<ScriptedSource>(samples), {}, fast(OverflowPolicy::Block));
    const auto stats = p.run();
    EXPECT_EQ(stats.consumed, 3u);
    EXPECT_EQ(stats.missing_measurements, 3u);
}

TEST(Pipeline, NullSourceIsRejected) {
    EXPECT_THROW(Pipeline(nullptr, {}, {}), std::invalid_argument);
}
