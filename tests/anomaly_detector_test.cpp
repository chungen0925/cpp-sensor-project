#include "sensor/anomaly_detector.hpp"
#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <algorithm>

using namespace sensor;
using namespace std::chrono_literals;

namespace {

ConstantVelocityTracker::Innovation innovation_with(double nis, double normalized_bias = 0.0) {
    ConstantVelocityTracker::Innovation inn;
    inn.covariance = ConstantVelocityTracker::Filter::MeasCov::identity();
    inn.covariance_inv = inn.covariance;
    for (std::size_t i = 0; i < 4; ++i) inn.residual(i, 0) = normalized_bias;
    inn.nis = nis;
    return inn;
}

Timestamp at(std::uint64_t seq) { return std::chrono::milliseconds(10 * seq); }

} // namespace

// --- Spikes

TEST(SpikeDetection, InjectedSpikeIsFlaggedAndRejected) {
    auto cfg = test::clean_config(1'000);
    cfg.spikes.push_back({600, {40.0, -25.0}});
    const auto run = test::run_offline(cfg);

    const auto spikes = run.of_type<SpikeAnomaly>();
    const auto hit = std::find_if(spikes.begin(), spikes.end(), [](const SpikeAnomaly& s) { return s.seq == 600; });
    ASSERT_NE(hit, spikes.end());
    EXPECT_GT(hit->nis, 100.0);
    // The gate is statistical (p = 1e-4), so a stray borderline NIS ~25 may also trip it.
    EXPECT_LE(spikes.size(), 2u);
    EXPECT_FALSE(run.results[600].measurement_used);
    // Rejected: the estimate did not jump toward the bad measurement.
    EXPECT_LT((run.results[600].estimate->position - run.samples[600].truth.position).norm(), 1.0);
}

TEST(SpikeDetection, RandomSpikesAreAllCaught) {
    auto cfg = test::clean_config(20'000);
    cfg.spike_prob = 0.003;
    cfg.spike_magnitude_m = 30.0;
    const auto run = test::run_offline(cfg);

    std::size_t injected = 0;
    std::size_t caught = 0;
    for (std::size_t i = 0; i < run.samples.size(); ++i) {
        const auto& s = run.samples[i];
        if ((s.measurement->position - s.truth.position).norm() > 20.0) {
            ++injected;
            if (!run.results[i].measurement_used) ++caught;
        }
    }
    ASSERT_GT(injected, 30u);
    EXPECT_EQ(caught, injected);
}

TEST(SpikeDetection, RepeatedOutliersReinitializeTheTrack) {
    AnomalyConfig cfg;
    cfg.max_consecutive_rejects = 3;
    AnomalyDetector det(cfg);
    EXPECT_EQ(det.assess(1, at(1), innovation_with(100.0)).action, AnomalyDetector::Action::Reject);
    EXPECT_EQ(det.assess(2, at(2), innovation_with(100.0)).action, AnomalyDetector::Action::Reject);
    EXPECT_EQ(det.assess(3, at(3), innovation_with(100.0)).action, AnomalyDetector::Action::Reinitialize);
    EXPECT_EQ(det.assess(4, at(4), innovation_with(1.0)).action, AnomalyDetector::Action::Accept);
}

TEST(SpikeDetection, TrackRecoversFromPositionJump) {
    // A real 200 m jump that persists, e.g. a sensor re-locking: reinitialise rather than reject forever.
    auto cfg = test::clean_config(1'000);
    for (std::uint64_t s = 400; s < 1'000; ++s) cfg.spikes.push_back({s, {200.0, 0.0}});
    const auto run = test::run_offline(cfg);
    const auto& last = run.results.back();
    const Vec2 expected = run.samples.back().truth.position + Vec2{200.0, 0.0};
    EXPECT_LT((last.estimate->position - expected).norm(), 2.0);
}

// --- Dropouts

TEST(DropoutDetection, LongDropoutReportedOnce) {
    auto cfg = test::clean_config(500);
    cfg.dropouts.push_back({200, 20}); // 200 ms
    const auto run = test::run_offline(cfg);
    const auto drops = run.of_type<DropoutAnomaly>();
    ASSERT_EQ(drops.size(), 1u);
    EXPECT_EQ(drops[0].seq, 204u); // last good at 199, gap reaches 50 ms at 204
    EXPECT_EQ(drops[0].gap, 50ms);
}

TEST(DropoutDetection, ShortGapIsNotAnAnomaly) {
    auto cfg = test::clean_config(500);
    cfg.dropouts.push_back({200, 3}); // 30 ms: within tolerance
    const auto run = test::run_offline(cfg);
    EXPECT_TRUE(run.of_type<DropoutAnomaly>().empty());
}

TEST(DropoutDetection, GapFromLostSamplesIsDetected) {
    // Samples never arrive (e.g. evicted by the ring buffer): there is no on_missing call at all.
    AnomalyDetector det;
    EXPECT_FALSE(det.on_present(0, at(0)));
    EXPECT_FALSE(det.on_present(1, at(1)));
    const auto gap = det.on_present(30, at(30));
    ASSERT_TRUE(gap);
    EXPECT_EQ(gap->gap, 290ms);
}

// --- Drift

TEST(DriftDetection, SlowPositionDriftIsDetected) {
    auto cfg = test::clean_config(3'000);
    cfg.drift = DriftEvent{1'000, {0.0, 1.0}}; // 1 m/s, about 0.5 sigma of position noise per second
    const auto run = test::run_offline(cfg);
    const auto drifts = run.of_type<DriftAnomaly>();
    ASSERT_EQ(drifts.size(), 1u);
    EXPECT_GT(drifts[0].seq, 1'000u);
    EXPECT_LT(drifts[0].seq, 1'300u) << "detected within 3 s";
}

TEST(DriftDetection, BiasedInnovationsTripTheWindowOnce) {
    AnomalyConfig cfg;
    cfg.drift_window = 50;
    AnomalyDetector det(cfg);
    int reports = 0;
    for (std::uint64_t i = 0; i < 200; ++i) {
        if (det.assess(i, at(i), innovation_with(1.0, 1.0)).drift) ++reports;
    }
    EXPECT_EQ(reports, 1) << "hysteresis: one drift, one report";
    EXPECT_TRUE(det.in_drift());
    for (std::uint64_t i = 200; i < 260; ++i) det.assess(i, at(i), innovation_with(1.0, 0.0));
    EXPECT_FALSE(det.in_drift()) << "clears once innovations are unbiased again";
}

// --- False alarms

TEST(FalseAlarms, CleanStreamIsQuiet) {
    const auto run = test::run_offline(test::clean_config(30'000, 11)); // 5 minutes
    EXPECT_TRUE(run.of_type<DriftAnomaly>().empty());
    EXPECT_TRUE(run.of_type<DropoutAnomaly>().empty());
    EXPECT_LE(run.of_type<SpikeAnomaly>().size(), 10u); // gate p=1e-4: expect ~3
}
