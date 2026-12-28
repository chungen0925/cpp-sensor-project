#include "sensor/kalman_filter.hpp"
#include "sensor/tracker.hpp"
#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numeric>

using namespace sensor;

namespace {

double rmse(const test::Run& run, bool filtered, std::size_t skip = 50) {
    double sq = 0.0;
    std::size_t n = 0;
    for (std::size_t i = skip; i < run.samples.size(); ++i) {
        const auto& s = run.samples[i];
        const auto& est = filtered ? run.results[i].estimate : s.measurement;
        if (!est) continue;
        const Vec2 d = est->position - s.truth.position;
        sq += d.x * d.x + d.y * d.y;
        ++n;
    }
    return std::sqrt(sq / static_cast<double>(n));
}

} // namespace

// Estimating a constant with no process noise has a closed-form answer:
// after n updates the variance is r / (n + 1) when it starts at r.
TEST(KalmanFilter, ConstantEstimateMatchesClosedForm) {
    using KF = KalmanFilter<1, 1>;
    const double r = 4.0;
    KF kf(KF::State{0.0}, KF::StateCov{r}, KF::MeasModel{1.0}, KF::MeasCov{r});
    const KF::StateCov f{1.0};
    const KF::StateCov q{0.0};
    for (int n = 1; n <= 100; ++n) {
        kf.predict(f, q);
        const auto inn = kf.innovate(KF::Meas{10.0});
        ASSERT_TRUE(inn);
        kf.correct(*inn);
        EXPECT_NEAR(kf.covariance()(0, 0), r / (n + 1), 1e-12);
    }
    EXPECT_NEAR(kf.state()(0, 0), 10.0 * 100.0 / 101.0, 1e-9); // started at 0 with weight 1/(n+1)
}

TEST(Tracker, FilteringCutsPositionErrorSubstantially) {
    const auto run = test::run_offline(test::clean_config(5'000));
    const double raw = rmse(run, false);
    const double filtered = rmse(run, true);
    EXPECT_NEAR(raw, 2.0 * std::sqrt(2.0), 0.15); // 2 m per axis
    EXPECT_LT(filtered, 0.1 * raw) << "raw " << raw << " filtered " << filtered;
}

TEST(Tracker, VelocityAndHeadingAreAccurate) {
    const auto run = test::run_offline(test::clean_config(3'000));
    double vel_sq = 0.0;
    double max_heading_err = 0.0;
    for (std::size_t i = 100; i < run.samples.size(); ++i) {
        const auto& est = *run.results[i].estimate;
        const auto& truth = run.samples[i].truth;
        const Vec2 d = est.velocity - truth.velocity;
        vel_sq += d.x * d.x + d.y * d.y;
        max_heading_err = std::max(max_heading_err, std::abs(wrap_angle(est.heading_rad - truth.heading_rad)));
    }
    EXPECT_LT(std::sqrt(vel_sq / 2900.0), 0.25); // raw sensor: 0.71 m/s
    EXPECT_LT(max_heading_err, 0.05);            // rad, about 3 degrees
}

// A consistent filter has NIS ~ chi-square(4), mean 4. A mean far from 4 means
// Q or R is mistuned, and the NIS gate would then report false spikes or miss real ones.
TEST(Tracker, NisIsConsistentWithChiSquare) {
    SensorSimulator sim(test::clean_config(20'000));
    ConstantVelocityTracker tracker;
    std::vector<double> nis;
    std::optional<Timestamp> last;
    while (auto s = sim.next()) {
        if (last) tracker.predict(to_seconds(s->t - *last));
        last = s->t;
        if (!tracker.initialized()) {
            tracker.initialize(*s->measurement);
            continue;
        }
        const auto inn = tracker.innovate(*s->measurement);
        ASSERT_TRUE(inn);
        nis.push_back(inn->nis);
        tracker.correct(*inn);
    }
    const double mean = std::accumulate(nis.begin(), nis.end(), 0.0) / static_cast<double>(nis.size());
    EXPECT_NEAR(mean, 4.0, 0.3);
}

TEST(Tracker, CoastsThroughDropout) {
    auto cfg = test::clean_config(1'000);
    cfg.dropouts.push_back({500, 30}); // 300 ms with no data
    const auto run = test::run_offline(cfg);
    for (std::uint64_t seq = 500; seq < 530; ++seq) {
        const auto& r = run.results[seq];
        ASSERT_TRUE(r.estimate);
        EXPECT_FALSE(r.measurement_used);
        EXPECT_LT((r.estimate->position - run.samples[seq].truth.position).norm(), 1.0) << "seq " << seq;
    }
}

TEST(Tracker, NoEstimateBeforeFirstMeasurement) {
    ConstantVelocityTracker tracker;
    EXPECT_FALSE(tracker.estimate().has_value());
    tracker.predict(0.01); // must be a harmless no-op
    EXPECT_FALSE(tracker.initialized());
}
