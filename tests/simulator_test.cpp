#include "sensor/simulator.hpp"
#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numeric>

using namespace sensor;

TEST(Simulator, SameSeedSameStream) {
    SensorSimulator a(test::clean_config(100, 1));
    SensorSimulator b(test::clean_config(100, 1));
    for (int i = 0; i < 100; ++i) {
        const auto sa = a.next();
        const auto sb = b.next();
        ASSERT_TRUE(sa && sb);
        EXPECT_EQ(sa->measurement->position, sb->measurement->position);
    }
}

TEST(Simulator, DifferentSeedsDiffer) {
    SensorSimulator a(test::clean_config(1, 1));
    SensorSimulator b(test::clean_config(1, 2));
    EXPECT_NE(a.next()->measurement->position, b.next()->measurement->position);
}

TEST(Simulator, StopsAtMaxSamplesWithTimestampsAtRate) {
    auto cfg = test::clean_config(250);
    cfg.rate_hz = 50.0;
    SensorSimulator sim(cfg);
    std::uint64_t n = 0;
    while (auto s = sim.next()) {
        EXPECT_EQ(s->seq, n);
        EXPECT_NEAR(to_seconds(s->t), static_cast<double>(n) / 50.0, 1e-9);
        ++n;
    }
    EXPECT_EQ(n, 250u);
}

TEST(Simulator, TruthFliesTheOrbit) {
    SensorSimulator sim(test::clean_config(1));
    for (double t : {0.0, 3.7, 42.0, 125.6}) {
        const auto m = sim.truth_at(t);
        EXPECT_NEAR(m.position.norm(), 400.0, 1e-9);
        EXPECT_NEAR(m.velocity.norm(), 20.0, 1e-9);
        EXPECT_NEAR(m.heading_rad, std::atan2(m.velocity.y, m.velocity.x), 1e-12);
    }
}

TEST(Simulator, NoiseMatchesConfiguredSigma) {
    auto cfg = test::clean_config(20'000);
    cfg.position_noise_m = 3.0;
    SensorSimulator sim(cfg);
    std::vector<double> errors;
    while (auto s = sim.next()) errors.push_back(s->measurement->position.x - s->truth.position.x);
    const double n = static_cast<double>(errors.size());
    const double mean = std::accumulate(errors.begin(), errors.end(), 0.0) / n;
    const double var = std::accumulate(errors.begin(), errors.end(), 0.0,
                                       [mean](double acc, double e) { return acc + (e - mean) * (e - mean); }) / n;
    EXPECT_NEAR(mean, 0.0, 0.1);
    EXPECT_NEAR(std::sqrt(var), 3.0, 0.1);
}

TEST(Simulator, ScheduledDropoutRemovesExactSamples) {
    auto cfg = test::clean_config(30);
    cfg.dropouts.push_back({10, 5});
    SensorSimulator sim(cfg);
    while (auto s = sim.next()) {
        const bool expected_missing = s->seq >= 10 && s->seq < 15;
        EXPECT_EQ(!s->measurement.has_value(), expected_missing) << "seq " << s->seq;
    }
}

TEST(Simulator, ScheduledSpikeAndDriftAreApplied) {
    auto cfg = test::clean_config(301);
    cfg.position_noise_m = 0.0;
    cfg.spikes.push_back({5, {100.0, 0.0}});
    cfg.drift = DriftEvent{100, {2.0, 0.0}}; // 2 m/s from seq 100
    SensorSimulator sim(cfg);
    while (auto s = sim.next()) {
        const double bias = s->measurement->position.x - s->truth.position.x;
        // Braces required: gtest macros expand to if/else, which GCC flags as a dangling else.
        if (s->seq == 5) {
            EXPECT_NEAR(bias, 100.0, 1e-9);
        } else if (s->seq == 300) {
            EXPECT_NEAR(bias, 4.0, 1e-9); // 2 s after drift start
        } else if (s->seq < 100) {
            EXPECT_NEAR(bias, 0.0, 1e-9);
        }
    }
}

TEST(Simulator, RejectsInvalidConfig) {
    SimulatorConfig cfg;
    cfg.rate_hz = 0.0;
    EXPECT_THROW(SensorSimulator{cfg}, std::invalid_argument);
}
