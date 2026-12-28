#pragma once

#include "sensor/processor.hpp"
#include "sensor/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace sensor::test {

struct Run {
    std::vector<SensorSample> samples;
    std::vector<ProcessResult> results;

    [[nodiscard]] std::vector<Anomaly> anomalies() const {
        std::vector<Anomaly> out;
        for (const auto& r : results) out.insert(out.end(), r.anomalies.begin(), r.anomalies.end());
        return out;
    }

    template <class A>
    [[nodiscard]] std::vector<A> of_type() const {
        std::vector<A> out;
        for (const auto& a : anomalies())
            if (const auto* p = std::get_if<A>(&a)) out.push_back(*p);
        return out;
    }
};

// Runs a simulator through a processor synchronously: no threads, deterministic.
inline Run run_offline(SimulatorConfig sim_config, ProcessorConfig proc_config = {}) {
    SensorSimulator sim(std::move(sim_config));
    SensorProcessor proc(proc_config);
    Run run;
    while (auto s = sim.next()) {
        run.results.push_back(proc.process(*s));
        run.samples.push_back(std::move(*s));
    }
    return run;
}

inline SimulatorConfig clean_config(std::uint64_t samples, std::uint64_t seed = 7) {
    SimulatorConfig c;
    c.max_samples = samples;
    c.seed = seed;
    return c;
}

} // namespace sensor::test
