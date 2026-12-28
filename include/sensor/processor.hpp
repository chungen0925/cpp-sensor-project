#pragma once

#include "sensor/anomaly_detector.hpp"
#include "sensor/tracker.hpp"
#include "sensor/types.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace sensor {

struct ProcessorConfig {
    TrackerConfig tracker;
    AnomalyConfig anomaly;
};

struct ProcessResult {
    std::uint64_t seq{};
    Timestamp t{};
    std::optional<Measurement> estimate; // nullopt until the track is initialised
    bool measurement_used = false;
    std::vector<Anomaly> anomalies;      // usually empty, and an empty vector does not allocate
};

// One sample in, one estimate out. Single-threaded: the pipeline runs it on the consumer thread.
class SensorProcessor {
public:
    explicit SensorProcessor(ProcessorConfig config = {});

    ProcessResult process(const SensorSample& sample);

private:
    ConstantVelocityTracker tracker_;
    AnomalyDetector detector_;
    std::optional<Timestamp> last_t_;
};

} // namespace sensor
