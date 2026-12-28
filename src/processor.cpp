#include "sensor/processor.hpp"

namespace sensor {

SensorProcessor::SensorProcessor(ProcessorConfig config) : tracker_(config.tracker), detector_(config.anomaly) {}

ProcessResult SensorProcessor::process(const SensorSample& sample) {
    ProcessResult out;
    out.seq = sample.seq;
    out.t = sample.t;

    // Predict across whatever time has passed, including lost samples.
    if (last_t_ && sample.t > *last_t_) tracker_.predict(to_seconds(sample.t - *last_t_));
    last_t_ = sample.t;

    if (!sample.measurement) {
        if (auto a = detector_.on_missing(sample.seq, sample.t)) out.anomalies.emplace_back(*a);
        out.estimate = tracker_.estimate(); // coast on the prediction
        return out;
    }

    const Measurement& z = *sample.measurement;
    if (auto a = detector_.on_present(sample.seq, sample.t)) out.anomalies.emplace_back(*a);

    if (!tracker_.initialized()) {
        tracker_.initialize(z);
        out.measurement_used = true;
    } else if (auto inn = tracker_.innovate(z)) {
        const auto verdict = detector_.assess(sample.seq, sample.t, *inn);
        if (verdict.spike) out.anomalies.emplace_back(*verdict.spike);
        if (verdict.drift) out.anomalies.emplace_back(*verdict.drift);

        switch (verdict.action) {
        case AnomalyDetector::Action::Accept:
            tracker_.correct(*inn);
            out.measurement_used = true;
            break;
        case AnomalyDetector::Action::Reject:
            break;
        case AnomalyDetector::Action::Reinitialize:
            tracker_.initialize(z);
            out.measurement_used = true;
            break;
        }
    }

    out.estimate = tracker_.estimate();
    return out;
}

} // namespace sensor
