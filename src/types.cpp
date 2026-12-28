#include "sensor/types.hpp"

#include <cstdio>
#include <variant>

namespace sensor {

std::string to_string(const Anomaly& anomaly) {
    char buf[128];
    std::visit(
        Overloaded{
            [&](const SpikeAnomaly& a) {
                std::snprintf(buf, sizeof buf, "[%8.3fs] seq=%-7llu SPIKE    nis=%.1f", to_seconds(a.t),
                              static_cast<unsigned long long>(a.seq), a.nis);
            },
            [&](const DropoutAnomaly& a) {
                std::snprintf(buf, sizeof buf, "[%8.3fs] seq=%-7llu DROPOUT  gap=%.0fms", to_seconds(a.t),
                              static_cast<unsigned long long>(a.seq), to_seconds(a.gap) * 1000.0);
            },
            [&](const DriftAnomaly& a) {
                std::snprintf(buf, sizeof buf, "[%8.3fs] seq=%-7llu DRIFT    score=%.2f", to_seconds(a.t),
                              static_cast<unsigned long long>(a.seq), a.score);
            },
        },
        anomaly);
    return buf;
}

} // namespace sensor
