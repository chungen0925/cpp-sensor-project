#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <string>
#include <variant>

namespace sensor {

using Clock = std::chrono::steady_clock;

// Simulated stream time since the first sample. The processing logic only ever
// looks at this, never at the wall clock, so it is deterministic and testable.
using Timestamp = std::chrono::nanoseconds;

struct Vec2 {
    double x{};
    double y{};

    constexpr Vec2& operator+=(Vec2 o) { x += o.x; y += o.y; return *this; }
    constexpr Vec2& operator-=(Vec2 o) { x -= o.x; y -= o.y; return *this; }
    friend constexpr Vec2 operator+(Vec2 a, Vec2 b) { return a += b; }
    friend constexpr Vec2 operator-(Vec2 a, Vec2 b) { return a -= b; }
    friend constexpr Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
    friend constexpr Vec2 operator*(double s, Vec2 a) { return a * s; }
    friend constexpr bool operator==(Vec2, Vec2) = default;

    [[nodiscard]] double norm() const { return std::hypot(x, y); }
};

// One reading of the navigation sensor (think GPS + velocity + compass).
struct Measurement {
    Vec2 position;       // m
    Vec2 velocity;       // m/s
    double heading_rad{}; // [-pi, pi)
};

struct SensorSample {
    std::uint64_t seq{};
    Timestamp t{};
    std::optional<Measurement> measurement; // nullopt = sensor dropout
    Measurement truth;                      // ground truth: only a simulator has it, used for scoring
    Clock::time_point produced_at{};        // wall clock at enqueue, for latency measurement
};

// --- Anomalies: a closed set of alternatives, so std::variant rather than a class hierarchy.

struct SpikeAnomaly {
    std::uint64_t seq{};
    Timestamp t{};
    double nis{}; // normalised innovation squared that tripped the gate
};

struct DropoutAnomaly {
    std::uint64_t seq{};
    Timestamp t{};
    Timestamp gap{}; // time since the last good measurement
};

struct DriftAnomaly {
    std::uint64_t seq{};
    Timestamp t{};
    double score{}; // largest |mean normalised innovation| over the window
};

using Anomaly = std::variant<SpikeAnomaly, DropoutAnomaly, DriftAnomaly>;

[[nodiscard]] std::string to_string(const Anomaly& anomaly);

// Helper for std::visit with a set of lambdas.
template <class... Ts>
struct Overloaded : Ts... { using Ts::operator()...; };
template <class... Ts>
Overloaded(Ts...) -> Overloaded<Ts...>;

[[nodiscard]] inline double wrap_angle(double rad) {
    constexpr double two_pi = 2.0 * std::numbers::pi;
    double r = std::fmod(rad + std::numbers::pi, two_pi);
    if (r < 0.0) r += two_pi;
    return r - std::numbers::pi;
}

[[nodiscard]] inline double to_seconds(Timestamp t) {
    return std::chrono::duration<double>(t).count();
}

} // namespace sensor
