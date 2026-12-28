#pragma once

#include "sensor/processor.hpp"
#include "sensor/ring_buffer.hpp"
#include "sensor/simulator.hpp"
#include "sensor/types.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

namespace sensor {

// RAII thread: joins in its destructor, so a thread can never be left
// joinable (that would call std::terminate). Move-only, like std::thread.
class JoiningThread {
public:
    JoiningThread() = default;
    template <class F>
    explicit JoiningThread(F&& f) : thread_(std::forward<F>(f)) {}

    JoiningThread(JoiningThread&&) noexcept = default;
    JoiningThread& operator=(JoiningThread&& other) noexcept {
        if (this != &other) {
            join();
            thread_ = std::move(other.thread_);
        }
        return *this;
    }
    JoiningThread(const JoiningThread&) = delete;
    JoiningThread& operator=(const JoiningThread&) = delete;

    ~JoiningThread() { join(); }

    void join() {
        if (thread_.joinable()) thread_.join();
    }

private:
    std::thread thread_;
};

struct PipelineConfig {
    std::size_t buffer_capacity = 256;
    OverflowPolicy overflow_policy = OverflowPolicy::DropOldest;
    bool realtime = true; // pace the producer at the sensor rate; false = as fast as possible
};

struct LatencySummary {
    double p50_us{};
    double p99_us{};
    double max_us{};
};

struct PipelineStats {
    std::uint64_t produced = 0;
    std::uint64_t consumed = 0;
    std::uint64_t buffer_overwrites = 0; // evicted by DropOldest
    std::uint64_t transport_lost = 0;    // seq gaps seen by the consumer
    std::uint64_t measurements = 0;
    std::uint64_t missing_measurements = 0;
    std::uint64_t spikes = 0;
    std::uint64_t dropouts = 0;
    std::uint64_t drifts = 0;
    double raw_rmse_m = 0.0;      // raw measurement position error vs truth
    double filtered_rmse_m = 0.0; // filtered position error vs truth
    LatencySummary latency;       // enqueue -> processed, wall clock
    std::chrono::duration<double> wall_time{};
    std::vector<Anomaly> anomalies;
};

// Producer thread: source -> ring buffer. Consumer thread: ring buffer -> processor.
class Pipeline {
public:
    Pipeline(std::unique_ptr<ISensorSource> source, ProcessorConfig processor_config,
             PipelineConfig pipeline_config);

    // The worker threads capture `this`, so a Pipeline must never move.
    Pipeline(const Pipeline&) = delete;
    Pipeline& operator=(const Pipeline&) = delete;
    Pipeline(Pipeline&&) = delete;
    Pipeline& operator=(Pipeline&&) = delete;
    ~Pipeline() = default;

    // Runs until the source is exhausted or request_stop() is called; returns once both threads have joined.
    PipelineStats run();

    // Safe from any thread.
    void request_stop() noexcept { stop_requested_.store(true, std::memory_order_relaxed); }

    // Readable while running, e.g. by a monitor.
    [[nodiscard]] std::uint64_t produced() const noexcept { return produced_.load(std::memory_order_relaxed); }
    [[nodiscard]] std::uint64_t consumed() const noexcept { return consumed_.load(std::memory_order_relaxed); }

private:
    using Buffer = RingBuffer<SensorSample>;

    void produce(Buffer& buffer);
    void consume(Buffer& buffer, PipelineStats& stats);

    std::unique_ptr<ISensorSource> source_;
    SensorProcessor processor_;
    PipelineConfig config_;
    std::atomic<bool> stop_requested_{false};
    std::atomic<std::uint64_t> produced_{0};
    std::atomic<std::uint64_t> consumed_{0};
};

} // namespace sensor
