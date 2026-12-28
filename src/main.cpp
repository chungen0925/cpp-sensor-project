#include "sensor/pipeline.hpp"
#include "sensor/simulator.hpp"

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace {

struct Options {
    double duration_s = 10.0;
    double rate_hz = 100.0;
    bool realtime = true;
    sensor::OverflowPolicy policy = sensor::OverflowPolicy::DropOldest;
    std::size_t capacity = 256;
    std::uint64_t seed = 42;
    double dropout_prob = 0.002;
    double spike_prob = 0.002;
    double drift_start_s = 6.0; // < 0 disables
    double drift_rate = 1.5;    // m/s
    bool list_anomalies = false;
};

void print_usage(const char* argv0) {
    std::printf(
        "Usage: %s [options]\n"
        "  --duration <s>       run time in seconds of stream time (default 10)\n"
        "  --rate <hz>          sensor rate (default 100)\n"
        "  --fast               do not pace in real time; push as fast as possible\n"
        "  --policy block|drop  ring buffer overflow policy (default drop)\n"
        "  --capacity <n>       ring buffer capacity (default 256)\n"
        "  --seed <n>           RNG seed (default 42)\n"
        "  --dropout-prob <p>   per-sample probability that a dropout starts (default 0.002)\n"
        "  --spike-prob <p>     per-sample probability of a position spike (default 0.002)\n"
        "  --drift-start <s>    when position drift begins, negative disables (default 6)\n"
        "  --drift-rate <m/s>   drift rate (default 1.5)\n"
        "  --list               print every anomaly\n",
        argv0);
}

Options parse(int argc, char** argv) {
    Options o;
    const std::vector<std::string_view> args(argv + 1, argv + argc);
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string_view a = args[i];
        auto value = [&]() -> std::string {
            if (i + 1 >= args.size()) throw std::invalid_argument("missing value for " + std::string(a));
            return std::string(args[++i]);
        };
        if (a == "--duration") o.duration_s = std::stod(value());
        else if (a == "--rate") o.rate_hz = std::stod(value());
        else if (a == "--fast") o.realtime = false;
        else if (a == "--policy") {
            const auto p = value();
            if (p == "block") o.policy = sensor::OverflowPolicy::Block;
            else if (p == "drop") o.policy = sensor::OverflowPolicy::DropOldest;
            else throw std::invalid_argument("--policy must be block or drop");
        }
        else if (a == "--capacity") o.capacity = std::stoul(value());
        else if (a == "--seed") o.seed = std::stoull(value());
        else if (a == "--dropout-prob") o.dropout_prob = std::stod(value());
        else if (a == "--spike-prob") o.spike_prob = std::stod(value());
        else if (a == "--drift-start") o.drift_start_s = std::stod(value());
        else if (a == "--drift-rate") o.drift_rate = std::stod(value());
        else if (a == "--list") o.list_anomalies = true;
        else if (a == "-h" || a == "--help") { print_usage(argv[0]); std::exit(0); }
        else throw std::invalid_argument("unknown option " + std::string(a));
    }
    return o;
}

} // namespace

int main(int argc, char** argv) {
    try {
        const Options opt = parse(argc, argv);

        sensor::SimulatorConfig sim;
        sim.rate_hz = opt.rate_hz;
        sim.max_samples = static_cast<std::uint64_t>(opt.duration_s * opt.rate_hz);
        sim.seed = opt.seed;
        sim.dropout_start_prob = opt.dropout_prob;
        sim.spike_prob = opt.spike_prob;
        if (opt.drift_start_s >= 0.0) {
            sim.drift = sensor::DriftEvent{static_cast<std::uint64_t>(opt.drift_start_s * opt.rate_hz),
                                           {opt.drift_rate, 0.0}};
        }

        sensor::PipelineConfig pc;
        pc.buffer_capacity = opt.capacity;
        pc.overflow_policy = opt.policy;
        pc.realtime = opt.realtime;

        sensor::Pipeline pipeline(std::make_unique<sensor::SensorSimulator>(sim), sensor::ProcessorConfig{}, pc);
        std::printf("Running %.1fs of %.0f Hz stream (%s, policy=%s, capacity=%zu)...\n", opt.duration_s,
                    opt.rate_hz, opt.realtime ? "real time" : "fast",
                    opt.policy == sensor::OverflowPolicy::Block ? "block" : "drop-oldest", opt.capacity);

        const sensor::PipelineStats s = pipeline.run();

        std::printf("\n== Throughput ==\n");
        std::printf("  produced %llu, consumed %llu, buffer overwrites %llu, lost in transport %llu\n",
                    static_cast<unsigned long long>(s.produced), static_cast<unsigned long long>(s.consumed),
                    static_cast<unsigned long long>(s.buffer_overwrites),
                    static_cast<unsigned long long>(s.transport_lost));
        std::printf("  wall time %.3fs (%.0f samples/s)\n", s.wall_time.count(),
                    static_cast<double>(s.consumed) / s.wall_time.count());
        std::printf("== Latency (enqueue -> processed) ==\n");
        std::printf("  p50 %.0f us, p99 %.0f us, max %.0f us\n", s.latency.p50_us, s.latency.p99_us,
                    s.latency.max_us);
        std::printf("== Accuracy (position RMSE vs truth) ==\n");
        std::printf("  raw %.2f m  ->  filtered %.2f m\n", s.raw_rmse_m, s.filtered_rmse_m);
        std::printf("== Anomalies ==\n");
        std::printf("  spikes %llu, dropouts %llu, drift %llu   (missing samples %llu)\n",
                    static_cast<unsigned long long>(s.spikes), static_cast<unsigned long long>(s.dropouts),
                    static_cast<unsigned long long>(s.drifts),
                    static_cast<unsigned long long>(s.missing_measurements));

        const std::size_t shown = opt.list_anomalies ? s.anomalies.size() : std::min<std::size_t>(s.anomalies.size(), 10);
        for (std::size_t i = 0; i < shown; ++i) std::printf("  %s\n", sensor::to_string(s.anomalies[i]).c_str());
        if (shown < s.anomalies.size()) std::printf("  ... %zu more (use --list)\n", s.anomalies.size() - shown);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        print_usage(argv[0]);
        return 1;
    }
}
