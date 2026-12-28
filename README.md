# Sensor Stream Processor (C++20)

A real-time navigation-sensor pipeline of the kind found in an autonomy
stack: a simulated 100 Hz sensor feeds a thread-safe ring buffer, and a
consumer thread smooths the stream with a Kalman filter and flags spikes,
dropouts and drift as they happen.

```
 producer thread                                    consumer thread
┌─────────────────┐   push    ┌──────────────┐  pop  ┌───────────────────────────────┐
│ SensorSimulator │ ────────▶ │  RingBuffer  │ ────▶ │ SensorProcessor               │
│ (ISensorSource) │           │ Block |      │       │  ├ ConstantVelocityTracker    │
│ 100 Hz, noise,  │           │ DropOldest   │       │  │   (KalmanFilter<4,4>)       │
│ dropouts, spike,│           └──────────────┘       │  └ AnomalyDetector            │
│ drift           │             shared_ptr           │      spike / dropout / drift  │
└─────────────────┘                                  └───────────────────────────────┘
```

## Results

| | Value |
|---|---|
| Position RMSE, raw → filtered (clean stream) | 2.84 m → 0.15 m |
| False spike alarms on a clean stream | ~1 per 10,000 samples (by design: chi-square gate at p = 1e-4) |
| Drift detection delay, 1.5 m/s position drift | ~1.7 s |
| Throughput, `--fast --policy block` | ~2.5 M samples/s (Apple Silicon, Release) |
| Latency enqueue → processed, real time 100 Hz | p50 ≈ 30 µs, p99 ≈ 1 ms (macOS) |

48 unit tests pass in plain, AddressSanitizer, ThreadSanitizer and
UndefinedBehaviorSanitizer builds.

## Build and run

Requires CMake ≥ 3.20 and a C++20 compiler (Clang 16+ or GCC 12+). GoogleTest
is used if installed, otherwise fetched automatically.

```bash
scripts/build.sh                      # Release build + all tests
scripts/build.sh --sanitizer thread   # ThreadSanitizer (also: address, undefined)

./build/release/sensor_app                   # 10 s in real time, faults on
./build/release/sensor_app --fast --list     # as fast as possible, list every anomaly
./build/release/sensor_app --fast --policy block --duration 600 --drift-start -1
./build/release/sensor_app --help
```

Sample output (`sensor_app`, real time):

```
== Throughput ==
  produced 1000, consumed 1000, buffer overwrites 0, lost in transport 0
== Latency (enqueue -> processed) ==
  p50 31 us, p99 985 us, max 5584 us
== Accuracy (position RMSE vs truth) ==
  raw 4.48 m  ->  filtered 0.74 m
== Anomalies ==
  spikes 2, dropouts 3, drift 1   (missing samples 35)
  [   4.370s] seq=437     SPIKE    nis=946.0
  [   5.040s] seq=504     DROPOUT  gap=50ms
  [   7.680s] seq=768     DRIFT    score=0.43
```

## Layout

| File | Role |
|---|---|
| `include/sensor/types.hpp` | `SensorSample`, `Measurement`, `Anomaly` = `std::variant<Spike, Dropout, Drift>` |
| `include/sensor/matrix.hpp` | Fixed-size `Matrix<R, C>` on `std::array`; shapes checked at compile time |
| `include/sensor/kalman_filter.hpp` | Generic `KalmanFilter<NX, NZ>` with separate `innovate` / `correct` steps |
| `include/sensor/ring_buffer.hpp` | Bounded MPMC `RingBuffer<T>`: mutex + 2 condition variables, two overflow policies |
| `src/simulator.cpp` | Circular loiter orbit + Gaussian noise + random/scheduled dropouts, spikes, drift |
| `src/tracker.cpp` | Constant-velocity model, state `[px, py, vx, vy]` |
| `src/anomaly_detector.cpp` | NIS gate, gap timer, sliding-window innovation bias test |
| `src/pipeline.cpp` | The two threads, RAII join, statistics, latency histogram |

## Design decisions

**Split the logic from the threading.** `SensorProcessor` and `AnomalyDetector`
are single-threaded pure logic driven by sample timestamps, never by the wall
clock. Every detection case is therefore a deterministic unit test, and
`Pipeline.MatchesOfflineProcessingExactly` checks that the threaded run
produces exactly the same anomalies as a plain loop.

**Kalman filter: constant-velocity model.** The state is
`[px, py, vx, vy]` and the sensor measures all four (H = I). Heading is
derived as `atan2(vy, vx)` rather than filtered, which keeps angle wrap-around
out of the linear filter. The covariance update uses the Joseph form to stay
symmetric positive-definite. The update is split into `innovate()` (compute
residual and NIS) and `correct()` (apply it), so the detector can veto a
measurement before it touches the state.

**Filter tuning was verified, not guessed.** With a consistent filter the
normalised innovation squared (NIS) follows chi-square(4), mean 4. The test
`Tracker.NisIsConsistentWithChiSquare` asserts that, which in turn is what makes
the anomaly thresholds below meaningful.

**Anomaly detection is based on the filter's innovations:**

| Anomaly | Rule | Why |
|---|---|---|
| Spike | NIS > 23.51 (chi-square 4 dof, p = 1e-4) → reject the measurement | A statistical gate scales with the current uncertainty: after a dropout P grows and the gate widens automatically |
| Dropout | No good measurement for ≥ 50 ms (5 samples) | Also catches gaps from samples lost in the buffer: there, `on_present` sees the time jump |
| Drift | Mean normalised innovation over 200 samples > 6/√200 | Redundant position and velocity measurements disagree in a consistent direction; white noise averages out, a bias does not |

Two failure modes are handled on purpose:
- **Gate lock-out.** If the vehicle truly jumps (e.g. the sensor re-locks), a pure
  gate would reject every measurement forever. After 5 consecutive rejections the
  track is re-initialised (`SpikeDetection.TrackRecoversFromPositionJump`).
- **Alarm flapping.** Drift uses hysteresis: it is raised above the threshold and
  cleared below half of it, so one drift event is reported once.

**Ring buffer and backpressure.** A sensor cannot be told to wait, so the
default policy is `DropOldest`: under overload the consumer always sees the
*freshest* data, and every eviction is counted (`buffer_overwrites`, plus
seq-gap detection in the consumer). `Block` is lossless and is the right
choice for logging or replay. Run `--fast` with each policy to see the
difference: with `drop` roughly half of 6000 samples are evicted (and counted), with `block` all 6000 arrive.
All slots are allocated in the constructor; steady state never allocates.
`close()` wakes every waiter, and consumers drain what is left before getting
`nullopt`, so shutdown loses nothing.

**Real-time pacing** uses `sleep_until` against absolute deadlines
(`start + seq × period`), so per-tick jitter does not accumulate into drift
the way repeated `sleep_for(period)` would.

## Modern C++ checklist

| Requirement | Where |
|---|---|
| RAII | `JoiningThread` joins in its destructor; `CloseOnExit` guard in `Pipeline::run` guarantees the consumer wakes even if starting the producer throws; `lock_guard` / `unique_lock` everywhere |
| `unique_ptr` | `Pipeline` owns its `ISensorSource` (swap in log replay or a real driver) |
| `shared_ptr` | The ring buffer, shared by producer and consumer threads |
| Move semantics | `push(T item)` takes by value and moves into the slot; `pop()` moves out; `RingBuffer<std::unique_ptr<int>>` is tested; `JoiningThread` is move-only |
| `std::thread`, `mutex`, `condition_variable`, `atomic` | `pipeline.cpp`, `ring_buffer.hpp` (`overwritten_`, `stop_requested_`, progress counters) |
| Templates / concepts | `Matrix<R, C>`, `KalmanFilter<NX, NZ>`, `concept BufferElement`, `requires(R == C)` on `identity()` |
| STL algorithms | `transform`, `max_element`, `find_if`, `copy_if`, `is_sorted`, `accumulate`, `iota` |
| `optional` / `variant` | `optional<Measurement>` = dropout, `optional<Filter>` = not yet initialised, `inverse()` → `nullopt` if singular, `Anomaly` variant + `std::visit` with an `Overloaded` helper |
| No raw `new`/`delete`, no C arrays | `std::array`, `std::vector`, `make_unique`, `make_shared` only |

Compiled with `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast -Werror`.

## Why C++ for this

- **Latency and determinism.** No garbage collector, so no stop-the-world pause
  in the control loop. Memory is allocated up front; the steady state does not
  hit the allocator.
- **Memory control.** `Matrix<4,4>` lives on the stack, and the ring buffer is
  one contiguous allocation. Layout and lifetime are explicit.
- **Errors at compile time.** A dimension mismatch in the filter math does not compile.
- **Fits the target.** It runs on embedded Linux / ARM next to existing C/C++
  flight software and drivers, with no runtime to deploy.

Python would be fine for prototyping the filter; Java would add GC pauses and a JVM.

## Threading model

Two threads, one per stage, with the ring buffer as the only shared state
(besides atomic counters). The processor is touched by exactly one thread, so
it needs no locks. Shutdown order is explicit: the producer finishes and closes
the buffer, the consumer drains it and exits, and both are joined by RAII
before `run()` returns statistics, which are read only after the join.

## Limitations and what breaks at 10 kHz

- **Wake-up latency, not throughput, is the limit.** The pipeline processes
  ~2.5 M samples/s, but p99 latency at 100 Hz is ~1 ms, dominated by the OS
  waking the consumer from a condition variable. At 10 kHz (100 µs period) that
  jitter is ten periods. Next steps: a lock-free SPSC ring with atomic head/tail
  (no mutex, no syscalls), a busy-poll or hybrid spin-then-wait consumer, a
  pinned core and real-time scheduling (`SCHED_FIFO`) on Linux.
- **Per-sample cost.** At 10 kHz, the generic 4×4 Gauss-Jordan inverse each step
  is worth replacing with a Cholesky solve, or with per-axis decoupled 2×2 filters.
- **Model.** Constant velocity with white-noise acceleration. Sustained hard
  manoeuvres produce biased innovations, which the drift test cannot tell apart
  from sensor drift; process noise is set high enough to keep this orbit
  quiet. A coordinated-turn or IMM filter would fix it.
- **Drift is relative.** It is detected as disagreement between position and
  velocity, so a bias common to both is invisible; it needs an independent
  reference (second sensor, map).
- **Small fixed dropout and drift windows** are tuned for 100 Hz; they are in
  samples and time, configurable in `AnomalyConfig`.
- **Ground truth travels with each sample** for scoring; a real source would
  leave it empty.

## Next step: multi-sensor fusion

`ISensorSource` already isolates the producer. For fusion: one producer per
sensor (GPS 10 Hz, IMU 200 Hz, ...) feeding a priority queue ordered by
timestamp (or per-sensor queues merged by time), a fusion filter with one
measurement model `H` per sensor type, out-of-sequence measurement handling
(buffer and replay, or a bounded lag), and per-sensor health from the same
spike/dropout/drift detectors, so a faulty sensor is excluded rather than
corrupting the fused estimate.
