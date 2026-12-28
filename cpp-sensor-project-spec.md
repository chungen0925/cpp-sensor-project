# C++ Sensor Stream Processor — Project Spec

Goal: prove modern C++ for Shield AI Applications Engineer (Hivemind deployment, autonomy).

## What to build
Real-time sensor stream processor in C++17/20:
- Simulated sensor feed: position/velocity/heading at 100Hz with noise + dropouts
- Kalman filter (or complementary filter) smoothing
- Anomaly detection: spike, dropout, drift
- Thread-safe ring buffer producer/consumer
- CMake build, GoogleTest unit tests, README with design decisions

## Must demonstrate
- RAII, smart pointers (unique_ptr/shared_ptr), move semantics
- std::thread, mutex, condition_variable, atomic
- Templates or concepts, STL algorithms, optional/variant
- No raw new/delete, no C-style arrays

## Steps
1. CMake + GoogleTest skeleton, CI-style build script
2. Sensor simulator + ring buffer
3. Filter + anomaly detector
4. Tests: filter accuracy, buffer concurrency, anomaly cases
5. README: architecture, trade-offs, how to run, limitations

## Interview talking points
- Why C++ here vs Python/Java: latency, determinism, memory control
- Threading model and backpressure
- What breaks at 10kHz / multi-sensor fusion next step
