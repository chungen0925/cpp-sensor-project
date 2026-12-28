#pragma once

#include <atomic>
#include <chrono>
#include <concepts>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace sensor {

// What push() does when the buffer is full: the backpressure policy.
enum class OverflowPolicy {
    Block,      // producer waits for space: lossless, but a slow consumer stalls the sensor
    DropOldest, // overwrite the oldest item: the consumer always sees the freshest data
};

enum class PushResult {
    Ok,
    Overwrote, // DropOldest evicted an item to make room
    Closed,    // buffer was closed: the item was not stored
};

// Slots are pre-allocated once; items are moved in and out, never copied.
template <typename T>
concept BufferElement = std::movable<T> && std::default_initializable<T>;

// Bounded multi-producer / multi-consumer FIFO guarded by one mutex and two
// condition variables. All memory is allocated in the constructor, so the
// steady state never touches the heap (beyond what T itself does).
template <BufferElement T>
class RingBuffer {
public:
    explicit RingBuffer(std::size_t capacity, OverflowPolicy policy = OverflowPolicy::Block)
        : slots_(capacity), policy_(policy) {
        if (capacity == 0) throw std::invalid_argument("RingBuffer: capacity must be > 0");
    }

    // Holds a mutex and is shared by reference between threads: neither copyable nor movable.
    RingBuffer(const RingBuffer&) = delete;
    RingBuffer& operator=(const RingBuffer&) = delete;
    RingBuffer(RingBuffer&&) = delete;
    RingBuffer& operator=(RingBuffer&&) = delete;
    ~RingBuffer() = default;

    // Takes the item by value so callers choose: pass an lvalue to copy, or std::move to move.
    PushResult push(T item) {
        PushResult result = PushResult::Ok;
        {
            std::unique_lock lock(mutex_);
            if (policy_ == OverflowPolicy::Block) {
                not_full_.wait(lock, [this] { return closed_ || size_ < slots_.size(); });
            }
            if (closed_) return PushResult::Closed;

            if (size_ == slots_.size()) { // only reachable with DropOldest
                head_ = next(head_);
                --size_;
                overwritten_.fetch_add(1, std::memory_order_relaxed);
                result = PushResult::Overwrote;
            }
            slots_[(head_ + size_) % slots_.size()] = std::move(item);
            ++size_;
        }
        not_empty_.notify_one(); // notify outside the lock: the woken thread can take it immediately
        return result;
    }

    // Blocks until an item is available. Returns nullopt only once the buffer
    // is closed *and* drained, so no item is lost at shutdown.
    std::optional<T> pop() {
        std::unique_lock lock(mutex_);
        not_empty_.wait(lock, [this] { return closed_ || size_ > 0; });
        return take(lock);
    }

    template <class Rep, class Period>
    std::optional<T> pop_for(std::chrono::duration<Rep, Period> timeout) {
        std::unique_lock lock(mutex_);
        if (!not_empty_.wait_for(lock, timeout, [this] { return closed_ || size_ > 0; })) {
            return std::nullopt;
        }
        return take(lock);
    }

    std::optional<T> try_pop() {
        std::unique_lock lock(mutex_);
        return take(lock);
    }

    // Wakes every waiter. Producers get Closed; consumers drain what is left, then get nullopt.
    void close() {
        {
            std::lock_guard lock(mutex_);
            closed_ = true;
        }
        not_empty_.notify_all();
        not_full_.notify_all();
    }

    [[nodiscard]] std::size_t size() const {
        std::lock_guard lock(mutex_);
        return size_;
    }
    [[nodiscard]] bool closed() const {
        std::lock_guard lock(mutex_);
        return closed_;
    }
    [[nodiscard]] std::size_t capacity() const noexcept { return slots_.size(); }
    [[nodiscard]] OverflowPolicy policy() const noexcept { return policy_; }
    // Lock-free read so a monitoring thread can poll it cheaply.
    [[nodiscard]] std::uint64_t overwritten() const noexcept {
        return overwritten_.load(std::memory_order_relaxed);
    }

private:
    [[nodiscard]] std::size_t next(std::size_t i) const noexcept { return (i + 1) % slots_.size(); }

    std::optional<T> take(std::unique_lock<std::mutex>& lock) {
        if (size_ == 0) return std::nullopt;
        std::optional<T> item{std::move(slots_[head_])};
        head_ = next(head_);
        --size_;
        lock.unlock();
        not_full_.notify_one();
        return item;
    }

    mutable std::mutex mutex_;
    std::condition_variable not_empty_;
    std::condition_variable not_full_;
    std::vector<T> slots_;
    std::size_t head_ = 0; // index of the oldest item
    std::size_t size_ = 0;
    bool closed_ = false;
    const OverflowPolicy policy_;
    std::atomic<std::uint64_t> overwritten_{0};
};

} // namespace sensor
