#include "sensor/ring_buffer.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <numeric>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using sensor::OverflowPolicy;
using sensor::PushResult;
using sensor::RingBuffer;

TEST(RingBuffer, FifoOrder) {
    RingBuffer<int> buf(4);
    for (int i = 0; i < 4; ++i) EXPECT_EQ(buf.push(i), PushResult::Ok);
    for (int i = 0; i < 4; ++i) EXPECT_EQ(buf.try_pop(), i);
    EXPECT_FALSE(buf.try_pop().has_value());
}

TEST(RingBuffer, ZeroCapacityThrows) {
    EXPECT_THROW(RingBuffer<int>(0), std::invalid_argument);
}

TEST(RingBuffer, WrapsAroundRepeatedly) {
    RingBuffer<int> buf(3);
    for (int i = 0; i < 100; ++i) {
        buf.push(i);
        EXPECT_EQ(buf.try_pop(), i);
    }
}

TEST(RingBuffer, DropOldestKeepsFreshestData) {
    RingBuffer<int> buf(3, OverflowPolicy::DropOldest);
    EXPECT_EQ(buf.push(1), PushResult::Ok);
    EXPECT_EQ(buf.push(2), PushResult::Ok);
    EXPECT_EQ(buf.push(3), PushResult::Ok);
    EXPECT_EQ(buf.push(4), PushResult::Overwrote);
    EXPECT_EQ(buf.push(5), PushResult::Overwrote);
    EXPECT_EQ(buf.overwritten(), 2u);
    EXPECT_EQ(buf.try_pop(), 3);
    EXPECT_EQ(buf.try_pop(), 4);
    EXPECT_EQ(buf.try_pop(), 5);
}

TEST(RingBuffer, HoldsMoveOnlyTypes) {
    RingBuffer<std::unique_ptr<int>> buf(2);
    buf.push(std::make_unique<int>(7));
    auto item = buf.pop();
    ASSERT_TRUE(item.has_value());
    EXPECT_EQ(**item, 7);
}

TEST(RingBuffer, BlockPolicyWaitsForSpace) {
    RingBuffer<int> buf(1, OverflowPolicy::Block);
    buf.push(1);
    std::atomic<bool> second_pushed{false};
    std::thread producer([&] {
        buf.push(2);
        second_pushed = true;
    });
    std::this_thread::sleep_for(50ms);
    EXPECT_FALSE(second_pushed.load()) << "push must block while the buffer is full";
    EXPECT_EQ(buf.pop(), 1);
    producer.join();
    EXPECT_TRUE(second_pushed.load());
    EXPECT_EQ(buf.pop(), 2);
}

TEST(RingBuffer, CloseWakesBlockedConsumer) {
    RingBuffer<int> buf(4);
    std::optional<int> result{-1};
    std::thread consumer([&] { result = buf.pop(); });
    std::this_thread::sleep_for(20ms);
    buf.close();
    consumer.join();
    EXPECT_FALSE(result.has_value());
}

TEST(RingBuffer, CloseWakesBlockedProducer) {
    RingBuffer<int> buf(1, OverflowPolicy::Block);
    buf.push(1);
    PushResult result = PushResult::Ok;
    std::thread producer([&] { result = buf.push(2); });
    std::this_thread::sleep_for(20ms);
    buf.close();
    producer.join();
    EXPECT_EQ(result, PushResult::Closed);
}

TEST(RingBuffer, CloseStillDrainsQueuedItems) {
    RingBuffer<int> buf(4);
    buf.push(1);
    buf.push(2);
    buf.close();
    EXPECT_EQ(buf.push(3), PushResult::Closed);
    EXPECT_EQ(buf.pop(), 1);
    EXPECT_EQ(buf.pop(), 2);
    EXPECT_FALSE(buf.pop().has_value());
}

TEST(RingBuffer, PopForTimesOut) {
    RingBuffer<int> buf(1);
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(buf.pop_for(30ms).has_value());
    EXPECT_GE(std::chrono::steady_clock::now() - start, 25ms);
}

// Many producers and many consumers with Block policy: every item is delivered
// exactly once, and items from one producer reach a given consumer in order.
TEST(RingBufferConcurrency, MpmcBlockIsLosslessAndOrdered) {
    constexpr int kProducers = 4;
    constexpr int kConsumers = 4;
    constexpr int kPerProducer = 20'000;
    RingBuffer<int> buf(64, OverflowPolicy::Block);

    std::vector<std::vector<int>> received(kConsumers);
    std::vector<std::thread> consumers;
    for (int c = 0; c < kConsumers; ++c) {
        consumers.emplace_back([&, c] {
            while (auto v = buf.pop()) received[static_cast<std::size_t>(c)].push_back(*v);
        });
    }
    std::vector<std::thread> producers;
    for (int p = 0; p < kProducers; ++p) {
        producers.emplace_back([&, p] {
            for (int i = 0; i < kPerProducer; ++i) buf.push(p * kPerProducer + i);
        });
    }
    for (auto& t : producers) t.join();
    buf.close();
    for (auto& t : consumers) t.join();

    for (const auto& seen : received) {
        for (int p = 0; p < kProducers; ++p) {
            std::vector<int> from_p;
            std::copy_if(seen.begin(), seen.end(), std::back_inserter(from_p),
                         [p](int v) { return v / kPerProducer == p; });
            EXPECT_TRUE(std::is_sorted(from_p.begin(), from_p.end()));
        }
    }

    std::vector<int> all;
    for (const auto& seen : received) all.insert(all.end(), seen.begin(), seen.end());
    std::sort(all.begin(), all.end());
    std::vector<int> expected(kProducers * kPerProducer);
    std::iota(expected.begin(), expected.end(), 0);
    EXPECT_EQ(all, expected);
}

// Fast producer, slow consumer, DropOldest: every item is either consumed or
// counted as overwritten. Nothing disappears without being counted.
TEST(RingBufferConcurrency, DropOldestAccountsForEveryItem) {
    constexpr int kItems = 50'000;
    RingBuffer<int> buf(16, OverflowPolicy::DropOldest);
    std::vector<int> consumed;
    std::thread consumer([&] {
        while (auto v = buf.pop()) {
            consumed.push_back(*v);
            if (consumed.size() % 64 == 0) std::this_thread::yield();
        }
    });
    for (int i = 0; i < kItems; ++i) buf.push(i);
    buf.close();
    consumer.join();

    EXPECT_EQ(consumed.size() + buf.overwritten(), static_cast<std::size_t>(kItems));
    EXPECT_TRUE(std::is_sorted(consumed.begin(), consumed.end()));
    ASSERT_FALSE(consumed.empty());
    EXPECT_EQ(consumed.back(), kItems - 1) << "the freshest item is never dropped";
}
