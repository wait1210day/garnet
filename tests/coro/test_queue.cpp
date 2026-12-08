// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "base/coro/ecr.h"

using namespace std::chrono_literals;

namespace
{

class EcrQueueTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        ecr::port::test_reset_clock();
    }
};

struct TrackedMoveOnly
{
    int value;
    int *live_count;

    TrackedMoveOnly(int v, int *counter) noexcept
        : value(v)
        , live_count(counter)
    {
        ++(*live_count);
    }

    TrackedMoveOnly(const TrackedMoveOnly &) = delete;
    TrackedMoveOnly &operator=(const TrackedMoveOnly &) = delete;

    TrackedMoveOnly(TrackedMoveOnly &&other) noexcept
        : value(other.value)
        , live_count(std::exchange(other.live_count, nullptr))
    {
    }

    TrackedMoveOnly &operator=(TrackedMoveOnly &&other) noexcept
    {
        if (this != &other)
        {
            if (live_count)
                --(*live_count);
            value = other.value;
            live_count = std::exchange(other.live_count, nullptr);
        }
        return *this;
    }

    ~TrackedMoveOnly()
    {
        if (live_count)
            --(*live_count);
    }
};

TEST_F(EcrQueueTest, RingWrapAroundAndNonDefaultMoveOnlyLifetime)
{
    int live = 0;
    {
        ecr::Queue<TrackedMoveOnly, 3> q;
        EXPECT_TRUE(q.empty());
        EXPECT_EQ(q.capacity(), 3u);

        EXPECT_TRUE(q.try_send(TrackedMoveOnly{1, &live}));
        EXPECT_TRUE(q.try_send(TrackedMoveOnly{2, &live}));
        EXPECT_TRUE(q.try_send(TrackedMoveOnly{3, &live}));
        EXPECT_TRUE(q.full());
        EXPECT_EQ(live, 3);

        // Full queue rejects new items without leaking.
        EXPECT_FALSE(q.try_send(TrackedMoveOnly{4, &live}));
        EXPECT_EQ(live, 3);

        auto v1 = q.try_recv();
        ASSERT_TRUE(v1.has_value());
        EXPECT_EQ(v1->value, 1);

        // Wrap around tail.
        EXPECT_TRUE(q.try_send(TrackedMoveOnly{4, &live}));
        EXPECT_TRUE(q.full());

        auto v2 = q.try_recv();
        ASSERT_TRUE(v2.has_value());
        EXPECT_EQ(v2->value, 2);

        // Remaining 2 elements must be destroyed by ~Queue().
    }
    EXPECT_EQ(live, 0);
}

TEST_F(EcrQueueTest, DirectHandoffFromIsrTrySendToSuspendedReceiver)
{
    ecr::Executor exec;
    ecr::Queue<int, 2> q;
    ecr::StaticFiber<512> consumer("consumer", 5);

    std::vector<int> got;
    consumer.spawn(exec, [](ecr::Queue<int, 2> &queue, std::vector<int> &out) -> ecr::Task<void> {
        out.push_back(co_await queue.recv());
        out.push_back(co_await queue.recv());
    }, q, got);

    exec.poll();
    EXPECT_TRUE(got.empty());
    EXPECT_FALSE(consumer.done());

    // Simulate ISR pushing items directly to waiting receiver.
    EXPECT_TRUE(q.try_send(100));
    EXPECT_TRUE(q.empty()); // Handed off directly without buffering
    exec.poll();
    EXPECT_EQ(got, (std::vector<int>{100}));

    EXPECT_TRUE(q.try_send(200));
    exec.poll();
    EXPECT_TRUE(consumer.done());
    EXPECT_EQ(got, (std::vector<int>{100, 200}));
}

TEST_F(EcrQueueTest, BackpressureWakesSendersInFifoOrder)
{
    ecr::Executor exec;
    ecr::Queue<int, 1> q;
    ASSERT_TRUE(q.try_send(0)); // Fill the single slot

    ecr::StaticFiber<512> p1("p1", 5);
    ecr::StaticFiber<512> p2("p2", 5);
    std::vector<int> sent_order;

    p1.spawn(exec, [](ecr::Queue<int, 1> &queue, std::vector<int> &out) -> ecr::Task<void> {
        co_await queue.send(1);
        out.push_back(1);
    }, q, sent_order);

    p2.spawn(exec, [](ecr::Queue<int, 1> &queue, std::vector<int> &out) -> ecr::Task<void> {
        co_await queue.send(2);
        out.push_back(2);
    }, q, sent_order);

    exec.poll();
    EXPECT_TRUE(sent_order.empty());

    // Popping 0 must wake p1 first and move 1 into the ring buffer.
    EXPECT_EQ(q.try_recv(), 0);
    exec.poll();
    EXPECT_EQ(sent_order, (std::vector<int>{1}));
    EXPECT_FALSE(p2.done());

    // Popping 1 must wake p2 and move 2 into the ring buffer.
    EXPECT_EQ(q.try_recv(), 1);
    exec.poll();
    EXPECT_EQ(sent_order, (std::vector<int>{1, 2}));
    EXPECT_TRUE(p2.done());
    EXPECT_EQ(q.try_recv(), 2);
    EXPECT_TRUE(q.empty());
}

TEST_F(EcrQueueTest, SendForAndRecvForTimeouts)
{
    ecr::Executor exec;
    ecr::Queue<int, 1> q;

    ecr::StaticFiber<512> f_recv("r", 5);
    std::optional<int> r_timeout = 99;
    std::optional<int> r_ok;

    f_recv.spawn(exec, [](ecr::Queue<int, 1> &queue,
                          std::optional<int> &out_to,
                          std::optional<int> &out_ok) -> ecr::Task<void> {
        out_to = co_await queue.recv_for(10ms);
        out_ok = co_await queue.recv_for(50ms);
    }, q, r_timeout, r_ok);

    exec.poll();
    ecr::port::test_advance_time(10ms);
    exec.poll();
    EXPECT_EQ(r_timeout, std::nullopt);
    EXPECT_FALSE(f_recv.done());

    ecr::port::test_advance_time(5ms);
    EXPECT_TRUE(q.try_send(7));
    exec.poll();
    EXPECT_TRUE(f_recv.done());
    EXPECT_EQ(r_ok, 7);
    EXPECT_FALSE(exec.has_pending_timers());

    // Now test send_for timeout on a full queue.
    ASSERT_TRUE(q.try_send(1));
    ecr::StaticFiber<512> f_send("s", 5);
    bool s_timeout = true;
    bool s_ok = false;

    f_send.spawn(exec, [](ecr::Queue<int, 1> &queue, bool &out_to, bool &out_ok) -> ecr::Task<void> {
        out_to = co_await queue.send_for(2, 10ms);
        out_ok = co_await queue.send_for(3, 50ms);
    }, q, s_timeout, s_ok);

    exec.poll();
    ecr::port::test_advance_time(10ms);
    exec.poll();
    EXPECT_FALSE(s_timeout);
    EXPECT_FALSE(f_send.done());

    EXPECT_EQ(q.try_recv(), 1);
    exec.poll();
    EXPECT_TRUE(f_send.done());
    EXPECT_TRUE(s_ok);
    EXPECT_EQ(q.try_recv(), 3);
    EXPECT_FALSE(exec.has_pending_timers());
}

TEST_F(EcrQueueTest, MpmcMultiProducerMultiConsumer)
{
    ecr::Executor exec;
    ecr::Queue<int, 2> q;

    ecr::StaticFiber<512> p1("p1", 5);
    ecr::StaticFiber<512> p2("p2", 5);
    ecr::StaticFiber<512> c1("c1", 5);
    ecr::StaticFiber<512> c2("c2", 5);

    std::vector<int> received;

    p1.spawn(exec, [](ecr::Queue<int, 2> &queue) -> ecr::Task<void> {
        for (int i = 0; i < 10; ++i)
            co_await queue.send(i);
    }, q);

    p2.spawn(exec, [](ecr::Queue<int, 2> &queue) -> ecr::Task<void> {
        for (int i = 10; i < 20; ++i)
            co_await queue.send(i);
    }, q);

    c1.spawn(exec, [](ecr::Queue<int, 2> &queue, std::vector<int> &out) -> ecr::Task<void> {
        for (int i = 0; i < 10; ++i)
            out.push_back(co_await queue.recv());
    }, q, received);

    c2.spawn(exec, [](ecr::Queue<int, 2> &queue, std::vector<int> &out) -> ecr::Task<void> {
        for (int i = 0; i < 10; ++i)
            out.push_back(co_await queue.recv());
    }, q, received);

    exec.poll();
    EXPECT_TRUE(p1.done());
    EXPECT_TRUE(p2.done());
    EXPECT_TRUE(c1.done());
    EXPECT_TRUE(c2.done());
    EXPECT_TRUE(q.empty());

    ASSERT_EQ(received.size(), 20u);
    std::sort(received.begin(), received.end());
    for (int i = 0; i < 20; ++i)
        EXPECT_EQ(received[i], i);
}

} // namespace
