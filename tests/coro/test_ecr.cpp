// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "base/coro/ecr.h"

using namespace std::chrono_literals;

namespace
{

class EcrTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        ecr::port::test_reset_clock();
    }
};

// ---------------------------------------------------------------------------
// FiberArena tests
// ---------------------------------------------------------------------------

TEST_F(EcrTest, FiberArenaLifoAndHighWaterMark)
{
    ecr::StaticFiberArena<512> arena;
    EXPECT_EQ(arena.used_bytes(), 0u);
    EXPECT_EQ(arena.high_water_mark(), 0u);

    void *p1 = arena.allocate(32);
    ASSERT_NE(p1, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(p1) % ecr::FiberArena::kAlign, 0u);
    const size_t after_p1 = arena.used_bytes();
    EXPECT_GE(after_p1, 32u);

    void *p2 = arena.allocate(64);
    ASSERT_NE(p2, nullptr);
    const size_t peak = arena.used_bytes();
    EXPECT_GT(peak, after_p1);
    EXPECT_EQ(arena.high_water_mark(), peak);

    arena.deallocate(p2);
    EXPECT_EQ(arena.used_bytes(), after_p1);
    EXPECT_EQ(arena.high_water_mark(), peak);

    arena.deallocate(p1);
    EXPECT_EQ(arena.used_bytes(), 0u);
    EXPECT_EQ(arena.high_water_mark(), peak);
}

TEST_F(EcrTest, FiberArenaOutOfOrderCoalescing)
{
    // Out-of-order deallocation is required for future when_any / when_all combinators.
    ecr::StaticFiberArena<512> arena;

    void *p1 = arena.allocate(64);
    void *p2 = arena.allocate(64);
    void *p3 = arena.allocate(64);

    // Free in arbitrary order: middle, first, last.
    arena.deallocate(p2);
    arena.deallocate(p1);
    arena.deallocate(p3);
    EXPECT_EQ(arena.used_bytes(), 0u);

    // Full capacity must be coalesced back into a single contiguous block.
    void *big = arena.allocate(arena.capacity() - 64);
    ASSERT_NE(big, nullptr);
    ecr::FiberArena::deallocate_block(big);
    EXPECT_EQ(arena.used_bytes(), 0u);
}

TEST_F(EcrTest, FiberArenaOutOfMemoryPanics)
{
    ecr::StaticFiberArena<128> arena;
    EXPECT_DEATH({ (void)arena.allocate(256); }, "FiberArena out of memory");
}

// ---------------------------------------------------------------------------
// Task<T> & Symmetric Transfer tests
// ---------------------------------------------------------------------------

ecr::Task<int> add_async(int a, int b)
{
    co_await ecr::yield();
    co_return a + b;
}

ecr::Task<std::unique_ptr<int>> make_move_only_async(int v)
{
    co_await ecr::delay(5ms);
    co_return std::make_unique<int>(v);
}

ecr::Task<int> nested_compute(int x)
{
    int sum = co_await add_async(x, 10);
    auto ptr = co_await make_move_only_async(sum * 2);
    co_return *ptr;
}

TEST_F(EcrTest, NestedTasksAndReturnValues)
{
    ecr::Executor exec;
    ecr::StaticFiber<1024> fiber("compute", 1);

    int result = 0;
    fiber.spawn(exec, [](int &out) -> ecr::Task<void> {
        out = co_await nested_compute(5);
    }, result);

    exec.poll();
    EXPECT_FALSE(fiber.done());
    EXPECT_EQ(exec.next_deadline(), ecr::Instant{5ms});

    ecr::port::test_advance_time(5ms);
    exec.poll();

    EXPECT_TRUE(fiber.done());
    EXPECT_EQ(result, 30);
    EXPECT_GT(fiber.arena().high_water_mark(), 0u);
}

ecr::Task<int> trivial_step(int i)
{
    co_return i + 1;
}

TEST_F(EcrTest, SymmetricTransferNoStackOverflowOrArenaLeak)
{
    ecr::Executor exec;
    ecr::StaticFiber<512> fiber("sym_transfer", 1);

    int acc = 0;
    fiber.spawn(exec, [](int &out) -> ecr::Task<void> {
        for (int i = 0; i < 2000; ++i)
            out = co_await trivial_step(out);
    }, acc);

    exec.poll();
    EXPECT_TRUE(fiber.done());
    EXPECT_EQ(acc, 2000);
}

// ---------------------------------------------------------------------------
// Executor: Yield & Priority tests
// ---------------------------------------------------------------------------

TEST_F(EcrTest, CooperativeYieldInterleaving)
{
    ecr::Executor exec;
    ecr::StaticFiber<512> fa("A", 5);
    ecr::StaticFiber<512> fb("B", 5);

    std::vector<int> trace;

    fa.spawn(exec, [](std::vector<int> &out) -> ecr::Task<void> {
        for (int i = 0; i < 3; ++i)
        {
            out.push_back(1);
            co_await ecr::yield();
        }
    }, trace);

    fb.spawn(exec, [](std::vector<int> &out) -> ecr::Task<void> {
        for (int i = 0; i < 3; ++i)
        {
            out.push_back(2);
            co_await ecr::yield();
        }
    }, trace);

    exec.poll();
    EXPECT_TRUE(fa.done());
    EXPECT_TRUE(fb.done());
    EXPECT_EQ(trace, (std::vector<int>{1, 2, 1, 2, 1, 2}));
}

TEST_F(EcrTest, HigherPriorityFiberRunsFirst)
{
    ecr::Executor exec;
    ecr::StaticFiber<512> low("low", 2);
    ecr::StaticFiber<512> high("high", 15);

    std::vector<const char *> order;

    low.spawn(exec, [](std::vector<const char *> &out) -> ecr::Task<void> {
        out.push_back("low_1");
        co_await ecr::yield();
        out.push_back("low_2");
    }, order);

    high.spawn(exec, [](std::vector<const char *> &out) -> ecr::Task<void> {
        out.push_back("high_1");
        co_await ecr::yield();
        out.push_back("high_2");
    }, order);

    exec.poll();
    EXPECT_EQ(order, (std::vector<const char *>{"high_1", "high_2", "low_1", "low_2"}));
}

// ---------------------------------------------------------------------------
// Delay & Chrono tests
// ---------------------------------------------------------------------------

TEST_F(EcrTest, DelayChronoOrderingAndCeiling)
{
    ecr::Executor exec;
    ecr::StaticFiber<512> f_fast("fast", 5);
    ecr::StaticFiber<512> f_mid("mid", 5);
    ecr::StaticFiber<512> f_slow("slow", 5);

    std::vector<int> woke;

    // 500us must ceil to 1ms, not truncate to 0ms.
    f_fast.spawn(exec, [](std::vector<int> &out) -> ecr::Task<void> {
        co_await ecr::delay(500us);
        out.push_back(1);
    }, woke);

    f_mid.spawn(exec, [](std::vector<int> &out) -> ecr::Task<void> {
        co_await ecr::delay(20ms);
        out.push_back(20);
    }, woke);

    f_slow.spawn(exec, [](std::vector<int> &out) -> ecr::Task<void> {
        co_await ecr::delay(1s);
        out.push_back(1000);
    }, woke);

    exec.poll();
    EXPECT_TRUE(woke.empty());
    EXPECT_EQ(exec.next_deadline(), ecr::Instant{1ms});

    ecr::port::test_advance_time(1ms);
    exec.poll();
    EXPECT_EQ(woke, (std::vector<int>{1}));
    EXPECT_EQ(exec.next_deadline(), ecr::Instant{20ms});

    ecr::port::test_advance_time(19ms);
    exec.poll();
    EXPECT_EQ(woke, (std::vector<int>{1, 20}));
    EXPECT_EQ(exec.next_deadline(), ecr::Instant{1000ms});

    ecr::port::test_advance_time(980ms);
    exec.poll();
    EXPECT_EQ(woke, (std::vector<int>{1, 20, 1000}));
    EXPECT_EQ(exec.next_deadline(), ecr::Instant::max());
}

TEST_F(EcrTest, ZeroAndPastDelayDoesNotSuspend)
{
    ecr::Executor exec;
    ecr::StaticFiber<512> fiber("immediate", 5);

    bool finished = false;
    fiber.spawn(exec, [](bool &out) -> ecr::Task<void> {
        co_await ecr::delay(0ms);
        co_await ecr::delay_until(ecr::Clock::now());
        out = true;
    }, finished);

    EXPECT_TRUE(exec.poll_once());
    EXPECT_TRUE(finished);
    EXPECT_TRUE(fiber.done());
    EXPECT_FALSE(exec.has_pending_timers());
}

// ---------------------------------------------------------------------------
// Cancellation & Race-Condition tests (foundation for when_any / ISR wakeups)
// ---------------------------------------------------------------------------

TEST_F(EcrTest, CancelTimerPreventsFiring)
{
    ecr::Executor exec;
    int fired = 0;

    struct CounterNode : ecr::ExecNode
    {
        int *counter;
    };

    CounterNode n{};
    n.counter = &fired;
    n.priority = 5;
    n.callback = +[](ecr::ExecNode *base) noexcept {
        ++(*static_cast<CounterNode *>(base)->counter);
    };

    exec.schedule_timer(n, ecr::Instant{10ms});
    EXPECT_TRUE(exec.has_pending_timers());

    EXPECT_TRUE(exec.cancel(n));
    EXPECT_FALSE(exec.cancel(n)); // Already idle
    EXPECT_FALSE(exec.has_pending_timers());

    ecr::port::test_advance_time(50ms);
    exec.poll();
    EXPECT_EQ(fired, 0);
}

TEST_F(EcrTest, PostOverridesPendingTimerWithoutDoubleFire)
{
    // Simulates an ISR waking a coroutine that was also waiting on a timeout.
    ecr::Executor exec;
    int fired = 0;

    struct CounterNode : ecr::ExecNode
    {
        int *counter;
    };

    CounterNode n{};
    n.counter = &fired;
    n.priority = 5;
    n.callback = +[](ecr::ExecNode *base) noexcept {
        ++(*static_cast<CounterNode *>(base)->counter);
    };

    exec.schedule_timer(n, ecr::Instant{10ms});
    EXPECT_TRUE(exec.post(n));   // ISR wakes it early
    EXPECT_FALSE(exec.post(n));  // Duplicate post is ignored

    exec.poll();
    EXPECT_EQ(fired, 1);

    // Advancing past the original deadline must not fire it a second time.
    ecr::port::test_advance_time(20ms);
    exec.poll();
    EXPECT_EQ(fired, 1);
}

} // namespace
