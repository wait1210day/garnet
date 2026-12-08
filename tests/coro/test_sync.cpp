// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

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

class EcrSyncTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        ecr::port::test_reset_clock();
    }
};

// ---------------------------------------------------------------------------
// AsyncSignal tests
// ---------------------------------------------------------------------------

TEST_F(EcrSyncTest, SignalLatchAndTryTakeReset)
{
    ecr::Signal<> sig;
    EXPECT_FALSE(sig.is_signaled());
    EXPECT_FALSE(sig.try_take());

    EXPECT_FALSE(sig.signal()); // No waiter yet -> latched
    EXPECT_TRUE(sig.is_signaled());
    EXPECT_TRUE(sig.try_take());
    EXPECT_FALSE(sig.is_signaled());

    sig.signal();
    sig.reset();
    EXPECT_FALSE(sig.is_signaled());

    // Pre-signaled wait() completes immediately without suspending.
    ecr::Executor exec;
    ecr::StaticFiber<512> fiber("waiter", 5);
    bool woke = false;

    sig.signal();
    fiber.spawn(exec, [](ecr::Signal<> &s, bool &done) -> ecr::Task<void> {
        co_await s.wait();
        done = true;
    }, sig, woke);

    EXPECT_TRUE(exec.poll_once());
    EXPECT_TRUE(woke);
    EXPECT_TRUE(fiber.done());
    EXPECT_FALSE(sig.is_signaled());
}

TEST_F(EcrSyncTest, SignalWakesSuspendedFiberAndCancelsTimer)
{
    ecr::Executor exec;
    ecr::Signal<> sig;
    ecr::StaticFiber<512> fiber("dma_waiter", 5);

    int resume_count = 0;
    bool got_signal = false;

    fiber.spawn(exec, [](ecr::Signal<> &s, bool &got, int &count) -> ecr::Task<void> {
        got = co_await s.wait_for(50ms);
        ++count;
    }, sig, got_signal, resume_count);

    exec.poll();
    EXPECT_FALSE(fiber.done());
    EXPECT_EQ(exec.next_deadline(), ecr::Instant{50ms});

    // Simulate ISR firing at 10ms (before 50ms timeout).
    ecr::port::test_advance_time(10ms);
    EXPECT_TRUE(sig.signal());
    exec.poll();

    EXPECT_TRUE(fiber.done());
    EXPECT_TRUE(got_signal);
    EXPECT_EQ(resume_count, 1);
    EXPECT_FALSE(exec.has_pending_timers());

    // Advancing past original timeout must not trigger anything.
    ecr::port::test_advance_time(100ms);
    exec.poll();
    EXPECT_EQ(resume_count, 1);
}

TEST_F(EcrSyncTest, SignalWaitForTimeoutUnlinksWaiter)
{
    ecr::Executor exec;
    ecr::Signal<> sig;
    ecr::StaticFiber<512> fiber("timeout_waiter", 5);

    bool got_signal = true;
    fiber.spawn(exec, [](ecr::Signal<> &s, bool &got) -> ecr::Task<void> {
        got = co_await s.wait_for(20ms);
    }, sig, got_signal);

    exec.poll();
    EXPECT_FALSE(fiber.done());

    ecr::port::test_advance_time(20ms);
    exec.poll();
    EXPECT_TRUE(fiber.done());
    EXPECT_FALSE(got_signal);

    // Waiter must have been unlinked; a late signal should latch cleanly.
    EXPECT_FALSE(sig.signal());
    EXPECT_TRUE(sig.is_signaled());
}

TEST_F(EcrSyncTest, SignalWithValueLatestWinsAndMoveOnly)
{
    ecr::Executor exec;
    ecr::Signal<int> sig;

    // Latest-value-wins overwrite when no waiter is suspended.
    EXPECT_FALSE(sig.signal(10));
    EXPECT_FALSE(sig.signal(42));
    EXPECT_EQ(sig.try_take(), 42);
    EXPECT_EQ(sig.try_take(), std::nullopt);

    // Timed wait receiving a value vs timing out.
    ecr::StaticFiber<512> f_val("val_waiter", 5);
    std::optional<int> r1;
    std::optional<int> r2 = 99;

    f_val.spawn(exec, [](ecr::Signal<int> &s,
                         std::optional<int> &out1,
                         std::optional<int> &out2) -> ecr::Task<void> {
        out1 = co_await s.wait_for(50ms);
        out2 = co_await s.wait_for(10ms);
    }, sig, r1, r2);

    exec.poll();
    EXPECT_FALSE(f_val.done());

    EXPECT_TRUE(sig.signal(77));
    exec.poll();
    EXPECT_EQ(r1, 77);
    EXPECT_FALSE(f_val.done());

    ecr::port::test_advance_time(10ms);
    exec.poll();
    EXPECT_TRUE(f_val.done());
    EXPECT_EQ(r2, std::nullopt);

    // Move-only payload support.
    ecr::Signal<std::unique_ptr<int>> move_sig;
    ecr::StaticFiber<512> f_move("move_waiter", 5);
    int extracted = 0;

    f_move.spawn(exec, [](ecr::Signal<std::unique_ptr<int>> &s, int &out) -> ecr::Task<void> {
        auto ptr = co_await s.wait();
        out = *ptr;
    }, move_sig, extracted);

    exec.poll();
    EXPECT_TRUE(move_sig.signal(std::make_unique<int>(123)));
    exec.poll();
    EXPECT_TRUE(f_move.done());
    EXPECT_EQ(extracted, 123);
}

TEST_F(EcrSyncTest, SignalSecondConcurrentWaiterPanics)
{
    EXPECT_DEATH({
        ecr::Executor exec;
        ecr::Signal<> sig;
        ecr::StaticFiber<512> f1("w1", 5);
        ecr::StaticFiber<512> f2("w2", 5);

        f1.spawn(exec, [](ecr::Signal<> &s) -> ecr::Task<void> {
            co_await s.wait();
        }, sig);
        f2.spawn(exec, [](ecr::Signal<> &s) -> ecr::Task<void> {
            co_await s.wait();
        }, sig);
        exec.poll();
    }, "ecr check failed");
}

// ---------------------------------------------------------------------------
// AsyncMutex tests
// ---------------------------------------------------------------------------

TEST_F(EcrSyncTest, MutexTryLockAndGuardMove)
{
    ecr::Mutex mtx;
    EXPECT_FALSE(mtx.is_locked());

    auto g1 = mtx.try_lock();
    ASSERT_TRUE(g1.has_value());
    EXPECT_TRUE(mtx.is_locked());
    EXPECT_FALSE(mtx.try_lock().has_value());

    // Move guard transfers ownership without unlocking.
    auto g2 = std::move(*g1);
    EXPECT_FALSE(g1->owns_lock());
    EXPECT_TRUE(g2.owns_lock());
    EXPECT_TRUE(mtx.is_locked());

    g2.unlock();
    EXPECT_FALSE(g2.owns_lock());
    EXPECT_FALSE(mtx.is_locked());
}

TEST_F(EcrSyncTest, MutexHeldAcrossAwaitAndFifoHandoff)
{
    ecr::Executor exec;
    ecr::Mutex mtx;
    ecr::StaticFiber<512> f1("owner", 5);
    ecr::StaticFiber<512> f2("waiter1", 5);
    ecr::StaticFiber<512> f3("waiter2", 5);

    std::vector<int> trace;

    f1.spawn(exec, [](ecr::Mutex &m, std::vector<int> &out) -> ecr::Task<void> {
        auto guard = co_await m.lock();
        out.push_back(10);
        co_await ecr::delay(10ms);
        out.push_back(11);
    }, mtx, trace);

    f2.spawn(exec, [](ecr::Mutex &m, std::vector<int> &out) -> ecr::Task<void> {
        auto guard = co_await m.lock();
        out.push_back(20);
        co_await ecr::delay(5ms);
        out.push_back(21);
    }, mtx, trace);

    f3.spawn(exec, [](ecr::Mutex &m, std::vector<int> &out) -> ecr::Task<void> {
        auto guard = co_await m.lock();
        out.push_back(30);
    }, mtx, trace);

    exec.poll();
    EXPECT_EQ(trace, (std::vector<int>{10}));
    EXPECT_TRUE(mtx.is_locked());

    // At 10ms, f1 unlocks -> hands off directly to f2 (f3 still waits).
    ecr::port::test_advance_time(10ms);
    exec.poll();
    EXPECT_EQ(trace, (std::vector<int>{10, 11, 20}));
    EXPECT_TRUE(mtx.is_locked());

    // At 15ms, f2 unlocks -> hands off to f3 -> f3 finishes and unlocks.
    ecr::port::test_advance_time(5ms);
    exec.poll();
    EXPECT_EQ(trace, (std::vector<int>{10, 11, 20, 21, 30}));
    EXPECT_FALSE(mtx.is_locked());
}

TEST_F(EcrSyncTest, MutexTryLockForTimeoutAndRecovery)
{
    ecr::Executor exec;
    ecr::Mutex mtx;
    ecr::StaticFiber<512> holder("holder", 5);
    ecr::StaticFiber<512> impatient("impatient", 5);
    ecr::StaticFiber<512> patient("patient", 5);

    bool impatient_acquired = true;
    bool patient_acquired = false;

    holder.spawn(exec, [](ecr::Mutex &m) -> ecr::Task<void> {
        auto guard = co_await m.lock();
        co_await ecr::delay(30ms);
    }, mtx);

    impatient.spawn(exec, [](ecr::Mutex &m, bool &acq) -> ecr::Task<void> {
        auto guard = co_await m.try_lock_for(10ms);
        acq = guard.has_value();
    }, mtx, impatient_acquired);

    patient.spawn(exec, [](ecr::Mutex &m, bool &acq) -> ecr::Task<void> {
        auto guard = co_await m.try_lock_for(50ms);
        acq = guard.has_value();
    }, mtx, patient_acquired);

    exec.poll();
    EXPECT_TRUE(mtx.is_locked());

    // 10ms: impatient times out and unlinks itself; holder still holds lock.
    ecr::port::test_advance_time(10ms);
    exec.poll();
    EXPECT_TRUE(impatient.done());
    EXPECT_FALSE(impatient_acquired);
    EXPECT_FALSE(patient.done());

    // 30ms: holder unlocks -> patient acquires immediately before its 50ms timeout.
    ecr::port::test_advance_time(20ms);
    exec.poll();
    EXPECT_TRUE(holder.done());
    EXPECT_TRUE(patient.done());
    EXPECT_TRUE(patient_acquired);
    EXPECT_FALSE(mtx.is_locked());
    EXPECT_FALSE(exec.has_pending_timers());
}

} // namespace
