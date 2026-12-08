// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_PORT_H
#define GARNET_CORO_PORT_H

#include <chrono>
#include <cstdint>
#include <source_location>

#include "base/defs.h"

namespace ecr
{

// Monotonic steady clock backed by platform tick (SysTick on MCU, mock clock on host).
struct Clock
{
    using rep = int64_t;
    using period = std::milli;
    using duration = std::chrono::milliseconds;
    using time_point = std::chrono::time_point<Clock>;
    static constexpr bool is_steady = true;

    static time_point now() noexcept;
};

using Duration = Clock::duration;
using Instant = Clock::time_point;

namespace port
{

[[noreturn]] void panic(
    const char *msg,
    std::source_location loc = std::source_location::current()) noexcept;

// Scoped critical section protecting executor queues against ISR wakeups.
// Supports nesting. On Cortex-M this masks IRQs at/below the syscall priority
// threshold via BASEPRI, keeping higher-priority IRQs (e.g. Ctrloop) unmasked.
class CriticalSection
{
public:
    GARNET_NON_COPYABLE(CriticalSection)
    GARNET_NON_MOVABLE(CriticalSection)

    CriticalSection() noexcept;
    ~CriticalSection() noexcept;

private:
    uint32_t saved_state_{0};
};

// Called by Executor::run() when no fibers are ready.
// `next_deadline` is Instant::max() if no timers are pending.
void wait_for_event(Instant next_deadline) noexcept;

#ifdef ECR_HOST_TEST
// Host-test hooks for deterministic time and idle control.
void test_set_now(Instant t) noexcept;
void test_advance_time(Duration dt) noexcept;
void test_reset_clock() noexcept;
#endif

} // namespace port

} // namespace ecr

#define ECR_CHECK(expr)                                      \
    do {                                                     \
        if (!(expr)) [[unlikely]] {                          \
            ::ecr::port::panic("ecr check failed: " #expr);  \
        }                                                    \
    } while (0)

#endif // GARNET_CORO_PORT_H
