// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <cstdio>
#include <cstdlib>

#include "base/coro/port.h"

namespace ecr
{

namespace
{

Instant g_mock_now{Duration{0}};
uint32_t g_cs_depth{0};

} // namespace

Clock::time_point Clock::now() noexcept
{
    return g_mock_now;
}

namespace port
{

void init() noexcept
{
    test_reset_clock();
}

[[noreturn]] void panic(const char *msg, std::source_location loc) noexcept
{
    std::fprintf(stderr, "ecr panic at %s:%u (%s): %s\n",
                 loc.file_name(), loc.line(), loc.function_name(), msg);
    std::fflush(stderr);
    std::abort();
}

CriticalSection::CriticalSection() noexcept
    : saved_state_(g_cs_depth++)
{
}

CriticalSection::~CriticalSection() noexcept
{
    --g_cs_depth;
    (void)saved_state_;
}

void notify_event() noexcept
{
}

void wait_for_event(Instant next_deadline) noexcept
{
    // On host tests, Executor::run() is not normally called; if it is,
    // fast-forward to the next timer deadline so tests cannot hang.
    if (next_deadline != Instant::max() && next_deadline > g_mock_now)
        g_mock_now = next_deadline;
}

void test_set_now(Instant t) noexcept
{
    g_mock_now = t;
}

void test_advance_time(Duration dt) noexcept
{
    g_mock_now += dt;
}

void test_reset_clock() noexcept
{
    g_mock_now = Instant{Duration{0}};
}

} // namespace port

} // namespace ecr
