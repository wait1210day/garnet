// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <atomic>
#include <cstdint>

#include "stm32g4xx_hal.h"

#include "base/panic.h"
#include "base/coro/port.h"

namespace ecr
{

namespace
{

// Highest NVIC priority (lowest numeric value) allowed to call ecr APIs from ISR.
// Priorities 0..5 (e.g. ADC1_2_IRQ=0, HRTIM1_FLT_IRQ=5) are NEVER masked by ecr
// critical sections and must not call ecr APIs.
// Priorities 6..15 (e.g. FDCAN2=6, I2C1/DMA=8, USART2/DMA=10, SysTick=15) are
// masked during CriticalSection and may safely wake fibers via Signal/Queue/post().
constexpr uint32_t kMaxSyscallIrqPriority = 6u;
constexpr uint32_t kBasepriMask = kMaxSyscallIrqPriority << (8u - __NVIC_PRIO_BITS);

volatile int64_t g_tick_ms{0};

} // namespace

Clock::time_point Clock::now() noexcept
{
    port::CriticalSection cs;
    return Instant{Duration{g_tick_ms}};
}

namespace port
{

void init() noexcept
{
    ECR_CHECK(NVIC_GetPriority(SysTick_IRQn) >= kMaxSyscallIrqPriority);
}

[[noreturn]] void panic(const char *msg, std::source_location loc) noexcept
{
    ::panic::panic_at(msg, loc.file_name(), loc.function_name(), loc.line());
}

CriticalSection::CriticalSection() noexcept
    : saved_state_(__get_BASEPRI())
{
    // BASEPRI_MAX only raises the mask if not already masked at a stricter priority.
    __set_BASEPRI_MAX(kBasepriMask);
    __DSB();
    __ISB();
    std::atomic_signal_fence(std::memory_order_acquire);
}

CriticalSection::~CriticalSection() noexcept
{
    std::atomic_signal_fence(std::memory_order_release);
    __set_BASEPRI(saved_state_);
}

void notify_event() noexcept
{
    __DSB();
    __SEV();
}

void wait_for_event(Instant /*next_deadline*/) noexcept
{
    __DSB();
    __WFE();
}

} // namespace port

extern "C" void SysTick_Handler()
{
    HAL_IncTick();
    g_tick_ms = g_tick_ms + 1;
}

} // namespace ecr
