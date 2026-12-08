// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_PRIORITIES_H
#define GARNET_PRIORITIES_H

#include <cstdint>
#include "base/coro/executor.h"

// A unified priority registry that combines NVIC and fiber priority.
enum class Priority : uint8_t
{
    kIdle = 0,

    kFumiLogger = 5,
    kFumiCmdPipe = 5,

    kAdcOptimizer = 10,
    kJanus = 15,
    kInitAndSpawn = 18,

    kFiberBoundary = ecr::Executor::kMaxPriorities,
    kIrqBoundary = 100,
    // IRQ priorities defined here are abstract values ONLY represents
    // their relative priority, and the numerical value does NOT have any
    // relationship with (and cannot be converted to) the register value of NVIC.

    kCtrloopIrq = 200
};
static_assert(Priority::kIrqBoundary > Priority::kFiberBoundary,
    "overlap between irq priorities and task priorities");

template<Priority PRI>
struct PriorityTraits
{
    constexpr static bool is_irq_handler()
    {
        return PRI > Priority::kIrqBoundary;
    }

    constexpr static bool is_fiber()
    {
        return PRI < Priority::kFiberBoundary;
    }

    constexpr static uint8_t as_u8()
    {
        return static_cast<uint8_t>(PRI);
    }
};

#endif //GARNET_PRIORITIES_H
