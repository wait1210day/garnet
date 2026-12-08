// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_EXECUTOR_H
#define GARNET_CORO_EXECUTOR_H

#include <array>
#include <cstddef>
#include <cstdint>

#include "base/defs.h"
#include "base/coro/fiber_arena.h"
#include "base/coro/list.h"
#include "base/coro/port.h"

namespace ecr
{

class Executor;

// Execution metadata bound to a running Fiber.
// Kept separate from Fiber<N> so Executor and Awaitables remain decoupled.
struct FiberContext
{
    Executor *executor{nullptr};
    FiberArena *arena{nullptr};
    const char *name{"<unnamed>"};
    uint8_t priority{0};
};

// Intrusive scheduling unit stored inside a Fiber or Awaiter.
// A node transitions strictly through:
//   kIdle -> kWaitingTimer -> kReady -> kIdle
//   kIdle -> kReady -> kIdle
// Cancellation from kWaitingTimer or kReady safely returns it to kIdle,
// guaranteeing a suspended coroutine or combinator branch is never woken twice.
struct ExecNode : IntrusiveNode
{
    enum class State : uint8_t
    {
        kIdle,
        kWaitingTimer,
        kReady,
    };

    using Callback = void (*)(ExecNode *node) noexcept;

    Callback callback{nullptr};
    FiberContext *ctx{nullptr};
    Instant deadline{Instant::max()};
    uint8_t priority{0};
    State state{State::kIdle};
};

// Embassy-inspired single-threaded cooperative executor with:
// - O(1) priority ready queues (higher numeric priority runs first)
// - Sorted intrusive timer queue using std::chrono time points
// - Safe ISR wakeup and cancellation (ready for future when_any / when_all)
class Executor
{
public:
    GARNET_NON_COPYABLE(Executor)
    GARNET_NON_MOVABLE(Executor)

    static constexpr uint8_t kMaxPriorities = 32;

    constexpr Executor() noexcept = default;

    // Enqueue `node` into the ready queue. Safe to call from task or ISR context.
    // If `node` was waiting on a timer, it is atomically removed from the timer queue.
    // Returns false if `node` was already ready (prevents double-enqueue).
    bool post(ExecNode& node) noexcept;

    // Schedule `node` to be moved to the ready queue at `deadline`.
    void schedule_timer(ExecNode& node, Instant deadline) noexcept;

    // Cancel `node` whether it is currently in the timer queue or ready queue.
    // Returns true if it was pending and cancelled, false if already idle.
    bool cancel(ExecNode& node) noexcept;

    // Promote expired timers and run at most one highest-priority ready node.
    // Returns true if a node was executed.
    bool poll_once() noexcept;

    // Drain all expired timers and ready nodes until nothing is runnable.
    void poll() noexcept;

    // Main loop: poll until idle, then sleep via port::wait_for_event().
    [[noreturn]] void run() noexcept;

    // Earliest pending timer deadline, or Instant::max() if none.
    [[nodiscard]] Instant next_deadline() const noexcept;

    [[nodiscard]] bool has_ready() const noexcept;
    [[nodiscard]] bool has_pending_timers() const noexcept;

private:
    void promote_expired_timers_locked(Instant now) noexcept;
    void enqueue_ready_locked(ExecNode& node) noexcept;

    std::array<IntrusiveList<ExecNode>, kMaxPriorities> ready_queues_{};
    uint32_t ready_mask_{0};
    IntrusiveList<ExecNode> timer_queue_{};
};

namespace detail
{

inline FiberContext *g_active_fiber_ctx{nullptr};

class ScopedFiberContext
{
public:
    GARNET_NON_COPYABLE(ScopedFiberContext)
    GARNET_NON_MOVABLE(ScopedFiberContext)

    explicit ScopedFiberContext(FiberContext *ctx) noexcept
        : prev_ctx_(g_active_fiber_ctx)
    {
        g_active_fiber_ctx = ctx;
    }

    ~ScopedFiberContext() noexcept
    {
        g_active_fiber_ctx = prev_ctx_;
    }

private:
    FiberContext *prev_ctx_;
};

} // namespace detail

// Returns the currently executing Fiber's context (nullptr outside executor).
[[nodiscard]] inline FiberContext *current_fiber_context() noexcept
{
    return detail::g_active_fiber_ctx;
}

} // namespace ecr

#endif // GARNET_CORO_EXECUTOR_H
