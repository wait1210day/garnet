// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_AWAITABLES_H
#define GARNET_CORO_AWAITABLES_H

#include <chrono>
#include <coroutine>

#include "base/defs.h"
#include "base/coro/executor.h"
#include "base/coro/port.h"

namespace ecr
{

namespace detail
{

struct ResumeNode : ExecNode
{
    std::coroutine_handle<> handle{nullptr};

    static void resume_callback(ExecNode *base) noexcept
    {
        auto *self = static_cast<ResumeNode *>(base);
        std::coroutine_handle<> h = self->handle;
        self->handle = nullptr;
        if (h)
            h.resume();
    }
};

} // namespace detail

// Cooperatively yields execution back to the Executor so other ready fibers
// (at the same or higher priority) can run before this fiber resumes.
class YieldAwaiter
{
public:
    GARNET_NON_COPYABLE(YieldAwaiter)
    GARNET_NON_MOVABLE(YieldAwaiter)

    YieldAwaiter() noexcept = default;

    ~YieldAwaiter() noexcept
    {
        if (node_.state != ExecNode::State::kIdle && node_.ctx && node_.ctx->executor)
            node_.ctx->executor->cancel(node_);
    }

    bool await_ready() const noexcept { return false; }

    void await_suspend(std::coroutine_handle<> handle) noexcept
    {
        FiberContext *ctx = current_fiber_context();
        ECR_CHECK(ctx != nullptr && ctx->executor != nullptr);

        node_.callback = &detail::ResumeNode::resume_callback;
        node_.ctx = ctx;
        node_.priority = ctx->priority;
        node_.handle = handle;

        ctx->executor->post(node_);
    }

    void await_resume() const noexcept {}

private:
    detail::ResumeNode node_{};
};

// Suspends the current coroutine until `deadline` is reached on `ecr::Clock`.
class DelayUntilAwaiter
{
public:
    GARNET_NON_COPYABLE(DelayUntilAwaiter)
    GARNET_NON_MOVABLE(DelayUntilAwaiter)

    explicit DelayUntilAwaiter(Instant deadline) noexcept
        : deadline_(deadline)
    {
    }

    ~DelayUntilAwaiter() noexcept
    {
        cancel();
    }

    bool await_ready() const noexcept
    {
        return deadline_ <= Clock::now();
    }

    void await_suspend(std::coroutine_handle<> handle) noexcept
    {
        FiberContext *ctx = current_fiber_context();
        ECR_CHECK(ctx != nullptr && ctx->executor != nullptr);

        node_.callback = &detail::ResumeNode::resume_callback;
        node_.ctx = ctx;
        node_.priority = ctx->priority;
        node_.handle = handle;

        ctx->executor->schedule_timer(node_, deadline_);
    }

    void await_resume() const noexcept {}

    // Hook for future combinators (e.g. when_any) to cancel a pending delay.
    bool cancel() noexcept
    {
        if (node_.state != ExecNode::State::kIdle && node_.ctx && node_.ctx->executor)
            return node_.ctx->executor->cancel(node_);
        return false;
    }

private:
    Instant deadline_;
    detail::ResumeNode node_{};
};

[[nodiscard]] inline YieldAwaiter yield() noexcept
{
    return YieldAwaiter{};
}

[[nodiscard]] inline DelayUntilAwaiter delay_until(Instant deadline) noexcept
{
    return DelayUntilAwaiter{deadline};
}

template<typename Rep, typename Period>
[[nodiscard]] DelayUntilAwaiter delay(std::chrono::duration<Rep, Period> dur) noexcept
{
    if (dur <= std::chrono::duration<Rep, Period>::zero())
        return DelayUntilAwaiter{Clock::now()};

    const Duration ticks = std::chrono::ceil<Duration>(dur);
    return DelayUntilAwaiter{Clock::now() + ticks};
}

} // namespace ecr

#endif // GARNET_CORO_AWAITABLES_H
