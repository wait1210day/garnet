// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_SIGNAL_H
#define GARNET_CORO_SIGNAL_H

#include <chrono>
#include <coroutine>
#include <optional>
#include <type_traits>
#include <utility>

#include "base/defs.h"
#include "base/coro/executor.h"
#include "base/coro/port.h"

namespace ecr
{

namespace detail
{

template<typename T>
struct SignalStorage
{
    std::optional<T> value{};

    template<typename U>
    void store(U &&v) noexcept
    {
        value.emplace(std::forward<U>(v));
    }

    [[nodiscard]] bool has_value() const noexcept
    {
        return value.has_value();
    }

    [[nodiscard]] T take() noexcept
    {
        ECR_CHECK(value.has_value());
        T out = std::move(*value);
        value.reset();
        return out;
    }

    void reset() noexcept
    {
        value.reset();
    }
};

template<>
struct SignalStorage<void>
{
    bool signaled{false};

    void store() noexcept { signaled = true; }
    [[nodiscard]] bool has_value() const noexcept { return signaled; }

    void take() noexcept
    {
        ECR_CHECK(signaled);
        signaled = false;
    }

    void reset() noexcept { signaled = false; }
};

} // namespace detail

// Lightweight 1-to-1 asynchronous signal (inspired by Embassy's Signal<T>).
//
// - Single consumer: at most one fiber may await on a signal at a time.
// - Latest-value-wins: signaling while no fiber is waiting latches (or overwrites)
//   the value for the next wait()/try_take().
// - Safe to signal from both task and ISR contexts (at/below syscall IRQ priority).
// - When T = void (default), acts as a pure binary event notification.
template<typename T = void>
class Signal
{
public:
    GARNET_NON_COPYABLE(Signal)
    GARNET_NON_MOVABLE(Signal)

    constexpr Signal() noexcept = default;

    // Wake the waiting fiber with `value`, or latch/overwrite `value` if none is waiting.
    // Safe to call from task or ISR context. Returns true if a waiter was woken.
    template<typename U = T>
        requires(!std::is_void_v<T> && std::constructible_from<T, U &&>)
    bool signal(U &&value) noexcept
    {
        port::CriticalSection cs;

        if (waiter_ != nullptr)
        {
            WaiterExecNode *w = waiter_;
            waiter_ = nullptr;
            w->delivered.store(std::forward<U>(value));
            w->ctx->executor->post(*w);
            return true;
        }

        latched_.store(std::forward<U>(value));
        return false;
    }

    // Wake the waiting fiber, or latch the signal if none is waiting (T = void).
    bool signal() noexcept
        requires(std::is_void_v<T>)
    {
        port::CriticalSection cs;

        if (waiter_ != nullptr)
        {
            WaiterExecNode *w = waiter_;
            waiter_ = nullptr;
            w->delivered.store();
            w->ctx->executor->post(*w);
            return true;
        }

        latched_.store();
        return false;
    }

    // Non-blocking consume. Returns std::optional<T> for valued signals, or bool for void.
    [[nodiscard]] auto try_take() noexcept
    {
        port::CriticalSection cs;
        if constexpr (std::is_void_v<T>)
        {
            if (!latched_.has_value())
                return false;
            latched_.take();
            return true;
        }
        else
        {
            if (!latched_.has_value())
                return std::optional<T>{std::nullopt};
            return std::optional<T>{latched_.take()};
        }
    }

    // Clear any latched value without waking a waiter.
    void reset() noexcept
    {
        port::CriticalSection cs;
        latched_.reset();
    }

    [[nodiscard]] bool is_signaled() const noexcept
    {
        port::CriticalSection cs;
        return latched_.has_value();
    }

private:
    struct WaiterExecNode : ExecNode
    {
        Signal *sig{nullptr};
        std::coroutine_handle<> handle{nullptr};
        detail::SignalStorage<T> delivered{};

        static void on_resume(ExecNode *base) noexcept
        {
            auto *self = static_cast<WaiterExecNode *>(base);
            std::coroutine_handle<> h{nullptr};
            {
                port::CriticalSection cs;
                if (self->sig->waiter_ == self)
                    self->sig->waiter_ = nullptr;

                // Guard against an ISR calling signal() between poll_once() popping
                // this timeout node and entering this critical section.
                if (self->state != ExecNode::State::kIdle)
                    self->ctx->executor->cancel(*self);

                h = self->handle;
                self->handle = nullptr;
            }
            if (h)
                h.resume();
        }
    };

public:
    // Awaiter for wait() (Timed=false) and wait_for()/wait_until() (Timed=true).
    // Return types of co_await:
    //   - T = void, Timed = false -> void
    //   - T = void, Timed = true  -> bool
    //   - T != void, Timed = false -> T
    //   - T != void, Timed = true  -> std::optional<T>
    template<bool Timed>
    class WaitAwaiter
    {
    public:
        GARNET_NON_COPYABLE(WaitAwaiter)
        GARNET_NON_MOVABLE(WaitAwaiter)

        WaitAwaiter(Signal &sig, Instant deadline) noexcept
            : sig_(sig)
            , deadline_(deadline)
        {
        }

        ~WaitAwaiter() noexcept
        {
            cancel();
        }

        bool await_ready() const noexcept { return false; }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            FiberContext *ctx = current_fiber_context();
            ECR_CHECK(ctx != nullptr && ctx->executor != nullptr);

            port::CriticalSection cs;

            if (sig_.latched_.has_value())
            {
                if constexpr (std::is_void_v<T>)
                {
                    sig_.latched_.take();
                    node_.delivered.store();
                }
                else
                {
                    node_.delivered.store(sig_.latched_.take());
                }
                return false;
            }

            if constexpr (Timed)
            {
                if (deadline_ <= Clock::now())
                    return false;
            }

            // Enforce 1-to-1 single-waiter invariant.
            ECR_CHECK(sig_.waiter_ == nullptr);

            node_.callback = &WaiterExecNode::on_resume;
            node_.ctx = ctx;
            node_.priority = ctx->priority;
            node_.sig = &sig_;
            node_.handle = handle;
            node_.delivered.reset();

            sig_.waiter_ = &node_;
            if constexpr (Timed)
                ctx->executor->schedule_timer(node_, deadline_);

            return true;
        }

        auto await_resume() noexcept
        {
            consumed_ = true;
            if constexpr (std::is_void_v<T>)
            {
                if constexpr (Timed)
                {
                    if (!node_.delivered.has_value())
                        return false;
                    node_.delivered.take();
                    return true;
                }
                else
                {
                    node_.delivered.take();
                }
            }
            else
            {
                if constexpr (Timed)
                {
                    if (!node_.delivered.has_value())
                        return std::optional<T>{std::nullopt};
                    return std::optional<T>{node_.delivered.take()};
                }
                else
                {
                    return node_.delivered.take();
                }
            }
        }

        void cancel() noexcept
        {
            port::CriticalSection cs;
            if (sig_.waiter_ == &node_)
                sig_.waiter_ = nullptr;

            if (node_.state != ExecNode::State::kIdle && node_.ctx && node_.ctx->executor)
                node_.ctx->executor->cancel(node_);

            // Preserve an already-delivered signal if cancelled before consumption
            // and no newer value has been latched yet.
            if (node_.delivered.has_value() && !consumed_ && !sig_.latched_.has_value())
            {
                if constexpr (std::is_void_v<T>)
                {
                    node_.delivered.take();
                    sig_.latched_.store();
                }
                else
                {
                    sig_.latched_.store(node_.delivered.take());
                }
            }
            node_.handle = nullptr;
        }

    private:
        Signal &sig_;
        Instant deadline_;
        bool consumed_{false};
        WaiterExecNode node_{};
    };

    [[nodiscard]] WaitAwaiter<false> wait() noexcept
    {
        return WaitAwaiter<false>{*this, Instant::max()};
    }

    [[nodiscard]] WaitAwaiter<true> wait_until(Instant deadline) noexcept
    {
        return WaitAwaiter<true>{*this, deadline};
    }

    template<typename Rep, typename Period>
    [[nodiscard]] WaitAwaiter<true> wait_for(std::chrono::duration<Rep, Period> timeout) noexcept
    {
        if (timeout <= std::chrono::duration<Rep, Period>::zero())
            return WaitAwaiter<true>{*this, Clock::now()};

        const Duration ticks = std::chrono::ceil<Duration>(timeout);
        return WaitAwaiter<true>{*this, Clock::now() + ticks};
    }

private:
    detail::SignalStorage<T> latched_{};
    WaiterExecNode *waiter_{nullptr};
};

} // namespace ecr

#endif // GARNET_CORO_SIGNAL_H
