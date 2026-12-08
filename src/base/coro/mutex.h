// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_MUTEX_H
#define GARNET_CORO_MUTEX_H

#include <chrono>
#include <coroutine>
#include <optional>
#include <utility>

#include "base/defs.h"
#include "base/coro/executor.h"
#include "base/coro/list.h"
#include "base/coro/port.h"

namespace ecr
{

// Non-recursive asynchronous mutex for cooperative fibers.
// Safe to hold a LockGuard across `co_await` suspension points.
// Ownership is handed off directly in FIFO order on unlock() to prevent starvation.
class Mutex
{
public:
    GARNET_NON_COPYABLE(Mutex)
    GARNET_NON_MOVABLE(Mutex)

    constexpr Mutex() noexcept = default;

    // Movable RAII lock guard. Unlocking is synchronous and safe in destructors.
    class LockGuard
    {
    public:
        GARNET_NON_COPYABLE(LockGuard)

        LockGuard(LockGuard&& other) noexcept
            : mutex_(std::exchange(other.mutex_, nullptr))
        {
        }

        LockGuard& operator=(LockGuard&& other) noexcept
        {
            if (this != &other)
            {
                unlock();
                mutex_ = std::exchange(other.mutex_, nullptr);
            }
            return *this;
        }

        ~LockGuard() noexcept
        {
            unlock();
        }

        void unlock() noexcept
        {
            if (mutex_)
            {
                mutex_->unlock();
                mutex_ = nullptr;
            }
        }

        [[nodiscard]] bool owns_lock() const noexcept { return mutex_ != nullptr; }

    private:
        friend class Mutex;
        explicit LockGuard(Mutex& m) noexcept : mutex_(&m) {}

        Mutex *mutex_{nullptr};
    };

    // Non-blocking lock attempt.
    [[nodiscard]] std::optional<LockGuard> try_lock() noexcept
    {
        port::CriticalSection cs;
        if (locked_)
            return std::nullopt;
        locked_ = true;
        return LockGuard{*this};
    }

    // Release the mutex, directly handing ownership to the next queued waiter if any.
    void unlock() noexcept
    {
        port::CriticalSection cs;
        ECR_CHECK(locked_);

        if (WaiterNode *waiter = waiters_.pop_front())
        {
            WaiterExecNode *w = waiter->exec;
            w->in_waiters = false;
            w->acquired = true;
            // Keep locked_ == true: ownership transfers directly to `w`.
            w->ctx->executor->post(*w);
            return;
        }

        locked_ = false;
    }

    [[nodiscard]] bool is_locked() const noexcept
    {
        port::CriticalSection cs;
        return locked_;
    }

private:
    struct WaiterExecNode;

    struct WaiterNode : IntrusiveNode
    {
        WaiterExecNode *exec{nullptr};
    };

    struct WaiterExecNode : ExecNode
    {
        Mutex *mutex{nullptr};
        std::coroutine_handle<> handle{nullptr};
        WaiterNode wait_node{};
        bool in_waiters{false};
        bool acquired{false};

        static void on_resume(ExecNode *base) noexcept
        {
            auto *self = static_cast<WaiterExecNode *>(base);
            std::coroutine_handle<> h{nullptr};
            {
                port::CriticalSection cs;
                if (self->in_waiters)
                {
                    self->mutex->waiters_.remove(self->wait_node);
                    self->in_waiters = false;
                }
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
    template<bool OptionalResult>
    class LockAwaiter
    {
    public:
        GARNET_NON_COPYABLE(LockAwaiter)
        GARNET_NON_MOVABLE(LockAwaiter)

        LockAwaiter(Mutex& mutex, bool has_deadline, Instant deadline) noexcept
            : mutex_(mutex)
            , has_deadline_(has_deadline)
            , deadline_(deadline)
        {
        }

        ~LockAwaiter() noexcept
        {
            cancel();
        }

        bool await_ready() const noexcept { return false; }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            FiberContext *ctx = current_fiber_context();
            ECR_CHECK(ctx != nullptr && ctx->executor != nullptr);

            port::CriticalSection cs;

            if (!mutex_.locked_)
            {
                mutex_.locked_ = true;
                node_.acquired = true;
                return false;
            }

            if (has_deadline_ && deadline_ <= Clock::now())
            {
                node_.acquired = false;
                return false;
            }

            node_.callback = &WaiterExecNode::on_resume;
            node_.ctx = ctx;
            node_.priority = ctx->priority;
            node_.mutex = &mutex_;
            node_.handle = handle;
            node_.wait_node.exec = &node_;
            node_.in_waiters = true;
            node_.acquired = false;

            mutex_.waiters_.push_back(node_.wait_node);
            if (has_deadline_)
                ctx->executor->schedule_timer(node_, deadline_);

            return true;
        }

        auto await_resume() noexcept
        {
            guard_taken_ = true;
            if constexpr (OptionalResult)
            {
                if (!node_.acquired)
                    return std::optional<LockGuard>{std::nullopt};
                return std::optional<LockGuard>{LockGuard{mutex_}};
            }
            else
            {
                ECR_CHECK(node_.acquired);
                return LockGuard{mutex_};
            }
        }

        void cancel() noexcept
        {
            bool release_lock = false;
            {
                port::CriticalSection cs;
                if (node_.in_waiters)
                {
                    mutex_.waiters_.remove(node_.wait_node);
                    node_.in_waiters = false;
                }
                if (node_.state != ExecNode::State::kIdle && node_.ctx && node_.ctx->executor)
                    node_.ctx->executor->cancel(node_);

                // If ownership was already handed off to us before cancellation,
                // release it so the next waiter isn't deadlocked.
                if (node_.acquired && !guard_taken_)
                {
                    node_.acquired = false;
                    release_lock = true;
                }
                node_.handle = nullptr;
            }
            if (release_lock)
                mutex_.unlock();
        }

    private:
        Mutex& mutex_;
        bool has_deadline_;
        Instant deadline_;
        bool guard_taken_{false};
        WaiterExecNode node_{};
    };

    [[nodiscard]] LockAwaiter<false> lock() noexcept
    {
        return LockAwaiter<false>{*this, false, Instant::max()};
    }

    [[nodiscard]] LockAwaiter<true> try_lock_until(Instant deadline) noexcept
    {
        return LockAwaiter<true>{*this, true, deadline};
    }

    template<typename Rep, typename Period>
    [[nodiscard]] LockAwaiter<true> try_lock_for(std::chrono::duration<Rep, Period> timeout) noexcept
    {
        if (timeout <= std::chrono::duration<Rep, Period>::zero())
            return LockAwaiter<true>{*this, true, Clock::now()};

        const Duration ticks = std::chrono::ceil<Duration>(timeout);
        return LockAwaiter<true>{*this, true, Clock::now() + ticks};
    }

private:
    bool locked_{false};
    IntrusiveList<WaiterNode> waiters_{};
};

} // namespace ecr

#endif // GARNET_CORO_MUTEX_H
