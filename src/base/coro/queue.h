// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_QUEUE_H
#define GARNET_CORO_QUEUE_H

#include <chrono>
#include <coroutine>
#include <cstddef>
#include <memory>
#include <new>
#include <optional>
#include <type_traits>
#include <utility>

#include "base/defs.h"
#include "base/coro/executor.h"
#include "base/coro/list.h"
#include "base/coro/port.h"

namespace ecr
{

// Static, zero-heap MPMC asynchronous FIFO queue (similar to Embassy's Channel<T, N>).
//
// - Supports arbitrary (including move-only and non-default-constructible) types `T`.
// - `try_send` and `try_recv` are safe from both task and ISR contexts.
// - Waiting senders and receivers are woken in strict FIFO order with direct handoff
//   to prevent starvation and eliminate redundant ring-buffer copies.
template<typename T, size_t Capacity>
class Queue
{
    static_assert(Capacity > 0, "Queue capacity must be greater than 0");

public:
    GARNET_NON_COPYABLE(Queue)
    GARNET_NON_MOVABLE(Queue)

    constexpr Queue() noexcept = default;

    ~Queue() noexcept
    {
        clear();
    }

    // Non-blocking send. Safe from task or ISR context.
    // Returns false if the queue is full.
    template<typename U = T>
        requires(std::constructible_from<T, U &&>)
    bool try_send(U &&item) noexcept
    {
        port::CriticalSection cs;

        // Direct handoff to a waiting receiver when the queue is empty.
        if (WaiterNode *waiter = recv_waiters_.pop_front())
        {
            auto *w = static_cast<RecvExecNode *>(waiter->exec);
            w->in_waiters = false;
            w->received.emplace(std::forward<U>(item));
            w->completed = true;
            w->ctx->executor->post(*w);
            return true;
        }

        if (count_ == Capacity)
            return false;

        push_ring_locked(std::forward<U>(item));
        return true;
    }

    // Non-blocking receive. Safe from task or ISR context.
    // Returns std::nullopt if the queue is empty.
    [[nodiscard]] std::optional<T> try_recv() noexcept
    {
        port::CriticalSection cs;

        if (count_ == 0)
            return std::nullopt;

        std::optional<T> out{pop_ring_locked()};
        wake_one_sender_locked();
        return out;
    }

    // Discard all currently buffered elements and wake waiting senders if space opens.
    void clear() noexcept
    {
        port::CriticalSection cs;
        while (count_ > 0)
            (void)pop_ring_locked();

        while (count_ < Capacity && !send_waiters_.empty())
            wake_one_sender_locked();
    }

    [[nodiscard]] static constexpr size_t capacity() noexcept { return Capacity; }

    [[nodiscard]] size_t size() const noexcept
    {
        port::CriticalSection cs;
        return count_;
    }

    [[nodiscard]] bool empty() const noexcept
    {
        port::CriticalSection cs;
        return count_ == 0;
    }

    [[nodiscard]] bool full() const noexcept
    {
        port::CriticalSection cs;
        return count_ == Capacity;
    }

private:
    struct WaiterExecBase : ExecNode
    {
        Queue *queue{nullptr};
        std::coroutine_handle<> handle{nullptr};
        bool in_waiters{false};
        bool completed{false};
    };

    struct WaiterNode : IntrusiveNode
    {
        WaiterExecBase *exec{nullptr};
    };

    struct SendExecNode : WaiterExecBase
    {
        WaiterNode wait_node{};
        std::optional<T> pending_item{};

        static void on_resume(ExecNode *base) noexcept
        {
            auto *self = static_cast<SendExecNode *>(base);
            std::coroutine_handle<> h{nullptr};
            {
                port::CriticalSection cs;
                if (self->in_waiters)
                {
                    self->queue->send_waiters_.remove(self->wait_node);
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

    struct RecvExecNode : WaiterExecBase
    {
        WaiterNode wait_node{};
        std::optional<T> received{};

        static void on_resume(ExecNode *base) noexcept
        {
            auto *self = static_cast<RecvExecNode *>(base);
            std::coroutine_handle<> h{nullptr};
            {
                port::CriticalSection cs;
                if (self->in_waiters)
                {
                    self->queue->recv_waiters_.remove(self->wait_node);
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

    T *slot_ptr(size_t idx) noexcept
    {
        return std::launder(reinterpret_cast<T *>(storage_ + idx * sizeof(T)));
    }

    template<typename U>
    void push_ring_locked(U &&item) noexcept
    {
        ECR_CHECK(count_ < Capacity);
        std::construct_at(slot_ptr(tail_), std::forward<U>(item));
        tail_ = (tail_ + 1) % Capacity;
        ++count_;
    }

    T pop_ring_locked() noexcept
    {
        ECR_CHECK(count_ > 0);
        T *ptr = slot_ptr(head_);
        T item = std::move(*ptr);
        std::destroy_at(ptr);
        head_ = (head_ + 1) % Capacity;
        --count_;
        return item;
    }

    void wake_one_sender_locked() noexcept
    {
        if (count_ == Capacity)
            return;

        if (WaiterNode *waiter = send_waiters_.pop_front())
        {
            auto *w = static_cast<SendExecNode *>(waiter->exec);
            w->in_waiters = false;
            ECR_CHECK(w->pending_item.has_value());
            push_ring_locked(std::move(*w->pending_item));
            w->pending_item.reset();
            w->completed = true;
            w->ctx->executor->post(*w);
        }
    }

public:
    // Awaiter for send() (Timed=false -> void) and send_for()/send_until() (Timed=true -> bool).
    template<bool Timed>
    class SendAwaiter
    {
    public:
        GARNET_NON_COPYABLE(SendAwaiter)
        GARNET_NON_MOVABLE(SendAwaiter)

        template<typename U>
        SendAwaiter(Queue &queue, U &&item, Instant deadline) noexcept
            : queue_(queue)
            , deadline_(deadline)
        {
            node_.pending_item.emplace(std::forward<U>(item));
        }

        ~SendAwaiter() noexcept
        {
            cancel();
        }

        bool await_ready() const noexcept { return false; }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            FiberContext *ctx = current_fiber_context();
            ECR_CHECK(ctx != nullptr && ctx->executor != nullptr);

            port::CriticalSection cs;

            // Fast path 1: hand off directly to a waiting receiver.
            if (WaiterNode *waiter = queue_.recv_waiters_.pop_front())
            {
                auto *w = static_cast<RecvExecNode *>(waiter->exec);
                w->in_waiters = false;
                w->received.emplace(std::move(*node_.pending_item));
                node_.pending_item.reset();
                w->completed = true;
                w->ctx->executor->post(*w);

                node_.completed = true;
                return false;
            }

            // Fast path 2: space available in ring buffer.
            if (queue_.count_ < Capacity)
            {
                queue_.push_ring_locked(std::move(*node_.pending_item));
                node_.pending_item.reset();
                node_.completed = true;
                return false;
            }

            if constexpr (Timed)
            {
                if (deadline_ <= Clock::now())
                {
                    node_.completed = false;
                    return false;
                }
            }

            node_.callback = &SendExecNode::on_resume;
            node_.ctx = ctx;
            node_.priority = ctx->priority;
            node_.queue = &queue_;
            node_.handle = handle;
            node_.wait_node.exec = &node_;
            node_.in_waiters = true;
            node_.completed = false;

            queue_.send_waiters_.push_back(node_.wait_node);
            if constexpr (Timed)
                ctx->executor->schedule_timer(node_, deadline_);

            return true;
        }

        auto await_resume() noexcept
        {
            if constexpr (Timed)
                return node_.completed;
            else
                ECR_CHECK(node_.completed);
        }

        void cancel() noexcept
        {
            port::CriticalSection cs;
            if (node_.in_waiters)
            {
                queue_.send_waiters_.remove(node_.wait_node);
                node_.in_waiters = false;
            }
            if (node_.state != ExecNode::State::kIdle && node_.ctx && node_.ctx->executor)
                node_.ctx->executor->cancel(node_);
            node_.handle = nullptr;
        }

    private:
        Queue &queue_;
        Instant deadline_;
        SendExecNode node_{};
    };

    // Awaiter for recv() (Timed=false -> T) and recv_for()/recv_until() (Timed=true -> std::optional<T>).
    template<bool Timed>
    class RecvAwaiter
    {
    public:
        GARNET_NON_COPYABLE(RecvAwaiter)
        GARNET_NON_MOVABLE(RecvAwaiter)

        RecvAwaiter(Queue &queue, Instant deadline) noexcept
            : queue_(queue)
            , deadline_(deadline)
        {
        }

        ~RecvAwaiter() noexcept
        {
            cancel();
        }

        bool await_ready() const noexcept { return false; }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            FiberContext *ctx = current_fiber_context();
            ECR_CHECK(ctx != nullptr && ctx->executor != nullptr);

            port::CriticalSection cs;

            if (queue_.count_ > 0)
            {
                node_.received.emplace(queue_.pop_ring_locked());
                queue_.wake_one_sender_locked();
                node_.completed = true;
                return false;
            }

            if constexpr (Timed)
            {
                if (deadline_ <= Clock::now())
                {
                    node_.completed = false;
                    return false;
                }
            }

            node_.callback = &RecvExecNode::on_resume;
            node_.ctx = ctx;
            node_.priority = ctx->priority;
            node_.queue = &queue_;
            node_.handle = handle;
            node_.wait_node.exec = &node_;
            node_.in_waiters = true;
            node_.completed = false;

            queue_.recv_waiters_.push_back(node_.wait_node);
            if constexpr (Timed)
                ctx->executor->schedule_timer(node_, deadline_);

            return true;
        }

        auto await_resume() noexcept
        {
            consumed_ = true;
            if constexpr (Timed)
            {
                if (!node_.completed)
                    return std::optional<T>{std::nullopt};
                ECR_CHECK(node_.received.has_value());
                return std::optional<T>{std::move(*node_.received)};
            }
            else
            {
                ECR_CHECK(node_.completed && node_.received.has_value());
                return std::move(*node_.received);
            }
        }

        void cancel() noexcept
        {
            std::optional<T> orphan{};
            {
                port::CriticalSection cs;
                if (node_.in_waiters)
                {
                    queue_.recv_waiters_.remove(node_.wait_node);
                    node_.in_waiters = false;
                }
                if (node_.state != ExecNode::State::kIdle && node_.ctx && node_.ctx->executor)
                    node_.ctx->executor->cancel(node_);

                if (node_.completed && !consumed_ && node_.received.has_value())
                {
                    orphan.emplace(std::move(*node_.received));
                    node_.received.reset();
                    node_.completed = false;
                }
                node_.handle = nullptr;
            }
            // If cancelled after direct handoff, return the item to the queue if possible.
            if (orphan.has_value())
                (void)queue_.try_send(std::move(*orphan));
        }

    private:
        Queue &queue_;
        Instant deadline_;
        bool consumed_{false};
        RecvExecNode node_{};
    };

    template<typename U = T>
        requires(std::constructible_from<T, U &&>)
    [[nodiscard]] SendAwaiter<false> send(U &&item) noexcept
    {
        return SendAwaiter<false>{*this, std::forward<U>(item), Instant::max()};
    }

    template<typename U = T>
        requires(std::constructible_from<T, U &&>)
    [[nodiscard]] SendAwaiter<true> send_until(U &&item, Instant deadline) noexcept
    {
        return SendAwaiter<true>{*this, std::forward<U>(item), deadline};
    }

    template<typename U = T, typename Rep, typename Period>
        requires(std::constructible_from<T, U &&>)
    [[nodiscard]] SendAwaiter<true> send_for(
        U &&item, std::chrono::duration<Rep, Period> timeout) noexcept
    {
        if (timeout <= std::chrono::duration<Rep, Period>::zero())
            return SendAwaiter<true>{*this, std::forward<U>(item), Clock::now()};

        const Duration ticks = std::chrono::ceil<Duration>(timeout);
        return SendAwaiter<true>{*this, std::forward<U>(item), Clock::now() + ticks};
    }

    [[nodiscard]] RecvAwaiter<false> recv() noexcept
    {
        return RecvAwaiter<false>{*this, Instant::max()};
    }

    [[nodiscard]] RecvAwaiter<true> recv_until(Instant deadline) noexcept
    {
        return RecvAwaiter<true>{*this, deadline};
    }

    template<typename Rep, typename Period>
    [[nodiscard]] RecvAwaiter<true> recv_for(std::chrono::duration<Rep, Period> timeout) noexcept
    {
        if (timeout <= std::chrono::duration<Rep, Period>::zero())
            return RecvAwaiter<true>{*this, Clock::now()};

        const Duration ticks = std::chrono::ceil<Duration>(timeout);
        return RecvAwaiter<true>{*this, Clock::now() + ticks};
    }

private:
    alignas(alignof(T)) std::byte storage_[Capacity * sizeof(T)];
    size_t head_{0};
    size_t tail_{0};
    size_t count_{0};
    IntrusiveList<WaiterNode> send_waiters_{};
    IntrusiveList<WaiterNode> recv_waiters_{};
};

} // namespace ecr

#endif // GARNET_CORO_QUEUE_H
