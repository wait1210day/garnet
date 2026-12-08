// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_TASK_H
#define GARNET_CORO_TASK_H

#include <coroutine>
#include <optional>
#include <utility>

#include "base/defs.h"
#include "base/coro/executor.h"
#include "base/coro/fiber_arena.h"
#include "base/coro/port.h"

namespace ecr
{

template<typename T = void>
class Task;

namespace detail
{

struct FinalAwaiter
{
    std::coroutine_handle<> continuation;

    bool await_ready() const noexcept { return false; }

    // Symmetric transfer directly to the awaiting parent coroutine (O(1) stack).
    std::coroutine_handle<> await_suspend(std::coroutine_handle<>) const noexcept
    {
        return continuation ? continuation : std::noop_coroutine();
    }

    void await_resume() const noexcept {}
};

struct PromiseBase
{
    std::coroutine_handle<> continuation{nullptr};

    std::suspend_always initial_suspend() const noexcept { return {}; }

    FinalAwaiter final_suspend() const noexcept
    {
        return FinalAwaiter{continuation};
    }

    void unhandled_exception() const noexcept
    {
        port::panic("unhandled exception in ecr::Task");
    }

    static void *operator new(size_t size)
    {
        FiberContext *ctx = current_fiber_context();
        ECR_CHECK(ctx != nullptr && ctx->arena != nullptr);
        return ctx->arena->allocate(size);
    }

    static void operator delete(void *ptr, size_t) noexcept
    {
        FiberArena::deallocate_block(ptr);
    }
};

template<typename T>
struct PromiseStore : PromiseBase
{
    std::optional<T> value;

    template<typename U = T>
    void return_value(U&& v) noexcept
    {
        value.emplace(std::forward<U>(v));
    }

    T take_result() noexcept
    {
        ECR_CHECK(value.has_value());
        return std::move(*value);
    }
};

template<>
struct PromiseStore<void> : PromiseBase
{
    void return_void() const noexcept {}
    void take_result() const noexcept {}
};

} // namespace detail

// Lazy, zero-heap C++20 coroutine task allocated inside the active FiberArena.
// Supports arbitrary nesting via symmetric transfer.
template<typename T>
class Task
{
public:
    GARNET_NON_COPYABLE(Task)

    struct promise_type : detail::PromiseStore<T>
    {
        Task get_return_object() noexcept
        {
            return Task{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
    };

    using Handle = std::coroutine_handle<promise_type>;

    constexpr Task() noexcept = default;
    explicit Task(Handle handle) noexcept : handle_(handle) {}

    Task(Task&& other) noexcept
        : handle_(std::exchange(other.handle_, nullptr))
    {
    }

    Task& operator=(Task&& other) noexcept
    {
        if (this != &other)
        {
            destroy();
            handle_ = std::exchange(other.handle_, nullptr);
        }
        return *this;
    }

    ~Task() noexcept
    {
        destroy();
    }

    struct Awaiter
    {
        Handle handle;

        bool await_ready() const noexcept
        {
            return !handle || handle.done();
        }

        std::coroutine_handle<> await_suspend(std::coroutine_handle<> caller) noexcept
        {
            handle.promise().continuation = caller;
            return handle;
        }

        T await_resume() noexcept
        {
            ECR_CHECK(handle);
            return handle.promise().take_result();
        }
    };

    Awaiter operator co_await() && noexcept
    {
        return Awaiter{handle_};
    }

    Awaiter operator co_await() & noexcept
    {
        return Awaiter{handle_};
    }

    [[nodiscard]] Handle handle() const noexcept { return handle_; }
    [[nodiscard]] bool valid() const noexcept { return static_cast<bool>(handle_); }
    [[nodiscard]] bool done() const noexcept { return !handle_ || handle_.done(); }

    void destroy() noexcept
    {
        if (handle_)
        {
            handle_.destroy();
            handle_ = nullptr;
        }
    }

private:
    Handle handle_{nullptr};
};

} // namespace ecr

#endif // GARNET_CORO_TASK_H
