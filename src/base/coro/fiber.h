// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_FIBER_H
#define GARNET_CORO_FIBER_H

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "base/defs.h"
#include "base/coro/executor.h"
#include "base/coro/fiber_arena.h"
#include "base/coro/task.h"

namespace ecr
{

// Top-level cooperative execution unit managed by an Executor.
// Binds a root Task<void> to a dedicated FiberArena, priority, and name.
class Fiber
{
public:
    GARNET_NON_COPYABLE(Fiber)
    GARNET_NON_MOVABLE(Fiber)

    Fiber(FiberArena &arena, const char *name, uint8_t priority = 0) noexcept
        : arena_(arena)
    {
        ctx_.arena = &arena_;
        ctx_.name = name ? name : "<unnamed>";
        ctx_.priority = priority;
    }

    ~Fiber() noexcept
    {
        if (ctx_.executor)
            ctx_.executor->cancel(start_node_);
        root_task_.destroy();
    }

    // Create the root coroutine inside this Fiber's arena and enqueue it on `executor`.
    // Note: Do NOT pass a temporary capturing lambda `[&]() -> Task<void> { ... }`
    // because C++20 coroutines store `this` by pointer and the temporary closure is
    // destroyed when spawn() returns. Pass state as explicit `args...` instead.
    template<typename Fn, typename... Args>
    void spawn(Executor &executor, Fn &&fn, Args &&...args) noexcept
    {
        static_assert(
            std::is_lvalue_reference_v<Fn> ||
            std::is_pointer_v<std::decay_t<Fn>> ||
            std::is_empty_v<std::remove_cvref_t<Fn>>,
            "Do not pass a temporary capturing lambda to Fiber::spawn(); "
            "pass state via arguments to spawn(exec, fn, args...) instead.");

        ECR_CHECK(!root_task_.valid() || root_task_.done());
        ECR_CHECK(ctx_.priority < Executor::kMaxPriorities);

        root_task_.destroy();
        ctx_.executor = &executor;

        {
            detail::ScopedFiberContext guard(&ctx_);
            root_task_ = std::forward<Fn>(fn)(std::forward<Args>(args)...);
        }

        ECR_CHECK(root_task_.valid());

        start_node_.callback = &start_callback;
        start_node_.ctx = &ctx_;
        start_node_.priority = ctx_.priority;
        start_node_.fiber = this;

        executor.post(start_node_);
    }

    [[nodiscard]] bool done() const noexcept { return root_task_.done(); }
    [[nodiscard]] const char *name() const noexcept { return ctx_.name; }
    [[nodiscard]] uint8_t priority() const noexcept { return ctx_.priority; }
    [[nodiscard]] const FiberArena &arena() const noexcept { return arena_; }

private:
    struct StartNode : ExecNode
    {
        Fiber *fiber{nullptr};
    };

    static void start_callback(ExecNode *base) noexcept
    {
        auto *node = static_cast<StartNode *>(base);
        Fiber *self = node->fiber;
        if (self->root_task_.valid() && !self->root_task_.done())
            self->root_task_.handle().resume();
    }

    FiberArena &arena_;
    FiberContext ctx_{};
    Task<void> root_task_{};
    StartNode start_node_{};
};

// Convenience Fiber owning its own StaticFiberArena<ArenaBytes>.
template<size_t ArenaBytes>
class StaticFiber
{
public:
    GARNET_NON_COPYABLE(StaticFiber)
    GARNET_NON_MOVABLE(StaticFiber)

    explicit StaticFiber(const char *name, uint8_t priority = 0) noexcept
        : arena_()
        , fiber_(arena_, name, priority)
    {
    }

    template<typename Fn, typename... Args>
    void spawn(Executor &executor, Fn &&fn, Args &&...args) noexcept
    {
        fiber_.spawn(executor, std::forward<Fn>(fn), std::forward<Args>(args)...);
    }

    [[nodiscard]] bool done() const noexcept { return fiber_.done(); }
    [[nodiscard]] const char *name() const noexcept { return fiber_.name(); }
    [[nodiscard]] uint8_t priority() const noexcept { return fiber_.priority(); }
    [[nodiscard]] const FiberArena &arena() const noexcept { return arena_; }
    [[nodiscard]] Fiber &fiber() noexcept { return fiber_; }

private:
    StaticFiberArena<ArenaBytes> arena_;
    Fiber fiber_;
};

} // namespace ecr

#endif // GARNET_CORO_FIBER_H
