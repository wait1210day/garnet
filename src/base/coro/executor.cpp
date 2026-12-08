// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <bit>

#include "base/coro/executor.h"

namespace ecr
{

void Executor::enqueue_ready_locked(ExecNode &node) noexcept
{
    ECR_CHECK(node.priority < kMaxPriorities);
    ECR_CHECK(node.callback != nullptr);

    node.state = ExecNode::State::kReady;
    ready_queues_[node.priority].push_back(node);
    ready_mask_ |= (uint32_t{1} << node.priority);
}

bool Executor::post(ExecNode &node) noexcept
{
    {
        port::CriticalSection cs;

        if (node.state == ExecNode::State::kReady)
            return false;

        if (node.state == ExecNode::State::kWaitingTimer)
            timer_queue_.remove(node);

        enqueue_ready_locked(node);
    }

    port::notify_event();
    return true;
}

void Executor::schedule_timer(ExecNode &node, Instant deadline) noexcept
{
    port::CriticalSection cs;

    ECR_CHECK(node.state == ExecNode::State::kIdle);
    ECR_CHECK(node.priority < kMaxPriorities);
    ECR_CHECK(node.callback != nullptr);

    node.deadline = deadline;
    node.state = ExecNode::State::kWaitingTimer;
    timer_queue_.insert_sorted(node, [](const ExecNode &a, const ExecNode &b) noexcept {
        return a.deadline < b.deadline;
    });
}

bool Executor::cancel(ExecNode &node) noexcept
{
    port::CriticalSection cs;

    if (node.state == ExecNode::State::kIdle)
        return false;

    if (node.state == ExecNode::State::kWaitingTimer)
    {
        timer_queue_.remove(node);
    }
    else if (node.state == ExecNode::State::kReady)
    {
        ready_queues_[node.priority].remove(node);
        if (ready_queues_[node.priority].empty())
            ready_mask_ &= ~(uint32_t{1} << node.priority);
    }

    node.state = ExecNode::State::kIdle;
    return true;
}

void Executor::promote_expired_timers_locked(Instant now) noexcept
{
    while (!timer_queue_.empty())
    {
        ExecNode *front = timer_queue_.front();
        if (front->deadline > now)
            break;

        timer_queue_.pop_front();
        enqueue_ready_locked(*front);
    }
}

bool Executor::poll_once() noexcept
{
    ExecNode *node = nullptr;
    {
        port::CriticalSection cs;
        promote_expired_timers_locked(Clock::now());

        if (ready_mask_ == 0)
            return false;

        // Pick highest set bit: higher numeric priority runs first.
        const uint8_t top_pri =
            static_cast<uint8_t>((kMaxPriorities - 1) - std::countl_zero(ready_mask_));
        node = ready_queues_[top_pri].pop_front();
        if (ready_queues_[top_pri].empty())
            ready_mask_ &= ~(uint32_t{1} << top_pri);

        node->state = ExecNode::State::kIdle;
    }

    detail::ScopedFiberContext ctx_guard(node->ctx);
    node->callback(node);
    return true;
}

void Executor::poll() noexcept
{
    while (poll_once())
    {
    }
}

[[noreturn]] void Executor::run() noexcept
{
    while (true)
    {
        poll();
        port::wait_for_event(next_deadline());
    }
}

Instant Executor::next_deadline() const noexcept
{
    port::CriticalSection cs;
    if (timer_queue_.empty())
        return Instant::max();
    return timer_queue_.front()->deadline;
}

bool Executor::has_ready() const noexcept
{
    port::CriticalSection cs;
    return ready_mask_ != 0;
}

bool Executor::has_pending_timers() const noexcept
{
    port::CriticalSection cs;
    return !timer_queue_.empty();
}

} // namespace ecr
