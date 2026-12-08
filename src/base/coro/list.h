// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_LIST_H
#define GARNET_CORO_LIST_H

#include <cstddef>

#include "base/defs.h"
#include "base/coro/port.h"

namespace ecr
{

// Intrusive doubly-linked list node. Zero dynamic allocation.
struct IntrusiveNode
{
    IntrusiveNode *prev{nullptr};
    IntrusiveNode *next{nullptr};

    [[nodiscard]] bool is_linked() const noexcept
    {
        return prev != nullptr || next != nullptr;
    }
};

// Intrusive doubly-linked list for types deriving from IntrusiveNode.
template<typename T>
class IntrusiveList
{
public:
    GARNET_NON_COPYABLE(IntrusiveList)
    GARNET_NON_MOVABLE(IntrusiveList)

    constexpr IntrusiveList() noexcept = default;

    [[nodiscard]] bool empty() const noexcept
    {
        return head_ == nullptr;
    }

    [[nodiscard]] T *front() const noexcept
    {
        return static_cast<T*>(head_);
    }

    void push_back(T& node) noexcept
    {
        IntrusiveNode *n = &node;
        ECR_CHECK(!n->is_linked());

        n->prev = tail_;
        n->next = nullptr;
        if (tail_)
            tail_->next = n;
        else
            head_ = n;
        tail_ = n;
    }

    // Insert `node` before the first element where `before_pred(node, existing)` is true.
    template<typename Pred>
    void insert_sorted(T& node, Pred&& before_pred) noexcept
    {
        IntrusiveNode *n = &node;
        ECR_CHECK(!n->is_linked());

        IntrusiveNode *curr = head_;
        while (curr != nullptr && !before_pred(node, *static_cast<const T *>(curr)))
            curr = curr->next;

        if (curr == nullptr)
        {
            push_back(node);
            return;
        }

        n->next = curr;
        n->prev = curr->prev;
        if (curr->prev)
            curr->prev->next = n;
        else
            head_ = n;
        curr->prev = n;
    }

    T *pop_front() noexcept
    {
        if (!head_)
            return nullptr;

        IntrusiveNode *n = head_;
        head_ = n->next;
        if (head_)
            head_->prev = nullptr;
        else
            tail_ = nullptr;

        n->prev = nullptr;
        n->next = nullptr;
        return static_cast<T *>(n);
    }

    void remove(T& node) noexcept
    {
        IntrusiveNode *n = &node;
        if (n->prev)
            n->prev->next = n->next;
        else if (head_ == n)
            head_ = n->next;

        if (n->next)
            n->next->prev = n->prev;
        else if (tail_ == n)
            tail_ = n->prev;

        n->prev = nullptr;
        n->next = nullptr;
    }

private:
    IntrusiveNode *head_{nullptr};
    IntrusiveNode *tail_{nullptr};
};

} // namespace ecr

#endif // GARNET_CORO_LIST_H
