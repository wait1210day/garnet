// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_HERMES_H
#define GARNET_HERMES_H

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <type_traits>

#include "base/coro/ecr.h"
#include "base/err.h"
#include "base/panic.h"

namespace hermes
{

template<uint16_t IdV, typename PayloadT_>
struct Topic
{
    static constexpr uint16_t kId = IdV;
    using PayloadT = PayloadT_;

    static_assert(std::is_trivially_copyable_v<PayloadT>, "requires trivially copyable payload");
    static_assert(std::is_standard_layout_v<PayloadT>, "requires standard layout payload");
};

template<typename TopicT>
concept TopicDef = requires {
    { TopicT::kId } -> std::convertible_to<uint16_t>;
    typename TopicT::PayloadT;
} && std::is_trivially_copyable_v<typename TopicT::PayloadT>;

struct MessageHeader
{
    uint16_t topic;
    const ecr::FiberContext *from_fiber;
    ecr::Instant timestamp;
};

template<TopicDef TopicT>
struct Message
{
    using TopicType = TopicT;
    using PayloadT = typename TopicT::PayloadT;

    MessageHeader header;
    PayloadT payload;
};

namespace detail
{

struct SubscriptionNode
{
    using DeliverFn = void (*)(void *sink, const void *msg) noexcept;

    void *sink{nullptr};
    DeliverFn deliver{nullptr};
    SubscriptionNode *next{nullptr};
    bool used{false};
};

template<size_t MaxTopics>
struct TopicTable
{
    std::array<SubscriptionNode *, MaxTopics> heads{};
};

} // namespace detail

template<TopicDef TopicT, size_t QueueDepth>
class Queue final : public ecr::Queue<Message<TopicT>, QueueDepth>
{
public:
    using ecr::Queue<Message<TopicT>, QueueDepth>::Queue;
};

// Latest-value-wins single-consumer subscription endpoint backed by ecr::Signal.
template<TopicDef TopicT>
class OverwriteQueue final : public ecr::Signal<Message<TopicT>>
{
public:
    using ecr::Signal<Message<TopicT>>::Signal;
};

template<size_t MaxTopics = 16, size_t MaxSubscriptions = 16, size_t MaxPayloadBytes = 128>
class Bus
{
public:
    constexpr Bus() = default;

    void init()
    {
        const ecr::port::CriticalSection cs;
        for (auto& node : sub_pool_)
            node = {};
        for (auto& head : topics_.heads)
            head = nullptr;
    }

    template<TopicDef TopicT, size_t QueueDepth>
    [[nodiscard]] ErrStatus sub(Queue<TopicT, QueueDepth>& queue)
    {
        static_assert(TopicT::kId < MaxTopics, "topic id exceeds bus topic table size");
        static_assert(sizeof(typename TopicT::PayloadT) <= MaxPayloadBytes,
                      "payload type exceeds bus max payload size");

        constexpr detail::SubscriptionNode::DeliverFn deliver =
            +[](void *sink, const void *msg) noexcept {
                auto *q = static_cast<Queue<TopicT, QueueDepth> *>(sink);
                (void)q->try_send(*static_cast<const Message<TopicT> *>(msg));
            };
        return sub_impl(TopicT::kId, &queue, deliver);
    }

    template<TopicDef TopicT>
    [[nodiscard]] ErrStatus sub_overwrite(OverwriteQueue<TopicT>& signal)
    {
        static_assert(TopicT::kId < MaxTopics, "topic id exceeds bus topic table size");
        static_assert(sizeof(typename TopicT::PayloadT) <= MaxPayloadBytes,
                      "payload type exceeds bus max payload size");

        constexpr detail::SubscriptionNode::DeliverFn deliver =
            +[](void *sink, const void *msg) noexcept {
                auto *s = static_cast<OverwriteQueue<TopicT> *>(sink);
                (void)s->signal(*static_cast<const Message<TopicT> *>(msg));
            };
        return sub_impl(TopicT::kId, &signal, deliver);
    }

    template<TopicDef TopicT>
    [[nodiscard]] ErrStatus pub(const typename TopicT::PayloadT& payload)
    {
        static_assert(TopicT::kId < MaxTopics, "topic id exceeds bus topic table size");
        static_assert(sizeof(typename TopicT::PayloadT) <= MaxPayloadBytes,
                      "payload type exceeds bus max payload size");

        auto *curr = topics_.heads[TopicT::kId];
        if (curr == nullptr)
            return ErrStatus::kOk;

        const Message<TopicT> msg{
            .header = MessageHeader{
                .topic = TopicT::kId,
                .from_fiber = ecr::current_fiber_context(),
                .timestamp = ecr::Clock::now(),
            },
            .payload = payload,
        };

        while (curr != nullptr)
        {
            curr->deliver(curr->sink, &msg);
            curr = curr->next;
        }

        return ErrStatus::kOk;
    }

    template<TopicDef TopicT>
    [[nodiscard]] std::expected<void, ErrStatus> pub_expected(
        const typename TopicT::PayloadT& payload)
    {
        auto err = pub<TopicT>(payload);
        if (err != ErrStatus::kOk)
            return std::unexpected(err);
        return {};
    }

private:
    [[nodiscard]] detail::SubscriptionNode *alloc_free_sub_node()
    {
        for (auto& node : sub_pool_)
        {
            if (!node.used)
            {
                node.used = true;
                node.sink = nullptr;
                node.deliver = nullptr;
                node.next = nullptr;
                return &node;
            }
        }
        return nullptr;
    }

    [[nodiscard]] ErrStatus sub_impl(
        uint16_t topic, void *sink, detail::SubscriptionNode::DeliverFn deliver)
    {
        if (topic >= MaxTopics || sink == nullptr || deliver == nullptr)
            return ErrStatus::kInvalidArg;

        const ecr::port::CriticalSection cs;

        auto *&head = topics_.heads[topic];
        for (auto *curr = head; curr != nullptr; curr = curr->next)
        {
            if (curr->sink == sink)
                return ErrStatus::kOk;
        }

        auto *node = alloc_free_sub_node();
        if (node == nullptr)
            return ErrStatus::kNoMem;

        node->sink = sink;
        node->deliver = deliver;
        node->next = head;
        head = node;

        return ErrStatus::kOk;
    }

    std::array<detail::SubscriptionNode, MaxSubscriptions> sub_pool_{};
    detail::TopicTable<MaxTopics> topics_{};
};

Bus<>& get_default_bus();

} // namespace hermes

#endif // GARNET_HERMES_H
