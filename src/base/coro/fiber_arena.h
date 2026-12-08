// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CORO_FIBER_ARENA_H
#define GARNET_CORO_FIBER_ARENA_H

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

#include "base/defs.h"
#include "base/coro/port.h"

namespace ecr
{

// Static, zero-heap coroutine frame allocator owned by a single Fiber.
//
// Supports both strictly nested (LIFO) child coroutines and out-of-order
// deallocation (needed by future `when_any` / `when_all` combinators) via
// lightweight block splitting and adjacent-block coalescing.
class FiberArena
{
public:
    GARNET_NON_COPYABLE(FiberArena)
    GARNET_NON_MOVABLE(FiberArena)

    static constexpr size_t kAlign = alignof(std::max_align_t);

    explicit FiberArena(std::span<std::byte> storage) noexcept
        : storage_(storage)
    {
        reset();
    }

    void reset() noexcept
    {
        ECR_CHECK(storage_.size() >= sizeof(BlockHeader) + kAlign);
        ECR_CHECK(reinterpret_cast<uintptr_t>(storage_.data()) % kAlign == 0);

        const size_t usable = align_down(storage_.size());
        auto *first = header_at(0);
        first->owner = this;
        first->size = usable;
        first->used = 0;

        usable_bytes_ = usable;
        used_bytes_ = 0;
        high_water_mark_ = 0;
    }

    [[nodiscard]] void *allocate(size_t bytes) noexcept
    {
        const size_t payload = align_up(std::max<size_t>(bytes, 1));
        const size_t needed = sizeof(BlockHeader) + payload;

        size_t offset = 0;
        while (offset < usable_bytes_)
        {
            auto *blk = header_at(offset);
            if (!blk->used && blk->size >= needed)
            {
                const size_t leftover = blk->size - needed;
                if (leftover >= sizeof(BlockHeader) + kAlign)
                {
                    // Split into [allocated | free]
                    auto *split = header_at(offset + needed);
                    split->owner = this;
                    split->size = leftover;
                    split->used = 0;
                    blk->size = needed;
                }

                blk->used = 1;
                used_bytes_ += blk->size;
                if (used_bytes_ > high_water_mark_)
                    high_water_mark_ = used_bytes_;

                return storage_.data() + offset + sizeof(BlockHeader);
            }
            offset += blk->size;
        }

        port::panic("FiberArena out of memory");
    }

    void deallocate(void *ptr) noexcept
    {
        if (!ptr)
            return;

        auto *raw = static_cast<std::byte *>(ptr) - sizeof(BlockHeader);
        ECR_CHECK(raw >= storage_.data() && raw < storage_.data() + usable_bytes_);

        auto *blk = reinterpret_cast<BlockHeader *>(raw);
        ECR_CHECK(blk->owner == this);
        ECR_CHECK(blk->used != 0);

        blk->used = 0;
        used_bytes_ -= blk->size;

        coalesce_free_blocks();
    }

    // Dispatches to the owning FiberArena recorded in the block header,
    // safe regardless of which FiberArena is currently active.
    static void deallocate_block(void *ptr) noexcept
    {
        if (!ptr)
            return;
        auto *blk = reinterpret_cast<BlockHeader *>(
            static_cast<std::byte *>(ptr) - sizeof(BlockHeader));
        ECR_CHECK(blk->owner != nullptr);
        blk->owner->deallocate(ptr);
    }

    [[nodiscard]] size_t capacity() const noexcept { return usable_bytes_; }
    [[nodiscard]] size_t used_bytes() const noexcept { return used_bytes_; }
    [[nodiscard]] size_t high_water_mark() const noexcept { return high_water_mark_; }
    [[nodiscard]] size_t free_bytes() const noexcept { return usable_bytes_ - used_bytes_; }

private:
    struct alignas(kAlign) BlockHeader
    {
        FiberArena *owner;
        size_t size; // Total block bytes including this header.
        uint32_t used;
    };
    static_assert(sizeof(BlockHeader) % kAlign == 0);

    static constexpr size_t align_up(size_t n) noexcept
    {
        return (n + kAlign - 1) & ~(kAlign - 1);
    }

    static constexpr size_t align_down(size_t n) noexcept
    {
        return n & ~(kAlign - 1);
    }

    BlockHeader *header_at(size_t offset) noexcept
    {
        return reinterpret_cast<BlockHeader *>(storage_.data() + offset);
    }

    void coalesce_free_blocks() noexcept
    {
        size_t offset = 0;
        while (offset < usable_bytes_)
        {
            auto *curr = header_at(offset);
            while (!curr->used && (offset + curr->size) < usable_bytes_)
            {
                auto *next = header_at(offset + curr->size);
                if (next->used)
                    break;
                curr->size += next->size;
            }
            offset += curr->size;
        }
    }

    std::span<std::byte> storage_;
    size_t usable_bytes_{0};
    size_t used_bytes_{0};
    size_t high_water_mark_{0};
};

namespace detail
{

template<size_t SizeBytes>
struct FiberArenaStorage
{
    alignas(FiberArena::kAlign) std::byte buf[SizeBytes];
};

} // namespace detail

// Owning statically-sized FiberArena (base-from-member ensures `buf` is alive
// before FiberArena's constructor initializes the first block header).
template<size_t SizeBytes>
class StaticFiberArena : private detail::FiberArenaStorage<SizeBytes>, public FiberArena
{
public:
    static_assert(SizeBytes >= 64, "FiberArena buffer too small");

    StaticFiberArena() noexcept
        : FiberArena(std::span<std::byte>{this->buf, SizeBytes})
    {
    }
};

} // namespace ecr

#endif // GARNET_CORO_FIBER_ARENA_H
