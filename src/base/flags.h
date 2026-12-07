// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_FLAGS_H
#define GARNET_FLAGS_H

#include <concepts>
#include <type_traits>
#include <atomic>

#include "base/defs.h"


template<typename T> requires(std::is_enum_v<T>)
class Flags
{
public:
    using U = std::underlying_type_t<T>;
    static_assert(std::is_unsigned_v<U>, "enum underlying type must be unsigned");

    constexpr Flags() = default;
    constexpr explicit Flags(U raw) : raw_(raw) {}
    constexpr explicit Flags(T initial_value) : raw_(static_cast<U>(initial_value)) {}

    [[nodiscard]] constexpr U raw_value() const { return raw_; }

    constexpr void reset() { raw_ = 0; }

    constexpr void set_raw(U value) { raw_ |= value; }
    constexpr void clear_raw(U value) { raw_ &= ~value; }

    constexpr void set(T value) { raw_ |= static_cast<U>(value); }
    constexpr void set(Flags value) { raw_ |= value.raw_value(); }

    template<std::same_as<T>...Args>
    constexpr void set(Args...args) { raw_ |= (0 | ... | static_cast<U>(args)); }

    constexpr void clear(T value) { raw_ &= ~static_cast<U>(value); }
    constexpr void clear(Flags value) { raw_ &= ~value.raw_value(); }

    template<std::same_as<T>...Args>
    constexpr void clear(Args...args) { raw_ &= ~(0 | ... | static_cast<U>(args)); }

    [[nodiscard]] constexpr  bool has(T value) const {
        return (static_cast<U>(value) & raw_) == static_cast<U>(value);
    }

    template<std::same_as<T>...Args>
    [[nodiscard]] constexpr bool has_any(Args...args) const {
        return (false || ... || has(args));
    }

    template<std::same_as<T>...Args>
    [[nodiscard]] constexpr bool has_all(Args...args) const {
        return (true && ... && has(args));
    }

private:
    U raw_{0};
};

template<typename T> requires (std::is_enum_v<T>)
class AtomicFlags
{
public:
    GARNET_NON_COPYABLE(AtomicFlags)
    GARNET_NON_MOVABLE(AtomicFlags)

    using U = std::underlying_type_t<T>;
    static_assert(std::is_unsigned_v<U>, "enum underlying type must be unsigned");

    constexpr AtomicFlags() noexcept : raw_(0) {}
    constexpr explicit AtomicFlags(U raw) noexcept : raw_(raw) {}
    constexpr explicit AtomicFlags(T initial_value) noexcept
        : raw_(static_cast<U>(initial_value)) {}

    [[nodiscard]] U raw_value(std::memory_order order) const noexcept {
        return raw_.load(order);
    }

    void reset(std::memory_order order) noexcept {
        raw_.store(0, order);
    }

    U set_raw(U value, std::memory_order order) noexcept {
        return raw_.fetch_or(value, order);
    }

    U clear_raw(U value, std::memory_order order) noexcept {
        return raw_.fetch_and(~value, order);
    }

    U set(T value, std::memory_order order) noexcept {
        return set_raw(static_cast<U>(value), order);
    }

    template<std::same_as<T>... Args>
    U set(std::memory_order order, Args... args) noexcept {
        return set_raw((0 | ... | static_cast<U>(args)), order);
    }

    U clear(T value, std::memory_order order) noexcept {
        return clear_raw(static_cast<U>(value), order);
    }

    template<std::same_as<T>... Args>
    U clear(std::memory_order order, Args... args) noexcept {
        return clear_raw((0 | ... | static_cast<U>(args)), order);
    }

    [[nodiscard]] bool has(T value, std::memory_order order) const noexcept {
        const U snapshot = raw_.load(order);
        const U mask = static_cast<U>(value);
        return (snapshot & mask) == mask;
    }

    template<std::same_as<T>... Args>
    [[nodiscard]] bool has_any(std::memory_order order, Args... args) const noexcept {
        const U snapshot = raw_.load(order);
        return (((snapshot & static_cast<U>(args)) == static_cast<U>(args)) || ...);
    }

    template<std::same_as<T>... Args>
    [[nodiscard]] bool has_all(std::memory_order order, Args... args) const noexcept {
        const U snapshot = raw_.load(order);
        const U mask = (0 | ... | static_cast<U>(args));
        return (snapshot & mask) == mask;
    }

    U toggle(T value, std::memory_order order) noexcept {
        return raw_.fetch_xor(static_cast<U>(value), order);
    }

    [[nodiscard]] Flags<T> load(std::memory_order order) const
    {
        return Flags<T>{raw_.load(order)};
    }

    [[nodiscard]] Flags<T> exchange(Flags<T> desired, std::memory_order order)
    {
        return Flags<T>{raw_.exchange(desired.raw_value(), order)};
    }

    [[nodiscard]] Flags<T> exchange_raw(U raw, std::memory_order order)
    {
        return Flags<T>{raw_.exchange(raw, order)};
    }

private:
    static_assert(std::atomic<U>::is_always_lock_free, "underlying type must be lock-free");
    std::atomic<U> raw_{0};
};

#endif //GARNET_FLAGS_H
