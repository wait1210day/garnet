// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_I2C_DEVICE_H
#define GARNET_I2C_DEVICE_H

#include <expected>
#include <type_traits>
#include <utility>

#include "base/coro/ecr.h"
#include "drivers/i2c_bus.h"
#include "drivers/i2c_command.h"
#include "drivers/i2c_registers.h"

namespace i2c
{

// Borrows a locked bus and stores the transfer parameters for one device.
// Do not outlive or move the owning Scoped while using this wrapper.
class Dev
{
public:
    Dev(Bus::Scoped& bus, uint8_t dev_addr, XferMethod method, ecr::Duration timeout)
        : bus_(bus)
        , dev_addr_(dev_addr)
        , method_(method)
        , timeout_(timeout)
    {
    }

    // Register-addressable device interface
    template<WritableReg RegT>
    [[nodiscard]] ecr::Task<std::expected<void, Err>> write(typename RegT::RawT raw)
    {
        uint8_t buf[RegT::kAddressBytes + RegT::kWidthBytes];
        detail::fill_reg_addr_unchecked<RegT>(buf);

        Err err = detail::store_to_buf<RegT>(raw, buf + RegT::kAddressBytes,
                                             RegT::kWidthBytes);
        if (err != Err::kOk)
            co_return std::unexpected(err);

        err = co_await bus_.transmit(dev_addr_, buf, method_, timeout_);
        if (err != Err::kOk)
            co_return std::unexpected(err);

        co_return {};
    }

    template<typename FirstFieldValue, typename... RestFieldValues>
        requires((std::is_same_v<typename FirstFieldValue::FieldT::RegT,
                                 typename RestFieldValues::FieldT::RegT>
                  && ...))
    [[nodiscard]] ecr::Task<std::expected<void, Err>> write(
        FirstFieldValue first, RestFieldValues... rest)
    {
        using RegT = typename FirstFieldValue::FieldT::RegT;
        Mutator<RegT> mut{};
        mut.template set<typename FirstFieldValue::FieldT>(first.value);
        (mut.template set<typename RestFieldValues::FieldT>(rest.value), ...);
        return write<RegT>(mut.raw());
    }

    template<ReadableReg RegT>
    [[nodiscard]] ecr::Task<std::expected<Mutator<RegT>, Err>> read()
    {
        uint8_t addrbuf[RegT::kAddressBytes];
        detail::fill_reg_addr_unchecked<RegT>(addrbuf);
        uint8_t recvbuf[RegT::kWidthBytes];

        Err err = co_await bus_.transmit_receive(dev_addr_, addrbuf, recvbuf, method_, timeout_);
        if (err != Err::kOk)
            co_return std::unexpected(err);

        typename RegT::RawT raw;
        err = detail::load_from_buf<RegT>(recvbuf, sizeof(recvbuf), raw);
        if (err != Err::kOk)
            co_return std::unexpected(err);
        co_return Mutator<RegT>{raw};
    }

    template<WritableReg RegT, typename Fn>
    [[nodiscard]] ecr::Task<std::expected<void, Err>> update(Fn fn)
    {
        static_assert(std::is_same_v<std::invoke_result_t<Fn, Mutator<RegT>>, Mutator<RegT>>,
                      "the callable object must return a Mutator<RegT>");

        // Scoped holds the bus lock across both transfers.
        auto current = co_await read<RegT>();
        if (!current)
            co_return std::unexpected(current.error());
        co_return co_await write<RegT>(fn(*current).raw());
    }

    template<typename FirstFieldValue, typename... RestFieldValues>
        requires((std::is_same_v<typename FirstFieldValue::FieldT::RegT,
                                 typename RestFieldValues::FieldT::RegT>
                  && ...))
    [[nodiscard]] ecr::Task<std::expected<void, Err>> update(
        FirstFieldValue first, RestFieldValues... rest)
    {
        using RegT = typename FirstFieldValue::FieldT::RegT;
        return update<RegT>([=](Mutator<RegT> mut) {
            mut.template set<typename FirstFieldValue::FieldT>(first.value);
            (mut.template set<typename RestFieldValues::FieldT>(rest.value), ...);
            return mut;
        });
    }

    // Command-frame-based device interface
    template<TxCommand CmdT>
    [[nodiscard]] ecr::Task<std::expected<void, Err>> execute(const CmdT& cmd)
    {
        uint8_t buf[CmdT::kMaxTxBytes];
        std::expected<size_t, Err> res = cmd.serialize(buf);
        if (!res)
            co_return std::unexpected(res.error());

        const size_t len = *res;
        if (len == 0)
            co_return {};

        Err err = co_await bus_.transmit(
            dev_addr_, std::span<const uint8_t>{buf, len}, method_, timeout_);
        if (err != Err::kOk)
            co_return std::unexpected(err);

        co_return {};
    }

    template<RxFrame RespT>
    [[nodiscard]] ecr::Task<std::expected<RespT, Err>> receive()
    {
        RespT resp{};
        uint8_t buf[RespT::kRxBytes];

        Err err = co_await bus_.receive(
            dev_addr_, std::span<uint8_t>(buf, sizeof(buf)), method_, timeout_);
        if (err != Err::kOk)
            co_return std::unexpected(err);

        err = resp.deserialize(buf);
        if (err != Err::kOk)
            co_return std::unexpected(err);
        co_return resp;
    }

private:
    Bus::Scoped& bus_;
    uint8_t dev_addr_;
    XferMethod method_;
    ecr::Duration timeout_;
};

} // namespace i2c

#endif // GARNET_I2C_DEVICE_H
