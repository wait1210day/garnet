// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_I2C_DEVICE_H
#define GARNET_I2C_DEVICE_H

#include <coroutine>
#include <expected>
#include <optional>
#include <span>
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
//
// Single-transfer operations (write, read, execute, receive) return lightweight
// zero-frame awaiters backed by Bus::scratch_buf(), avoiding FiberArena allocations
// and keeping frame/register buffers out of caller coroutine frames.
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

    // Zero-frame awaiter for write() and execute().
    class ExpectedVoidAwaiter
    {
    public:
        GARNET_NON_COPYABLE(ExpectedVoidAwaiter)
        GARNET_NON_MOVABLE(ExpectedVoidAwaiter)

        // Immediate completion (success or early error, no bus transfer).
        ExpectedVoidAwaiter(Bus::Scoped& bus, Err immediate_err) noexcept
            : immediate_done_(true)
            , immediate_err_(immediate_err)
            , xfer_(bus.transmit(0, {}, XferMethod::kIRQ, ecr::Duration::zero()))
        {
        }

        // Delegate to a Bus::TransferAwaiter constructed in-place (guaranteed copy elision).
        ExpectedVoidAwaiter(
            Bus::Scoped& bus, uint8_t dev_addr, std::span<const uint8_t> txbuf,
            XferMethod method, ecr::Duration timeout) noexcept
            : xfer_(bus.transmit(dev_addr, txbuf, method, timeout))
        {
        }

        bool await_ready() const noexcept
        {
            return immediate_done_ || xfer_.await_ready();
        }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            return xfer_.await_suspend(handle);
        }

        std::expected<void, Err> await_resume() noexcept
        {
            const Err err = immediate_done_ ? immediate_err_ : xfer_.await_resume();
            if (err != Err::kOk)
                return std::unexpected(err);
            return {};
        }

    private:
        bool immediate_done_{false};
        Err immediate_err_{Err::kOk};
        Bus::TransferAwaiter xfer_;
    };

    // Zero-frame awaiter for read<RegT>().
    template<ReadableReg RegT>
    class ReadRegAwaiter
    {
    public:
        GARNET_NON_COPYABLE(ReadRegAwaiter)
        GARNET_NON_MOVABLE(ReadRegAwaiter)

        ReadRegAwaiter(
            Bus::Scoped& bus, uint8_t dev_addr,
            std::span<const uint8_t> addrbuf, std::span<uint8_t> recvbuf,
            XferMethod method, ecr::Duration timeout) noexcept
            : recvbuf_(recvbuf)
            , xfer_(bus.transmit_receive(dev_addr, addrbuf, recvbuf, method, timeout))
        {
        }

        bool await_ready() const noexcept { return xfer_.await_ready(); }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            return xfer_.await_suspend(handle);
        }

        std::expected<Mutator<RegT>, Err> await_resume() noexcept
        {
            Err err = xfer_.await_resume();
            if (err != Err::kOk)
                return std::unexpected(err);

            typename RegT::RawT raw;
            err = detail::load_from_buf<RegT>(recvbuf_.data(), recvbuf_.size(), raw);
            if (err != Err::kOk)
                return std::unexpected(err);
            return Mutator<RegT>{raw};
        }

    private:
        std::span<const uint8_t> recvbuf_;
        Bus::TransferAwaiter xfer_;
    };

    // Zero-frame awaiter for receive<RespT>().
    // RespT is constructed on the main stack inside await_resume(), never stored in a coroutine frame.
    template<RxFrame RespT>
    class ReceiveFrameAwaiter
    {
    public:
        GARNET_NON_COPYABLE(ReceiveFrameAwaiter)
        GARNET_NON_MOVABLE(ReceiveFrameAwaiter)

        ReceiveFrameAwaiter(
            Bus::Scoped& bus, uint8_t dev_addr, std::span<uint8_t> rxbuf,
            XferMethod method, ecr::Duration timeout) noexcept
            : rxbuf_(rxbuf)
            , xfer_(bus.receive(dev_addr, rxbuf, method, timeout))
        {
        }

        bool await_ready() const noexcept { return xfer_.await_ready(); }

        bool await_suspend(std::coroutine_handle<> handle) noexcept
        {
            return xfer_.await_suspend(handle);
        }

        std::expected<RespT, Err> await_resume() noexcept
        {
            Err err = xfer_.await_resume();
            if (err != Err::kOk)
                return std::unexpected(err);

            RespT resp{};
            err = resp.deserialize(rxbuf_);
            if (err != Err::kOk)
                return std::unexpected(err);
            return resp;
        }

    private:
        std::span<const uint8_t> rxbuf_;
        Bus::TransferAwaiter xfer_;
    };

    // Register-addressable device interface
    template<WritableReg RegT>
    [[nodiscard]] ExpectedVoidAwaiter write(typename RegT::RawT raw)
    {
        constexpr size_t kTotalBytes = RegT::kAddressBytes + RegT::kWidthBytes;
        static_assert(kTotalBytes <= Bus::kScratchBytes,
                      "register frame exceeds Bus::kScratchBytes");

        auto buf = bus_.scratch_buf().first(kTotalBytes);
        detail::fill_reg_addr_unchecked<RegT>(buf.data());

        const Err err = detail::store_to_buf<RegT>(
            raw, buf.data() + RegT::kAddressBytes, RegT::kWidthBytes);
        if (err != Err::kOk)
            return ExpectedVoidAwaiter{bus_, err};

        return ExpectedVoidAwaiter{bus_, dev_addr_, buf, method_, timeout_};
    }

    template<typename FirstFieldValue, typename... RestFieldValues>
        requires((std::is_same_v<typename FirstFieldValue::FieldT::RegT,
                                 typename RestFieldValues::FieldT::RegT>
                  && ...))
    [[nodiscard]] ExpectedVoidAwaiter write(
        FirstFieldValue first, RestFieldValues... rest)
    {
        using RegT = typename FirstFieldValue::FieldT::RegT;
        Mutator<RegT> mut{};
        mut.template set<typename FirstFieldValue::FieldT>(first.value);
        (mut.template set<typename RestFieldValues::FieldT>(rest.value), ...);
        return write<RegT>(mut.raw());
    }

    template<ReadableReg RegT>
    [[nodiscard]] ReadRegAwaiter<RegT> read()
    {
        static_assert(RegT::kAddressBytes + RegT::kWidthBytes <= Bus::kScratchBytes,
                      "register frame exceeds Bus::kScratchBytes");

        auto scratch = bus_.scratch_buf();
        auto addrbuf = scratch.subspan(0, RegT::kAddressBytes);
        auto recvbuf = scratch.subspan(RegT::kAddressBytes, RegT::kWidthBytes);
        detail::fill_reg_addr_unchecked<RegT>(addrbuf.data());

        return ReadRegAwaiter<RegT>{bus_, dev_addr_, addrbuf, recvbuf, method_, timeout_};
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
    [[nodiscard]] ExpectedVoidAwaiter execute(const CmdT& cmd)
    {
        static_assert(CmdT::kMaxTxBytes <= Bus::kScratchBytes,
                      "command TX frame exceeds Bus::kScratchBytes");

        auto scratch = bus_.scratch_buf().first(CmdT::kMaxTxBytes);
        std::expected<size_t, Err> res = cmd.serialize(scratch);
        if (!res)
            return ExpectedVoidAwaiter{bus_, res.error()};

        const size_t len = *res;
        if (len == 0)
            return ExpectedVoidAwaiter{bus_, Err::kOk};

        return ExpectedVoidAwaiter{bus_, dev_addr_, scratch.first(len), method_, timeout_};
    }

    template<RxFrame RespT>
    [[nodiscard]] ReceiveFrameAwaiter<RespT> receive()
    {
        static_assert(RespT::kRxBytes <= Bus::kScratchBytes,
                      "command RX frame exceeds Bus::kScratchBytes");

        auto rxbuf = bus_.scratch_buf().first(RespT::kRxBytes);
        return ReceiveFrameAwaiter<RespT>{bus_, dev_addr_, rxbuf, method_, timeout_};
    }

private:
    Bus::Scoped& bus_;
    uint8_t dev_addr_;
    XferMethod method_;
    ecr::Duration timeout_;
};

} // namespace i2c

#endif // GARNET_I2C_DEVICE_H
