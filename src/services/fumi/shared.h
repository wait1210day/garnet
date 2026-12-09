// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_SHARED_H
#define GARNET_SHARED_H

#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <type_traits>

#include "base/coro/ecr.h"
#include "drivers/uart.h"
#include "services/fumi/crc16.h"
#include "services/fumi/protocol.h"
#include "services/fumi/wirecodec.h"

namespace fumi
{

enum class FrameError
{
    kOk,
    kFail,
    kErrAcquireLock,
    kErrSize,
    kErrEncode,
    kErrTransport
};

class SharedResources
{
public:
    using PayloadWriterFn = bool (*)(void *ctx, proto::PacketWriter& writer);

    struct Config
    {
        CRC_TypeDef *ll_crc;
        uart::Transmitter *uart_tx;
    };

    void init(const Config& config);

    // Cooperative single-threaded execution guarantees no other fiber can preempt
    // this synchronous hardware CRC computation (must not be called from ISR).
    [[nodiscard]] uint16_t compute_crc16(std::span<const uint8_t> data) const;

    // Acquire exclusive ownership of both the UART transmitter and the shared TX buffer.
    ecr::Task<std::optional<uart::Transmitter::Scoped>> acquire_tx(ecr::Duration timeout)
    {
        return uart_tx_->acquire(timeout);
    }

    // Synchronously serialize, CRC, and COBS-encode a frame into `tx_buffer_`.
    // The caller must hold `tx_lock` until transmission of the returned span finishes.
    [[nodiscard]] std::expected<std::span<const uint8_t>, FrameError>
    encode_frame(const uart::Transmitter::Scoped& tx_lock, proto::Channel ch,
                 PayloadWriterFn fn, void *ctx);

    template<typename F>
    [[nodiscard]] std::expected<std::span<const uint8_t>, FrameError>
    encode_frame(const uart::Transmitter::Scoped& tx_lock, proto::Channel ch, F&& callback)
    {
        return encode_frame(
            tx_lock, ch,
            [](void *ctx, proto::PacketWriter& w) -> bool {
                return (*static_cast<std::remove_reference_t<F> *>(ctx))(w);
            },
            const_cast<void *>(static_cast<const void *>(&callback))
        );
    }

private:
    WireAccelCrc16 crc_;

    uart::Transmitter *uart_tx_{nullptr};
    alignas(4) uint8_t tx_buffer_[wire::kWireBufferBytes]{};
};

} // namespace fumi

#endif // GARNET_SHARED_H
