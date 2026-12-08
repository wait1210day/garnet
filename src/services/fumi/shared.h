// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_SHARED_H
#define GARNET_SHARED_H

#include <cstddef>
#include <cstdint>
#include <span>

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
    struct Config
    {
        CRC_TypeDef *ll_crc;
        uart::Transmitter *uart_tx;
    };

    void init(const Config& config);

    // Cooperative single-threaded execution guarantees no other fiber can preempt
    // this synchronous hardware CRC computation (must not be called from ISR).
    [[nodiscard]] uint16_t compute_crc16(std::span<const uint8_t> data) const;

    template<typename F>
    ecr::Task<FrameError> encode_send_frame(proto::Channel ch, ecr::Duration timeout, F callback)
    {
        auto tx = co_await uart_tx_->acquire(timeout);
        if (!tx)
            co_return FrameError::kErrAcquireLock;

        proto::PacketWriter writer(std::span{
            tx_buffer_ + wire::kCobsHeadroom, wire::kMaxCobsInputBytes});

        // Header
        writer.write_numeric(proto::kMagic);
        writer.write_numeric(proto::kVersion);
        writer.write_enum(ch);
        std::size_t payload_size_pos = writer.current_pos();
        writer.skip_bytes(sizeof(uint16_t));
        if (writer.has_error())
            co_return FrameError::kErrSize;

        // Write payload
        if (!callback(writer))
            co_return FrameError::kErrSize;
        if (writer.has_error() || writer.current_pos() > proto::kMaxFrameBytes)
            co_return FrameError::kErrSize;

        const std::size_t payload_size = writer.current_pos()
            - payload_size_pos - sizeof(uint16_t);
        writer.write_numeric_at<uint16_t>(payload_size, payload_size_pos);

        // Compute and append CRC
        const uint16_t crc16 = compute_crc16(writer.result());
        writer.write_numeric<uint16_t>(crc16);
        GCHECK(!writer.has_error());

        // COBS encoding
        auto encoded = wire::encode_inplace(tx_buffer_, writer.current_pos());
        if (encoded.empty())
            co_return FrameError::kErrEncode;

        // Send
        if (co_await tx->transmit(encoded, XferMethod::kDMA, timeout) != ErrStatus::kOk)
            co_return FrameError::kErrTransport;
        co_return FrameError::kOk;
    }

private:
    WireAccelCrc16 crc_;

    uart::Transmitter *uart_tx_{nullptr};
    alignas(4) uint8_t tx_buffer_[wire::kWireBufferBytes]{};
};

} // namespace fumi

#endif // GARNET_SHARED_H
