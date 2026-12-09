// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include "base/panic.h"
#include "services/fumi/shared.h"

namespace fumi
{

void SharedResources::init(const Config& config)
{
    crc_.init(config.ll_crc);
    uart_tx_ = config.uart_tx;
}

uint16_t SharedResources::compute_crc16(std::span<const uint8_t> data) const
{
    crc_.reset();
    for (uint8_t byte : data)
        crc_.update(byte);

    return crc_.value();
}

std::expected<std::span<const uint8_t>, FrameError>
SharedResources::encode_frame(const uart::Transmitter::Scoped& /*tx_lock*/, proto::Channel ch,
                              PayloadWriterFn fn, void *ctx)
{
    proto::PacketWriter writer(std::span{
        tx_buffer_ + wire::kCobsHeadroom, wire::kMaxCobsInputBytes});

    // Header
    writer.write_numeric(proto::kMagic);
    writer.write_numeric(proto::kVersion);
    writer.write_enum(ch);
    std::size_t payload_size_pos = writer.current_pos();
    writer.skip_bytes(sizeof(uint16_t));
    if (writer.has_error())
        return std::unexpected(FrameError::kErrSize);

    // Write payload
    if (!fn(ctx, writer))
        return std::unexpected(FrameError::kErrSize);
    if (writer.has_error() || writer.current_pos() > proto::kMaxFrameBytes)
        return std::unexpected(FrameError::kErrSize);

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
        return std::unexpected(FrameError::kErrEncode);

    return encoded;
}

} // namespace fumi
