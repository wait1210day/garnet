// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <chrono>

#include "base/flags.h"
#include "base/panic.h"
#include "base/utils.h"
#include "services/fumi/cmdpipe.h"
#include "services/fumi/logger.h"

namespace fumi
{

namespace
{
    constexpr auto kTAG = FUMI_LITERAL_STR("cmdpipe");
    using RespFlag = proto::ResponseFlag;
} // namespace

ErrStatus CmdPipe::init(const Config& config)
{
    if (!config.executor || !config.shared || !config.uart_rx)
        return ErrStatus::kInvalidArg;

    shared_ = config.shared;
    uart_rx_ = config.uart_rx;

    fiber_.emplace(fiber_arena_, "fumi::cmdpipe", config.priority);
    fiber_->spawn(*config.executor, &CmdPipe::task_routine, this);

    return ErrStatus::kOk;
}

ecr::Task<void> CmdPipe::handle_frame(std::span<uint8_t> frame)
{
    proto::PacketReader reader(frame);

    auto magic = reader.read_numeric<uint8_t>();
    auto version = reader.read_numeric<uint8_t>();
    auto channel = reader.read_enum<proto::Channel>();
    auto payload_len = reader.read_numeric<uint16_t>();
    if (reader.has_error())
        co_return;

    if (magic != proto::kMagic || version != proto::kVersion)
        co_return;

    if (payload_len != reader.remaining_bytes())
        co_return;

    if (channel != proto::Channel::kCmd || payload_len == 0)
        co_return;

    auto opcode = reader.read_enum<proto::CmdOpcode>();
    auto transaction_id = reader.read_numeric<uint16_t>();
    auto nb_operands = reader.read_numeric<uint8_t>();
    if (reader.has_error())
        co_return;

    auto tx = co_await shared_->acquire_tx(kTimeout);
    if (!tx)
        co_return;

    CmdParseInfo info{
        .reader = reader,
        .transaction_id = transaction_id,
        .nb_operands = nb_operands
    };

    EncodedFrame encoded = std::unexpected(FrameError::kFail);
    // Protocol defined commands
    switch (opcode)
    {
        case proto::CmdOpcode::kHostHello:
            encoded = handle_cmd_host_hello(*tx, info);
            break;

        case proto::CmdOpcode::kSetLevel:
            encoded = handle_cmd_set_level(*tx, info);
            break;

        case proto::CmdOpcode::kGetStats:
            encoded = handle_cmd_get_stats(*tx, info);
            break;

        case proto::CmdOpcode::kPing:
            encoded = handle_cmd_ping(*tx, info);
            break;

        default:
            FUMI_LOGW(kTAG, "unrecognized opcode 0x%02x", static_cast<uint8_t>(opcode));
            encoded = encode_resp_err(*tx, info.transaction_id, 0, proto::ErrCode::kInvalidOpcode);
            break;
    }

    if (encoded)
        (void)co_await tx->transmit(*encoded, XferMethod::kDMA, kTimeout);
}

#define READER_ZERO_REMAIN_CHECK(tx_lock, info)                         \
    if ((info).reader.remaining_bytes() > 0) {                          \
        return encode_resp_err((tx_lock), (info).transaction_id, 0,     \
            proto::ErrCode::kIllFormedPacket);                          \
    }

#define RESP_INVALID_OPERAND_IF(tx_lock, info, cond)                    \
    if (cond) {                                                         \
        return encode_resp_err((tx_lock), (info).transaction_id, 0,     \
            proto::ErrCode::kInvalidOperands);                          \
    }


CmdPipe::EncodedFrame CmdPipe::handle_cmd_host_hello(
    const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info)
{
    RESP_INVALID_OPERAND_IF(tx_lock, info, info.nb_operands != 0)
    READER_ZERO_REMAIN_CHECK(tx_lock, info)

    auto build_hash = get_build_id_sha1();
    GCHECK(build_hash.size_bytes() == 20);

    return encode_resp(
        tx_lock, info.transaction_id, 0,
        Flags{proto::ResponseFlag::kDone},
        [build_hash](proto::PacketWriter& w) {
            w.write_istr("Garnet");
            w.write_istr("GaN buck-boost DC/DC converter");
            return w.write_ibytes(build_hash);
        }
    );
}

CmdPipe::EncodedFrame CmdPipe::handle_cmd_set_level(
    const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info)
{
    RESP_INVALID_OPERAND_IF(tx_lock, info, info.nb_operands != 1)

    auto level = info.reader.read_tagged_primitive<uint8_t>();
    READER_ZERO_REMAIN_CHECK(tx_lock, info)
    RESP_INVALID_OPERAND_IF(tx_lock, info, info.reader.has_error())

    RESP_INVALID_OPERAND_IF(tx_lock, info,
        level != static_cast<uint8_t>(proto::LogLevel::kDebug) &&
        level != static_cast<uint8_t>(proto::LogLevel::kInfo) &&
        level != static_cast<uint8_t>(proto::LogLevel::kWarn) &&
        level != static_cast<uint8_t>(proto::LogLevel::kError) &&
        level != static_cast<uint8_t>(proto::LogLevel::kSilent))

    FUMI_LOGI(kTAG, "log level will be set to 0x%02x", static_cast<uint8_t>(level));
    get_default_logger().set_level(static_cast<proto::LogLevel>(level));

    return encode_resp(tx_lock, info.transaction_id, 0, Flags{proto::ResponseFlag::kDone},
        [](proto::PacketWriter&) { return true; });
}

CmdPipe::EncodedFrame CmdPipe::handle_cmd_get_stats(
    const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info)
{
    RESP_INVALID_OPERAND_IF(tx_lock, info, info.nb_operands != 0)
    READER_ZERO_REMAIN_CHECK(tx_lock, info)

    Stats stats{};
    get_default_logger().get_stats_approx(stats);

    return encode_resp(
        tx_lock, info.transaction_id, 0, Flags{proto::ResponseFlag::kDone},
        [stats](proto::PacketWriter& w) {
            w.write_numeric<uint32_t>(stats.sent);
            w.write_numeric<uint32_t>(stats.uart_tx_error);
            w.write_numeric<uint32_t>(stats.encode_error);
            w.write_numeric<uint32_t>(stats.resource_unavail_error);
            w.write_numeric<uint32_t>(stats.drop_no_free_slot);
            w.write_numeric<uint32_t>(stats.drop_in_isr);
            return w.write_numeric<uint32_t>(stats.drop_unknown);
        }
    );
}

CmdPipe::EncodedFrame CmdPipe::handle_cmd_ping(
    const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info)
{
    RESP_INVALID_OPERAND_IF(tx_lock, info, info.nb_operands != 0)
    READER_ZERO_REMAIN_CHECK(tx_lock, info)

    return encode_resp(
        tx_lock, info.transaction_id, 0, Flags{proto::ResponseFlag::kDone},
        [](proto::PacketWriter& w) {
            return w.write_istr("PONG!");
        }
    );
}


ecr::Task<void> CmdPipe::task_routine(CmdPipe *self)
{
    using namespace std::chrono_literals;

    // UART receiver is exclusively used by this fiber.
    auto rxscope = self->uart_rx_->try_acquire();
    GCHECK(rxscope);

    while (true)
    {
        auto recvbuf = self->frame_clctor_.writable_span();
        GCHECK(!recvbuf.empty() && "failed to get a writable buffer");

        // This wakes us up for many reasons, like a buffer-full event,
        // UART idle interrupt, a transport layer error, etc.
        // The frame collector handles frame boundaries and oversized frames.
        auto read_result = co_await rxscope->read_some(recvbuf);
        if (read_result.status != uart::Receiver::Status::kOk)
        {
            FUMI_LOGE(kTAG, "uart rx error, reset frame collector and try again later...");
            self->frame_clctor_.reset();

            co_await ecr::delay(500ms);
            continue;
        }
        FUMI_LOGD(kTAG, "read %u bytes from uart", read_result.size);

        self->frame_clctor_.commit_write(read_result.size);

        while (auto frame = self->frame_clctor_.next_frame())
        {
            uint16_t expected_crc;
            auto decoded = wire::decode_inplace(*frame, expected_crc);
            if (decoded.empty())
            {
                FUMI_LOGW(kTAG, "got a frame of size %u but failed to decode, ignored",
                          frame->size_bytes());
                continue;
            }

            const std::size_t len = decoded.size();
            if (len > proto::kMaxFrameBytes)
            {
                // oversized frame
                FUMI_LOGW(kTAG, "oversized frame, dropped");
                continue;
            }

            const uint16_t actual_crc = self->shared_->compute_crc16(decoded);

            FUMI_LOGD(kTAG, "got a frame, len=%u decoded_len=%u actual_crc=0x%04x expected_crc=0x%04x",
                frame->size_bytes(), len, actual_crc, expected_crc);

            if (actual_crc != expected_crc)
            {
                FUMI_LOGW(kTAG, "frame dropped because of CRC");
                continue;
            }

            co_await self->handle_frame(decoded);
        }
    }
}

} // namespace fumi
