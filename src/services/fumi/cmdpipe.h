// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_CMDPIPE_H
#define GARNET_CMDPIPE_H

#include <chrono>
#include <expected>
#include <optional>
#include <span>

#include "base/coro/ecr.h"
#include "base/err.h"
#include "base/flags.h"
#include "drivers/uart.h"
#include "services/fumi/shared.h"
#include "services/fumi/wirecodec.h"

namespace fumi
{

struct CmdParseInfo
{
    proto::PacketReader& reader;
    uint16_t transaction_id;
    uint8_t nb_operands;
};

class CmdPipe
{
public:
    constexpr static size_t kFiberArenaBytes = 1024;
    constexpr static ecr::Duration kTimeout = std::chrono::milliseconds(10);

    using EncodedFrame = std::expected<std::span<const uint8_t>, FrameError>;

    struct Config
    {
        ecr::Executor *executor;
        SharedResources *shared;
        uart::Receiver *uart_rx;
        uint8_t priority;
    };

    ErrStatus init(const Config& config);

private:
    template<typename F>
    [[nodiscard]] EncodedFrame encode_resp(
        const uart::Transmitter::Scoped& tx_lock,
        uint16_t transaction_id, uint16_t resp_seq,
        Flags<proto::ResponseFlag> flags, F&& fill_payload)
    {
        return shared_->encode_frame(
            tx_lock, proto::Channel::kResponse,
            [transaction_id, resp_seq, flags, &fill_payload](proto::PacketWriter& w) {
                w.write_numeric(transaction_id);
                w.write_numeric(resp_seq);
                w.write_numeric(flags.raw_value());
                return fill_payload(w);
            }
        );
    }

    [[nodiscard]] EncodedFrame encode_resp_err(
        const uart::Transmitter::Scoped& tx_lock,
        uint16_t transaction_id, uint16_t seq, proto::ErrCode err)
    {
        Flags<proto::ResponseFlag> flags;
        flags.set(proto::ResponseFlag::kDone);
        flags.set(proto::ResponseFlag::kErr);
        return encode_resp(
            tx_lock, transaction_id, seq, flags, [err](proto::PacketWriter& w) {
                w.write_enum(err);
                return true;
            }
        );
    }

    ecr::Task<void> handle_frame(std::span<uint8_t> frame);
    static ecr::Task<void> task_routine(CmdPipe *self);

    // Synchronous protocol command handlers: encode response into shared TX buffer.
    [[nodiscard]] EncodedFrame handle_cmd_host_hello(
        const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info);
    [[nodiscard]] EncodedFrame handle_cmd_set_level(
        const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info);
    [[nodiscard]] EncodedFrame handle_cmd_get_stats(
        const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info);
    [[nodiscard]] EncodedFrame handle_cmd_ping(
        const uart::Transmitter::Scoped& tx_lock, const CmdParseInfo& info);

    SharedResources *shared_{nullptr};
    uart::Receiver *uart_rx_{nullptr};

    wire::FrameCollector frame_clctor_{};

    ecr::StaticFiberArena<kFiberArenaBytes> fiber_arena_{};
    std::optional<ecr::Fiber> fiber_{};
};

} // namespace fumi

#endif // GARNET_CMDPIPE_H
