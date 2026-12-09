// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <chrono>
#include <cstring>

#include "base/panic.h"
#include "base/utils.h"
#include "services/fumi/logger.h"
#include "services/fumi/protocol.h"
#include "services/fumi/wirecodec.h"

namespace fumi
{

namespace
{
Logger g_default_logger;
} // namespace

LiteralStrId strerr(ErrStatus err)
{
    switch (err)
    {
#define CASE(e, s) case e: return FUMI_LITERAL_STR(s);
        GARNET_ERR_STATUS_STR_LIST(CASE)
        default:
            return FUMI_LITERAL_STR("unknown error");
#undef CASE
    }
}

Logger& get_default_logger()
{
    return g_default_logger;
}


int32_t Logger::try_get_free_slot_index()
{
    if (__get_IPSR() != 0U)
    {
        stats_.drop_in_isr++;
        return -1;
    }

    auto slot_idx = q_free_slot_.try_recv();
    if (!slot_idx.has_value())
    {
        stats_.drop_no_free_slot++;
        return -1;
    }
    GCHECK(*slot_idx < kNbSlots);

    return *slot_idx;
}

void Logger::submit_slot(uint8_t slot_idx)
{
    if (!q_ready_slot_.try_send(slot_idx))
    {
        stats_.drop_unknown++;
        (void)q_free_slot_.try_send(slot_idx);
    }
}


ecr::Task<void> Logger::task_routine(Logger *self)
{
    using namespace std::chrono_literals;

    while (true)
    {
        const uint8_t slot_idx = co_await self->q_ready_slot_.recv();
        GCHECK(slot_idx < kNbSlots && "invalid slot index");

        Message *slot = &self->slots_[slot_idx];
        ScopeExitGuard send_free_slot([self, slot_idx] {
            (void)self->q_free_slot_.try_send(slot_idx);
        });

        FrameError result = FrameError::kOk;
        auto tx = co_await self->shared_->acquire_tx(10ms);
        if (!tx)
        {
            result = FrameError::kErrAcquireLock;
        }
        else
        {
            auto encoded = self->shared_->encode_frame(
                *tx, proto::Channel::kLog, [slot, &send_free_slot](proto::PacketWriter& w) {
                    w.write_enum(slot->level);
                    w.write_numeric<uint64_t>(slot->timestamp);
                    w.write_sstr(slot->tag);
                    w.write_sstr(slot->fmt);
                    w.write_numeric<uint8_t>(slot->nb_args);
                    w.write_bytes({slot->argsbuf, slot->argsbuf_len});

                    send_free_slot.advance();
                    return true;
                }
            );

            if (!encoded)
                result = encoded.error();
            else if (co_await tx->transmit(*encoded, XferMethod::kDMA, 10ms) != ErrStatus::kOk)
                result = FrameError::kErrTransport;
        }

        if (result == FrameError::kOk)
            self->stats_.sent++;
        else if (result == FrameError::kErrAcquireLock)
            self->stats_.resource_unavail_error++;
        else if (result == FrameError::kErrTransport)
            self->stats_.uart_tx_error++;
        else if (result == FrameError::kErrEncode)
            self->stats_.encode_error++;
        else
            self->stats_.drop_unknown++;
    }
}

ErrStatus Logger::init(const Config& config)
{
    if (!config.executor || !config.shared)
        return ErrStatus::kInvalidArg;

    shared_ = config.shared;

    // Initially, all the slots are available (free). Add them to the
    // FREE queue so that a log producer can get one free slot.
    for (uint8_t i = 0; i < kNbSlots; i++)
        GCHECK(q_free_slot_.try_send(i));

    fiber_.emplace(fiber_arena_, "fumi::logger", config.priority);
    fiber_->spawn(*config.executor, &Logger::task_routine, this);

    ready_ = true;
    return ErrStatus::kOk;
}

void Logger::set_level(proto::LogLevel level)
{
    level_.store(level, std::memory_order_relaxed);
}

void Logger::get_stats_approx(Stats& out) const
{
    memcpy(&out, &stats_, sizeof(stats_));
}

} // namespace fumi
