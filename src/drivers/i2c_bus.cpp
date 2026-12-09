// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <algorithm>
#include <utility>

#include "drivers/i2c_bus.h"
#include "drivers/ll_helper.h"

// Reference: STM32G4 HAL library, part of DMA and I2C peripheral

namespace i2c
{
namespace
{

// DMA completion only means the data register has been serviced; I2C TC/TCR
// and STOP determine when to restart, reload and report completion.
constexpr size_t kMaxChunkSize = 255;
constexpr uint32_t kTransferInterrupts = I2C_CR1_TXIE
                                       | I2C_CR1_RXIE
                                       | I2C_CR1_TCIE
                                       | I2C_CR1_STOPIE
                                       | I2C_CR1_NACKIE
                                       | I2C_CR1_ERRIE;
constexpr uint32_t kClearFlags = I2C_ICR_STOPCF
                               | I2C_ICR_NACKCF
                               | I2C_ICR_BERRCF
                               | I2C_ICR_ARLOCF
                               | I2C_ICR_OVRCF
                               | I2C_ICR_TIMOUTCF;

void flush_tx(I2C_TypeDef *i2c)
{
    // Same sequence as HAL's I2C_Flush_TXDR: flushing TXE alone does not
    // acknowledge a pending TXIS request after a failed transfer.
    if (LL_I2C_IsActiveFlag_TXIS(i2c))
        LL_I2C_TransmitData8(i2c, 0);
    LL_I2C_ClearFlag_TXE(i2c);
}

} // namespace

Bus::TransferAwaiter::TransferAwaiter(
    Bus& bus,
    uint16_t dev_addr,
    std::span<const uint8_t> txbuf,
    std::span<uint8_t> rxbuf,
    XferMethod method,
    ecr::Duration xfer_timeout,
    Err early_error) noexcept
    : bus_(bus)
    , dev_addr_(dev_addr)
    , txbuf_(txbuf)
    , rxbuf_(rxbuf)
    , method_(method)
    , xfer_timeout_(xfer_timeout)
    , early_error_(early_error)
{
}

Bus::TransferAwaiter::~TransferAwaiter() noexcept
{
    waiter_.reset();
    if (started_ && !finished_)
    {
        const ecr::port::CriticalSection cs;
        (void)finish_locked();
    }
}

bool Bus::TransferAwaiter::await_suspend(std::coroutine_handle<> handle) noexcept
{
    if (!bus_.i2c_)
    {
        early_error_ = Err::kNotInitialized;
        return false;
    }

    if (dev_addr_ > 0x7f)
    {
        early_error_ = Err::kInvalidArg;
        return false;
    }

    if (method_ == XferMethod::kDMA &&
        ((!txbuf_.empty() && !bus_.tx_dma_.instance) ||
         (!rxbuf_.empty() && !bus_.rx_dma_.instance)))
    {
        early_error_ = Err::kUnsupported;
        return false;
    }

    if (xfer_timeout_ <= ecr::Duration::zero())
    {
        early_error_ = Err::kTimeout;
        return false;
    }

    {
        const ecr::port::CriticalSection cs;

        if (!LL_I2C_IsEnabled(bus_.i2c_))
        {
            early_error_ = Err::kNotInitialized;
            return false;
        }
        if (LL_I2C_IsActiveFlag_BUSY(bus_.i2c_))
        {
            early_error_ = Err::kBusy;
            return false;
        }

        // Drain an ISR completion that raced with the preceding timeout.
        bus_.completion_.reset();

        LL_I2C_WriteReg(bus_.i2c_, ICR, kClearFlags);
        if (LL_I2C_IsActiveFlag_RXNE(bus_.i2c_))
            (void)LL_I2C_ReceiveData8(bus_.i2c_);
        flush_tx(bus_.i2c_);

        bus_.tx_ = txbuf_;
        bus_.rx_ = rxbuf_;
        bus_.address_ = dev_addr_ << 1;
        bus_.method_ = method_;
        bus_.reading_ = txbuf_.empty() && !rxbuf_.empty();
        bus_.result_ = Err::kOk;
        bus_.active_ = true;
        started_ = true;

        bus_.start_chunk(
            bus_.reading_ ? LL_I2C_GENERATE_START_READ : LL_I2C_GENERATE_START_WRITE);
    }

    const ecr::Instant deadline = ecr::Clock::now() + xfer_timeout_;
    waiter_.emplace(bus_.completion_, deadline);
    return waiter_->await_suspend(handle);
}

Err Bus::TransferAwaiter::await_resume() noexcept
{
    if (!started_)
        return early_error_;

    if (waiter_.has_value())
    {
        (void)waiter_->await_resume();
        waiter_.reset();
    }

    const ecr::port::CriticalSection cs;
    return finish_locked();
}

Err Bus::TransferAwaiter::finish_locked() noexcept
{
    finished_ = true;
    if (bus_.active_)
    {
        // Disable DMA before returning borrowed buffers, even if no IRQ arrived.
        bus_.quiesce(true);
        bus_.active_ = false;
        if (bus_.result_ == Err::kOk)
            bus_.result_ = Err::kTimeout;
    }
    bus_.tx_ = {};
    bus_.rx_ = {};
    return bus_.result_;
}

ErrStatus Bus::init(const Config& config)
{
    // Conflict DMA instance and channel.
    if (config.tx_dma.instance &&
        config.tx_dma.instance == config.rx_dma.instance &&
        config.tx_dma.channel == config.rx_dma.channel)
        return ErrStatus::kInvalidArg;

    if (i2c_ || !LL_I2C_IsEnabled(config.i2c) || LL_I2C_IsActiveFlag_BUSY(config.i2c) ||
        (LL_I2C_ReadReg(config.i2c, CR1) & (kTransferInterrupts | I2C_CR1_ADDRIE |
                                          I2C_CR1_TXDMAEN | I2C_CR1_RXDMAEN)))
        return ErrStatus::kFail;

    for (const auto dma : {config.tx_dma, config.rx_dma})
    {
        if (dma.instance && LL_DMA_IsEnabledChannel(dma.instance, dma.channel))
            return ErrStatus::kFail;
    }

    completion_.reset();

    tx_dma_ = config.tx_dma;
    rx_dma_ = config.rx_dma;
    i2c_ = config.i2c;
    return ErrStatus::kOk;
}

std::optional<Bus::Scoped> Bus::try_acquire()
{
    if (!i2c_)
        return std::nullopt;
    if (auto guard = bus_lock_.try_lock())
        return Scoped{*this, std::move(*guard)};
    return std::nullopt;
}

ecr::Task<Bus::Scoped> Bus::acquire()
{
    GCHECK(i2c_ && "i2c bus not initialized");
    auto guard = co_await bus_lock_.lock();
    co_return Scoped{*this, std::move(guard)};
}

ecr::Task<std::optional<Bus::Scoped>> Bus::acquire(ecr::Duration timeout)
{
    if (!i2c_)
        co_return std::nullopt;
    if (auto guard = co_await bus_lock_.try_lock_for(timeout))
        co_return Scoped{*this, std::move(*guard)};
    co_return std::nullopt;
}

Bus::TransferAwaiter Bus::probe(uint16_t dev_addr, ecr::Duration timeout)
{
    return TransferAwaiter{*this, dev_addr, {}, {}, XferMethod::kIRQ, timeout};
}

Bus::TransferAwaiter Bus::transmit(
    uint16_t dev_addr, std::span<const uint8_t> txbuf,
    XferMethod method, ecr::Duration xfer_timeout)
{
    return TransferAwaiter{*this, dev_addr, txbuf, {}, method, xfer_timeout};
}

Bus::TransferAwaiter Bus::receive(
    uint16_t dev_addr, std::span<uint8_t> rxbuf,
    XferMethod method, ecr::Duration xfer_timeout)
{
    const Err early = rxbuf.empty() ? Err::kInvalidArg : Err::kOk;
    return TransferAwaiter{*this, dev_addr, {}, rxbuf, method, xfer_timeout, early};
}

Bus::TransferAwaiter Bus::transmit_receive(
    uint16_t dev_addr, std::span<const uint8_t> txbuf,
    std::span<uint8_t> rxbuf, XferMethod method,
    ecr::Duration xfer_timeout)
{
    const Err early = (txbuf.empty() || rxbuf.empty()) ? Err::kInvalidArg : Err::kOk;
    return TransferAwaiter{*this, dev_addr, txbuf, rxbuf, method, xfer_timeout, early};
}

void Bus::start_chunk(uint32_t request)
{
    const auto size = reading_ ? rx_.size() : tx_.size();
    chunk_remaining_ = static_cast<uint16_t>(std::min(size, kMaxChunkSize));

    uint32_t end_mode;
    if (size > kMaxChunkSize)
        end_mode = LL_I2C_MODE_RELOAD;
    else if (!reading_ && !rx_.empty())
        end_mode = LL_I2C_MODE_SOFTEND;
    else
        end_mode = LL_I2C_MODE_AUTOEND;

    LL_I2C_DisableIT_TX(i2c_);
    LL_I2C_DisableIT_RX(i2c_);
    LL_I2C_EnableIT_NACK(i2c_);
    LL_I2C_EnableIT_ERR(i2c_);

    if (method_ == XferMethod::kDMA && chunk_remaining_ != 0)
    {
        const auto dma = reading_ ? rx_dma_ : tx_dma_;

        LL_I2C_DisableIT_TC(i2c_);
        LL_I2C_DisableIT_STOP(i2c_);
        LL_DMA_DisableChannel(dma.instance, dma.channel);
        LL_DMA_DisableIT_HT(dma.instance, dma.channel);

        llhelper::dma_clear_intr_flags(dma.instance, dma.channel);

        // We skip configuring the DMA by `LL_DMA_ConfigTransfer()` and
        // `LL_DMA_SetPeriphRequest()` since the board initialization code
        // (generated by cubemx) has done that.

        uint32_t periph_addr = LL_I2C_DMA_GetRegAddr(
            i2c_, reading_ ? LL_I2C_DMA_REG_DATA_RECEIVE : LL_I2C_DMA_REG_DATA_TRANSMIT);

        LL_DMA_SetPeriphAddress(dma.instance, dma.channel, periph_addr);
        LL_DMA_SetMemoryAddress(
            dma.instance, dma.channel,
            reinterpret_cast<uintptr_t>(reading_ ? rx_.data() : tx_.data()));

        LL_DMA_SetDataLength(dma.instance, dma.channel, chunk_remaining_);

        LL_DMA_EnableIT_TC(dma.instance, dma.channel);
        LL_DMA_EnableIT_TE(dma.instance, dma.channel);

        dma_active_ = true;
        __DMB();

        LL_DMA_EnableChannel(dma.instance, dma.channel);

        if (reading_)
            LL_I2C_EnableDMAReq_RX(i2c_);
        else
            LL_I2C_EnableDMAReq_TX(i2c_);
    }
    else
    {
        LL_I2C_EnableIT_TC(i2c_);
        LL_I2C_EnableIT_STOP(i2c_);
        if (chunk_remaining_ != 0)
        {
            if (reading_)
                LL_I2C_EnableIT_RX(i2c_);
            else
                LL_I2C_EnableIT_TX(i2c_);
        }
    }

    LL_I2C_HandleTransfer(i2c_, address_, LL_I2C_ADDRSLAVE_7BIT,
                          chunk_remaining_, end_mode, request);
}

void Bus::stop_dma()
{
    LL_I2C_DisableDMAReq_TX(i2c_);
    LL_I2C_DisableDMAReq_RX(i2c_);

    if (!dma_active_)
        return;

    const auto dma = reading_ ? rx_dma_ : tx_dma_;

    LL_DMA_DisableChannel(dma.instance, dma.channel);
    LL_DMA_DisableIT_TC(dma.instance, dma.channel);
    LL_DMA_DisableIT_TE(dma.instance, dma.channel);
    llhelper::dma_clear_intr_flags(dma.instance, dma.channel);
    __DSB();

    dma_active_ = false;
}

void Bus::quiesce(bool reset)
{
    LL_I2C_WriteReg(i2c_, CR1, LL_I2C_ReadReg(i2c_, CR1) & ~kTransferInterrupts);
    stop_dma();

    if (reset)
    {
        // A missing STOP (e.g. held SCL) must not leave an IRQ or DMA accessing
        // the caller's buffers. PE reset preserves timing/filter configuration.
        LL_I2C_Disable(i2c_);
        // Keep PE low for at least three APB cycles, independent of CPU clock.
        (void)LL_I2C_ReadReg(i2c_, CR1);
        (void)LL_I2C_ReadReg(i2c_, CR1);
        (void)LL_I2C_ReadReg(i2c_, CR1);
    }

    LL_I2C_WriteReg(i2c_, CR2, 0);
    LL_I2C_WriteReg(i2c_, ICR, kClearFlags);

    if (LL_I2C_IsActiveFlag_RXNE(i2c_))
        (void)LL_I2C_ReceiveData8(i2c_);

    flush_tx(i2c_);

    if (reset)
        LL_I2C_Enable(i2c_);
}

void Bus::finish_from_isr(Err error, bool reset)
{
    quiesce(reset);
    result_ = error;
    active_ = false;
    completion_.signal();
}

bool Bus::handle_error()
{
    if (!LL_I2C_IsEnabledIT_ERR(i2c_))
        return false;

    // Arbitration loss has precedence: never generate STOP on another master's
    // transaction, even if a bus error is reported in the same ISR snapshot.
    if (LL_I2C_IsActiveFlag_ARLO(i2c_))
        finish_from_isr(Err::kI2cArbitrationLost, false);
    else if (LL_I2C_IsActiveFlag_BERR(i2c_))
        finish_from_isr(Err::kI2cBus, true);
    else if (LL_I2C_IsActiveFlag_OVR(i2c_))
        finish_from_isr(Err::kOverrun, true);
    else if (LL_I2C_IsActiveSMBusFlag_TIMEOUT(i2c_))
        finish_from_isr(Err::kTimeout, true);
    else
        return false;
    return true;
}

void Bus::handle_event()
{
    if (handle_error())
        return;

    if (LL_I2C_IsEnabledIT_NACK(i2c_) && LL_I2C_IsActiveFlag_NACK(i2c_))
    {
        LL_I2C_ClearFlag_NACK(i2c_);
        result_ = Err::kI2cNack;
        stop_dma();
        LL_I2C_DisableIT_TX(i2c_);
        LL_I2C_DisableIT_RX(i2c_);
        LL_I2C_DisableIT_TC(i2c_);
        // Hardware automatically generates STOP on master NACK, even in RELOAD
        // or SOFTEND. Keep waiting for it before releasing the bus lock.
        LL_I2C_EnableIT_STOP(i2c_);
    }

    // RXNE may coexist with STOPF: consume the final byte before completion.
    if (result_ == Err::kOk && chunk_remaining_ != 0)
    {
        if (reading_ && LL_I2C_IsEnabledIT_RX(i2c_) && LL_I2C_IsActiveFlag_RXNE(i2c_))
        {
            rx_.front() = LL_I2C_ReceiveData8(i2c_);
            rx_ = rx_.subspan(1);
            --chunk_remaining_;
        }
        else if (!reading_ && LL_I2C_IsEnabledIT_TX(i2c_) && LL_I2C_IsActiveFlag_TXIS(i2c_))
        {
            LL_I2C_TransmitData8(i2c_, tx_.front());
            tx_ = tx_.subspan(1);
            --chunk_remaining_;
        }
    }

    if (LL_I2C_IsEnabledIT_STOP(i2c_) && LL_I2C_IsActiveFlag_STOP(i2c_))
    {
        auto error = result_;
        if (error == Err::kOk && (!tx_.empty() || !rx_.empty()))
            error = Err::kI2cUnexpectedStop;
        finish_from_isr(error, false);
        return;
    }
    if (result_ != Err::kOk || !LL_I2C_IsEnabledIT_TC(i2c_))
        return;

    if (LL_I2C_IsActiveFlag_TCR(i2c_))
    {
        if (chunk_remaining_ != 0 || (reading_ ? rx_.empty() : tx_.empty()))
            finish_from_isr(Err::kI2cUnexpectedStop, true);
        else
            start_chunk(LL_I2C_GENERATE_NOSTARTSTOP);
    }
    else if (LL_I2C_IsActiveFlag_TC(i2c_))
    {
        if (chunk_remaining_ != 0 || reading_ || !tx_.empty() || rx_.empty())
            finish_from_isr(Err::kI2cUnexpectedStop, true);
        else
        {
            reading_ = true;
            start_chunk(LL_I2C_GENERATE_RESTART_7BIT_READ);
        }
    }
}

void Bus::on_i2c_event_irq()
{
    const ecr::port::CriticalSection cs;
    if (i2c_ && active_)
        handle_event();
}

void Bus::on_i2c_error_irq()
{
    const ecr::port::CriticalSection cs;
    if (i2c_ && active_)
        (void)handle_error();
}

void Bus::on_rx_dma_irq()
{
    handle_dma_irq(true);
}

void Bus::on_tx_dma_irq()
{
    handle_dma_irq(false);
}

void Bus::handle_dma_irq(bool reading)
{
    const ecr::port::CriticalSection cs;
    if (i2c_ && active_ && dma_active_ && reading_ == reading)
    {
        const auto dma = reading ? rx_dma_ : tx_dma_;
        const uint32_t flags = llhelper::dma_get_intr_flags(dma.instance, dma.channel);

        if ((flags & DMA_ISR_TEIF1) && LL_DMA_IsEnabledIT_TE(dma.instance, dma.channel))
        {
            if (!handle_error())
                finish_from_isr(Err::kDma, true);
        }
        else if ((flags & DMA_ISR_TCIF1) && LL_DMA_IsEnabledIT_TC(dma.instance, dma.channel))
        {
            stop_dma();
            if (reading_)
                rx_ = rx_.subspan(chunk_remaining_);
            else
                tx_ = tx_.subspan(chunk_remaining_);
            chunk_remaining_ = 0;
            // These flags are level-triggered: already pending STOP/TCR/TC
            // is serviced as soon as its interrupt is enabled.
            LL_I2C_EnableIT_TC(i2c_);
            LL_I2C_EnableIT_STOP(i2c_);
        }
    }
}

} // namespace i2c
