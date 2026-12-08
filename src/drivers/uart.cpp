// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include "stm32g4xx_ll_dma.h"

#include <algorithm>

#include "base/panic.h"
#include "drivers/ll_helper.h"
#include "drivers/uart.h"

namespace uart
{

ErrStatus Transmitter::init(USART_TypeDef *uart, DmaChannel dma)
{
    GCHECK(uart && "invalid uart peripheral address");
    uart_ = uart;
    dma_ = dma;
    notifier_.reset();

    return ErrStatus::kOk;
}

std::optional<Transmitter::Scoped> Transmitter::try_acquire()
{
    if (!uart_)
        return std::nullopt;
    if (auto guard = mutex_.try_lock())
        return Scoped{this, std::move(*guard)};
    return std::nullopt;
}

ecr::Task<Transmitter::Scoped> Transmitter::acquire()
{
    GCHECK(uart_ && "uart transmitter not initialized");
    auto guard = co_await mutex_.lock();
    co_return Scoped{this, std::move(guard)};
}

ecr::Task<std::optional<Transmitter::Scoped>> Transmitter::acquire(ecr::Duration timeout)
{
    if (!uart_)
        co_return std::nullopt;
    if (auto guard = co_await mutex_.try_lock_for(timeout))
        co_return Scoped{this, std::move(*guard)};
    co_return std::nullopt;
}

ecr::Task<ErrStatus> Transmitter::transmit(
    std::span<const uint8_t> data, XferMethod method, ecr::Duration timeout)
{
    if (data.empty())
        co_return ErrStatus::kOk;
    // Non-blocking transfer is impossible on an asynchronous peripheral,
    // no matter if it is polling method or DMA method.
    if (timeout <= ecr::Duration::zero())
        co_return ErrStatus::kTimeout;

    if (method != XferMethod::kPolling && method != XferMethod::kDMA)
        co_return ErrStatus::kInvalidArg;
    if (method == XferMethod::kDMA)
    {
        if (data.size_bytes() > 0xffff)
            co_return ErrStatus::kUnsupported;
        if (!dma_.instance)
            co_return ErrStatus::kUnsupported;
    }

    if (method == XferMethod::kDMA)
        co_return co_await transmit_dma(data, timeout);
    if (method == XferMethod::kPolling)
        co_return co_await transmit_poll(data, timeout);

    panic::unreachable_code();
}

ecr::Task<ErrStatus> Transmitter::transmit_poll(
    std::span<const uint8_t> data, ecr::Duration timeout)
{
    const ecr::Instant deadline = ecr::Clock::now() + timeout;

    for (uint8_t byte : data)
    {
        while (!LL_USART_IsActiveFlag_TXE_TXFNF(uart_))
        {
            if (ecr::Clock::now() >= deadline)
                co_return ErrStatus::kTimeout;
            co_await ecr::yield();
        }

        LL_USART_TransmitData8(uart_, byte);
    }

    // The USART has accepted the final byte; wait_flush() waits for the TX pin.
    co_return ErrStatus::kOk;
}

ecr::Task<ErrStatus> Transmitter::transmit_dma(
    std::span<const uint8_t> data, ecr::Duration timeout)
{
    // Drain an ISR completion that raced with the preceding timeout.
    notifier_.reset();

    // Prepare DMA transfer.
    LL_DMA_DisableChannel(dma_.instance, dma_.channel);
    LL_DMA_DisableIT_HT(dma_.instance, dma_.channel);
    llhelper::dma_clear_intr_flags(dma_.instance, dma_.channel);

    const uint32_t periph_addr = LL_USART_DMA_GetRegAddr(uart_, LL_USART_DMA_REG_DATA_TRANSMIT);
    LL_DMA_SetPeriphAddress(dma_.instance, dma_.channel, periph_addr);
    LL_DMA_SetMemoryAddress(
        dma_.instance, dma_.channel,
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(data.data())));
    LL_DMA_SetDataLength(dma_.instance, dma_.channel, data.size_bytes());

    LL_DMA_EnableIT_TC(dma_.instance, dma_.channel);
    LL_DMA_EnableIT_TE(dma_.instance, dma_.channel);

    __DMB();

    // Go!
    LL_DMA_EnableChannel(dma_.instance, dma_.channel);
    LL_USART_EnableDMAReq_TX(uart_);

    const std::optional<ErrStatus> result = co_await notifier_.wait_for(timeout);

    LL_USART_DisableDMAReq_TX(uart_);
    LL_DMA_DisableChannel(dma_.instance, dma_.channel);
    LL_DMA_DisableIT_TC(dma_.instance, dma_.channel);
    LL_DMA_DisableIT_TE(dma_.instance, dma_.channel);
    llhelper::dma_clear_intr_flags(dma_.instance, dma_.channel);

    if (!result.has_value())
    {
        // Flush the FIFO to prevent spitting corrupted data in the
        // next transfer request.
        if (LL_USART_IsEnabledFIFO(uart_))
            LL_USART_RequestTxDataFlush(uart_);

        co_return ErrStatus::kTimeout;
    }

    if (*result != ErrStatus::kOk)
    {
        if (LL_USART_IsEnabledFIFO(uart_))
            LL_USART_RequestTxDataFlush(uart_);
        co_return *result;
    }

    co_return ErrStatus::kOk;
}

ecr::Task<ErrStatus> Transmitter::wait_flush(ecr::Duration timeout)
{
    {
        const ecr::port::CriticalSection cs;

        // DMA and USART completion share this signal under the transmitter lock.
        // A DMA IRQ may have completed just after transmit_dma() timed out.
        notifier_.reset();

        if (LL_USART_IsActiveFlag_TC(uart_))
            co_return ErrStatus::kOk;
        if (timeout <= ecr::Duration::zero())
            co_return ErrStatus::kTimeout;

        LL_USART_EnableIT_TC(uart_);
    }

    (void)co_await notifier_.wait_for(timeout);

    const ecr::port::CriticalSection cs;
    LL_USART_DisableIT_TC(uart_);
    // TC may have become set as the signal wait timed out.
    co_return LL_USART_IsActiveFlag_TC(uart_) ? ErrStatus::kOk : ErrStatus::kTimeout;
}

void Transmitter::on_usart_irq(uint32_t isr, uint32_t cr1)
{
    if (!(cr1 & USART_CR1_TCIE) || !(isr & USART_ISR_TC))
        return;

    LL_USART_DisableIT_TC(uart_);
    notifier_.signal(ErrStatus::kOk);
}

void Transmitter::on_tx_dma_irq()
{
    DMA_TypeDef *dma = dma_.instance;
    const uint32_t channel = dma_.channel;

    // This helper normalizes any provided channel flags to channel 1 bit positions,
    // so use `DMA_ISR_xxIF1` to test a specific flag.
    const uint32_t flags = llhelper::dma_get_intr_flags(dma, channel);
    llhelper::dma_clear_intr_flags(dma, channel);

    if ((flags & DMA_ISR_TEIF1) && LL_DMA_IsEnabledIT_TE(dma, channel))
    {
        notifier_.signal(ErrStatus::kFail);
    }
    else if ((flags & DMA_ISR_TCIF1) && LL_DMA_IsEnabledIT_TC(dma, channel))
    {
        notifier_.signal(ErrStatus::kOk);
    }
}

ErrStatus Receiver::init(USART_TypeDef *uart, DmaChannel dma)
{
    GCHECK(uart && "invalid peripheral address");

    uart_ = uart;
    dma_ = dma;
    notifier_.reset();
    dma_read_pos_ = 0;
    ring_head_ = 0;
    ring_tail_ = 0;
    ring_count_ = 0;
    error_ = Status::kOk;

    // Prepare DMA transfer.
    LL_DMA_DisableChannel(dma.instance, dma.channel);
    LL_DMA_DisableIT_HT(dma.instance, dma.channel);
    llhelper::dma_clear_intr_flags(dma.instance, dma.channel);

    LL_DMA_SetPeriphAddress(
        dma.instance, dma.channel,
        LL_USART_DMA_GetRegAddr(uart, LL_USART_DMA_REG_DATA_RECEIVE));
    LL_DMA_SetMemoryAddress(
        dma.instance, dma.channel,
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(dma_buffer_.data())));
    LL_DMA_SetDataLength(dma.instance, dma.channel, kDmaSize);

    LL_DMA_EnableIT_HT(dma.instance, dma.channel);
    LL_DMA_EnableIT_TC(dma.instance, dma.channel);
    LL_DMA_EnableIT_TE(dma.instance, dma.channel);

    // Prepare USART peripheral.
    LL_USART_RequestRxDataFlush(uart);
    LL_USART_ClearFlag_IDLE(uart);
    LL_USART_ClearFlag_ORE(uart);
    LL_USART_ClearFlag_FE(uart);
    LL_USART_ClearFlag_NE(uart);
    LL_USART_ClearFlag_PE(uart);

    __DMB();

    LL_DMA_EnableChannel(dma.instance, dma.channel);
    LL_USART_EnableDMAReq_RX(uart);
    LL_USART_EnableIT_IDLE(uart);
    LL_USART_EnableIT_ERROR(uart);
    LL_USART_EnableIT_PE(uart);

    return ErrStatus::kOk;
}

std::optional<Receiver::Scoped> Receiver::try_acquire()
{
    if (!uart_)
        return std::nullopt;
    if (auto guard = mutex_.try_lock())
        return Scoped{this, std::move(*guard)};
    return std::nullopt;
}

ecr::Task<Receiver::Scoped> Receiver::acquire()
{
    GCHECK(uart_ && "uart receiver not initialized");
    auto guard = co_await mutex_.lock();
    co_return Scoped{this, std::move(guard)};
}

ecr::Task<std::optional<Receiver::Scoped>> Receiver::acquire(ecr::Duration timeout)
{
    if (!uart_)
        co_return std::nullopt;
    if (auto guard = co_await mutex_.try_lock_for(timeout))
        co_return Scoped{this, std::move(*guard)};
    co_return std::nullopt;
}

ecr::Task<Receiver::ReadResult> Receiver::read_some(
    std::span<uint8_t> data, std::optional<ecr::Duration> timeout)
{
    if (data.empty())
        co_return ReadResult{0, Status::kInvalidArg};

    const ecr::Instant deadline = timeout.has_value()
        ? (ecr::Clock::now() + *timeout)
        : ecr::Instant::max();

    for (;;)
    {
        {
            const ecr::port::CriticalSection cs;
            if (error_ != Status::kOk)
            {
                const Status error = error_;
                error_ = Status::kOk;
                co_return ReadResult{0, error};
            }

            if (ring_count_ > 0)
            {
                const size_t count = std::min(data.size(), ring_count_);
                const size_t first = std::min(count, kRingSize - ring_tail_);
                std::copy_n(ring_.data() + ring_tail_, first, data.data());
                if (count > first)
                    std::copy_n(ring_.data(), count - first, data.data() + first);
                ring_tail_ = (ring_tail_ + count) % kRingSize;
                ring_count_ -= count;
                co_return ReadResult{count, Status::kOk};
            }

            // Drain a notification after consuming all previously available data.
            notifier_.reset();

            if (timeout.has_value() && ecr::Clock::now() >= deadline)
                co_return ReadResult{0, Status::kTimeout};
        }

        if (timeout.has_value())
            (void)co_await notifier_.wait_until(deadline);
        else
            co_await notifier_.wait();
    }
}

void Receiver::set_error(Status error)
{
    if (error_ == Status::kOk)
        error_ = error;
    ring_head_ = ring_tail_ = ring_count_ = 0;
    notifier_.signal();
}

void Receiver::sync_dmabuf_to_ringbuf(uint32_t flags)
{
    const size_t remaining = LL_DMA_GetDataLength(dma_.instance, dma_.channel);
    const size_t position = (kDmaSize - remaining) % kDmaSize;
    const size_t count = (position + kDmaSize - dma_read_pos_) % kDmaSize;

    // A pending milestone must lie between the last copied position and the
    // current DMA position. Otherwise DMA has made at least one extra lap.
    const uint32_t milestones = flags & (DMA_ISR_HTIF1 | DMA_ISR_TCIF1);
    const bool wrapped = position < dma_read_pos_;
    const bool crossed_half = wrapped
        ? (dma_read_pos_ < kDmaSize / 2 || position >= kDmaSize / 2)
        : (dma_read_pos_ < kDmaSize / 2 && position >= kDmaSize / 2);

    if ((milestones && count == 0) ||
        ((milestones & DMA_ISR_HTIF1) && !crossed_half) ||
        ((milestones & DMA_ISR_TCIF1) && !wrapped))
    {
        dma_read_pos_ = position;
        set_error(Status::kOverflow);
        return;
    }

    if (count > kRingSize - ring_count_)
    {
        dma_read_pos_ = position;
        set_error(Status::kOverflow);
        return;
    }

    __DMB();
    size_t copied = 0;
    size_t dma_pos = dma_read_pos_;
    while (copied < count)
    {
        const size_t chunk = std::min(
            count - copied,
            std::min(kDmaSize - dma_pos, kRingSize - ring_head_));
        std::copy_n(dma_buffer_.data() + dma_pos, chunk, ring_.data() + ring_head_);
        dma_pos = (dma_pos + chunk) % kDmaSize;
        ring_head_ = (ring_head_ + chunk) % kRingSize;
        copied += chunk;
    }
    ring_count_ += count;
    dma_read_pos_ = position;
    if (count != 0)
        notifier_.signal();
}

void Receiver::restart_dma()
{
    LL_USART_DisableDMAReq_RX(uart_);
    LL_DMA_DisableChannel(dma_.instance, dma_.channel);
    llhelper::dma_clear_intr_flags(dma_.instance, dma_.channel);

    LL_USART_RequestRxDataFlush(uart_);
    LL_DMA_SetDataLength(dma_.instance, dma_.channel, kDmaSize);

    dma_read_pos_ = 0;

    __DMB();
    LL_DMA_EnableChannel(dma_.instance, dma_.channel);
    LL_USART_EnableDMAReq_RX(uart_);
}

void Receiver::on_usart_irq(uint32_t isr, uint32_t cr1, uint32_t cr3)
{
    const uint32_t errors = isr & (USART_ISR_ORE | USART_ISR_FE |
                                   USART_ISR_NE | USART_ISR_PE);
    if (errors && ((cr3 & USART_CR3_EIE) || (cr1 & USART_CR1_PEIE)))
    {
        Status error = Status::kParity;
        if (errors & USART_ISR_ORE)
            error = Status::kOverrun;
        else if (errors & USART_ISR_FE)
            error = Status::kFraming;
        else if (errors & USART_ISR_NE)
            error = Status::kNoise;

        if (errors & USART_ISR_ORE)
            LL_USART_ClearFlag_ORE(uart_);
        if (errors & USART_ISR_FE)
            LL_USART_ClearFlag_FE(uart_);
        if (errors & USART_ISR_NE)
            LL_USART_ClearFlag_NE(uart_);
        if (errors & USART_ISR_PE)
            LL_USART_ClearFlag_PE(uart_);
        if (isr & USART_ISR_IDLE)
            LL_USART_ClearFlag_IDLE(uart_);

        set_error(error);
        restart_dma();
        return;
    }

    if ((isr & USART_ISR_IDLE) && (cr1 & USART_CR1_IDLEIE))
    {
        LL_USART_ClearFlag_IDLE(uart_);
        // IDLE and DMA milestones can be pending together. Consume both once.
        const uint32_t flags = llhelper::dma_get_intr_flags(dma_.instance, dma_.channel);
        llhelper::dma_clear_intr_flags(dma_.instance, dma_.channel);
        if (flags & DMA_ISR_TEIF1)
        {
            set_error(Status::kDma);
            restart_dma();
        }
        else
        {
            sync_dmabuf_to_ringbuf(flags);
        }
    }
}

void Receiver::on_rx_dma_irq()
{
    const uint32_t flags = llhelper::dma_get_intr_flags(dma_.instance, dma_.channel);
    llhelper::dma_clear_intr_flags(dma_.instance, dma_.channel);
    if (flags & DMA_ISR_TEIF1)
    {
        set_error(Status::kDma);
        restart_dma();
    }
    else if (flags & (DMA_ISR_HTIF1 | DMA_ISR_TCIF1))
    {
        sync_dmabuf_to_ringbuf(flags);
    }
}

ErrStatus Port::init(const Config &config)
{
    if (!config.uart || !config.rx_dma.instance)
        return ErrStatus::kInvalidArg;
    if (config.tx_dma.instance == config.rx_dma.instance &&
        config.tx_dma.channel == config.rx_dma.channel)
        return ErrStatus::kInvalidArg;

    const ErrStatus result = tx_.init(config.uart, config.tx_dma);
    if (result != ErrStatus::kOk)
        return result;

    uart_ = config.uart;
    return rx_.init(config.uart, config.rx_dma);
}

void Port::on_usart_irq()
{
    if (!uart_)
        return;

    const uint32_t isr = uart_->ISR;
    const uint32_t cr1 = uart_->CR1;
    const uint32_t cr3 = uart_->CR3;
    rx_.on_usart_irq(isr, cr1, cr3);
    tx_.on_usart_irq(isr, cr1);
}

void Port::on_tx_dma_irq()
{
    if (!uart_)
        return;

    tx_.on_tx_dma_irq();
}

void Port::on_rx_dma_irq()
{
    if (!uart_)
        return;

    rx_.on_rx_dma_irq();
}

} // namespace uart
