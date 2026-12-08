// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_UART_H
#define GARNET_UART_H

#include <array>
#include <optional>
#include <span>
#include <utility>

#include "stm32g4xx_ll_dma.h"
#include "stm32g4xx_ll_usart.h"

#include "base/coro/ecr.h"
#include "base/defs.h"
#include "base/err.h"
#include "base/panic.h"
#include "base/xfer_method.h"

namespace uart
{

class Port;

struct DmaChannel
{
    DMA_TypeDef *instance{nullptr};
    uint32_t channel{LL_DMA_CHANNEL_1};
};

class Transmitter
{
public:
    GARNET_NON_COPYABLE(Transmitter)
    GARNET_NON_MOVABLE(Transmitter)

    Transmitter() = default;
    ~Transmitter() = default;

    class Scoped
    {
    public:
        GARNET_NON_COPYABLE(Scoped)

        ~Scoped() = default;

        Scoped(Scoped &&other) noexcept
            : tx_(std::exchange(other.tx_, nullptr))
            , guard_(std::move(other.guard_))
        {
        }

        Scoped &operator=(Scoped &&other) noexcept
        {
            if (&other != this)
            {
                guard_ = std::move(other.guard_);
                tx_ = std::exchange(other.tx_, nullptr);
            }
            return *this;
        }

        // Borrows memory `data` during transmitting (accessed by DMA if DMA method
        // is used), and the ownership of `data` is given back to caller when the
        // returned Task completes.
        // It only guarantees that all the `data` has been TRANSFERRED to the USART
        // peripheral, and does NOT guarantee all the data have been shifted out
        // (TRANSMITTED) on the UART TX wire.
        [[nodiscard]] ecr::Task<ErrStatus> transmit(
            std::span<const uint8_t> data, XferMethod method, ecr::Duration timeout)
        {
            GCHECK(tx_ && "invalid operation");
            return tx_->transmit(data, method, timeout);
        }

        // Wait until all transmitted bytes have shifted out on the TX pin (USART TC).
        // Call after transmit() within the same Scoped lock acquisition.
        [[nodiscard]] ecr::Task<ErrStatus> wait_flush(ecr::Duration timeout)
        {
            GCHECK(tx_ && "invalid operation");
            return tx_->wait_flush(timeout);
        }

    private:
        friend class Transmitter;
        Scoped(Transmitter *tx, ecr::Mutex::LockGuard guard) noexcept
            : tx_(tx)
            , guard_(std::move(guard))
        {
        }

        Transmitter *tx_{nullptr};
        ecr::Mutex::LockGuard guard_;
    };

    [[nodiscard]] std::optional<Scoped> try_acquire();
    [[nodiscard]] ecr::Task<Scoped> acquire();
    [[nodiscard]] ecr::Task<std::optional<Scoped>> acquire(ecr::Duration timeout);

private:
    friend class Port;

    ErrStatus init(USART_TypeDef *uart, DmaChannel dma);
    void on_usart_irq(uint32_t isr, uint32_t cr1);
    void on_tx_dma_irq();

    ecr::Task<ErrStatus> transmit(
        std::span<const uint8_t> data, XferMethod method, ecr::Duration timeout);
    ecr::Task<ErrStatus> transmit_dma(std::span<const uint8_t> data, ecr::Duration timeout);
    ecr::Task<ErrStatus> transmit_poll(std::span<const uint8_t> data, ecr::Duration timeout);
    ecr::Task<ErrStatus> wait_flush(ecr::Duration timeout);

    USART_TypeDef *uart_{nullptr};
    DmaChannel dma_{};
    ecr::Mutex mutex_{};
    ecr::Signal<ErrStatus> notifier_{};
};

class Receiver
{
public:
    GARNET_NON_COPYABLE(Receiver)
    GARNET_NON_MOVABLE(Receiver)

    Receiver() = default;
    ~Receiver() = default;

    enum class Status : uint8_t
    {
        kOk,
        kTimeout,
        kInvalidArg,
        kOverflow,
        kOverrun,
        kFraming,
        kNoise,
        kParity,
        kDma,
    };

    struct ReadResult
    {
        size_t size;
        Status status;
    };

    class Scoped
    {
    public:
        GARNET_NON_COPYABLE(Scoped)

        ~Scoped() = default;

        Scoped(Scoped &&other) noexcept
            : rx_(std::exchange(other.rx_, nullptr))
            , guard_(std::move(other.guard_))
        {
        }

        Scoped &operator=(Scoped &&other) noexcept
        {
            if (this != &other)
            {
                guard_ = std::move(other.guard_);
                rx_ = std::exchange(other.rx_, nullptr);
            }
            return *this;
        }

        // Wait indefinitely for available bytes, up to data.size(). On error, data
        // received before the error is discarded; later bytes remain available.
        // A line boundary is determined by the caller, not by USART IDLE.
        [[nodiscard]] ecr::Task<ReadResult> read_some(std::span<uint8_t> data)
        {
            GCHECK(rx_ && "invalid operation");
            return rx_->read_some(data, std::nullopt);
        }

        // Timed read_some(); timeout <= 0ms checks currently buffered data without suspending.
        [[nodiscard]] ecr::Task<ReadResult> read_some(
            std::span<uint8_t> data, ecr::Duration timeout)
        {
            GCHECK(rx_ && "invalid operation");
            return rx_->read_some(data, timeout);
        }

    private:
        friend class Receiver;
        Scoped(Receiver *rx, ecr::Mutex::LockGuard guard) noexcept
            : rx_(rx)
            , guard_(std::move(guard))
        {
        }

        Receiver *rx_{nullptr};
        ecr::Mutex::LockGuard guard_;
    };

    [[nodiscard]] std::optional<Scoped> try_acquire();
    [[nodiscard]] ecr::Task<Scoped> acquire();
    [[nodiscard]] ecr::Task<std::optional<Scoped>> acquire(ecr::Duration timeout);

private:
    friend class Port;
    static constexpr size_t kDmaSize = 256;
    static constexpr size_t kRingSize = 1024;
    static_assert(kRingSize >= kDmaSize);

    ErrStatus init(USART_TypeDef *uart, DmaChannel dma);

    ecr::Task<ReadResult> read_some(
        std::span<uint8_t> data, std::optional<ecr::Duration> timeout);

    void on_usart_irq(uint32_t isr, uint32_t cr1, uint32_t cr3);
    void on_rx_dma_irq();

    void sync_dmabuf_to_ringbuf(uint32_t flags);
    void set_error(Status error);
    void restart_dma();

    USART_TypeDef *uart_{nullptr};
    DmaChannel dma_{};
    ecr::Mutex mutex_{};
    ecr::Signal<> notifier_{};
    std::array<uint8_t, kDmaSize> dma_buffer_{};
    std::array<uint8_t, kRingSize> ring_{};
    size_t dma_read_pos_{0};
    size_t ring_head_{0};
    size_t ring_tail_{0};
    size_t ring_count_{0};
    Status error_{Status::kOk};
};

// One owner per USART. TX and RX may operate concurrently.
class Port
{
public:
    GARNET_NON_COPYABLE(Port)
    GARNET_NON_MOVABLE(Port)

    Port() = default;
    ~Port() = default;

    struct Config
    {
        USART_TypeDef *uart{nullptr};
        DmaChannel tx_dma{};
        DmaChannel rx_dma{};
    };

    // Board code enables the USART and configures RX DMA as circular,
    // byte-wide, memory-incrementing DMA with a dedicated IRQ channel.
    // Bind one Port to each USART before concurrent use.
    ErrStatus init(const Config &config);
    Transmitter &tx() { return tx_; }
    Receiver &rx() { return rx_; }

    void on_usart_irq();
    void on_tx_dma_irq();
    void on_rx_dma_irq();

private:
    USART_TypeDef *uart_{nullptr};
    Transmitter tx_{};
    Receiver rx_{};
};

#define UART_IRQ_HANDLER_IMPL(sym, instance, type) \
    extern "C" void sym() { (instance).on_##type##_irq(); }

} // namespace uart

#endif // GARNET_UART_H
