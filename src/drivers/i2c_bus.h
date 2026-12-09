// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_I2C_BUS_H
#define GARNET_I2C_BUS_H

#include <array>
#include <coroutine>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <utility>

#include "stm32g4xx_ll_dma.h"
#include "stm32g4xx_ll_i2c.h"

#include "base/coro/ecr.h"
#include "base/defs.h"
#include "base/err.h"
#include "base/panic.h"
#include "base/xfer_method.h"

namespace i2c
{

using Err = ErrStatus;

// Asynchronous (ecr coroutine), master-only, 7-bit I2C bus. No heap allocation or HAL calls.
// One owner per peripheral; do not mix HAL transfers with this driver.
//
// Device addresses are un-shifted 7-bit addresses.
// Fiber-side bus operations require a Scoped obtained from acquire()/try_acquire().
class Bus
{
public:
    // Shared DMA-accessible scratch buffer owned by the bus (protected by bus_lock_).
    // Used by i2c::Dev helpers so command/register buffers do not inflate coroutine frames.
    static constexpr size_t kScratchBytes = 64;

    Bus() = default;
    // All Scoped objects must be destroyed and IRQ forwarding detached first.
    ~Bus() = default;

    GARNET_NON_COPYABLE(Bus)
    GARNET_NON_MOVABLE(Bus)

    // Zero-frame awaiter for a single I2C transfer.
    // Allocated directly inside the caller's coroutine frame (no FiberArena allocation).
    class TransferAwaiter
    {
    public:
        GARNET_NON_COPYABLE(TransferAwaiter)
        GARNET_NON_MOVABLE(TransferAwaiter)

        TransferAwaiter(
            Bus& bus,
            uint16_t dev_addr,
            std::span<const uint8_t> txbuf,
            std::span<uint8_t> rxbuf,
            XferMethod method,
            ecr::Duration xfer_timeout,
            Err early_error = Err::kOk) noexcept;

        ~TransferAwaiter() noexcept;

        bool await_ready() const noexcept { return early_error_ != Err::kOk; }
        bool await_suspend(std::coroutine_handle<> handle) noexcept;
        Err await_resume() noexcept;

    private:
        Err finish_locked() noexcept;

        Bus& bus_;
        uint16_t dev_addr_;
        std::span<const uint8_t> txbuf_;
        std::span<uint8_t> rxbuf_;
        XferMethod method_;
        ecr::Duration xfer_timeout_;
        Err early_error_{Err::kOk};
        bool started_{false};
        bool finished_{false};
        std::optional<ecr::Signal<>::WaitAwaiter<true>> waiter_{};
    };

    // Owns the bus mutex until destruction; movable, but not copyable.
    // Bus must outlive Scoped. Moving transfers ownership; operations on the
    // moved-from Scoped trigger panic.
    class Scoped
    {
    public:
        GARNET_NON_COPYABLE(Scoped)

        ~Scoped() noexcept = default;

        Scoped(Scoped&& other) noexcept
            : bus_(std::exchange(other.bus_, nullptr))
            , guard_(std::move(other.guard_))
        {
        }

        Scoped& operator=(Scoped&& other) noexcept
        {
            if (this != &other)
            {
                guard_ = std::move(other.guard_);
                bus_ = std::exchange(other.bus_, nullptr);
            }
            return *this;
        }

        [[nodiscard]] TransferAwaiter probe(uint16_t dev_addr, ecr::Duration timeout)
        {
            GCHECK(bus_ && "invalid operation");
            return bus_->probe(dev_addr, timeout);
        }

        // Buffers are borrowed until the returned TransferAwaiter completes, including abort cleanup.
        // DMA buffers must be DMA-accessible (not the CCM core alias).
        // On failure RX may be partially updated. Empty TX probes the address;
        // empty RX is rejected. Each timeout covers only this transfer, not
        // acquisition or earlier operations. Zero or negative never starts a transfer.
        [[nodiscard]] TransferAwaiter transmit(
            uint16_t dev_addr, std::span<const uint8_t> txbuf,
            XferMethod method, ecr::Duration xfer_timeout)
        {
            GCHECK(bus_ && "invalid operation");
            return bus_->transmit(dev_addr, txbuf, method, xfer_timeout);
        }

        [[nodiscard]] TransferAwaiter receive(
            uint16_t dev_addr, std::span<uint8_t> rxbuf,
            XferMethod method, ecr::Duration xfer_timeout)
        {
            GCHECK(bus_ && "invalid operation");
            return bus_->receive(dev_addr, rxbuf, method, xfer_timeout);
        }

        // Nonempty buffers: write + repeated START + read + STOP, one timeout.
        [[nodiscard]] TransferAwaiter transmit_receive(
            uint16_t dev_addr,
            std::span<const uint8_t> txbuf,
            std::span<uint8_t> rxbuf,
            XferMethod method, ecr::Duration xfer_timeout)
        {
            GCHECK(bus_ && "invalid operation");
            return bus_->transmit_receive(dev_addr, txbuf, rxbuf, method, xfer_timeout);
        }

        // Exclusive access to the bus's DMA-safe scratch buffer while Scoped is held.
        [[nodiscard]] std::span<uint8_t> scratch_buf() noexcept
        {
            GCHECK(bus_ && "invalid operation");
            return bus_->scratch_;
        }

    private:
        friend class Bus;
        Scoped(Bus& bus, ecr::Mutex::LockGuard guard) noexcept
            : bus_(&bus)
            , guard_(std::move(guard))
        {
        }

        Bus *bus_{nullptr};
        ecr::Mutex::LockGuard guard_;
    };

    struct DmaChannel
    {
        DMA_TypeDef *instance{nullptr};
        uint32_t channel{LL_DMA_CHANNEL_1};
    };

    struct Config
    {
        I2C_TypeDef *i2c{nullptr};
        DmaChannel tx_dma{};
        DmaChannel rx_dma{};
    };

    // Bind once, before concurrent use. Board code configures GPIO, clocks,
    // TIMINGR, filters and enables I2C first.
    //
    // Use ordinary I2C mode with slave address matching disabled.
    // For DMA, also enable DMA/DMAMUX clocks and reserve distinct channels
    // with DMAMUX synchronization/event generation disabled.
    // Board code configures normal-mode byte transfers, memory increment,
    // fixed peripheral addresses and the matching DMAMUX requests.
    [[nodiscard]] ErrStatus init(const Config& config);

    // Non-blocking acquire attempt. Nullopt if uninitialized or bus is locked.
    [[nodiscard]] std::optional<Scoped> try_acquire();

    // Wait indefinitely for bus ownership (non-recursive).
    [[nodiscard]] ecr::Task<Scoped> acquire();

    // Wait up to `timeout` for bus ownership. Nullopt if uninitialized or timed out.
    [[nodiscard]] ecr::Task<std::optional<Scoped>> acquire(ecr::Duration timeout);

    // Forward the peripheral's EV/ER and both configured DMA channel IRQs here.
    // These IRQs must run at/below ecr's syscall IRQ priority threshold.
    void on_i2c_event_irq();
    void on_i2c_error_irq();
    void on_rx_dma_irq();
    void on_tx_dma_irq();

#define I2C_BUS_IRQ_HANDLER_IMPL(sym, instance, type) \
    extern "C" void sym() { (instance).on_##type##_irq(); }

private:
    // Called only while Scoped owns bus_lock_. IRQ handlers do not take it.
    [[nodiscard]] TransferAwaiter probe(uint16_t dev_addr, ecr::Duration timeout);
    [[nodiscard]] TransferAwaiter transmit(
        uint16_t dev_addr, std::span<const uint8_t> txbuf,
        XferMethod method, ecr::Duration xfer_timeout);
    [[nodiscard]] TransferAwaiter receive(
        uint16_t dev_addr, std::span<uint8_t> rxbuf,
        XferMethod method, ecr::Duration xfer_timeout);
    [[nodiscard]] TransferAwaiter transmit_receive(
        uint16_t dev_addr,
        std::span<const uint8_t> txbuf,
        std::span<uint8_t> rxbuf,
        XferMethod method, ecr::Duration xfer_timeout);

    void start_chunk(uint32_t request);
    void stop_dma();
    void quiesce(bool reset);
    void finish_from_isr(Err error, bool reset);
    void handle_event();
    bool handle_error();
    void handle_dma_irq(bool reading);

    I2C_TypeDef *i2c_{nullptr};
    ecr::Mutex bus_lock_{};
    ecr::Signal<> completion_{};
    DmaChannel tx_dma_{};
    DmaChannel rx_dma_{};

    std::span<const uint8_t> tx_{};
    std::span<uint8_t> rx_{};
    uint16_t address_{0};
    uint16_t chunk_remaining_{0};
    XferMethod method_{XferMethod::kIRQ};
    Err result_{Err::kOk};
    bool reading_{false};
    bool active_{false};
    bool dma_active_{false};

    alignas(4) std::array<uint8_t, kScratchBytes> scratch_{};
};

} // namespace i2c

#endif // GARNET_I2C_BUS_H
