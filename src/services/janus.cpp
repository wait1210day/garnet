// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include <chrono>
#include <optional>

#include "stm32g4xx_ll_gpio.h"

#include "base/panic.h"
#include "base/ewma_filter.h"

#include "drivers/i2c_device.h"
#include "drivers/i2cdev/mcp4728.h"
#include "drivers/i2cdev/pca9536.h"

#include "services/fumi/logger.h"
#include "services/hermes_messages.h"
#include "services/janus.h"

using namespace std::chrono_literals;

namespace
{
constexpr auto kTAG = FUMI_LITERAL_STR("janus");

using PcaCrPortHighBiasEn1 = pca9536::CR::P2;
using PcaCrPortHighBiasEn2 = pca9536::CR::P3;
using PcaOdrPortHighBiasEn1 = pca9536::ODR::P2;
using PcaOdrPortHighBiasEn2 = pca9536::ODR::P3;

constexpr ecr::Duration kGdrvPwrWait = 30ms;
constexpr ecr::Duration kHibernateTimeout = 10s;

// 40V is the physical design limit for both input and output due to the fully
// symmetric topology:
//  40V * (7.5 / 100) = 3.0V
// where 7.5/100 is the Vin/Vout differential sensing circuit gain.
// Thus, the threshold seen by the OVP comparator is 3.0V (target DAC output = 3.0V).
//
// Given the internal 2.048V reference with 2x gain (FSR = 4.096V, 1 mV/LSB),
// the raw DAC value is directly set to 3000.
constexpr uint16_t kHwOvpMaxThreshold = 3000;

constexpr mcp4728::ChConf kMcp4728ChannelConf[4]{
    {
        // channel A, input side OVP
        .channel = mcp4728::Channel::kA,
        .update_now = true,
        .vref = mcp4728::Vref::kInt,
        .pd = mcp4728::PowerDown::kNormal,
        .gain = mcp4728::Gain::kX2,
        .data = kHwOvpMaxThreshold
    },
    {
        // channel B, output side OVP
        .channel = mcp4728::Channel::kB,
        .update_now = true,
        .vref = mcp4728::Vref::kInt,
        .pd = mcp4728::PowerDown::kNormal,
        .gain = mcp4728::Gain::kX2,
        .data = kHwOvpMaxThreshold
    },
    {
        // channel C, inductor OCP
        // TODO(masshiroio): not implemented yet
        .channel = mcp4728::Channel::kC,
        .update_now = true,
        .vref = mcp4728::Vref::kInt,
        .pd = mcp4728::PowerDown::kNormal,
        .gain = mcp4728::Gain::kX2,
        .data = 0
    },
    {
        // channel D, not used
        .channel = mcp4728::Channel::kD,
        .update_now = true,
        .vref = mcp4728::Vref::kInt,
        .pd = mcp4728::PowerDown::kNormal,
        .gain = mcp4728::Gain::kX2,
        .data = 0
    }
};


ecr::Task<std::expected<mcp4728::DeviceStatus, i2c::Err>>
    mcp4728_wait_por(i2c::Dev& dev)
{
    using namespace mcp4728;

    const ecr::Instant start = ecr::Clock::now();
    while (ecr::Clock::now() - start < 100ms)
    {
        auto status = co_await dev.receive<DeviceStatus>();
        if (!status)
        {
            FUMI_LOGE(kTAG, "mcp4728: failed to retrieve device status: %s",
                fumi::strerr(status.error()));
            co_return status;
        }
        // POR=1 means normal state.
        // Each channel has a POR state flag, but all of them are
        // the same copy of the device's global POR state flag.
        if (status->channels[0].por_flag)
            co_return status;

        co_await ecr::delay(10ms);
    }

    co_return std::unexpected(i2c::Err::kTimeout);
}

ecr::Task<std::expected<mcp4728::DeviceStatus, i2c::Err>>
    mcp4728_wait_eeprom_ready(i2c::Dev& dev)
{
    using namespace mcp4728;

    const ecr::Instant start = ecr::Clock::now();
    while (ecr::Clock::now() - start < 100ms)
    {
        auto status = co_await dev.receive<DeviceStatus>();
        if (!status)
        {
            FUMI_LOGE(kTAG, "mcp4728: failed to retrieve device status: %s",
                fumi::strerr(status.error()));
            co_return status;
        }

        if (status->channels[0].is_ready)
            co_return status;

        co_await ecr::delay(10ms);
    }

    co_return std::unexpected(i2c::Err::kTimeout);
}

bool mcp4728_verify_eeprom_config(const mcp4728::DeviceStatus& status)
{
    for (int i = 0; i < 4; i++)
    {
        const auto& eeprom_ch = status.channels[i];
        if (eeprom_ch.eeprom_vref != kMcp4728ChannelConf[i].vref ||
            eeprom_ch.eeprom_gain != kMcp4728ChannelConf[i].gain ||
            eeprom_ch.eeprom_pd != kMcp4728ChannelConf[i].pd ||
            eeprom_ch.eeprom_val != kMcp4728ChannelConf[i].data)
        {
            return false;
        }
    }
    return true;
}

ecr::Task<ErrStatus> init_mcp4728_dac(i2c::Bus *bus)
{
    using namespace mcp4728;
    if (auto scoped = co_await bus->acquire(100ms))
    {
        FUMI_LOGI(kTAG, "mcp4728: probing device in i2c bus...");
        if (auto err = co_await scoped->probe(kDefaultAddr, 5ms); err != i2c::Err::kOk)
        {
            FUMI_LOGE(kTAG, "mcp4728: failed to probe device: %s", fumi::strerr(err));
            co_return ErrStatus::kFail;
        }
        FUMI_LOGI(kTAG, "mcp4728: device probed");

        i2c::Dev dev(*scoped, kDefaultAddr, XferMethod::kIRQ, 100ms);

        // query for device's current status
        auto status = co_await mcp4728_wait_por(dev);
        if (!status)
            co_return ErrStatus::kFail;

        FUMI_LOGI(kTAG, "mcp4728: normal operational, POR=%d EEPROM_RDY=%d",
            static_cast<int>(status->channels[0].por_flag),
            static_cast<int>(status->channels[0].is_ready));

        if (!status->channels[0].is_ready)
        {
            FUMI_LOGE(kTAG, "mcp4728: device reports eeprom not ready, "
                "which is abnormal in initialization");
            co_return ErrStatus::kFail;
        }

        if (mcp4728_verify_eeprom_config(*status))
        {
            FUMI_LOGI(kTAG, "mcp4728: verified device eeprom");
            co_return ErrStatus::kOk;
        }

        FUMI_LOGI(kTAG, "mcp4728: writing parameters into device's eeprom");

        // this command will save parameters in EEPROM
        auto seq_wr_result = co_await dev.execute<SequentialWrite>({
            .start_channel = Channel::kA,
            .update_now = true,
            .channels = {
                kMcp4728ChannelConf[0],
                kMcp4728ChannelConf[1],
                kMcp4728ChannelConf[2],
                kMcp4728ChannelConf[3]
            }
        });
        if (!seq_wr_result)
        {
            FUMI_LOGE(kTAG, "mcp4728: failed to write parameters: %s",
                fumi::strerr(seq_wr_result.error()));
        }

        status = co_await mcp4728_wait_eeprom_ready(dev);
        if (!status)
            co_return ErrStatus::kFail;

        // verify parameters
        if (!mcp4728_verify_eeprom_config(*status))
        {
            FUMI_LOGE(kTAG, "mcp4728: eeprom verification failed");
            co_return ErrStatus::kFail;
        }
        FUMI_LOGI(kTAG, "mcp4728: eeprom verified");

        co_return ErrStatus::kOk;
    }

    FUMI_LOGE(kTAG, "failed to acquire onboard i2c bus");
    co_return ErrStatus::kTimeout;
}

ecr::Task<ErrStatus> hwovp_init(i2c::Bus *bus)
{
    return init_mcp4728_dac(bus);
}

constexpr float kMaxVout = 36.0f;
constexpr float kMinVout = 3.3f;
constexpr float kMaxVin = 36.0f;
// This current limit applies to both side (input and output).
constexpr float kMaxCurrent = 20.0f;

// Approximate efficiency, to estimate input current
constexpr float kApproxEff = 0.90f;

ctrl::TargetSet eval_output_soa_protect(const msg::SetpointRequest& desired)
{
    // TODO(masshiroio): implement this
    return {
        .outstate = desired.outstate,
        .vout = desired.vout,
        .iout = desired.iout
    };
}

} // namespace

ErrStatus Janus::init(const Config& config)
{
    if (!config.executor || !config.ctrl || !config.bus || !config.gdrv_pwren_port)
        return ErrStatus::kInvalidArg;

    cfg_ = config;
    ctrl_ = config.ctrl;

    // Immediately force gate driver power domain OFF before starting the fiber.
    LL_GPIO_ResetOutputPin(cfg_.gdrv_pwren_port, cfg_.gdrv_pwren_pin);

    power_seq_fiber_.emplace(power_seq_fiber_arena_, "janus::power_seq_fiber", config.priority);
    power_seq_fiber_->spawn(*config.executor, &Janus::power_seq_fiber, this);

    measures_fiber_.emplace(measures_fiber_arena_, "janus::measures_fiber", config.priority);

    return ErrStatus::kOk;
}

ecr::Task<ErrStatus> Janus::init_hardware()
{
    ErrStatus err = co_await hwovp_init(cfg_.bus);
    if (err != ErrStatus::kOk)
        co_return err;

    // Configure PCA9536 and enable the high-side isolated power supply.
    if (auto bus = co_await cfg_.bus->acquire(100ms))
    {
        namespace d = pca9536;

        i2c::Dev dev(*bus, d::kDevAddr, XferMethod::kIRQ, 100ms);
        auto res = co_await dev.update(
            PcaOdrPortHighBiasEn1::assign(d::Level::kHigh),
            PcaOdrPortHighBiasEn2::assign(d::Level::kHigh));
        if (res.has_value())
        {
            res = co_await dev.update(
                PcaCrPortHighBiasEn1::assign(d::Dir::kOut),
                PcaCrPortHighBiasEn2::assign(d::Dir::kOut));
        }

        if (!res.has_value())
        {
            FUMI_LOGE(kTAG, "failed to config pca9536 on i2c: %s",
                      fumi::strerr(res.error()));
            co_return ErrStatus::kFail;
        }
    }
    else
    {
        FUMI_LOGE(kTAG, "failed to acquire the onboard i2c bus");
        co_return ErrStatus::kFail;
    }
    FUMI_LOGI(kTAG, "configured power stage: GDRV_PWR=off, HGBIAS1=on, HGBIAS2=on");

    // Initialize control loop.
    auto [reader, writer] = ctrl_pipe_
        .make_transfer_pair<Priority::kCtrloopIrq, Priority::kJanus>();
    ctrl_pipe_writer_ = std::move(writer);

    err = ctrl_->init(cfg_.ctrl_config, std::move(reader));
    if (err != ErrStatus::kOk)
    {
        FUMI_LOGE(kTAG, "failed to initialize control: %s", fumi::strerr(err));
        co_return err;
    }
    FUMI_LOGI(kTAG, "initialized control");

    co_return ErrStatus::kOk;
}

ecr::Task<void> Janus::power_seq_fiber(Janus *self)
{
    FUMI_LOGI(kTAG, "janus fiber started");

    GCHECK_OK(co_await self->init_hardware(), "failed to initialize janus hardware");

    self->measures_fiber_->spawn(*self->cfg_.executor, &Janus::measures_fiber, self);

    GCHECK_OK(hermes::get_default_bus().sub_overwrite(self->q_setpoint_),
              "failed to subscribe event on hermes bus");

    bool gdrv_enabled = false;
    ecr::Instant standby_start{};

    auto gdrv_enable = [self, &gdrv_enabled] {
        gdrv_enabled = true;
        LL_GPIO_SetOutputPin(self->cfg_.gdrv_pwren_port, self->cfg_.gdrv_pwren_pin);
    };

    auto gdrv_disable = [self, &gdrv_enabled] {
        gdrv_enabled = false;
        LL_GPIO_ResetOutputPin(self->cfg_.gdrv_pwren_port, self->cfg_.gdrv_pwren_pin);
    };

    while (true)
    {
        std::optional<hermes::Message<msg::SetpointRequest::Topic>> req_sp;
        if (gdrv_enabled)
        {
            const ecr::Duration elapsed = ecr::Clock::now() - standby_start;
            if (elapsed >= kHibernateTimeout)
            {
                gdrv_disable();
                FUMI_LOGI(kTAG, "hibernate: gdrv power disabled");
                continue;
            }
            req_sp = co_await self->q_setpoint_.wait_for(kHibernateTimeout - elapsed);
        }
        else
        {
            req_sp.emplace(co_await self->q_setpoint_.wait());
        }

        if (!req_sp.has_value())
        {
            // No messages arrived during `kHibernateTimeout`.
            gdrv_disable();
            FUMI_LOGI(kTAG, "hibernate: gdrv power disabled");
            continue;
        }
        if (req_sp->payload.outstate == ctrl::OutputState::kOff)
            continue;

        // An ON state is requested.
        const ctrl::TargetSet final_sp = eval_output_soa_protect(req_sp->payload);
        if (final_sp.outstate == ctrl::OutputState::kOff)
        {
            FUMI_LOGW(kTAG, "requested output (%.02fV,%.02fA) was rejected by SOA protection",
                final_sp.vout, final_sp.iout);
            continue;
        }

        if (!gdrv_enabled)
        {
            FUMI_LOGI(kTAG, "recovering from hibernation...");

            // Enable gate driver power domain, and wait for the
            // power rail and hardware to become stable.
            gdrv_enable();

            const ecr::Instant deadline = ecr::Clock::now() + kGdrvPwrWait;
            bool request_cancelled = false;
            while (ecr::Clock::now() < deadline)
            {
                auto cancel_msg = co_await self->q_setpoint_.wait_until(deadline);
                if (cancel_msg && cancel_msg->payload.outstate == ctrl::OutputState::kOff)
                {
                    // Sender is ONLY allowed to cancel the output enable request,
                    // by sending an output disable request, during the power-on sequence.
                    // Output parameters cannot be changed.
                    gdrv_disable();
                    request_cancelled = true;
                    break;
                }
            }

            if (request_cancelled)
            {
                FUMI_LOGI(kTAG, "output enable request was cancelled");
                continue;
            }
        }
        else
        {
            // Hot start
            FUMI_LOGI(kTAG, "hot start, not in hibernation");
        }

        // Ready: submit the setpoint to the control loop.
        FUMI_LOGI(kTAG, "output enabled, setpoint (%.02fV,%.02fA)", final_sp.vout, final_sp.iout);
        self->ctrl_pipe_writer_.store(final_sp);

        while (true)
        {
            auto active_req = co_await self->q_setpoint_.wait();
            if (active_req.payload.outstate != ctrl::OutputState::kOff)
            {
                // Update setpoint
                const ctrl::TargetSet update_sp = eval_output_soa_protect(active_req.payload);
                if (update_sp.outstate == ctrl::OutputState::kOff)
                    continue;

                FUMI_LOGD(kTAG, "update output setpoint (%.02fV,%.02fA)",
                    update_sp.vout, update_sp.iout);
                self->ctrl_pipe_writer_.store(update_sp);
            }
            else
            {
                // Disable output
                self->ctrl_pipe_writer_.store({
                    .outstate = ctrl::OutputState::kOff,
                    .vout = 0,
                    .iout = 0
                });
                FUMI_LOGI(kTAG, "output disabled");
                break;
            }
        }

        standby_start = ecr::Clock::now();
    }
}

ecr::Task<void> Janus::measures_fiber(Janus *self)
{
    FUMI_LOGI(kTAG, "janus measures fiber started");

    EwmaFilterF32 vin_flt(0.8);
    EwmaFilterF32 vout_flt(0.8);
    EwmaFilterF32 iin_flt(0.2);
    EwmaFilterF32 iout_flt(0.2);

    auto& reader = self->ctrl_->get_measures_reader();
    auto& m = self->measures_;
    while (true)
    {

        auto result = reader.load<Priority::kJanus>(5ms);
        GCHECK(result && "bug: failed to load measures from lock-free pipe");

        m.vin = result->v1;
        m.vout = result->v2;
        m.iin = result->i1;
        m.iout = result->i2;
        m.ctrl_state = result->ctrl_state;
        m.op_region = result->op_region;

        m.vin_filtered = vin_flt.update(m.vin);
        m.vout_filtered = vout_flt.update(m.vout);
        m.iin_filtered = iin_flt.update(m.iin);
        m.iout_filtered = iout_flt.update(m.iout);

        float in_power = m.vin_filtered * m.iin_filtered;
        float out_power = m.vout_filtered * m.iout_filtered;
        if (out_power >= 5.0f && in_power >= 5.0f)
            m.eff = out_power / in_power;
        else
            m.eff = 0;

        auto err = hermes::get_default_bus().pub<msg::PowerMeasures::Topic>(m);
        if (err != ErrStatus::kOk)
            FUMI_LOGE(kTAG, "failed to publish PowerMeasures topic");

        co_await ecr::delay(5ms);
    }
}
