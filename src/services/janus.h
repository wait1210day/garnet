// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_JANUS_H
#define GARNET_JANUS_H

#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/atomic_snapshot.h"
#include "base/coro/ecr.h"
#include "base/err.h"
#include "base/priorities.h"
#include "control/ctrloop.h"
#include "drivers/i2c_bus.h"
#include "services/hermes_messages.h"

class Janus
{
public:
    constexpr static size_t kFiberArenaBytes = 2048;
    constexpr static float kDefaultVout = 5.0f;
    constexpr static float kDefaultIout = 2.0f;

    struct Config
    {
        ecr::Executor *executor;
        ctrl::Ctrloop::Config ctrl_config;
        ctrl::Ctrloop *ctrl;
        i2c::Bus *bus;
        uint8_t priority;
        GPIO_TypeDef *gdrv_pwren_port;
        uint32_t gdrv_pwren_pin;
    };

    // Synchronous setup: puts gate-driver power into safe OFF state and spawns
    // Janus's fiber, which performs async I2C hardware init and then enters
    // the power-sequencing loop.
    ErrStatus init(const Config& config);

private:
    ecr::Task<ErrStatus> init_hardware();
    static ecr::Task<void> fiber_routine(Janus *self);

    Config cfg_{};
    ctrl::Ctrloop *ctrl_{nullptr};

    AtomicSnapshot<ctrl::TargetSet> ctrl_pipe_{
        {
            .outstate = ctrl::OutputState::kOff,
            .vout = kDefaultVout,
            .iout = kDefaultIout
        }
    };
    using PipeWriter = AtomicSnapshot<ctrl::TargetSet>::Writer<Priority::kJanus>;
    using PipeReader = AtomicSnapshot<ctrl::TargetSet>::Reader<Priority::kCtrloopIrq>;
    PipeWriter ctrl_pipe_writer_;

    ecr::StaticFiberArena<kFiberArenaBytes> fiber_arena_{};
    std::optional<ecr::Fiber> fiber_{};
    hermes::OverwriteQueue<msg::Setpoint::Topic> q_setpoint_{};
};

#endif // GARNET_JANUS_H
