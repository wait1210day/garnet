// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_HERMES_MESSAGES_H
#define GARNET_HERMES_MESSAGES_H

#include "control/ctrloop_pub.h"
#include "services/hermes.h"

namespace msg
{

enum TopicId
{
    kSetpointRequest,
    kSetpointReply,
    kPowerMeasures,
    kMeasures
};

struct SetpointRequest
{
    using Topic = hermes::Topic<TopicId::kSetpointRequest, SetpointRequest>;

    uint32_t req_id;

    enum class ClampPolicy
    {
        kReject,
        kSaturate
    };

    ctrl::OutputState outstate;
    ClampPolicy clamp_policy;

    float vout;
    float iout;

    float out_ovp;
    float in_ovp;
};

struct SetpointReply
{
    using Topic = hermes::Topic<TopicId::kSetpointReply, SetpointReply>;

    enum class Status
    {
        kAccepted,
        kClamped,
        kRejectedOutOfSoa,
        kRejectedInvalidOvp
    };

    SetpointRequest req_feedback;
    Status status;
};

struct PowerMeasures
{
    using Topic = hermes::Topic<TopicId::kPowerMeasures, PowerMeasures>;

    float vin;
    float iin;
    float vout;
    float iout;

    float vin_filtered;
    float iin_filtered;
    float vout_filtered;
    float iout_filtered;

    float eff;

    ctrl::ControlState ctrl_state;
    ctrl::OpRegion op_region;
};

struct Measures
{
    using Topic = hermes::Topic<TopicId::kMeasures, Measures>;

    float vout_set;
    float iout_set;
    float vin;
    float iin;
    float vout;
    float iout;
    float eff;
    float temp1;
    float temp2;
    float coretemp;
    float vdd_5v;
    ctrl::OpRegion op_region;
};

} // namespace msg

#endif //GARNET_HERMES_MESSAGES_H
