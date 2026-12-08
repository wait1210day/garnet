// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#include "services/fumi/shared.h"

namespace fumi
{

void SharedResources::init(const Config& config)
{
    crc_.init(config.ll_crc);
    uart_tx_ = config.uart_tx;
}

uint16_t SharedResources::compute_crc16(std::span<const uint8_t> data) const
{
    crc_.reset();
    for (uint8_t byte : data)
        crc_.update(byte);

    return crc_.value();
}

} // namespace fumi
