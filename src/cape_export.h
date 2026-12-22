// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include "math_types.h"

#include <cstdint>

namespace dcp::bridge {
struct CloakInstance;
}

namespace dcp::cape {
void Publish(std::uint32_t formId, const bridge::CloakInstance& inst, const dc::M34& refWorld, float wetness, float dt);

void Forget(const bridge::CloakInstance* inst);

}
