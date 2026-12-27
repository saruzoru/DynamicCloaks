// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once
#include <string>

namespace dcp::loadguard {
void Install(bool wanted);
std::string StatusText();

}
