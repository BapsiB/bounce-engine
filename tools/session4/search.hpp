// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <bounce/engine.hpp>
#include <string_view>

namespace session4 {
// Select once outside the timed region. The caller owns the playback instance.
bounce::live::CollisionSearchFn select(std::string_view name);
} // namespace session4
