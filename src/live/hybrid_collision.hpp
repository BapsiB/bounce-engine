// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <bounce/live/rt_collision.hpp>

namespace bounce::live::rt {

// Default live search. Vertical launches are handled by LivePlayback.
core::engine::BallCollisionStep hybrid_collision(const core::curve::CompiledPiecewiseBezier& curve,
                                                 const core::engine::BallisticInit& init,
                                                 double start, double bound, int depart_segment,
                                                 double depart_u) noexcept;

} // namespace bounce::live::rt
