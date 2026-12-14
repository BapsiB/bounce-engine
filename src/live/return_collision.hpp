// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <bounce/live/rt_collision.hpp>

namespace bounce::live::rt {

// A rebound that comes down on the spot it left. Both searches require progress in x of
// 2^-kBisectBits of the coordinate scale, because the departure is itself a contact. A
// rebound that is vertical to rounding lands below that floor, so it was never found and
// the ball fell through a sloped line. Here the departure is divided out of the contact
// equation and the landing is what remains. Only landings below the floor are returned,
// so every contact a search finds is unchanged. Needs the departure recorded by the
// previous contact and a quadratic graph segment. Fixed storage.
core::engine::BallCollisionStep return_collision(const core::curve::CompiledPiecewiseBezier& curve,
                                                 const core::engine::BallisticInit& init,
                                                 double start, double bound, int depart_segment,
                                                 double depart_u) noexcept;

} // namespace bounce::live::rt
