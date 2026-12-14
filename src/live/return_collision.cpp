// SPDX-License-Identifier: GPL-3.0-only
#include "return_collision.hpp"
#include "bezier_search.hpp"

namespace bounce::live::rt {
using namespace detail;

BallCollisionStep return_collision(const CompiledPiecewiseBezier& curve, const BallisticInit& p,
                                   double start, double bound, int depart,
                                   double depart_u) noexcept {
  BallCollisionStep out{};
  if (p.vx == 0 || !(p.g > 0) || depart < 0 || depart >= static_cast<int>(curve.segments.size()) ||
      !(depart_u >= 0 && depart_u <= 1))
    return out;
  const auto& s = curve.segments[static_cast<std::size_t>(depart)];
  const auto& v = s.control;
  if (s.kind != curve::BezierKind::Quadratic ||
      !(v[0].x <= v[1].x && v[1].x <= v[2].x && v[0].x < v[2].x))
    return out;
  // The searches' floor, written as they write it: they answer above it, this below.
  const auto [low, high] = std::minmax(start, bound);
  const double floor = std::ldexp(std::max({1., std::abs(low), std::abs(high), std::abs(p.x0)}),
                                  -engine::kBisectBits);
  const double min_t = floor / std::abs(p.vx);
  {
    // Nearly every flight travels far more than the floor: say so in a few operations.
    // To first order the rebound lands where it meets the tangent again.
    const double xa = v[0].x - 2 * v[1].x + v[2].x, ya = v[0].y - 2 * v[1].y + v[2].y;
    const double xp = 2 * (xa * depart_u + (v[1].x - v[0].x));
    const double yp = 2 * (ya * depart_u + (v[1].y - v[0].y));
    const double travel =
        p.vx * (p.vy * xp - p.vx * yp) * xp / (.5 * p.g * xp * xp + p.vx * (p.vx * ya - p.vy * xa));
    if (!(std::abs(travel) <= 4 * floor)) return out;
  }

  // Where the ball stands on the segment: X(u0) = x0. As in the search, a recorded
  // rebound is taken to be on its surface there.
  const Gap gap(s, p);
  D u0;
  if (value(gap.x.a) == 0) {
    u0 = -gap.x.c / gap.x.b;
  } else {
    auto roots = quadratic(gap.x.a, gap.x.b, gap.x.c);
    if (roots.count == 0) return out;
    u0 = roots.r[0];
    if (roots.count == 2 && std::abs(value(roots.r[1]) - depart_u) < std::abs(value(u0) - depart_u))
      u0 = roots.r[1];
  }
  // A ball moved on from a graze no longer stands where it departed.
  if (!(std::abs(value(u0) - depart_u) <= 1e-9)) return out;

  // With w = u - u0, X - x0 = w X1(w) and Y - y0 = w Y1(w), where X1 = X'(u0) + x.a w.
  // The gap vx^2 (Y - y0) + (X - x0)(h (X - x0) - vx vy) is then w times the cubic
  // vx^2 Y1 - vx vy X1 + h w X1^2. Its root w = 0 was the departure. Near it the cubic is
  // almost linear, so the landing is the root next to -c0 / c1.
  const D xp = D{2} * gap.x.a * u0 + gap.x.b, yp = D{2} * gap.y.a * u0 + gap.y.b;
  const D c0 = gap.vx * (gap.vx * yp - gap.vy * xp);
  const D c1 = gap.vx * (gap.vx * gap.y.a - gap.vy * gap.x.a) + gap.h * xp * xp;
  const D c2 = D{2} * gap.h * xp * gap.x.a, c3 = gap.h * gap.x.a * gap.x.a;
  D w = -c0 / c1;
  for (int step = 0; step < 4; ++step) w = -c0 / (c1 + w * (c2 + c3 * w));
  const double left = value(c0 + w * (c1 + w * (c2 + c3 * w)));
  if (!(std::abs(left) <= 1e-24 * std::abs(value(c0)))) return out;

  const D t = w * (xp + gap.x.a * w) / gap.vx;
  const double dt = value(t);
  double param = value(u0 + w);
  // Not above the floor (the search's part), and still on the segment it left.
  if (!(dt > 0 && dt <= min_t) || !(param >= -1e-9 && param <= 1 + 1e-9)) return out;
  param = std::clamp(param, 0., 1.);
  const double x = value(D{p.x0} + gap.vx * t);
  const double y = value(D{p.y0} + w * (yp + gap.y.a * w));
  const auto n = curve::normal(s, param);
  const double speed = std::abs(n.nx * p.vx + n.ny * (p.vy - p.g * dt));
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(speed) ||
      !engine::impact_at_or_above_graze(speed))
    return out;
  return {true, true, dt, x, y, speed, depart, param, engine::CollisionRootPath::BezierSParam};
}

} // namespace bounce::live::rt
