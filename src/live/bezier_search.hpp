// SPDX-License-Identifier: GPL-3.0-only
#pragma once

// Private helpers for the live quadratic Bézier search. The research targets
// reuse the same coefficient construction and contact filters with other roots.
#include "hybrid_arithmetic.hpp"
#include <bounce/live/rt_collision.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace bounce::live::rt::detail {
namespace engine = bounce::core::engine;
namespace curve = bounce::core::curve;
using curve::CompiledBezierSegment;
using curve::CompiledPiecewiseBezier;
using engine::BallCollisionStep;
using engine::BallisticInit;

struct Roots {
  std::array<D, 4> r{};
  int count = 0;
  void add(D x) {
    if (std::isfinite(value(x)) && count < 4) r[count++] = x;
  }
};

// Real roots, in order. A constant (including coincidence) has no isolated hit.
inline Roots quadratic(D a, D b, D c) {
  Roots out;
  if (value(a) == 0) {
    if (value(b) != 0) out.add(-c / b);
    return out;
  }
  D disc = b * b - D{4} * a * c;
  if (value(disc) < 0) return out;
  if (value(disc) == 0) {
    out.add(-b / (D{2} * a));
    return out;
  }
  D s{std::sqrt(value(disc))};
  s = s + (disc - s * s) / (D{2} * s);
  D q = D{-.5} * (value(b) < 0 ? b - s : b + s);
  out.add(q / a);
  out.add(c / q);
  if (out.count == 2 && value(out.r[0] - out.r[1]) > 0) std::swap(out.r[0], out.r[1]);
  return out;
}

struct Axis {
  D a, b, c;
  Axis(double p, double q, double r, double origin)
      : a(D{p} - D{2} * D{q} + D{r}), b(D{2} * (D{q} - D{p})), c(D{p} - D{origin}) {}
  D at(D u) const { return (a * u + b) * u + c; }
  D slope(D u) const { return D{2} * a * u + b; }
};

// Let x = X(u) - x0, y = Y(u) - y0. Eliminating t gives the quartic
// vx^2 y + x (g x / 2 - vx vy) = 0 without dividing by small vx.
// Keep the final evaluation factored, especially when
// vx is small and the expanded polynomial loses the contribution of Y.
struct Gap {
  Axis x, y;
  D vx, vy, h; // h = g/2
  Gap(const CompiledBezierSegment& s, const BallisticInit& p)
      : x(s.control[0].x, s.control[1].x, s.control[2].x, p.x0),
        y(s.control[0].y, s.control[1].y, s.control[2].y, p.y0), vx{p.vx}, vy{p.vy}, h{.5 * p.g} {}

  D at(D u) const {
    D dx = x.at(u);
    return vx * vx * y.at(u) + dx * (h * dx - vx * vy);
  }
  D slope(D u) const { return vx * vx * y.slope(u) + x.slope(u) * (D{2} * h * x.at(u) - vx * vy); }
  std::array<D, 5> coefficients() const {
    D m = D{2} * h * x.c - vx * vy;
    return {at({0}), vx * vx * y.b + x.b * m, vx * vx * y.a + x.a * m + h * x.b * x.b,
            D{2} * h * x.a * x.b, h * x.a * x.a};
  }
  // With X affine, substitute u=(vx*t-x.c)/x.b, clearing x.b^2.
  Roots times(bool departing) const {
    D b2 = x.b * x.b;
    return quadratic(h * b2 + y.a * vx * vx, vx * (y.b * x.b - D{2} * y.a * x.c) - vy * b2,
                     departing ? D{} : y.a * x.c * x.c - y.b * x.c * x.b + y.c * b2);
  }
};

template <auto solve_quartic>
BallCollisionStep search(const CompiledPiecewiseBezier& curve, const BallisticInit& p, double start,
                         double bound, int depart, double depart_u) noexcept {
  BallCollisionStep best{};
  if (p.vx == 0) return best; // vertical playback bypasses this callback
  const auto [low, high] = std::minmax(start, bound);
  const double min_t = std::ldexp(std::max({1., std::abs(low), std::abs(high), std::abs(p.x0)}),
                                  -engine::kBisectBits) /
                       std::abs(p.vx);
  const double edge = std::nextafter(p.x0, std::copysign(INFINITY, p.vx));
  for (int index = 0; index < static_cast<int>(curve.segments.size()); ++index) {
    const auto& s = curve.segments[index];
    const auto& v = s.control;
    // A non-graph segment invalidates the assumptions for the whole query.
    // Keep the sampled path available for unsupported geometry.
    if (s.kind != curve::BezierKind::Quadratic ||
        !(v[0].x <= v[1].x && v[1].x <= v[2].x && v[0].x < v[2].x) || p.g < 0)
      return bounce::live::rt::step_ball_next_collision_bezier(curve, p, start, bound, depart,
                                                               depart_u);
    if (v[2].x < low || v[0].x > high) continue;

    Gap gap(s, p);
    const bool departing = index == depart && depart_u >= 0 && depart_u <= 1;
    const Axis surface = gap.y;
    auto accept = [&](D t, D u) {
      double dt = value(t), param = value(u);
      if (!(dt > min_t && std::isfinite(dt) && param >= 0 && param <= 1)) return;
      if (departing && (p.vx > 0 ? param <= depart_u : param >= depart_u)) return;
      double x = value(D{p.x0} + gap.vx * t);
      if (!std::isfinite(x) || x < low - 1e-12 || x > high + 1e-12 ||
          (p.vx > 0 ? x <= edge : x >= edge))
        return;
      auto n = curve::normal(s, param);
      double speed = std::abs(n.nx * p.vx + n.ny * (p.vy - p.g * dt));
      if (!std::isfinite(speed) || !engine::impact_at_or_above_graze(speed)) return;
      // Ascending segment traversal retains the lower index on an exact tie.
      if (best.found && dt >= best.t) return;
      double y = value(D{p.y0} + surface.at(u));
      if (!std::isfinite(y)) return;
      best = {true, true, dt, x, y, speed, index, param, engine::CollisionRootPath::BezierSParam};
    };

    if (value(gap.x.a) == 0) {
      auto roots = gap.times(departing);
      for (int i = 0; i < roots.count; ++i) {
        D t = roots.r[i];
        accept(t, (gap.vx * t - gap.x.c) / gap.x.b);
      }
      continue;
    }

    // Treat a recorded rebound as being on its surface. Suppress the small
    // vertical offset from rounding x and y independently at the previous hit.
    if (departing) {
      auto inverse = quadratic(gap.x.a, gap.x.b, gap.x.c);
      for (int i = 0; i < inverse.count; ++i) {
        D u = inverse.r[i];
        if (value(u) >= 0 && value(u) <= 1) {
          gap.y.c = gap.y.c - gap.y.at(u);
          break;
        }
      }
    }
    auto f = gap.coefficients();
    Roots roots;
    if (value(f[4]) == 0)
      roots = quadratic(f[2], f[1], f[0]);
    else
      roots = solve_quartic(gap, f);
    for (int i = 0; i < roots.count; ++i) {
      D u = roots.r[i];
      D t = gap.x.at(u) / gap.vx;
      // Reject unconverged roots in physical units. Allow loss of precision
      // converting a near-vertical parameter root back to flight time.
      double scale = 1 + std::abs(p.y0) + std::abs(p.vy * value(t)) + p.g * value(t) * value(t);
      double tol = scale * (1e-23 + 1e-29 / std::abs(p.vx));
      if (!(std::abs(value(gap.y.at(u) + t * (gap.h * t - gap.vy))) <= tol)) continue;
      accept(t, u);
    }
  }
  return best;
}
} // namespace bounce::live::rt::detail
