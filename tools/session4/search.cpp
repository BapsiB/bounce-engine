// SPDX-License-Identifier: GPL-3.0-only
#include "search.hpp"
#include "bezier_search.hpp"
#include "hybrid_collision.hpp"

#include <stdexcept>

namespace session4 {
namespace {
using namespace bounce::live::rt::detail;

// Largest real root of z^3 + a z^2 + b z + c. In Ferrari's construction
// the resolvent has a positive root unless the quartic is biquadratic.
double cubic_largest(double a, double b, double c) {
  double k = a / 3, p = b / 3 - k * k, q = (k * b - c) / 2 - k * k * k;
  double delta = q * q + p * p * p;
  if (delta <= 0 && p < 0) {
    double s = std::sqrt(-p);
    return 2 * s * std::cos(std::acos(std::clamp(q / (s * s * s), -1., 1.)) / 3) - k;
  }
  double u = std::cbrt(q + std::copysign(std::sqrt(delta), q));
  return (u == 0 ? 0 : u - p / u) - k;
}

// Depress to w^4+p w^2+q w+r, then factor as
// (w^2+(p+z)/2)^2 - (sqrt(z) w - q/(2 sqrt(z)))^2.
Roots ferrari(const std::array<D, 5>& f) {
  Roots out;
  double lead = value(f[4]);
  double a = value(f[3]) / lead, b = value(f[2]) / lead;
  double c = value(f[1]) / lead, d = value(f[0]) / lead;
  double k = a / 4;
  double p = b - 6 * k * k, q = c - 2 * b * k + 8 * k * k * k,
         r = d - k * c + k * k * (b - 3 * k * k);
  if (q == 0) {
    auto squares = quadratic({1}, {p}, {r});
    for (int i = 0; i < squares.count; ++i) {
      double z = value(squares.r[i]);
      if (z < 0) continue;
      out.add({std::sqrt(z) - k});
      out.add({-std::sqrt(z) - k});
    }
  } else {
    double z = cubic_largest(2 * p, p * p - 4 * r, -q * q);
    if (!(z > 0)) return out;
    for (double s : {std::sqrt(z), -std::sqrt(z)}) {
      auto pair = quadratic({1}, {s}, {0.5 * (p + z - q / s)});
      for (int i = 0; i < pair.count; ++i)
        out.add(pair.r[i] - D{k});
    }
  }
  return out;
}

Roots polished_ferrari(const Gap& gap, const std::array<D, 5>& f) {
  Roots roots = ferrari(f);
  for (int i = 0; i < roots.count; ++i) {
    D& u = roots.r[i];
    for (int k = 0; k < 4; ++k) {
      D r = gap.at(u), slope = gap.slope(u);
      if (value(r) == 0 || value(slope) == 0) break;
      u = u - r / slope;
    }
  }
  return roots;
}

BallCollisionStep direct(const CompiledPiecewiseBezier& curve, const BallisticInit& p, double start,
                         double bound, int depart, double depart_u) noexcept {
  for (const auto& segment : curve.segments) {
    if (value(Gap(segment, p).x.a) != 0)
      return bounce::live::rt::step_ball_next_collision_bezier(curve, p, start, bound, depart,
                                                               depart_u);
  }
  return bounce::live::rt::hybrid_collision(curve, p, start, bound, depart, depart_u);
}

} // namespace

bounce::live::CollisionSearchFn select(std::string_view name) {
  if (name == "current") return bounce::live::rt::step_ball_next_collision_bezier;
  if (name == "direct") return direct;
  if (name == "ferrari") return search<polished_ferrari>;
  if (name == "hybrid") return bounce::live::rt::hybrid_collision;
  throw std::invalid_argument("unknown search");
}
} // namespace session4
