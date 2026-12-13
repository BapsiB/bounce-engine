// SPDX-License-Identifier: GPL-3.0-only
#include "hybrid_collision.hpp"
#include "bezier_search.hpp"

namespace bounce::live::rt {
namespace {
using namespace detail;

// Interior critical points partition [0,1] into monotone intervals. In exact
// arithmetic a strict sign change gives one simple crossing. In floating point
// neither the signs nor the critical points constitute an isolation proof.
template <class Eval, class Slope> Roots crossings(const Roots& critical, Eval f, Slope df) {
  Roots out;
  D left{}, fl = f(left);
  if (value(fl) == 0) out.add(left);
  for (int i = 0; i <= critical.count; ++i) {
    D right{1};
    if (i < critical.count) {
      right = critical.r[i];
      if (value(right - left) <= 0 || value(right - D{1}) >= 0) continue;
    }
    D fr = f(right);
    if (value(fr) == 0) {
      out.add(right);
    } else if (value(fl) != 0 && std::signbit(value(fl)) != std::signbit(value(fr))) {
      D lo = left, hi = right, u = (lo + hi) * D{.5};
      for (int step = 0; step < 96; ++step) {
        D fu = f(u);
        if (value(fu) == 0) break;
        if (std::signbit(value(fl)) == std::signbit(value(fu)))
          lo = u;
        else
          hi = u;
        D slope = df(u);
        if (value(slope) != 0) {
          D update = fu / slope;
          D next = u - update;
          // A tiny parameter correction can still matter after dividing
          // horizontal displacement by a nearly vertical launch's vx.
          if (std::abs(value(update)) <= 1e-30) {
            if (value(next - lo) >= 0 && value(next - hi) <= 0) u = next;
            break;
          }
          if (value(next - lo) > 0 && value(next - hi) < 0) {
            u = next;
            continue;
          }
        }
        u = (lo + hi) * D{.5};
      }
      out.add(u);
    }
    left = right;
    fl = fr;
  }
  return out;
}

Roots partition(const Gap& gap, const std::array<D, 5>& f) {
  D a = D{4} * f[4], b = D{3} * f[3], c = D{2} * f[2];
  auto turn = quadratic(D{3} * a, D{2} * b, c);
  auto critical = crossings(
      turn, [&](D u) { return ((a * u + b) * u + c) * u + f[1]; },
      [&](D u) { return (D{3} * a * u + D{2} * b) * u + c; });
  return crossings(critical, [&](D u) { return gap.at(u); }, [&](D u) { return gap.slope(u); });
}

} // namespace

core::engine::BallCollisionStep hybrid_collision(const core::curve::CompiledPiecewiseBezier& curve,
                                                 const core::engine::BallisticInit& init,
                                                 double start, double bound, int depart_segment,
                                                 double depart_u) noexcept {
  return detail::search<partition>(curve, init, start, bound, depart_segment, depart_u);
}

} // namespace bounce::live::rt
