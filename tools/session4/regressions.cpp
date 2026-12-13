// SPDX-License-Identifier: GPL-3.0-only
#include "hybrid_arithmetic.hpp"
#include "search.hpp"
#include <cmath>
#include <cstdio>

#define CHECK(test)                                                                                \
  do {                                                                                             \
    if (!(test)) {                                                                                 \
      std::fprintf(stderr, "%s failed\n", #test);                                                  \
      return 1;                                                                                    \
    }                                                                                              \
  } while (0)

int main() {
  using namespace session4;
  using namespace bounce::live::rt::detail;
  using namespace bounce;
  using core::curve::compile_quadratic_bezier;
  const live::ScopedIeeeSubnormals ieee;
  D x{1 + 0x1p-27};
  D old = dd_mul(x, x), local = x * x;
  std::printf("(1 + 2^-27)^2 low word: legacy %a, hybrid %a\n", old.lo, local.lo);
  CHECK(local.hi == 1 + 0x1p-26 && local.lo == 0x1p-54);

  for (auto method : {"direct", "ferrari", "hybrid"}) {
    auto solve = select(method);
    core::curve::CompiledPiecewiseBezier line{{compile_quadratic_bezier({-2, 1}, {0, 1}, {2, 1})}};
    // A one-ulp offset could produce a false return at ~1e-10 s. Without
    // the departure hint this same launch really does cross twice.
    core::engine::BallisticInit p{0, 1 - 0x1p-53, 1, 0x1p-20, 2};
    auto next = solve(line, p, std::nextafter(0., 1.), 2, 0, .5);
    CHECK(next.accepted && next.t == p.vy);
    auto first = solve(line, p, 0, 2, -1, 0);
    CHECK(first.accepted && first.t < 2e-10 && first.t > 1e-10);

    live::LiveSetup setup;
    setup.gravity = 2;
    setup.curve.segments = {compile_quadratic_bezier({-2, 0}, {-1, 0}, {0, 0}),
                            compile_quadratic_bezier({0, 0}, {1, 1}, {2, 2})};
    for (int id : {21, 7, 18})
      setup.balls.push_back({id, {-1, 1, 1, 0, 2}, 1});
    live::LivePlayback sim;
    sim.reset(setup);
    sim.set_collision_search(solve);
    sim.prime();
    CHECK(sim.presolve(3) == 3);
    CHECK(sim.advance_to(1) == 3);
    auto events = sim.diag_events();
    CHECK(events[0].ball_id == 7 && events[1].ball_id == 18 && events[2].ball_id == 21);
    for (int i = 0; i < 3; ++i) {
      CHECK(events[i].seq == i && events[i].t == 1 && events[i].s == 0);
      CHECK(sim.state(i).depart_segment == 0);
    }
    CHECK(sim.presolve_hits() == 3);
  }
}
