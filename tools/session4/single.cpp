// SPDX-License-Identifier: GPL-3.0-only
// First accepted contact for each independent query, including departure hints.
#include "search.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace bounce;
int main(int argc, char** argv) {
  const live::ScopedIeeeSubnormals ieee;
  if (argc != 2) return 1;
  auto search = session4::select(argv[1]);
  std::cout << std::setprecision(17);
  int n, depart;
  double u;
  core::engine::BallisticInit p;
  while (std::cin >> n >> depart >> u >> p.x0 >> p.y0 >> p.vx >> p.vy >> p.g) {
    core::curve::CompiledPiecewiseBezier curve;
    for (int i = 0; i < n; ++i) {
      core::curve::Vec2 a, b, c;
      if (!(std::cin >> a.x >> a.y >> b.x >> b.y >> c.x >> c.y)) return 2;
      curve.segments.push_back(core::curve::compile_quadratic_bezier(a, b, c));
    }
    if (p.vx == 0) {
      live::LivePlayback sim;
      sim.reset({curve, p.g, {{0, p, 1}}});
      sim.set_collision_search(search);
      sim.advance_to(0);
      double t;
      if (sim.peek_next_event_time(t) && sim.advance_to(t) == 1) {
        auto state = sim.state(0);
        std::cout << state.depart_segment << ' ' << t << ' ' << state.init.x0 << ' '
                  << state.init.y0 << '\n';
      } else
        std::cout << "-1\n";
    } else {
      double bound =
          p.vx > 0 ? curve.segments.back().control[2].x : curve.segments.front().control[0].x;
      double start = depart < 0 ? p.x0 : std::nextafter(p.x0, std::copysign(INFINITY, p.vx));
      auto hit = search(curve, p, start, bound, depart, u);
      if (hit.found && hit.accepted)
        std::cout << hit.segment_index << ' ' << hit.t << ' ' << hit.x << ' ' << hit.y << '\n';
      else
        std::cout << "-1\n";
    }
  }
  return std::cin.eof() ? 0 : 3;
}
