// SPDX-License-Identifier: GPL-3.0-only
#include <bounce/engine.hpp>
#include <iostream>

int main() {
  const bounce::live::ScopedIeeeSubnormals ieee;
  bounce::live::LiveSetup setup;
  setup.gravity = 10;
  setup.curve.segments.push_back(
      bounce::core::curve::compile_quadratic_bezier({-2, 0}, {0, 0}, {2, 0}));
  setup.balls.push_back({7, {0, 5, 0, 0, 10}, 1});

  bounce::live::LivePlayback sim;
  sim.reset(setup);
  sim.advance_to(0);
  double t;
  if (!sim.peek_next_event_time(t)) return 1;
  sim.clear_diag_events();
  sim.advance_to(t);
  for (const auto& event : sim.diag_events())
    std::cout << "Ball " << event.ball_id << " hit x=" << event.s << " at " << event.t << " s\n";
  const auto pose = sim.pose(0, t + 0.5);
  std::cout << "Half a second later y=" << pose.pos.y << '\n';
  return sim.event_count() == 1 && t == 1 && pose.pos.y == 3.75 ? 0 : 1;
}
