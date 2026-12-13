// SPDX-License-Identifier: GPL-3.0-only
#include <bounce/engine.hpp>
#include <doctest/doctest.h>
#include <cmath>

using namespace bounce::live;
using bounce::core::curve::compile_quadratic_bezier;

namespace {
LiveSetup drop() {
  LiveSetup s;
  s.gravity = 10;
  s.curve.segments = {compile_quadratic_bezier({-2, 0}, {0, 0}, {2, 0})};
  s.balls = {{9, {0, 5, 0, 0, 42}, 1}};
  return s;
}
}

TEST_CASE("vertical prediction, simultaneous event order, departure and next hit") {
  auto s = drop();
  s.balls.push_back({2, {1, 5, 0, 0, 10}, 1});
  auto preview = first_flight(s, 1, s.gravity);
  REQUIRE(preview.hit);
  CHECK(preview.t == 1);
  CHECK(preview.at.x == 1);
  CHECK(preview.at.y == 0);
  CHECK_FALSE(first_flight(s, -1, 10).hit);
  LivePlayback sim;
  sim.reset(s);
  sim.prime();
  CHECK(sim.presolve(2) == 2);
  CHECK(sim.advance_to(1) == 2);
  auto events = sim.diag_events();
  REQUIRE(events.size() == 2);
  CHECK(events[0].ball_id == 2);
  CHECK(events[1].ball_id == 9);
  CHECK(events[1].seq == 1);
  CHECK(sim.state(0).depart_segment == 0);
  CHECK(sim.state(0).depart_s == .5);
  CHECK(sim.pose(0, 1.5).pos.y == 3.75);
  double next[2]{};
  sim.diag_next_hits(next);
  CHECK(next[0] == 3);
  CHECK(next[1] == 3);
  sim.seek(.5);
  CHECK(sim.event_count() == 0);
  CHECK(sim.pose(0, .5).pos.y == 3.75);
}

TEST_CASE("restart with new launches, physical settle versus free exit") {
  auto s = drop();
  LivePlayback sim;
  sim.reset(s);
  s.balls.front().restitution = 0;
  s.balls.push_back({3, {4, 5, 0, 0, 10}, 1});
  sim.restart_with(10, s.balls);
  CHECK(sim.advance_to(2) == 1);
  CHECK(sim.state(0).settled);
  CHECK_FALSE(sim.state(0).flight_only);
  CHECK(sim.pose(0, 2).pos.y == 0);
  CHECK_FALSE(sim.state(1).settled);
  CHECK(sim.state(1).flight_only);
  CHECK(sim.pose(1, 2).pos.y == -15);
  double next;
  sim.diag_next_hits({&next, 1});
  CHECK(std::isinf(next));
}

TEST_CASE("Session 1 close pair remains missed in offline and live searches") {
  constexpr double c = 43.0 / 128;
  constexpr double a = 1 - c * c + 0x1p-36;
  LiveSetup s;
  s.gravity = 2;
  s.curve.segments = {compile_quadratic_bezier({0, a}, {.5, a+c}, {1, a+2*c-2})};
  s.balls = {{0, {0, 1, 1, 0, 2}, 1}};
  CHECK_FALSE(bounce::core::engine::step_ball_next_collision_bezier(
      s.curve, s.balls[0].init, 0, 1).found);
  LivePlayback sim;
  sim.reset(s);
  CHECK(sim.advance_to(1) == 0);
  CHECK(sim.state(0).flight_only);
}
