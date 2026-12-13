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

TEST_CASE("Session 1 close pair is recovered by preview and live playback") {
  constexpr double c = 43.0 / 128;
  constexpr double a = 1 - c * c + 0x1p-36;
  LiveSetup s;
  s.gravity = 2;
  s.curve.segments = {compile_quadratic_bezier({0, a}, {.5, a+c}, {1, a+2*c-2})};
  s.balls = {{0, {0, 1, 1, 0, 2}, 1}};
  CHECK_FALSE(bounce::core::engine::step_ball_next_collision_bezier(
      s.curve, s.balls[0].init, 0, 1).found);
  CHECK_FALSE(rt::step_ball_next_collision_bezier(s.curve, s.balls[0].init, 0, 1).found);
  constexpr double first = c - 0x1p-18;
  const auto preview = first_flight(s, 0, s.gravity);
  REQUIRE(preview.hit);
  CHECK(preview.t == first);
  CHECK(preview.at.x == first);
  LivePlayback sim;
  sim.reset(s);
  sim.prime();
  CHECK(sim.advance_to(first - 1e-8) == 0);
  REQUIRE(sim.advance_to(first) == 1);
  CHECK(sim.diag_events()[0].t == first);
  CHECK(sim.diag_events()[0].s == first);
}

TEST_CASE("quartic playback selects the first crossing and skips a true tangent") {
  // X=u+u². Y-1+X² = ((u-m)²-d²)(u²+2.625u-2), with a later crossing.
  constexpr double m = 5.0/16;
  for (double d : {0x1p-18, 0.0}) {
    const double c = m*m - d*d;
    const double a = 1 - 2*c, b = 2.625*c + 4*m, k = -3 - 2*m*2.625;
    LiveSetup s;
    s.gravity = 2;
    s.curve.segments = {compile_quadratic_bezier({0, a}, {.5, a+b/2}, {2, a+b+k+c})};
    s.balls = {{0, {0, 1, 1, 0, 2}, 1}};
    const auto hit = first_flight(s, 0, s.gravity);
    REQUIRE(hit.hit);
    if (d == 0) {
      CHECK(std::abs(hit.t - 0.9975072261620201) < 1e-14);
    } else {
      CHECK(hit.t == (m-d)*(1+m-d));
    }
  }
}

TEST_CASE("near-vertical quartic launches retain their horizontal motion and travel floor") {
  LiveSetup s;
  s.gravity = 2;
  s.curve.segments = {compile_quadratic_bezier({-2, 4}, {-1, -4}, {2, 4})};
  for (double direction : {-1., 1.}) {
    s.balls = {{0, {0, 1, direction*0x1p-37, 0, 2}, 1}};
    const auto hit = first_flight(s, 0, s.gravity);
    REQUIRE(hit.hit);
    CHECK(std::abs(hit.t - 0.88152574551) < 1e-10);
    CHECK(hit.at.x * direction > 0);
    s.balls[0].init.vx = direction*0x1p-42;
    CHECK_FALSE(first_flight(s, 0, s.gravity).hit);
  }

  // The final Newton correction here is less than 1e-30 in u. Dropping it
  // before dividing by vx caused the height check to reject a real contact.
  s.gravity = 8.085825709381911;
  s.curve.segments = {compile_quadratic_bezier({-18, -1.5685764289963615},
                                              {-1.550919872523344, -2.868482541567237},
                                              {15, 1.6653698996535002})};
  s.balls = {{0, {-14.707043303630027, .8913397224705806, -3.428983335566086e-7,
                  -3.5233897048837592, s.gravity}, 1}};
  const auto hit = first_flight(s, 0, s.gravity);
  REQUIRE(hit.hit);
  CHECK(std::abs(hit.t - .48524361588849768) < 1e-14);
}
