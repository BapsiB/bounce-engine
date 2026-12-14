// SPDX-License-Identifier: GPL-3.0-only
// A rebound that lands on the spot it left (src/live/return_collision.hpp).
// A ball dropped from rest goes back the way it came once it meets the line square. It
// then leaves its first spot straight up, to rounding, stops where it was dropped and
// falls on that spot again. On a sloped spot that landing used to be lost.
#include <bounce/engine.hpp>
#include <doctest/doctest.h>
#include <algorithm>
#include <cmath>
#include <vector>

using namespace bounce::live;
using bounce::core::curve::compile_quadratic_bezier;

namespace {

struct Played {
  int hits = 0;
  bool lost = false;
  bool settled = false;
  double x_off = 0; // furthest from the same hit of the first loop
  double t_off = 0; // furthest from the first loop's time plus whole periods
};

// One ball dropped from rest at (x0, y0), `per` hits a loop of `period` seconds.
Played play(LiveSetup s, double x0, double y0, int per, double period, double seconds,
            bool sampled, double restitution = 1) {
  s.balls = {{0, {x0, y0, 0, 0, s.gravity}, restitution}};
  static LivePlayback sim; // large: not on the stack
  sim.set_collision_search(sampled ? &rt::step_ball_next_collision_bezier : nullptr);
  sim.reset(s);
  std::vector<double> x, t;
  Played out;
  for (double now = 1; now <= seconds; now += 1) {
    sim.clear_diag_events();
    sim.advance_to(now);
    for (const auto& e : sim.diag_events()) {
      if (out.hits < per) {
        x.push_back(e.s);
        t.push_back(e.t);
      } else {
        const auto i = static_cast<std::size_t>(out.hits % per);
        out.x_off = std::max(out.x_off, std::abs(e.s - x[i]));
        out.t_off = std::max(out.t_off, std::abs(e.t - (t[i] + period * (out.hits / per))));
      }
      ++out.hits;
    }
  }
  out.lost = sim.state(0).flight_only;
  out.settled = sim.state(0).settled;
  return out;
}

// Walls at 45 degrees meeting at the origin. `mid` places each wall's middle control
// along it: one half gives X linear in the parameter.
LiveSetup right_angled_v(double mid) {
  LiveSetup s;
  s.gravity = 10;
  s.curve.segments = {compile_quadratic_bezier({-4, 4}, {-4 * mid, 4 * mid}, {0, 0}),
                      compile_quadratic_bezier({0, 0}, {4 * mid, 4 * mid}, {4, 4})};
  return s;
}

LiveSetup bowl() {
  LiveSetup s;
  s.gravity = 11;
  s.curve.segments = {compile_quadratic_bezier({-6, 6}, {-3, .5}, {0, .5}),
                      compile_quadratic_bezier({0, .5}, {3, .5}, {6, 6})};
  return s;
}

} // namespace

TEST_CASE("the ball dropped at the 3:2 place of a right-angled V loops for an hour") {
  // Across the two walls the motion is two independent bounces. Their heights are 9:4 from
  // (5/8, 13/8), so their periods are 3:2: five hits a loop of 6 sqrt(2/g) seconds. The
  // third hit is square. The fifth leaves the first spot straight up.
  const double period = 6 * std::sqrt(.2);
  for (double mid : {.5, .3}) {
    for (bool sampled : {false, true}) {
      CAPTURE(mid);
      CAPTURE(sampled);
      const auto p = play(right_angled_v(mid), .625, 1.625, 5, period, 3600, sampled);
      CHECK_FALSE(p.lost);
      CHECK(p.hits == 6708);
      CHECK(p.x_off < 1e-7);
      CHECK(p.t_off < 1e-7);
    }
  }
}

TEST_CASE("rest-drop loops on a curved slope keep their path") {
  // Places above the bowl, at height 5, from which the second or the third hit is square.
  // Each was found by bisection on the sine of the leaving flight against the normal.
  struct Loop {
    double x0;
    int per;
  };
  for (const Loop loop : {Loop{-0.83614707526703502, 3}, Loop{-3.2339555210192952, 5},
                          Loop{-0.097190779299211064, 5}, Loop{-1.6552791506121585, 7}}) {
    for (bool sampled : {false, true}) {
      CAPTURE(loop.x0);
      CAPTURE(sampled);
      const auto p = play(bowl(), loop.x0, 5, loop.per, 0, 600, sampled);
      CHECK_FALSE(p.lost);
      CHECK(p.hits > 60 * loop.per);
      CHECK(p.x_off < 1e-7);
    }
  }
}

TEST_CASE("a floor level only to rounding holds the ball as a level one does") {
  // The tilt turns a vertical drop into a rebound a few 1e-13 off upright.
  LiveSetup level, tilted;
  level.gravity = tilted.gravity = 10;
  level.curve.segments = {compile_quadratic_bezier({-2, 0}, {0, 0}, {2, 0})};
  tilted.curve.segments = {compile_quadratic_bezier({-2, 0}, {0, 2e-14}, {2, 4e-14})};
  for (bool sampled : {false, true}) {
    CAPTURE(sampled);
    const auto p = play(tilted, 0, 5, 1, 2, 100, sampled);
    CHECK_FALSE(p.lost);
    CHECK(p.hits == 50);
    CHECK(p.t_off < 1e-9);
    // Losing half its speed at each hit, it comes to rest on the line, after no fewer
    // hits than the level floor plays.
    const auto a = play(level, 0, 5, 1, 0, 100, sampled, .5);
    const auto b = play(tilted, 0, 5, 1, 0, 100, sampled, .5);
    CHECK(b.settled);
    CHECK_FALSE(b.lost);
    CHECK(b.hits >= a.hits);
  }
}

TEST_CASE("an ordinary rebound is not caught again where it left") {
  // Random launches over the bowl: no ball hits twice within a nanosecond and 1e-9 units.
  auto s = bowl();
  for (int i = 0; i < 40; ++i) {
    const double f = i / 39.0;
    s.balls.push_back({i, {-5 + 10 * f, 6.5 + std::sin(7 * f), 3 * std::cos(11 * f),
                           2 * std::sin(5 * f), s.gravity}, 1});
  }
  static LivePlayback sim;
  sim.set_collision_search(nullptr);
  sim.reset(s);
  std::vector<double> last_t(40, -1), last_x(40, 0);
  int hits = 0, near = 0;
  for (double now = .05; now <= 60; now += .05) {
    sim.clear_diag_events();
    sim.advance_to(now);
    for (const auto& e : sim.diag_events()) {
      const auto b = static_cast<std::size_t>(e.ball_id);
      near += last_t[b] >= 0 && e.t - last_t[b] <= 1e-9 && std::abs(e.s - last_x[b]) <= 1e-9;
      last_t[b] = e.t;
      last_x[b] = e.s;
      ++hits;
    }
  }
  CHECK(hits > 1000);
  CHECK(near == 0);
}
