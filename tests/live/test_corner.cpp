// SPDX-License-Identifier: GPL-3.0-only
// A corner that holds the ball (src/live/live_playback.cpp, corner_bounce()).
// Two pieces meeting at an angle, the ball on the inside: a V's bottom. A ball that met its
// point bounced off the touched piece alone, which sent it straight under the other piece:
// it fell through. It now bounces off both, by the mean of the two ways it could have met
// them; in a right-angled corner both ways send it back the way it came.
#include <bounce/engine.hpp>
#include <doctest/doctest.h>
#include <algorithm>
#include <cmath>
#include <vector>

using namespace bounce::live;
using bounce::core::curve::compile_quadratic_bezier;

namespace {

// Straight walls rising `left` and `right` units for each unit away from the origin, where
// they meet, up to a height of 8 (above any ball here).
LiveSetup v_floor(double left, double right) {
  LiveSetup s;
  s.gravity = 10;
  s.curve.segments = {
      compile_quadratic_bezier({-8 / left, 8}, {-4 / left, 4}, {0, 0}),
      compile_quadratic_bezier({0, 0}, {4 / right, 4}, {8 / right, 8})};
  return s;
}

struct Played {
  int hits = 0;
  bool lost = false;
  bool settled = false;
  double below = 0;  // furthest under the line, sampled every millisecond
  double x_off = 0;  // furthest hit from the origin
  double t_off = 0;  // furthest hit from (2k + 1) half-periods
  std::vector<bounce::core::events::CollisionEvent> first; // the first few hits
};

double line_y(const LiveSetup& s, double x) {
  for (const auto& seg : s.curve.segments) {
    const auto& c = seg.control;
    if (x >= c[0].x && x <= c[2].x) {
      const double f = (x - c[0].x) / (c[2].x - c[0].x); // the walls are straight
      return c[0].y + f * (c[2].y - c[0].y);
    }
  }
  return -INFINITY;
}

// One ball from (x0, y0) thrown at (vx, vy), for `seconds`. `period`: 0, or the time between
// the hits of a ball bouncing straight up and down.
Played play(const LiveSetup& setup, double x0, double y0, double vx, double vy, double seconds,
            double period = 0, double restitution = 1, bool sampled = false) {
  LiveSetup s = setup;
  s.balls = {{0, {x0, y0, vx, vy, s.gravity}, restitution}};
  static LivePlayback sim; // large: not on the stack
  sim.set_collision_search(sampled ? &rt::step_ball_next_collision_bezier : nullptr);
  sim.reset(s);
  Played out;
  for (double now = 1e-3; now <= seconds; now += 1e-3) {
    sim.clear_diag_events();
    sim.advance_to(now);
    for (const auto& e : sim.diag_events()) {
      if (out.first.size() < 4) {
        out.first.push_back(e);
      }
      out.x_off = std::max(out.x_off, std::abs(e.s));
      if (period > 0) {
        out.t_off = std::max(out.t_off, std::abs(e.t - (out.hits + .5) * period));
      }
      ++out.hits;
    }
    const auto p = sim.pose(0, now).pos;
    out.below = std::max(out.below, line_y(s, p.x) - p.y);
  }
  out.lost = sim.state(0).flight_only;
  out.settled = sim.state(0).settled;
  return out;
}

} // namespace

TEST_CASE("a ball dropped on a V's point bounces straight back up") {
  // Dropped from 5 at rest: a hit every 2 s. Beside the point by less than a search can
  // tell, the same. Also a ball lifted off the point by a hair (a ball put on the line).
  for (const double wall : {1.0, 1.0 / 3, 3.0}) {
    for (const double dx : {0.0, 1e-15, -1e-15, 1e-12, -1e-12, 1e-9, -1e-9}) {
      CAPTURE(wall);
      CAPTURE(dx);
      const auto p = play(v_floor(wall, wall), dx, 5, 0, 0, 30, 2);
      CHECK_FALSE(p.lost);
      CHECK(p.hits == 15);
      // Beside the point, a hit can be as far off it as a vertical drop finds a piece
      // past its end, 1e-9 (up to 3e-9 under the other wall), and its period that much
      // shorter or longer.
      CHECK(p.below < 1e-8);
      CHECK(p.x_off <= std::abs(dx) + 1e-15);
      CHECK(p.t_off < (dx == 0.0 ? 1e-12 : 1e-7));
      REQUIRE_FALSE(p.first.empty());
      CHECK(p.first[0].normal_x == 0.0); // pushed straight up
      CHECK(p.first[0].normal_y == 1.0);
      CHECK(p.first[0].impact_speed == doctest::Approx(10.0)); // all its speed
    }
    const double hair = 2e-5;
    const auto p = play(v_floor(wall, wall), 0, hair, 0, 0, 10, 2 * std::sqrt(2 * hair / 10));
    CHECK_FALSE(p.lost);
    CHECK(p.hits > 2000); // every 4 ms
    CHECK(p.x_off == 0.0);
    CHECK(p.below < 1e-9);
  }
}

TEST_CASE("a ball thrown into a right-angled corner's point comes back the way it came") {
  // From (-1, 2) at (1, 3) under g = 10 it meets (0, 0) at t = 1, going at (1, -7).
  for (const bool sampled : {false, true}) {
    CAPTURE(sampled);
    const auto p = play(v_floor(1, 1), -1, 2, 1, 3, 1.5, 0, 1, sampled);
    CHECK_FALSE(p.lost);
    CHECK(p.below < 1e-9);
    REQUIRE_FALSE(p.first.empty());
    const auto& e = p.first[0];
    CHECK(e.t == doctest::Approx(1.0).epsilon(1e-12));
    CHECK(std::abs(e.s) < 1e-12);
    CHECK(e.vx == doctest::Approx(-1.0).epsilon(1e-9));
    CHECK(e.impact_speed == doctest::Approx(std::sqrt(50.0)).epsilon(1e-9));
  }
}

TEST_CASE("a ball dropped on the point of an uneven V leaves above both walls") {
  for (const double right : {2.0, 3.0, 0.5, 0.2}) {
    CAPTURE(right);
    const auto p = play(v_floor(1, right), 0, 5, 0, 0, 30);
    CHECK_FALSE(p.lost);
    CHECK(p.hits > 10);
    CHECK(p.below < 1e-9);
    REQUIRE_FALSE(p.first.empty());
    CHECK(p.first[0].normal_y > 0.0); // pushed up
  }
}

TEST_CASE("a damped ball dropped on a right-angled V's point bounces as on a level floor") {
  // Off each wall at half its speed along that wall's normal: half its speed, straight up.
  LiveSetup level;
  level.gravity = 10;
  level.curve.segments = {compile_quadratic_bezier({-8, 0}, {0, 0}, {8, 0})};
  const auto v = play(v_floor(1, 1), 0, 5, 0, 0, 30, 0, .5);
  const auto flat = play(level, 0, 5, 0, 0, 30, 0, .5);
  // (Both are lost once a hop is shorter than the vertical drop's 1e-9 s floor.)
  CHECK(v.hits == flat.hits);
  CHECK(v.lost == flat.lost);
  CHECK(v.x_off == 0.0);
  REQUIRE(v.first.size() == flat.first.size());
  for (std::size_t i = 0; i < v.first.size(); ++i) {
    CHECK(v.first[i].t == doctest::Approx(flat.first[i].t).epsilon(1e-14));
    CHECK(v.first[i].impact_speed == doctest::Approx(flat.first[i].impact_speed).epsilon(1e-14));
  }
}

TEST_CASE("a crest's point, and pieces meeting smoothly, are no corner") {
  // A crest: the ball comes off the piece it touched, as before.
  LiveSetup crest;
  crest.gravity = 10;
  crest.curve.segments = {compile_quadratic_bezier({-4, 0}, {-2, 2}, {0, 4}),
                          compile_quadratic_bezier({0, 4}, {2, 2}, {4, 0})};
  auto p = play(crest, 0, 9, 0, 0, 1.2);
  REQUIRE_FALSE(p.first.empty());
  const auto n = bounce::core::curve::normal(crest.curve.segments[0], 1.0);
  CHECK(p.first[0].normal_x == doctest::Approx(n.nx).epsilon(1e-12));
  CHECK(p.first[0].normal_y == doctest::Approx(n.ny).epsilon(1e-12));
  // A bowl's level joint: straight up, off the touched piece's normal.
  LiveSetup bowl;
  bowl.gravity = 10;
  bowl.curve.segments = {compile_quadratic_bezier({-4, 4}, {-2, 0}, {0, 0}),
                         compile_quadratic_bezier({0, 0}, {2, 0}, {4, 4})};
  p = play(bowl, 0, 5, 0, 0, 30, 2);
  CHECK_FALSE(p.lost);
  CHECK(p.hits == 15);
  REQUIRE_FALSE(p.first.empty());
  const auto level = bounce::core::curve::normal(bowl.curve.segments[0], 1.0);
  CHECK(std::abs(p.first[0].normal_x - level.nx) < 1e-12);
  CHECK(std::abs(p.first[0].normal_y - level.ny) < 1e-12);
}
