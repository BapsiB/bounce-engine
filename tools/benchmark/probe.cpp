// SPDX-License-Identifier: GPL-3.0-only
// Only the Python driver speaks this local protocol. Emit fields explicitly, never padding.
#include "bounce/engine.hpp"

#include <algorithm>

#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace bounce::core;
using namespace bounce::live;
using Event = events::CollisionEvent;
using Wall = std::chrono::steady_clock;
static_assert(std::endian::native == std::endian::little && sizeof(double) == 8);

void require(bool ok) {
  if (!ok) throw std::runtime_error("invalid input or inconsistent event capture");
}

template<class... Fields>
void write_row(Fields... fields) {
  const double values[]{static_cast<double>(fields)...};
  require(std::fwrite(values, sizeof(double), sizeof...(fields), stdout) == sizeof...(fields));
}

double cpu_us() {
  timespec ts{};
  require(clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0);
  return 1e6 * ts.tv_sec + 1e-3 * ts.tv_nsec;
}

struct Input {
  std::string mode;
  int limit, balls, block, rate;
  engine::BallSpec ball{};
  double bound;
  curve::CompiledPolynomial poly{};
  LiveSetup setup{};

  Input() {
    auto& p = ball.init;
    int count;
    std::cin >> mode >> limit >> balls >> block >> rate >> p.x0 >> p.y0 >> p.vx >> p.vy
             >> p.g >> ball.restitution >> bound >> count;
    require(std::cin && limit > 0 && balls > 0 && balls <= kMaxLiveBalls && count > 0);
    if (mode == "poly") {
      std::vector<double> coeff(count);
      for (auto& c : coeff) std::cin >> c;
      poly = curve::compile_polynomial(coeff);
    } else {
      setup.gravity = p.g;
      for (int i = 0; i < count; ++i) {
        curve::Vec2 a{}, b{}, c{};
        std::cin >> a.x >> a.y >> b.x >> b.y >> c.x >> c.y;
        setup.curve.segments.push_back(curve::compile_quadratic_bezier(a, b, c));
      }
      for (int i = 0; i < balls; ++i)
        setup.balls.push_back({i, p, ball.restitution});
      if (mode == "spread") {
        curve::Vec2 a{}, b{};
        std::cin >> a.x >> a.y >> b.x >> b.y;
        for (int i = 0; i < balls; ++i) {
          const double t = balls == 1 ? 0.5 : static_cast<double>(i) / (balls - 1);
          setup.balls[i].init.x0 = (1.0 - t) * a.x + t * b.x;
          setup.balls[i].init.y0 = (1.0 - t) * a.y + t * b.y;
        }
      }
      require(setup.curve.segments.back().control[2].x == bound);
    }
    require(bool(std::cin));
  }
};

void prepare(LivePlayback& live, const LiveSetup& setup) {
  live.reset(setup);
#ifdef BOUNCE_BENCHMARK_LEGACY
  live.set_collision_search(rt::step_ball_next_collision_bezier);
#endif
}

// The offline event lacks y and outgoing vy. Audit polynomial runs outside the
// timing window with the same public step/reflection calls, checking alignment.
void polynomial_states(const Input& in, const std::vector<Event>& events) {
  auto p = in.ball.init;
  double xmin = p.x0, time = 0;
  for (const Event& e : events) {
    auto step = engine::polynomial_route_time_primary(in.ball.restitution, in.poly.degree)
                    ? engine::step_ball_next_collision_time_primary
                    : engine::step_ball_next_collision;
    const auto hit = step(in.poly, p, xmin, in.bound);
    const auto v = engine::reflect_velocity(in.poly, hit.x, p.vx, p.vy - p.g * hit.t,
                                            in.ball.restitution);
    time += hit.t;
    require(hit.found && hit.accepted && hit.x == e.s && time == e.t && v.vx == e.vx);
    write_row(hit.y, v.vy);
    p = {hit.x, hit.y, v.vx, v.vy, p.g};
    xmin = v.vx == 0 ? hit.x : std::nextafter(hit.x, std::copysign(INFINITY, v.vx));
  }
}

void trajectory(const Input& in, bool audit) {
  LivePlayback live;
  using State = std::pair<double, double>;
  std::vector<State> states;
  std::vector<Event> events;
  if (in.mode == "live") {
    prepare(live, in.setup);
    events.reserve(in.limit);
    if (audit) states.reserve(in.limit);
  }
  const double start = cpu_us();
  if (in.mode == "poly") {
    events = engine::simulate_multi_ball_collisions(in.poly, &in.ball, 1, in.bound, in.limit).events;
  } else if (in.mode == "bezier") {
    events = engine::simulate_multi_ball_collisions_bezier(
        in.setup.curve, &in.ball, 1, in.bound, in.limit).events;
  } else {
    require(in.mode == "live" && in.balls == 1);
    live.advance_to(0);
    double next;
    while (events.size() < static_cast<size_t>(in.limit) && live.peek_next_event_time(next)) {
      live.clear_diag_events();
      live.advance_to(next);
      require(!live.diag_dropped());
      if (live.diag_events().empty()) {
        // A predicted vertical contact can be rejected as a graze.
        if (live.debug_ball(0).flight_only) break;
        double later;
        require(live.peek_next_event_time(later) && later > next);
        continue;
      }
      for (const auto& e : live.diag_events()) events.push_back(e);
      if (audit) {
        const auto ball = live.debug_ball(0);
        require(live.diag_events().size() == 1 && !ball.settled && ball.abs_time == next);
        states.emplace_back(ball.init.y0, ball.init.vy);
      }
    }
  }
  write_row(cpu_us() - start, events.size());
  for (const auto& e : events)
    write_row(e.t, e.s, e.impact_speed, e.normal_x, e.normal_y, e.vx, e.ball_id, e.seq, e.schema_version);
  if (audit && in.mode == "poly") polynomial_states(in, events);
  for (const auto& [y, vy] : states) write_row(y, vy);
}

void blocks(const Input& in) {
  LivePlayback sim;
  prepare(sim, in.setup);
  sim.prime();
  sim.presolve(kMaxLiveBalls);
  for (int i = 0; i < in.limit; ++i) {
    const auto wall = Wall::now();
    const double start = cpu_us();
    sim.clear_diag_events();
    const auto n = sim.advance_to(((i + 1) * in.block - 0.5) / in.rate);
    sim.presolve(std::clamp(static_cast<int>(in.block * 4000.0 / in.rate), 1, kMaxLiveBalls));
    const double cpu = cpu_us() - start;
    const double elapsed = std::chrono::duration<double, std::micro>(Wall::now() - wall).count();
    require(!sim.diag_dropped() && n == static_cast<int>(sim.diag_events().size()));
    write_row(cpu, elapsed, n);
    for (int j = 0; j < n; ++j) {
      const auto& e = sim.diag_events()[j];
      const auto& h = sim.diag_hit_points()[j];
      write_row(e.t, h.x, h.y, h.nx, h.ny, e.impact_speed, e.ball_id, e.seq);
    }
  }
}
} // namespace

int main(int argc, char**) {
  const ScopedIeeeSubnormals ieee;
  const Input in;
  if (in.mode == "blocks" || in.mode == "spread") blocks(in);
  else trajectory(in, argc > 1);
}
