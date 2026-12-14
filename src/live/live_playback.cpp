// SPDX-License-Identifier: GPL-3.0-only
#include "bounce/live/live_playback.hpp"

#include "hybrid_collision.hpp"
#include "return_collision.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace bounce::live {
namespace {

double next_x_min(double x_contact, double vx) {
  if (vx > 0.0) {
    return std::nextafter(x_contact, std::numeric_limits<double>::infinity());
  }
  if (vx < 0.0) {
    return std::nextafter(x_contact, -std::numeric_limits<double>::infinity());
  }
  return x_contact;
}

bool time_less_bezier(double t_a, int ball_a, int seg_a, double t_b, int ball_b, int seg_b) {
  if (t_a != t_b) {
    return t_a < t_b;
  }
  if (ball_a != ball_b) {
    return ball_a < ball_b;
  }
  return seg_a < seg_b;
}

bounce::core::engine::ReflectedVelocity reflect_bezier(
    const bounce::core::curve::CompiledBezierSegment& segment, double s, double vx, double vy,
    double restitution) {
  const auto n = bounce::core::curve::normal(segment, s);
  const double vn = vx * n.nx + vy * n.ny;
  bounce::core::engine::ReflectedVelocity out{};
  out.vx = vx - (1.0 + restitution) * vn * n.nx;
  out.vy = vy - (1.0 + restitution) * vn * n.ny;
  out.normal_speed_out = std::abs(restitution * vn);
  return out;
}

// Locate curve sample at world x (segment + s + y). Needed for vertical drops:
// frozen step_ball_next_collision_bezier early-outs when vx==0.
bool locate_bezier_at_x(const bounce::core::curve::CompiledPiecewiseBezier& curve, double x,
                        int& segment_index, double& s_out, double& y_out) {
  constexpr double kEps = 1e-9;
  for (std::size_t si = 0; si < curve.segments.size(); ++si) {
    const auto& segment = curve.segments[si];
    // B7.4: only the controls the piece has (a quadratic's fourth slot is unused, (0, 0)):
    // taking it widened every quadratic's box to x = 0, so a ball dropped straight down
    // between a piece and the centre was found on that piece, at its end, in mid-air.
    const int controls = segment.kind == bounce::core::curve::BezierKind::Quadratic ? 3 : 4;
    double xmin = segment.control[0].x;
    double xmax = segment.control[0].x;
    for (int c = 1; c < controls; ++c) {
      xmin = std::min(xmin, segment.control[static_cast<std::size_t>(c)].x);
      xmax = std::max(xmax, segment.control[static_cast<std::size_t>(c)].x);
    }
    if (x < xmin - kEps || x > xmax + kEps) {
      continue;
    }
    double slo = 0.0;
    double shi = 1.0;
    for (int i = 0; i < 64; ++i) {
      const double sm = 0.5 * (slo + shi);
      const double xm = bounce::core::curve::eval(segment, sm).x;
      if (xm < x) {
        slo = sm;
      } else {
        shi = sm;
      }
    }
    const double s = 0.5 * (slo + shi);
    const auto p = bounce::core::curve::eval(segment, s);
    segment_index = static_cast<int>(si);
    s_out = s;
    y_out = p.y;
    return true;
  }
  return false;
}

// Closed-form vertical drop (vx==0) onto the curve under gravity. The frozen Bézier
// VCA returns found=false for vx==0; without this path live Play marks balls settled
// immediately and they vanish at (0,0).
bounce::core::engine::BallCollisionStep step_vertical_drop_bezier(
    const bounce::core::curve::CompiledPiecewiseBezier& curve,
    const bounce::core::engine::BallisticInit& init) {
  bounce::core::engine::BallCollisionStep out{};
  if (init.vx != 0.0) {
    return out;
  }
  int seg = -1;
  double s = 0.0;
  double y_curve = 0.0;
  if (!locate_bezier_at_x(curve, init.x0, seg, s, y_curve)) {
    return out;
  }

  // y0 + vy t - 0.5 g t^2 = y_curve  →  (g/2) t^2 - vy t + (y_curve - y0) = 0
  const double a = 0.5 * init.g;
  const double b = -init.vy;
  const double c = y_curve - init.y0;
  double t_hit = -1.0;
  constexpr double kTMin = 1e-9;
  if (std::abs(a) < 1e-18) {
    if (std::abs(b) < 1e-18) {
      return out;
    }
    const double t = -c / b;
    if (t > kTMin) {
      t_hit = t;
    }
  } else {
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) {
      return out;
    }
    const double root = std::sqrt(disc);
    const double t1 = (-b - root) / (2.0 * a);
    const double t2 = (-b + root) / (2.0 * a);
    for (double t : {t1, t2}) {
      if (t > kTMin && (t_hit < 0.0 || t < t_hit)) {
        t_hit = t;
      }
    }
  }
  if (t_hit < 0.0) {
    return out;
  }

  const double vy_contact = init.vy - init.g * t_hit;
  const auto& segment = curve.segments[static_cast<std::size_t>(seg)];
  const auto n = bounce::core::curve::normal(segment, s);
  const double impact = std::abs(init.vx * n.nx + vy_contact * n.ny);
  out.found = true;
  out.accepted = bounce::core::engine::impact_at_or_above_graze(impact);
  out.t = t_hit;
  out.x = init.x0;
  out.y = y_curve;
  out.impact_speed = impact;
  out.segment_index = seg;
  out.segment_s = s;
  out.root_path = bounce::core::engine::CollisionRootPath::BezierTimeFallback;
  return out;
}

} // namespace

void LivePlayback::reset(const LiveSetup& setup) {
  curve_ = setup.curve;
  auto& segs = curve_.segments;
  for (std::size_t i = 1; i < segs.size(); ++i) {
    segs[i].control[0] = segs[i - 1].control[2];
  }
  if (curve_.segments.empty()) {
    domain_min_ = 0.0;
    domain_max_ = 1.0;
  } else {
    double xmin = curve_.segments.front().control[0].x;
    double xmax = xmin;
    for (const auto& seg : curve_.segments) {
      for (int c = 0; c < 3; ++c) {
        xmin = std::min(xmin, seg.control[static_cast<std::size_t>(c)].x);
        xmax = std::max(xmax, seg.control[static_cast<std::size_t>(c)].x);
      }
    }
    domain_min_ = xmin;
    domain_max_ = xmax;
  }
  restart_with(setup.gravity, setup.balls);
}

void LivePlayback::restart_with(double gravity, std::span<const LiveBallSpec> balls) {
  start_gravity_ = gravity;
  ball_count_ = static_cast<int>(std::min(balls.size(), initial_.size()));
  std::copy_n(balls.begin(), ball_count_, initial_.begin());
  restart();
}

void LivePlayback::restart() {
  for (int i = 0; i < ball_count_; ++i) {
    auto& rt = balls_[static_cast<std::size_t>(i)];
    const auto& src = initial_[static_cast<std::size_t>(i)];
    rt.active = {};
    rt.active.ball_id = src.ball_id;
    rt.active.init = src.init;
    rt.active.init.g = start_gravity_;
    rt.active.restitution = src.restitution;
    rt.active.x_min = src.init.x0;
    rt.active.abs_time = 0.0;
    rt.active.settled = false;
    rt.active.depart_segment = -1;
    rt.active.depart_s = 0.0;
    rt.settle_pos = {};
    rt.flight_only = false;
    rt.step_valid = false;
    rt.step = {};
    rt.ahead_valid = false;
    rt.stop_kind = StopKind::None;
    rt.stop_vals = {};
  }
  sim_time_ = 0.0;
  event_count_ = 0;
  presolve_hits_ = 0;
  inline_solves_ = 0;
  gravity_now_ = start_gravity_;
  presolve_g_ = gravity_now_;
  ready_ = ball_count_ > 0 && !curve_.segments.empty();
  next_valid_ = false;
  last_event_ = {};
  clear_diag_events();
}

void LivePlayback::prime() {
  if (!ready_) {
    return;
  }
  for (int i = 0; i < ball_count_; ++i) {
    const auto& rt = balls_[static_cast<std::size_t>(i)];
    if (!rt.active.settled && !rt.flight_only && !rt.step_valid) {
      solve_step(i);
    }
  }
}

void LivePlayback::seek(double t_abs) {
  if (!ready_) {
    return;
  }
  if (t_abs < sim_time_ - 1e-15) {
    restart();
  }
  advance_to(t_abs);
}

// Next contact from `ball`'s state. A pure function of the state's init, x_min,
// depart_segment and depart_s (and of the program's curve, domain and search), which is
// what lets presolve() solve it ahead (B1.5).
bool LivePlayback::compute_step(const bounce::core::engine::ActiveBall& ball,
                                bounce::core::engine::BallCollisionStep& out) const {
  if (ball.init.vx == 0.0) {
    // Frozen VCA early-outs on vx==0; use closed-form vertical drop instead.
    out = step_vertical_drop_bezier(curve_, ball.init);
  } else {
    const double x_bound = ball.init.vx > 0.0 ? domain_max_ : domain_min_;
    const CollisionSearchFn search =
        search_ != nullptr ? search_ : &rt::hybrid_collision;
    out = search(curve_, ball.init, ball.x_min, x_bound, ball.depart_segment,
                 ball.depart_s);
    // A rebound that lands on the spot it left moves too little in x for either search.
    const auto back = rt::return_collision(curve_, ball.init, ball.x_min, x_bound,
                                           ball.depart_segment, ball.depart_s);
    if (back.found && (!out.found || back.t < out.t)) {
      out = back;
    }
  }
  return out.found;
}

namespace {
bool same_bits(double a, double b) {
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}
// True when compute_step() would get the same inputs from `a` as from `b`.
bool same_search_inputs(const bounce::core::engine::ActiveBall& a,
                        const bounce::core::engine::ActiveBall& b) {
  return same_bits(a.init.x0, b.init.x0) && same_bits(a.init.y0, b.init.y0) &&
         same_bits(a.init.vx, b.init.vx) && same_bits(a.init.vy, b.init.vy) &&
         same_bits(a.init.g, b.init.g) && same_bits(a.x_min, b.x_min) &&
         a.depart_segment == b.depart_segment && same_bits(a.depart_s, b.depart_s);
}
} // namespace

// Next contact for ball i from its current state. A ball's state changes only when it
// is the chosen ball in advance_to(), so the result stays valid until then.
void LivePlayback::solve_step(int ball_index) {
  auto& rt = balls_[static_cast<std::size_t>(ball_index)];
  auto& ball = rt.active;
  bounce::core::engine::BallCollisionStep step{};
  bool found = false;
  if (rt.ahead_valid && !rt.ahead_state.settled && same_search_inputs(rt.ahead_state, ball)) {
    step = rt.ahead_step; // solved ahead for exactly this state (B1.5)
    found = rt.ahead_found;
    ++presolve_hits_;
  } else {
    found = compute_step(ball, step);
    ++inline_solves_;
  }
  rt.ahead_valid = false;
  if (!found) {
    // No further contact inside the curve domain (often: elastic exit). Do NOT park at
    // the last contact — that freezes the ball on the curve (bug001 "stick"). Keep
    // ballistic flight via pose(); skip future collision queries.
    rt.stop_kind = StopKind::FlightOnly;
    rt.stop_vals = {ball.init.vx, ball.init.vy, ball.init.x0, ball.init.y0};
    rt.flight_only = true;
    rt.step_valid = false;
    return;
  }
  rt.step = step;
  rt.step_valid = true;
}

// The state advance_to() gives a ball at contact `step`, reached at `t_abs`.
LivePlayback::Transition LivePlayback::transition(
    const bounce::core::engine::ActiveBall& ball,
    const bounce::core::engine::BallCollisionStep& step, double t_abs) const {
  Transition out{};
  out.next = ball;
  auto& next = out.next;
  const double vy_contact = ball.init.vy - ball.init.g * step.t;
  if (!step.accepted) {
    next.init.x0 = step.x;
    next.init.y0 = step.y;
    next.init.vy = vy_contact;
    next.x_min = next_x_min(step.x, ball.init.vx);
    return out;
  }
  const auto& segment = curve_.segments[static_cast<std::size_t>(step.segment_index)];
  out.reflected = reflect_bezier(segment, step.segment_s, ball.init.vx, vy_contact, ball.restitution);
  if (bounce::core::engine::should_settle_after_bounce(ball.restitution,
                                                      out.reflected.normal_speed_out)) {
    out.settles = true;
    next.settled = true;
    return out;
  }
  next.init.x0 = step.x;
  next.init.y0 = step.y;
  next.init.vx = out.reflected.vx;
  next.init.vy = out.reflected.vy;
  next.abs_time = t_abs;
  next.x_min = next_x_min(step.x, next.init.vx);
  next.depart_segment = step.segment_index;
  next.depart_s = step.segment_s;
  // B1.3: a gravity change reaches a ball here, as it leaves a contact, so its
  // picture never jumps. Unchanged gravity: the same value, bit for bit.
  next.init.g = gravity_now_;
  return out;
}

int LivePlayback::presolve(int max_solves) {
  if (!ready_ || !cache_steps_) {
    return 0;
  }
  if (!same_bits(gravity_now_, presolve_g_)) {
    // Gravity is moving (a host automating it): what is solved now would most likely be
    // stale by its contact. Wait for a call that finds it unchanged.
    presolve_g_ = gravity_now_;
    return 0;
  }
  int done = 0;
  while (done < max_solves) {
    int pick = -1;
    double pick_t = 0.0;
    for (int i = 0; i < ball_count_; ++i) {
      const auto& rt = balls_[static_cast<std::size_t>(i)];
      if (rt.active.settled || rt.flight_only || !rt.step_valid) {
        continue;
      }
      if (rt.ahead_valid && same_bits(rt.ahead_g, gravity_now_)) {
        continue; // solved ahead, and gravity has not changed since
      }
      const double t = rt.active.abs_time + rt.step.t;
      if (pick < 0 || t < pick_t) {
        pick = i;
        pick_t = t;
      }
    }
    if (pick < 0) {
      break;
    }
    auto& rt = balls_[static_cast<std::size_t>(pick)];
    const Transition tr = transition(rt.active, rt.step, pick_t);
    rt.ahead_state = tr.next;
    rt.ahead_g = gravity_now_;
    rt.ahead_found = false;
    rt.ahead_step = {};
    if (!tr.settles) {
      rt.ahead_found = compute_step(tr.next, rt.ahead_step);
    }
    rt.ahead_valid = true;
    ++done;
  }
  return done;
}

void LivePlayback::diag_next_hits(std::span<double> out) const {
  const int n = std::min(diag_count_, static_cast<int>(out.size()));
  // Walking back from the last event: per ball, the next hit after the one being looked at.
  std::array<double, kMaxLiveBalls> next{};
  for (int b = 0; b < ball_count_; ++b) {
    const auto& rt = balls_[static_cast<std::size_t>(b)];
    const bool known = !rt.active.settled && !rt.flight_only && rt.step_valid &&
                       rt.step.found && rt.step.accepted;
    next[static_cast<std::size_t>(b)] = known ? rt.active.abs_time + rt.step.t : kNoNextHit;
  }
  for (int i = diag_count_ - 1; i >= 0; --i) {
    const auto& ev = diag_events_[static_cast<std::size_t>(i)];
    int b = 0;
    while (b < ball_count_ && balls_[static_cast<std::size_t>(b)].active.ball_id != ev.ball_id) {
      ++b;
    }
    if (b == ball_count_) {
      if (i < n) {
        out[static_cast<std::size_t>(i)] = kNoNextHit;
      }
      continue;
    }
    if (i < n) {
      out[static_cast<std::size_t>(i)] = next[static_cast<std::size_t>(b)];
    }
    next[static_cast<std::size_t>(b)] = ev.t;
  }
}

int LivePlayback::advance_to(double t_abs) {
  if (!ready_) {
    return 0;
  }
  if (t_abs < sim_time_ - 1e-15) {
    restart();
  }

  int applied = 0;
  // Bound work per UI/audio tick: live next-event, never a bulk precompute tape.
  for (int step_i = 0; step_i < kMaxStepsPerAdvance; ++step_i) {
    int chosen = -1;
    bounce::core::engine::BallCollisionStep chosen_step{};
    double chosen_t_abs = 0.0;
    bool have_candidate = false;

    for (int i = 0; i < ball_count_; ++i) {
      auto& rt = balls_[static_cast<std::size_t>(i)];
      auto& ball = rt.active;
      if (ball.settled || rt.flight_only) {
        continue;
      }
      if (!rt.step_valid || !cache_steps_) {
        solve_step(i);
        if (rt.flight_only) {
          continue;
        }
      }
      const auto& step = rt.step;
      const double t_cand = ball.abs_time + step.t;
      if (!have_candidate ||
          time_less_bezier(t_cand, ball.ball_id, step.segment_index, chosen_t_abs,
                           balls_[static_cast<std::size_t>(chosen)].active.ball_id,
                           chosen_step.segment_index)) {
        chosen = i;
        chosen_step = step;
        chosen_t_abs = t_cand;
        have_candidate = true;
      }
    }

    if (!have_candidate || chosen < 0) {
      break;
    }
    // Horizon: do not apply contacts beyond the caller's clock.
    if (chosen_t_abs > t_abs + 1e-15) {
      next_valid_ = true;
      next_ball_index_ = chosen;
      next_step_ = chosen_step;
      next_event_.t = chosen_t_abs;
      break;
    }

    auto& rt = balls_[static_cast<std::size_t>(chosen)];
    auto& ball = rt.active;
    rt.step_valid = false; // the chosen ball's state changes below
    const Transition tr = transition(ball, chosen_step, chosen_t_abs);

    if (!chosen_step.accepted) {
      ball = tr.next;
      continue;
    }

    const auto& segment =
        curve_.segments[static_cast<std::size_t>(chosen_step.segment_index)];
    const auto n = bounce::core::curve::normal(segment, chosen_step.segment_s);
    const auto& reflected = tr.reflected;

    bounce::core::events::CollisionEvent event{};
    event.t = chosen_t_abs;
    event.ball_id = ball.ball_id;
    event.s = chosen_step.x;
    event.impact_speed = chosen_step.impact_speed;
    event.normal_x = n.nx;
    event.normal_y = n.ny;
    event.vx = reflected.vx;
    event.seq = event_count_;
    event.schema_version = 1;

    if (tr.settles) {
      ball.settled = true;
      rt.settle_pos = {chosen_step.x, chosen_step.y};
      rt.stop_kind = StopKind::PhysicalSettle;
      rt.stop_vals = {ball.restitution, reflected.normal_speed_out, 0.0, 0.0};
    } else {
      ball = tr.next;
    }

    last_event_ = event;
    if (diag_count_ < kMaxStepsPerAdvance) {
      // B5.4: the normal turned towards the side the ball leaves on (display only).
      const double out = n.nx * reflected.vx + n.ny * reflected.vy;
      const double side = out < 0.0 ? -1.0 : 1.0;
      diag_points_[static_cast<std::size_t>(diag_count_)] = {chosen_step.x, chosen_step.y,
                                                             n.nx * side, n.ny * side};
      diag_events_[static_cast<std::size_t>(diag_count_++)] = event;
    } else {
      ++diag_dropped_;
    }
    ++event_count_;
    ++applied;
    next_valid_ = false;
  }

  sim_time_ = t_abs;
  return applied;
}

bool LivePlayback::peek_next_event_time(double& t_out) const {
  if (!ready_ || !next_valid_) {
    return false;
  }
  t_out = next_event_.t;
  return true;
}

LiveBallPose LivePlayback::pose(int ball_index, double t_abs) const {
  LiveBallPose out{};
  if (ball_index < 0 || ball_index >= ball_count_) {
    return out;
  }
  const auto& rt = balls_[static_cast<std::size_t>(ball_index)];
  if (rt.active.settled) {
    out.settled = true;
    out.pos = rt.settle_pos;
    return out;
  }
  const double dt = t_abs - rt.active.abs_time;
  const auto p = bounce::core::engine::position_at_time(rt.active.init, dt);
  out.pos = {p.x, p.y};
  return out;
}

LiveBallState LivePlayback::state(int ball_index) const {
  LiveBallState out{};
  if (ball_index < 0 || ball_index >= ball_count_) {
    return out;
  }
  const auto& rt = balls_[static_cast<std::size_t>(ball_index)];
  out.ball_id = rt.active.ball_id;
  out.init = rt.active.init;
  out.restitution = rt.active.restitution;
  out.abs_time = rt.active.abs_time;
  out.x_min = rt.active.x_min;
  out.settled = rt.active.settled;
  out.flight_only = rt.flight_only;
  out.settle_pos = rt.settle_pos;
  out.depart_segment = rt.active.depart_segment;
  out.depart_s = rt.active.depart_s;
  return out;
}

LiveBallDebug LivePlayback::debug_ball(int ball_index) const {
  if (ball_index < 0 || ball_index >= ball_count_) return {};
  LiveBallDebug out{state(ball_index), {}};
  const auto& rt = balls_[static_cast<std::size_t>(ball_index)];
  // Same text the C-004 live path wrote when the ball stopped (bug001 diag format).
  if (rt.stop_kind == StopKind::FlightOnly) {
    char reason[192];
    std::snprintf(reason, sizeof(reason),
                  "flight_only_no_contact vx=%.17g vy=%.17g x0=%.17g y0=%.17g path=%s",
                  rt.stop_vals[0], rt.stop_vals[1], rt.stop_vals[2], rt.stop_vals[3],
                  rt.stop_vals[0] == 0.0 ? "vertical_drop" : "vca_bezier");
    out.settle_reason = reason;
  } else if (rt.stop_kind == StopKind::PhysicalSettle) {
    char reason[128];
    std::snprintf(reason, sizeof(reason), "physical_settle e=%.17g n_out=%.17g",
                  rt.stop_vals[0], rt.stop_vals[1]);
    out.settle_reason = reason;
  }
  return out;
}

FirstFlight first_flight(const LiveSetup& s, int ball, double g) {
  FirstFlight out;
  if (ball < 0 || ball >= static_cast<int>(s.balls.size()) || !(g > 0.0)) {
    return out;
  }
  LiveSetup one{s.curve, g, {s.balls[static_cast<std::size_t>(ball)]}};
  one.balls.front().ball_id = 0;
  one.balls.front().init.g = g;
  LivePlayback pb;
  pb.reset(one);
  pb.advance_to(0.0); // solves the first contact and keeps it as the next one ahead
  double t = 0.0;
  if (!pb.peek_next_event_time(t) || !std::isfinite(t)) {
    return out;
  }
  out.hit = true;
  out.t = t;
  const auto at = bounce::core::engine::position_at_time(one.balls.front().init, t);
  out.at = {at.x, at.y};
  return out;
}

} // namespace bounce::live
