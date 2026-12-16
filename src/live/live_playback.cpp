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

// A contact this near a corner's point, relative to the corner's size, is taken on the point.
// Far above the searches' floor (2^-40 of that size), under which a second contact is lost,
// and above the 1e-9 by which a vertical drop finds a piece past its end.
constexpr double kCornerReach = 1e-8;
// Pieces meeting at less of an angle than this (its sine) meet smoothly: no corner.
constexpr double kCornerTurn = 1e-9;
// Most reflections a ball makes inside a corner (an elastic one makes fewer than 180 degrees
// over the corner's angle): a corner sharper than a fifth of a degree sends it straight back.
constexpr int kCornerReflections = 1024;

// How a ball leaves a contact: its velocity, and the normal it is pushed along (unit, towards
// the side it leaves on), with its speed along it before and after.
struct Bounce {
  bounce::core::curve::UnitNormal n{};
  double impact_speed = 0.0;
  bounce::core::engine::ReflectedVelocity out{};
};

double dot(double vx, double vy, bounce::core::curve::UnitNormal n) {
  return vx * n.nx + vy * n.ny;
}

// A corner that holds the ball: two pieces meeting at an angle, the ball on the inside (a V's
// bottom). A ball that meets its point meets both pieces at once. The touched piece's normal
// alone sent it straight under the other piece, which it met again at no distance, nearer
// than any search can see: it fell through. Here it bounces off both, as a ball beside the
// point would: off one piece, then the other, until it leaves above both. Which piece is met
// first decides where it goes, and on the point neither is, so it leaves by the mean of the
// two ways, at their speed. In a right-angled corner both ways send it back the way it came;
// dropped into a symmetric V, it goes straight back up. False when (x, y) is no such point.
bool corner_bounce(const bounce::core::curve::CompiledPiecewiseBezier& curve, int seg, double x,
                   double y, double vx, double vy, double restitution, Bounce& out) {
  using bounce::core::curve::BezierKind;
  using bounce::core::curve::UnitNormal;
  using bounce::core::curve::Vec2;
  const int count = static_cast<int>(curve.segments.size());
  if (seg < 0 || seg >= count) {
    return false;
  }
  const auto& here = curve.segments[static_cast<std::size_t>(seg)];
  // The touched piece's end that meets a neighbour, the nearer one.
  int other = -1;
  double here_s = 0.0;
  double other_s = 0.0;
  Vec2 point{};
  double nearest = std::numeric_limits<double>::infinity();
  const auto consider = [&](int o, double hs, double os, Vec2 p) {
    const double d = std::hypot(x - p.x, y - p.y);
    if (d < nearest) {
      nearest = d;
      other = o;
      here_s = hs;
      other_s = os;
      point = p;
    }
  };
  if (seg + 1 < count) {
    consider(seg + 1, 1.0, 0.0, here.control[here.kind == BezierKind::Quadratic ? 2 : 3]);
  }
  if (seg > 0) {
    consider(seg - 1, 0.0, 1.0, here.control[0]);
  }
  if (other < 0 ||
      !(nearest <= kCornerReach * std::max({1.0, std::abs(point.x), std::abs(point.y)}))) {
    return false;
  }
  const auto& there = curve.segments[static_cast<std::size_t>(other)];
  UnitNormal a = bounce::core::curve::normal(here, here_s);
  UnitNormal b = bounce::core::curve::normal(there, other_s);
  // Both towards the ball (pieces in a row turn their normals to the same side): it comes
  // into the piece it touched.
  if (dot(vx, vy, a) > 0.0) {
    a = {-a.nx, -a.ny};
    b = {-b.nx, -b.ny};
  }
  // The other piece leaves the point towards the ball's side of the touched one.
  Vec2 away = bounce::core::curve::deriv(there, other_s);
  if (other_s == 1.0) {
    away = {-away.x, -away.y};
  }
  if (!(dot(away.x, away.y, a) > kCornerTurn * std::hypot(away.x, away.y))) {
    return false;
  }
  const auto off = [restitution](double& wx, double& wy, UnitNormal n) {
    const double wn = dot(wx, wy, n);
    wx -= (1.0 + restitution) * wn * n.nx;
    wy -= (1.0 + restitution) * wn * n.ny;
  };
  // Off the pieces in turn, the touched one first or the other, off each only while it goes
  // into it, until it goes into neither.
  const auto leave = [&](bool touched_first, double& wx, double& wy) {
    wx = vx;
    wy = vy;
    bool on_a = touched_first;
    for (int i = 0; i < kCornerReflections; ++i, on_a = !on_a) {
      const bool into_a = dot(wx, wy, a) < 0.0;
      const bool into_b = dot(wx, wy, b) < 0.0;
      if (!into_a && !into_b) {
        return true;
      }
      off(wx, wy, (on_a ? into_a : !into_b) ? a : b);
    }
    return false;
  };
  double ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0;
  double wx = -restitution * vx; // a corner too sharp to leave: straight back
  double wy = -restitution * vy;
  if (leave(true, ax, ay) && leave(false, bx, by)) {
    if (dot(vx, vy, a) == dot(vx, vy, b) && restitution == 1.0) {
      // Both walls met as hard (down a symmetric V's middle): the two ways mirror each other
      // and their mean goes straight back, at the speed it came. Exactly, as off a level floor.
      wx = -vx;
      wy = -vy;
    } else {
      const double mx = 0.5 * (ax + bx);
      const double my = 0.5 * (ay + by);
      const double len = std::hypot(mx, my);
      const double speed = 0.5 * (std::hypot(ax, ay) + std::hypot(bx, by));
      wx = len > 0.0 ? mx * (speed / len) : 0.0;
      wy = len > 0.0 ? my * (speed / len) : 0.0;
    }
  }
  // Pushed along the change in its velocity.
  const double px = wx - vx;
  const double py = wy - vy;
  const double push = std::hypot(px, py);
  if (!(push > 0.0) || !std::isfinite(push)) {
    return false;
  }
  out.n = {px / push, py / push};
  out.impact_speed = std::abs(dot(vx, vy, out.n));
  out.out.vx = wx;
  out.out.vy = wy;
  out.out.normal_speed_out = std::abs(dot(wx, wy, out.n));
  return true;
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
  if (out.found) {
    // On a corner that holds the ball, it is pushed along the corner's normal, not the
    // touched piece's: what it meets, and how hard, is the corner's.
    Bounce corner{};
    if (corner_bounce(curve_, out.segment_index, out.x, out.y, ball.init.vx,
                      ball.init.vy - ball.init.g * out.t, ball.restitution, corner)) {
      out.impact_speed = corner.impact_speed;
      out.accepted = bounce::core::engine::impact_at_or_above_graze(corner.impact_speed);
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
  Bounce corner{};
  if (corner_bounce(curve_, step.segment_index, step.x, step.y, ball.init.vx, vy_contact,
                    ball.restitution, corner)) {
    out.reflected = corner.out;
    out.normal = corner.n;
  } else {
    const auto& segment = curve_.segments[static_cast<std::size_t>(step.segment_index)];
    out.reflected =
        reflect_bezier(segment, step.segment_s, ball.init.vx, vy_contact, ball.restitution);
    out.normal = bounce::core::curve::normal(segment, step.segment_s);
  }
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

    const auto n = tr.normal;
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
