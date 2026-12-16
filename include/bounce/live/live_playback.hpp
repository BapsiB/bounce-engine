// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "bounce/curve/bezier.hpp"
#include "bounce/engine/ballistic.hpp"
#include "bounce/engine/collision_sim.hpp"
#include "bounce/engine/vca.hpp"
#include "bounce/events/collision_event.hpp"

#include <array>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace bounce::live {

inline constexpr int kMaxLiveBalls = 100;
inline constexpr double kNoNextHit = std::numeric_limits<double>::infinity();

struct LiveBallSpec {
  int ball_id = 0;
  bounce::core::engine::BallisticInit init{};
  double restitution = 1.0;
};

// Connected quadratic segments in increasing x order. Gravity overrides each init.g.
struct LiveSetup {
  bounce::core::curve::CompiledPiecewiseBezier curve{};
  double gravity = 11.0;
  std::vector<LiveBallSpec> balls{};
};

struct FirstFlight {
  bool hit = false;
  double t = 0.0;
  bounce::core::curve::Vec2 at{};
};

// Offline preview of a single launch. Uses the same pending contact as advance_to(0).
FirstFlight first_flight(const LiveSetup& setup, int ball_index, double gravity);

// Contact position and normal oriented towards the outgoing side.
struct LiveHitPoint {
  double x = 0.0;
  double y = 0.0;
  double nx = 0.0;
  double ny = 1.0;
};

struct LiveBallPose {
  bounce::core::curve::Vec2 pos{};
  bool settled = false;
};


// State at the start of the current flight. For a settled ball use settle_pos.
struct LiveBallState {
  int ball_id = 0;
  bounce::core::engine::BallisticInit init{};
  double restitution = 1.0;
  double abs_time = 0.0;
  double x_min = 0.0;
  bool settled = false;
  // True once VCA/vertical step returns !found: keep ballistic flight, no more contacts.
  bool flight_only = false;
  bounce::core::curve::Vec2 settle_pos{};
  int depart_segment = -1;
  double depart_s = 0.0;
};

struct LiveBallDebug : LiveBallState {
  // Why the live path marked settled / flight_only (empty if still seeking contacts).
  std::string settle_reason{};
};

// Most collision-search steps one advance_to() call takes, hence also the most
// collisions it can report (each step applies at most one).
constexpr int kMaxStepsPerAdvance = 256;

// Nonvertical search signature shared by the hybrid and sampled paths.
using CollisionSearchFn = bounce::core::engine::BallCollisionStep (*)(
    const bounce::core::curve::CompiledPiecewiseBezier&, const bounce::core::engine::BallisticInit&,
    double x_min, double x_max, int depart_segment, double depart_s);

// Owns mutable ActiveBall-equivalent state; advances by discovering the next
// accepted collision only when simulation time reaches it.
//
// Real-time contract (B1.1): reset() copies the setup and may allocate, so it runs off
// the audio thread. After it, restart(), prime(), advance_to(), seek(), pose() and the
// event accessors never allocate, lock or throw.
class LivePlayback {
public:
  // Copies the setup (may allocate). Off the audio thread.
  void reset(const LiveSetup& setup);
  // Back to t = 0 with the setup already held. Allocation-free.
  void restart();
  // Replace the initial conditions on the existing curve and rewind without allocating.
  // Only the first kMaxLiveBalls entries are used.
  void restart_with(double gravity, std::span<const LiveBallSpec> balls);
  // B1.3: gravity for what follows. A ball in flight keeps its arc (it is never moved);
  // it takes `g` when it leaves its next accepted contact. Balls that have stopped seeking
  // contacts keep theirs. restart() goes back to the setup's gravity. Allocation-free.
  void set_gravity(double g) { gravity_now_ = g; }
  double gravity_now() const { return gravity_now_; }
  double start_gravity() const { return start_gravity_; }
  // True until the clock first moves forward from t = 0.
  bool at_start() const { return sim_time_ == 0.0 && event_count_ == 0; }
  // Solves every ball's first contact now (the work advance_to would otherwise do on
  // its first call). Same results either way; lets the caller keep it off the audio thread.
  void prime();
  void seek(double t_abs);
  // Advance simulation clock to t_abs; returns number of NEW accepted collisions
  // applied during this call (0..kMaxStepsPerAdvance). Each ball's next contact is
  // solved once, when its state changes, and kept until it is reached.
  int advance_to(double t_abs);
  // B1.5: solves ahead, for up to `max_solves` balls (soonest contact first), the contact
  // that follows each ball's next one, so a burst of simultaneous hits does not put all
  // its searches in one audio block. advance_to() uses a solve made ahead only when the
  // ball's state after the contact is the one it was solved for, bit for bit (else it
  // solves again, as before), so the events are the same whether or when this runs.
  // It does nothing in a call that finds gravity changed since the last one (the work
  // would be stale by the contact). Allocation-free. Returns the number of balls solved.
  int presolve(int max_solves);
  // Contacts advance_to() took from presolve() / solved itself, since the last restart().
  long presolve_hits() const { return presolve_hits_; }
  long inline_solves() const { return inline_solves_; }
  LiveBallPose pose(int ball_index, double t_abs) const;
  LiveBallState state(int ball_index) const;
  LiveBallDebug debug_ball(int ball_index) const; // formats strings: not for the audio thread
  int ball_count() const { return ball_count_; }
  int event_count() const { return event_count_; }
  double sim_time() const { return sim_time_; }
  bool ready() const { return ready_; }
  const bounce::core::events::CollisionEvent* last_event() const {
    return event_count_ > 0 ? &last_event_ : nullptr;
  }
  bool peek_next_event_time(double& t_out) const;
  // Accepted collisions since last clear_diag_events() (ordered). Fixed capacity
  // kMaxStepsPerAdvance: clear before each advance_to() to see every event.
  void clear_diag_events() {
    diag_count_ = 0;
    diag_dropped_ = 0;
  }
  std::span<const bounce::core::events::CollisionEvent> diag_events() const {
    return {diag_events_.data(), static_cast<std::size_t>(diag_count_)};
  }
  // B5.4: for each event of diag_events(), where it struck (LiveHitPoint).
  std::span<const LiveHitPoint> diag_hit_points() const {
    return {diag_points_.data(), static_cast<std::size_t>(diag_count_)};
  }
  // Events not recorded since the last clear because the buffer was full.
  int diag_dropped() const { return diag_dropped_; }
  // B2.3: for each event of diag_events(), the time of the same ball's next hit: a later
  // event of the list, or else the contact the ball is headed for now (known after
  // advance_to(): every ball's next contact is solved before it returns). kNoNextHit when
  // none is known: the ball has left the line or come to rest, its next contact is a
  // graze (not a hit), or the advance stopped at kMaxStepsPerAdvance before solving it.
  // The same times however the clock is cut into advances. Writes min(out.size(),
  // events) values. Allocation-free.
  void diag_next_hits(std::span<double> out) const;
  // Select before reset or restart. nullptr selects the default hybrid.
  // The legacy rt::step_ball_next_collision_bezier replays the sampled search.
  void set_collision_search(CollisionSearchFn fn) {
    search_ = fn;
    for (auto& rt : balls_) {
      rt.ahead_valid = false;
    }
  }
  // false: re-solve every ball's next contact on every step, as the C-004 live path
  // did before B1.1. Tests use it as the reference for the cache; for differential tests only.
  void set_cache_steps(bool on) { cache_steps_ = on; }

private:
  enum class StopKind : unsigned char { None, FlightOnly, PhysicalSettle };

  struct BallRuntime {
    bounce::core::engine::ActiveBall active{};
    bounce::core::curve::Vec2 settle_pos{};
    bool flight_only = false;
    // Cached next contact for the ball's current state (valid until the state changes).
    bool step_valid = false;
    bounce::core::engine::BallCollisionStep step{};
    // Why the ball stopped seeking contacts, kept as numbers so the audio thread never
    // formats text; debug_ball() turns them into the reason string.
    StopKind stop_kind = StopKind::None;
    std::array<double, 4> stop_vals{};
    // B1.5: what presolve() found for the state after `step` (valid until consumed by
    // solve_step() or a restart). `ahead_g`: the gravity that state was built with.
    bool ahead_valid = false;
    bool ahead_found = false;
    bounce::core::engine::ActiveBall ahead_state{};
    bounce::core::engine::BallCollisionStep ahead_step{};
    double ahead_g = 0.0;
  };

  // A ball's state after a contact (what advance_to() applies).
  struct Transition {
    bounce::core::engine::ActiveBall next{};
    bool settles = false;
    bounce::core::engine::ReflectedVelocity reflected{};
    bounce::core::curve::UnitNormal normal{}; // the one it was pushed along
  };
  Transition transition(const bounce::core::engine::ActiveBall& ball,
                        const bounce::core::engine::BallCollisionStep& step, double t_abs) const;
  // The next contact from `ball`'s state; false when there is none (flight only).
  bool compute_step(const bounce::core::engine::ActiveBall& ball,
                    bounce::core::engine::BallCollisionStep& out) const;
  void solve_step(int ball_index);

  bounce::core::curve::CompiledPiecewiseBezier curve_{};
  double domain_min_ = 0.0;
  double domain_max_ = 1.0;
  double start_gravity_ = 0.0;
  std::array<LiveBallSpec, kMaxLiveBalls> initial_{};
  double gravity_now_ = 0.0;
  CollisionSearchFn search_ = nullptr;
  bool cache_steps_ = true;
  std::array<BallRuntime, kMaxLiveBalls> balls_{};
  int ball_count_ = 0;
  double sim_time_ = 0.0;
  int event_count_ = 0;
  bool ready_ = false;
  bounce::core::events::CollisionEvent last_event_{};
  std::array<bounce::core::events::CollisionEvent, kMaxStepsPerAdvance> diag_events_{};
  std::array<LiveHitPoint, kMaxStepsPerAdvance> diag_points_{};
  int diag_count_ = 0;
  int diag_dropped_ = 0;
  long presolve_hits_ = 0;
  long inline_solves_ = 0;
  double presolve_g_ = 0.0; // gravity at the last presolve() call
  // Cached earliest pending contact beyond last advance horizon (UI hint only).
  bool next_valid_ = false;
  int next_ball_index_ = -1;
  bounce::core::engine::BallCollisionStep next_step_{};
  bounce::core::events::CollisionEvent next_event_{};
};

} // namespace bounce::live
