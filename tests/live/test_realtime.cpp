// SPDX-License-Identifier: GPL-3.0-only
// Isolate replacement operators from doctest and the rest of the test suite.
#include <bounce/engine.hpp>
#include <cfloat>
#include <cstdlib>
#include <new>

namespace {
bool measuring = false;
int allocations = 0;

bool subnormals_alive() {
  volatile double t = DBL_MIN;
  volatile double half = t / 2.0;
  return half * 2.0 == t;
}

bool check_guard() {
#if defined(__aarch64__)
  std::uint64_t saved;
  asm volatile("mrs %0, fpcr" : "=r"(saved));
  asm volatile("msr fpcr, %0" : : "r"(saved | (1ull << 24)));
#elif defined(__x86_64__) || defined(__i386__)
  const unsigned saved = _mm_getcsr();
  _mm_setcsr(saved | 0x8040u);
#else
  return subnormals_alive();
#endif
  bool ok = !subnormals_alive();
  {
    const bounce::live::ScopedIeeeSubnormals guard;
    ok = ok && subnormals_alive();
  }
  ok = ok && !subnormals_alive();
#if defined(__aarch64__)
  asm volatile("msr fpcr, %0" : : "r"(saved));
#elif defined(__x86_64__) || defined(__i386__)
  _mm_setcsr(saved);
#endif
  return ok;
}
} // namespace

void* operator new(std::size_t n) {
  if (measuring) ++allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return ::operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

int main(int argc, char** argv) {
  if (!check_guard()) return 1;
  bounce::live::LiveSetup setup;
  using bounce::core::curve::compile_quadratic_bezier;
  const bool quartic = argc > 1 && argv[1][0] == 'q';
  // Rebounds that land on the spot they left: the 3:2 drop of tests/live/test_return.cpp.
  const bool returns = argc > 1 && argv[1][0] == 'r';
  if (returns) {
    setup.curve.segments = {compile_quadratic_bezier({-4, 4}, {-1.2, 1.2}, {0, 0}),
                            compile_quadratic_bezier({0, 0}, {1.2, 1.2}, {4, 4})};
    setup.gravity = 10;
  } else if (quartic) {
    setup.curve.segments = {compile_quadratic_bezier({-2.5, 1.25}, {-.75, 0}, {0, 0}),
                            compile_quadratic_bezier({0, 0}, {.75, 0}, {2.5, 1.25})};
    setup.gravity = 128;
  } else {
    setup.curve.segments = {compile_quadratic_bezier({-2, 2}, {0, -2}, {2, 2})};
    setup.gravity = 64;
  }
  for (int i = 0; i < 100; ++i) {
    if (returns)
      setup.balls.push_back({i, {.625, 1.625, 0, 0, setup.gravity}, 1});
    else
      setup.balls.push_back({i, {0, quartic ? 1.3125 : 1., i == 0 ? 0.0 : 8.0, 0, setup.gravity}, 1});
  }
  bounce::live::LivePlayback sim;
  sim.reset(setup);

  measuring = true;
  sim.restart_with(setup.gravity, setup.balls);
  sim.prime();
  sim.presolve(100);
  double next[100];
  for (int i = 1; i <= 8; ++i) {
    sim.clear_diag_events();
    sim.advance_to(i * (returns ? 0.5 : 0.25));
    sim.diag_next_hits(next);
    sim.presolve(100);
  }
  const int count = sim.event_count();
  sim.seek(0);
  measuring = false;
  if (allocations != 0) return 2;
  // In four seconds each returning ball hits seven times, the sixth on its first spot.
  return count >= (returns ? 7 * 100 : 8 * 99) && sim.event_count() == 0 ? 0 : 3;
}
