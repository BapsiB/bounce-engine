// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <bounce/numerics/double_double.hpp>

namespace bounce::live::rt::detail {
using D = bounce::core::numerics::DoubleDouble;

inline D operator+(D a, D b) { return dd_add(a, b); }
inline D operator-(D a, D b) { return dd_sub(a, b); }
inline D operator-(D a) { return {-a.hi, -a.lo}; }
inline double value(D a) { return bounce::core::numerics::to_double(a); }
// Dekker product for live intersections only. The frozen dd_mul omits the product of the low
// halves of the split heads. Its dd_div also calls that multiply.
inline D operator*(D a, D b) {
  auto upper = [](double x) {
    double t = 134217729.0 * x;
    return t - (t - x);
  };
  double ah = upper(a.hi), al = a.hi - ah, bh = upper(b.hi), bl = b.hi - bh;
  double p = a.hi * b.hi;
  double e = (((ah * bh - p) + ah * bl) + al * bh) + al * bl;
  return D{p} + D{e + (a.lo * b.hi + a.hi * b.lo)};
}
inline D operator/(D a, D b) {
  D q{a.hi / b.hi};
  return q + D{value(a - q * b) / b.hi};
}

} // namespace bounce::live::rt::detail
