// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

#pragma once

#include <bit>
#include <cstdint>
#include <stdexcept>

/**
 * Bit-exact C++ equivalents of the `java.lang.Math` primitives the Java line
 * relies on.
 *
 * These exist because the obvious C++ spellings are *not* equivalent, and the
 * differences are exactly the kind that a parity harness catches late and
 * expensively:
 *
 * - `std::clamp(v, lo, hi)` is undefined behavior when `lo > hi`, where
 *   `Math.clamp` throws. It also has no opinion about signed zero.
 * - `std::fmin` / `std::fmax` return the *non-NaN* operand when exactly one
 *   operand is NaN; `Math.min` / `Math.max` propagate the NaN. They also
 *   disagree about `min(-0.0, +0.0)`.
 *
 * Everything here is `constexpr` and header-only so the compiler can fold it
 * away; the point is fidelity, not speed.
 *
 * This is an implementation detail of the library, published only because the
 * headers ship as one tree. Consumers should not depend on it.
 */
namespace bline::detail {

/**
 * The bit pattern of -0.0, which is Java's `negativeZeroDoubleBits`. Comparing
 * against it is how `Math.min` and `Math.max` tell the two zeros apart.
 */
inline constexpr std::int64_t kNegativeZeroBits = std::bit_cast<std::int64_t>(-0.0);

/**
 * True for both quiet and signaling NaN. Spelled as the self-comparison rather
 * than `std::isnan` because MSVC's `std::isnan` is not usable in a constant
 * expression, and everything here has to fold at compile time.
 */
constexpr bool IsNaN(double value) {
  return value != value;
}

/**
 * `Double.doubleToLongBits`: the raw bits, with every NaN collapsed onto the
 * single canonical quiet NaN, which is what makes Java's `Double.compare` a
 * total order.
 */
constexpr std::int64_t DoubleToLongBits(double value) {
  if (IsNaN(value)) {
    return 0x7ff8000000000000LL;
  }
  return std::bit_cast<std::int64_t>(value);
}

/**
 * `Double.compare`. Unlike `<`, this orders -0.0 below +0.0 and orders NaN
 * above everything, including positive infinity.
 */
constexpr int Compare(double a, double b) {
  if (a < b) {
    return -1;
  }
  if (a > b) {
    return 1;
  }
  // Either equal, involving a signed zero, or NaN. Fall through to the bits.
  std::int64_t aBits = DoubleToLongBits(a);
  std::int64_t bBits = DoubleToLongBits(b);
  if (aBits == bBits) {
    return 0;
  }
  return aBits < bBits ? -1 : 1;
}

/**
 * `Math.max(double, double)`, including its NaN propagation and its
 * `max(-0.0, +0.0) == +0.0` behavior. Not `std::fmax`.
 *
 * Java writes this as a single `(a >= b) ? a : b` after one signed-zero check.
 * That spelling is not safe here: at /O2, and even under the default
 * /fp:precise, MSVC contracts it into a `maxsd`, which returns its second
 * operand whenever the two compare equal or either is NaN. The release build
 * then answers -0.0 where Java answers +0.0. The fix is to settle NaN and the
 * both-zero case before the comparison, so that whatever the compiler makes of
 * what is left cannot change the answer: the operands there are neither NaN nor
 * both zero, and when they compare equal they are bitwise identical.
 */
constexpr double Max(double a, double b) {
  if (IsNaN(a)) {
    return a;
  }
  if (IsNaN(b)) {
    // Java reaches this through `(a >= b) ? a : b`, which is false against NaN.
    return b;
  }
  if (a == 0.0 && b == 0.0) {
    // +0.0 is the larger. Java only tests `a`, because if `a` is +0.0 its
    // comparison already returns it.
    return std::bit_cast<std::int64_t>(a) == kNegativeZeroBits ? b : a;
  }
  return (a > b) ? a : b;
}

/**
 * `Math.min(double, double)`, including its NaN propagation and its
 * `min(+0.0, -0.0) == -0.0` behavior. Not `std::fmin`.
 *
 * Structured like Max above, and for the same reason; see the note there.
 */
constexpr double Min(double a, double b) {
  if (IsNaN(a)) {
    return a;
  }
  if (IsNaN(b)) {
    return b;
  }
  if (a == 0.0 && b == 0.0) {
    // -0.0 is the smaller.
    return std::bit_cast<std::int64_t>(b) == kNegativeZeroBits ? b : a;
  }
  return (a < b) ? a : b;
}

/**
 * `Math.clamp(double, double, double)`, Java 21+.
 *
 * Deliberately throws where Java throws rather than degrading to the
 * `std::clamp` contract, because the alternative is undefined behavior on the
 * exact inputs Java rejects loudly. A NaN `value` propagates; a NaN bound is an
 * error. The bounds are compared with `Compare`, so `clamp(v, 0.0, -0.0)` is an
 * error while `clamp(v, -0.0, 0.0)` is not.
 *
 * @throws std::invalid_argument if either bound is NaN, or if min > max.
 */
constexpr double Clamp(double value, double min, double max) {
  // The negated comparison is Java's: it keeps the common path to one branch
  // and routes NaN, which is unordered, into the error checks below.
  if (!(min < max)) {
    if (IsNaN(min)) {
      throw std::invalid_argument{"min is NaN"};
    }
    if (IsNaN(max)) {
      throw std::invalid_argument{"max is NaN"};
    }
    if (Compare(min, max) > 0) {
      throw std::invalid_argument{"min > max"};
    }
    // min and max are exactly equal, or min is -0.0 and max is +0.0. Fine.
  }
  return Min(max, Max(value, min));
}

/**
 * `Math.signum`: zero and NaN pass through, everything else becomes its sign.
 *
 * Not `std::copysign`, which turns zero into 1. The distinction matters: this
 * is applied to a controller output that can legitimately be exactly zero, and
 * the caller then falls back to a second direction hint.
 */
constexpr double Signum(double value) {
  if (value == 0.0 || IsNaN(value)) {
    return value;
  }
  return value > 0.0 ? 1.0 : -1.0;
}

}  // namespace bline::detail
