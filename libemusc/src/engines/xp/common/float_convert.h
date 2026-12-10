/* SPDX-License-Identifier: CC0-1.0 */
/*
 *  Conversions between floating point and integers for the per-sample
 *  paths, each the same value as the plain cast it stands in for.
 *
 *  A 32-bit x86 build without SSE2 keeps every double on the x87 stack,
 *  where a truncating cast swaps the control word in and out around the
 *  store, and where an unsigned 32-bit operand goes through a 64-bit
 *  integer in memory in either direction. Everywhere else these are the
 *  casts themselves.
 */
#ifndef EMUSC_XP_COMMON_FLOAT_CONVERT_H
#define EMUSC_XP_COMMON_FLOAT_CONVERT_H

#include <cfloat>
#include <cmath>
#include <stdint.h>

#if defined(__i386__) && !defined(__SSE2_MATH__)
#define XP_X87_DOUBLE 1
#endif

/* 1 where every double operation rounds to a double as it is computed: the
   compiler evaluates doubles as doubles, or the build keeps them on an x87
   whose precision control is set to 53 bits (EMUSC_X87_DOUBLE_PRECISION,
   libemusc/tools/x87_precision.h), which rounds each result's significand
   as a double does. That x87 still has the wider exponent range, so the
   promise holds for values that stay clear of a double's subnormals and
   overflow. Where it holds, two loops that make the same operations in the
   same order make the same values, however each was compiled. */
#if FLT_EVAL_METHOD == 0 || defined(EMUSC_X87_DOUBLE_PRECISION)
#define XP_DOUBLE_ROUNDS_AS_DOUBLE 1
#else
#define XP_DOUBLE_ROUNDS_AS_DOUBLE 0
#endif

/* (int32_t)value for a value truncation leaves inside int32_t. Rounding to
   nearest needs no control-word change; stepping back from a result that
   came out above the value turns it into the truncation, for the
   non-negative values every caller has. Anything else takes the cast. */
static inline int32_t xp_truncate_to_int32(double value)
{
#ifdef XP_X87_DOUBLE
  if (value >= 0.0 && value < 2147483647.0) {
    const long nearest = std::lrint(value);
    return (int32_t)(nearest - ((double)nearest > value ? 1 : 0));
  }
#endif
  return (int32_t)value;
}

/* (uint32_t)value, for a value inside uint32_t. */
static inline uint32_t xp_truncate_to_uint32(double value)
{
#ifdef XP_X87_DOUBLE
  if (value >= 0.0 && value < 2147483647.0)
    return (uint32_t)xp_truncate_to_int32(value);
#endif
  return (uint32_t)value;
}

/* (float)value: a value below 2^31 is the same number as an int32_t, which
   converts without the 64-bit detour. */
static inline float xp_uint32_to_float(uint32_t value)
{
#if defined(__i386__)
  if (value <= (uint32_t)INT32_MAX)
    return (float)(int32_t)value;
#endif
  return (float)value;
}

/* (double)value, likewise. */
static inline double xp_uint32_to_double(uint32_t value)
{
#if defined(__i386__)
  if (value <= (uint32_t)INT32_MAX)
    return (double)(int32_t)value;
#endif
  return (double)value;
}

#endif
