/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * This file consists entirely of AI-generated code without direct human
 * authorship and is dedicated to the public domain under CC0 1.0.
 *
 *  The C library's transcendental functions under x87 precision control
 *  (x87_precision.h). They are written for the x87's 64-bit significand:
 *  their own intermediates need the extra bits for the result to round to
 *  the right double, so at 53 bits a result can come out one unit in the
 *  last place away. Each wrapper here widens the precision for the call and
 *  narrows it again, and rounds the result to its type in between.
 *
 *  The link redirects every call to these with --wrap (the list in the
 *  top-level CMakeLists.txt names the same functions), so no caller needs to
 *  know.
 */

#if defined(EMUSC_X87_DOUBLE_PRECISION) && defined(__GNUC__) && \
    defined(__i386__)

namespace {

// Holds the precision control at the x87's 64-bit significand for its
// lifetime and puts back what it found.
class ExtendedPrecision {
public:
  ExtendedPrecision()
  {
    __asm__ __volatile__("fnstcw %0" : "=m"(_saved));
    const unsigned short extended = (unsigned short) (_saved | 0x0300u);
    __asm__ __volatile__("fldcw %0" : : "m"(extended));
  }
  ~ExtendedPrecision() { __asm__ __volatile__("fldcw %0" : : "m"(_saved)); }

private:
  unsigned short _saved;
};

}  // namespace

#define EMUSC_WRAP_1(type, name)                                        \
  extern "C" type __real_##name(type);                                  \
  extern "C" type __wrap_##name(type x)                                 \
  {                                                                     \
    volatile type result;                                               \
    {                                                                   \
      ExtendedPrecision extended;                                       \
      result = __real_##name(x);                                        \
    }                                                                   \
    return result;                                                      \
  }

#define EMUSC_WRAP_2(type, name)                                        \
  extern "C" type __real_##name(type, type);                            \
  extern "C" type __wrap_##name(type x, type y)                         \
  {                                                                     \
    volatile type result;                                               \
    {                                                                   \
      ExtendedPrecision extended;                                       \
      result = __real_##name(x, y);                                     \
    }                                                                   \
    return result;                                                      \
  }

#define EMUSC_WRAP_BOTH_1(name)                                         \
  EMUSC_WRAP_1(double, name) EMUSC_WRAP_1(float, name##f)
#define EMUSC_WRAP_BOTH_2(name)                                         \
  EMUSC_WRAP_2(double, name) EMUSC_WRAP_2(float, name##f)

EMUSC_WRAP_BOTH_1(sin)   EMUSC_WRAP_BOTH_1(cos)   EMUSC_WRAP_BOTH_1(tan)
EMUSC_WRAP_BOTH_1(asin)  EMUSC_WRAP_BOTH_1(acos)  EMUSC_WRAP_BOTH_1(atan)
EMUSC_WRAP_BOTH_1(sinh)  EMUSC_WRAP_BOTH_1(cosh)  EMUSC_WRAP_BOTH_1(tanh)
EMUSC_WRAP_BOTH_1(exp)   EMUSC_WRAP_BOTH_1(exp2)  EMUSC_WRAP_BOTH_1(expm1)
EMUSC_WRAP_BOTH_1(log)   EMUSC_WRAP_BOTH_1(log2)  EMUSC_WRAP_BOTH_1(log10)
EMUSC_WRAP_BOTH_1(log1p) EMUSC_WRAP_BOTH_1(cbrt)
EMUSC_WRAP_BOTH_2(pow)   EMUSC_WRAP_BOTH_2(atan2) EMUSC_WRAP_BOTH_2(hypot)

#endif
