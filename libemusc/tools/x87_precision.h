/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * This file consists entirely of AI-generated code without direct human
 * authorship and is dedicated to the public domain under CC0 1.0.
 *
 *  x87 precision control for the host tools that render audio, in a build
 *  that keeps doubles on the x87 stack (an SSE1 target has no double
 *  arithmetic anywhere else).
 *
 *  The x87 computes to the precision its control word selects, 64 bits of
 *  significand by default, and rounds to a double's 53 only when a value is
 *  stored. GCC therefore stores and reloads every double intermediate
 *  (-fexcess-precision=standard), which is what makes such a build slow.
 *  With the control word at 53 bits each operation rounds to double as it is
 *  computed, and the build drops the reloads (-fexcess-precision=fast).
 *  The top-level CMakeLists.txt's EMUSC_X87_DOUBLE_PRECISION switches both
 *  together, and says how close the result is to a build without it; without
 *  the option this header does nothing.
 *
 *  Per-thread CPU state, like MXCSR: every thread that renders calls
 *  set_x87_double_precision() before it does, and a host whose audio API may
 *  load the control word behind its back calls it again before each block.
 *  libemusc's own render threads copy the floating-point environment of the
 *  thread that created them, this included. Only the precision field is
 *  written; rounding mode and exception masks stay as the runtime set them.
 */

#ifndef EMUSC_TOOLS_X87_PRECISION_H
#define EMUSC_TOOLS_X87_PRECISION_H

#if defined(EMUSC_X87_DOUBLE_PRECISION) && defined(__GNUC__) && \
    defined(__i386__)

inline void set_x87_double_precision(void)
{
  // Precision control is bits 8-9 of the control word: 10 selects a 53-bit
  // significand, 11 the 64-bit default.
  unsigned short word;
  __asm__ __volatile__("fnstcw %0" : "=m"(word));
  const unsigned short wanted = (unsigned short) ((word & ~0x0300u) | 0x0200u);
  if (wanted != word)
    __asm__ __volatile__("fldcw %0" : : "m"(wanted));
}

#else

inline void set_x87_double_precision(void) {}

#endif

#endif
