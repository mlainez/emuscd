// Sets flush-to-zero at process start, for every host tool that renders
// audio (emuscd, emusc-render, emusc-winmidi). XP's delay effect
// (engines/xp/delay.cc) has a float feedback line and a one-pole pre-filter
// that decay geometrically and never reach exact zero, so quiet or decaying
// material spends a measurable fraction of frames with a denormal operand -
// on SC-88 Y4002_03.MID @44100, 4.0% (293,778/7,421,900). x86 FPUs handle a
// denormal operand through a slow microcode-assist path regardless of
// whether the result is affected (denormal * 0 is exactly 0 either way), so
// this is a real performance cost, not a correctness one. Flush-to-zero
// replaces the RESULT of an operation that underflows to a denormal with a
// zero, which breaks the loop: once the feedback line's own output is a hard
// zero instead of an ever-shrinking denormal, nothing downstream sees one
// either. The same is what lets the XP effects come to rest after the music
// stops (engines/xp/common/rest.h): their state then reaches exact zero.
//
// x86: FTZ only, deliberately not DAZ (denormals-are-zero, which
// additionally flushes denormal INPUTS): DAZ is SSE2-and-later, and an
// ldmxcsr with it set raises #GP on a Pentium III or Athlon XP - exactly the
// hardware this matters for. FTZ alone is SSE1-era safe. With FTZ set no
// SSE operation produces a denormal, so none reaches an input either.
//
// ARM: the FZ bit (bit 24) of FPSCR on 32-bit ARM and of FPCR on AArch64.
// It flushes denormal inputs as well as results, and judges a result tiny
// before rounding where x86 judges it after, so a result at the very bottom
// of the normal range can flush on ARM and not on x86. 32-bit ARM renders the
// same bytes as x86-64 with it; AArch64, whose fused multiply-adds already
// give it its own output, changes in a few rare samples.
//
// Process-level CPU state, so it lives in each host tool's own startup, not
// in the library; threads created afterwards inherit it, and libemusc's
// render workers copy the creating thread's floating-point environment. Only
// the flush bit is written - rounding mode and the exception masks are left
// exactly as the runtime set them.

#ifndef EMUSC_TOOLS_FLUSH_TO_ZERO_H
#define EMUSC_TOOLS_FLUSH_TO_ZERO_H

#if defined(__SSE__)
#include <xmmintrin.h>

inline void set_flush_denormals_to_zero(void)
{
  _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
}
#elif defined(__aarch64__) && defined(__GNUC__)
inline void set_flush_denormals_to_zero(void)
{
  unsigned long long fpcr;
  __asm__ __volatile__("mrs %0, fpcr" : "=r"(fpcr));
  fpcr |= 1ull << 24;
  __asm__ __volatile__("msr fpcr, %0" : : "r"(fpcr));
}
#elif defined(__arm__) && defined(__ARM_FP) && defined(__GNUC__)
inline void set_flush_denormals_to_zero(void)
{
  unsigned int fpscr;
  __asm__ __volatile__("vmrs %0, fpscr" : "=r"(fpscr));
  fpscr |= 1u << 24;
  __asm__ __volatile__("vmsr fpscr, %0" : : "r"(fpscr));
}
#else
inline void set_flush_denormals_to_zero(void) {}
#endif

#endif
