/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * This file consists entirely of AI-generated code without direct human
 * authorship and is dedicated to the public domain under CC0 1.0.
 *
 *  Sets the x87 precision control (x87_precision.h) on the thread that runs
 *  static initializers, before main(). Linked into every executable of a
 *  build with EMUSC_X87_DOUBLE_PRECISION, so one that renders without being
 *  a host tool - a test - computes as the tools do.
 */

#include "x87_precision.h"

namespace {

struct X87PrecisionAtStartup {
  X87PrecisionAtStartup() { set_x87_double_precision(); }
} x87PrecisionAtStartup;

}  // namespace
