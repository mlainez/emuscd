/* SPDX-License-Identifier: CC0-1.0 */
/*
 *  The JV-1080 engine's own 32 kHz to host-rate converter; see the header.
 */

#include "jv1080_resample.h"

#include "../common/worker_pool.h"

#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace EmuSC { namespace Xp {

namespace {

const double kPi = 3.14159265358979323846;
/* The Kaiser window's beta: about -90 dB of stopband. */
const double kBeta = 9.0;
/* The kernel's -6 dB point when the host runs at or above 32 kHz. With 64
   taps the transition is about 2.9 kHz wide, so the band is flat to about
   13 kHz and the machine's own images, from 16 kHz up, are under the
   stopband. Below 32 kHz the same fraction of the host's Nyquist is kept.
   A choice of this converter, not a measurement of the machine. */
const double kPassHz = 14500.0;

double bessel_i0(double x)
{
  double sum = 1.0, term = 1.0;
  for (int k = 1; k < 64; ++k) {
    double t = x / (2.0 * (double)k);
    term *= t * t;
    sum += term;
    if (term < 1e-12 * sum)
      break;
  }
  return sum;
}

/* The history's capacity: a kernel still in reach, and a block pushed
   after it. */
const int kHistoryFrames = 2 * kJvResampleHalf + kJvResampleBlock;

}  // namespace

bool jv_resampler_init(struct JvResampler *rs, double inputRate,
                        double outputRate)
{
  if (!rs || inputRate <= 0.0 || outputRate <= 0.0)
    return false;
  std::memset(rs, 0, sizeof *rs);
  const int taps = 2 * kJvResampleHalf;
  /* The kernel at each phase, and at one past the last, as the floats the
     interpolation between two phases is defined on. */
  float *kernel = (float *)std::malloc((size_t)(kJvResamplePhases + 1) *
                                       (size_t)taps * sizeof *kernel);
  rs->table = (double *)std::malloc((size_t)kJvResamplePhases *
                                    (size_t)taps * 2u * sizeof *rs->table);
  rs->history = (double *)std::malloc((size_t)kHistoryFrames * 2u *
                                      sizeof *rs->history);
  if (!kernel || !rs->table || !rs->history) {
    std::free(kernel);
    jv_resampler_free(rs);
    return false;
  }
  rs->ratio = inputRate / outputRate;
  double passHz = outputRate >= inputRate
    ? kPassHz : kPassHz * outputRate / inputRate;
  double fc = passHz / inputRate;      /* cycles per input sample */
  const double i0beta = bessel_i0(kBeta);
  for (int p = 0; p <= kJvResamplePhases; ++p) {
    double frac = (double)p / (double)kJvResamplePhases;
    float *row = kernel + (size_t)p * (size_t)taps;
    double sum = 0.0;
    double h[2 * kJvResampleHalf];
    for (int j = 0; j < taps; ++j) {
      double d = (double)(j - kJvResampleHalf + 1) - frac;
      double x = 2.0 * fc * d;
      double sinc = std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x);
      double w = d / (double)kJvResampleHalf;
      double win = std::fabs(w) >= 1.0 ? 0.0
        : bessel_i0(kBeta * std::sqrt(1.0 - w * w)) / i0beta;
      h[j] = sinc * win;
      sum += h[j];
    }
    for (int j = 0; j < taps; ++j)
      row[j] = (float)(h[j] / sum);
  }
  for (int p = 0; p < kJvResamplePhases; ++p) {
    const float *a = kernel + (size_t)p * (size_t)taps;
    const float *b = a + taps;
    double *row = rs->table + (size_t)p * (size_t)taps * 2u;
    for (int j = 0; j < taps; ++j) {
      row[2 * j] = (double)a[j];
      row[2 * j + 1] = (double)b[j] - (double)a[j];
    }
  }
  std::free(kernel);
  jv_resampler_reset(rs);
  return true;
}

void jv_resampler_free(struct JvResampler *rs)
{
  if (!rs)
    return;
  std::free(rs->table);
  std::free(rs->history);
  rs->table = nullptr;
  rs->history = nullptr;
}

/* The history is primed with half a kernel of silence, so input sample 0
   is push number `half` and the first output is centred on it: the
   output's time zero is the engine's time zero. */
void jv_resampler_reset(struct JvResampler *rs)
{
  if (!rs || !rs->history)
    return;
  std::memset(rs->history, 0,
              (size_t)kJvResampleHalf * 2u * sizeof *rs->history);
  rs->position = 0.0;
  rs->written = kJvResampleHalf;
  rs->base = 0;
  rs->held = kJvResampleHalf;
}

size_t jv_resampler_plan(const struct JvResampler *rs, size_t frames,
                          size_t *input)
{
  /* The positions the pull will visit, by the additions it makes. An
     output at `position` reads pushes floor(position) + 1 onwards, a
     kernel's worth, so it needs that many written. */
  double position = rs->position;
  size_t outputs = 0;
  *input = 0;
  while (outputs < frames && outputs < (size_t)kJvResampleBlock) {
    long long needed =
      (long long)position + 2 * kJvResampleHalf + 1 - rs->written;
    if (needed > kJvResampleBlock) {
      if (!outputs)
        *input = (size_t)kJvResampleBlock;
      break;
    }
    if (needed > 0)
      *input = (size_t)needed;
    position += rs->ratio;
    ++outputs;
  }
  return outputs;
}

void jv_resampler_push(struct JvResampler *rs, const float *stereo,
                        size_t frames)
{
  /* Nothing before the next output's first tap is read again. */
  long long drop = (long long)rs->position + 1 - rs->base;
  if (drop > (long long)rs->held)
    drop = (long long)rs->held;
  if (drop > 0) {
    rs->held -= (size_t)drop;
    rs->base += drop;
    std::memmove(rs->history, rs->history + (size_t)drop * 2u,
                 rs->held * 2u * sizeof *rs->history);
  }
  assert(rs->held + frames <= (size_t)kHistoryFrames);
  double *at = rs->history + rs->held * 2u;
  for (size_t k = 0; k < frames * 2u; ++k)
    at[k] = (double)stereo[k];
  rs->held += frames;
  rs->written += (long long)frames;
}

namespace {

/* One output frame at `position`, which is never negative, so the
   conversion to an integer is its floor. */
inline void resample_frame(const struct JvResampler *rs, double position,
                           float *out)
{
  const int taps = 2 * kJvResampleHalf;
  long long i0 = (long long)position;
  double frac = position - (double)i0;
  double u = frac * (double)kJvResamplePhases;
  int p = (int)u;
  if (p >= kJvResamplePhases)
    p = kJvResamplePhases - 1;
  double t = u - (double)p;
  const double *row = rs->table + (size_t)p * (size_t)taps * 2u;
  /* Push number of the first tap: input sample i0 - half + 1, which is
     push i0 + 1. */
  const double *x = rs->history + (size_t)(i0 + 1 - rs->base) * 2u;
  double l = 0.0, r = 0.0;
  for (int j = 0; j < taps; ++j) {
    double w = row[2 * j] + t * row[2 * j + 1];
    l += w * x[2 * j];
    r += w * x[2 * j + 1];
  }
  out[0] = (float)l;
  out[1] = (float)r;
}

struct PullJob {
  const struct JvResampler *rs;
  const double *position;
  float *out;
  size_t frames;
  unsigned parts;
};

void pull_part(void *context, unsigned index)
{
  const struct PullJob *job = (const struct PullJob *)context;
  size_t first = job->frames * index / job->parts;
  size_t last = job->frames * (index + 1u) / job->parts;
  for (size_t k = first; k < last; ++k)
    resample_frame(job->rs, job->position[k], job->out + k * 2u);
}

/* Below this many output frames a pull is not worth waking a thread for. */
const size_t kPooledMinFrames = 64u;

}  // namespace

void jv_resampler_pull(struct JvResampler *rs, float *stereo, size_t frames,
                        WorkerPool *pool)
{
  assert(frames <= (size_t)kJvResampleBlock);
  double position[kJvResampleBlock];
  float out[kJvResampleBlock * 2];
  for (size_t k = 0; k < frames; ++k) {
    position[k] = rs->position;
    rs->position += rs->ratio;
  }
  struct PullJob job = { rs, position, out, frames, 1u };
  if (pool && pool->threads() > 1u && frames >= kPooledMinFrames) {
    job.parts = pool->threads();
    pool->run(job.parts, pull_part, &job);
  } else {
    pull_part(&job, 0u);
  }
  for (size_t k = 0; k < frames * 2u; ++k)
    stereo[k] += out[k];
}

}}  // namespace EmuSC::Xp
