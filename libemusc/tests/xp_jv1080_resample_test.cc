/* SPDX-License-Identifier: CC0-1.0 */
#include "engines/xp/devices/jv1080_resample.h"

#include "engines/xp/common/worker_pool.h"

#include <cassert>
#ifdef NDEBUG
#error "this test is assertion-driven; NDEBUG compiles it away"
#endif
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace EmuSC::Xp;

namespace {

const double kInputRate = 32000.0;
const double kRates[] = { 8000.0, 22050.0, 44100.0, 48000.0, 96000.0 };

/* Input frame `n` of a fixed pseudo-random stereo signal: any frame can be
   asked for by its number, so every way of driving the converter is fed
   the same input. */
void noise_frame(long long n, float *stereo)
{
  uint32_t x = (uint32_t)n * 2654435761u + 12345u;
  for (unsigned c = 0; c < 2u; ++c) {
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    stereo[c] = (float)(int32_t)x / 2147483648.0f;
  }
}

typedef void (*Source)(long long n, float *stereo);

/* `frames` of output, asked for `chunk` at a time, the input rendered
   only as the plan asks for it. Checks on the way that the plan never
   runs the input ahead of the last output it covers. */
std::vector<float> convert(struct JvResampler *rs, Source source,
                           size_t frames, size_t chunk,
                           WorkerPool *pool = nullptr)
{
  std::vector<float> out(frames * 2u, 0.0f);
  float input[kJvResampleBlock * 2];
  long long fed = 0;
  for (size_t f = 0; f < frames;) {
    size_t want = frames - f < chunk ? frames - f : chunk;
    double first = rs->position;
    size_t need;
    size_t outputs = jv_resampler_plan(rs, want, &need);
    assert(outputs <= want && outputs <= (size_t)kJvResampleBlock);
    assert(need <= (size_t)kJvResampleBlock);
    assert(outputs || need);
    for (size_t k = 0; k < need; ++k)
      source(fed + (long long)k, input + k * 2u);
    jv_resampler_push(rs, input, need);
    fed += (long long)need;
    if (outputs) {
      /* The last output's kernel ends on the newest input pushed for it,
         when any was. */
      double last = first + (double)(outputs - 1u) * rs->ratio;
      if (need)
        assert(rs->written <=
               (long long)std::floor(last + 1e-6) + 2 * kJvResampleHalf + 1);
      assert(rs->written > (long long)std::floor(last - 1e-6) +
             2 * kJvResampleHalf - 1);
    }
    jv_resampler_pull(rs, out.data() + f * 2u, outputs, pool);
    f += outputs;
  }
  return out;
}

bool same_bytes(const std::vector<float> &a, const std::vector<float> &b)
{
  return a.size() == b.size() &&
    !std::memcmp(a.data(), b.data(), a.size() * sizeof(float));
}

/* The output is the same bytes however the request is cut up: a frame at
   a time, in uneven runs, or a block at once. */
void check_chunking(double rate)
{
  const size_t frames = 6000u;
  struct JvResampler rs;
  assert(jv_resampler_init(&rs, kInputRate, rate));
  std::vector<float> whole = convert(&rs, noise_frame, frames, frames);
  const size_t chunks[] = { 1u, 2u, 7u, 64u, 333u, 512u, 4096u };
  for (size_t chunk : chunks) {
    jv_resampler_reset(&rs);
    assert(same_bytes(whole, convert(&rs, noise_frame, frames, chunk)));
  }
  bool silent = true;
  for (float v : whole)
    silent = silent && v == 0.0f;
  assert(!silent);
  jv_resampler_free(&rs);
}

void unit_frame(long long, float *stereo)
{
  stereo[0] = 1.0f;
  stereo[1] = -0.5f;
}

void sine_frame(long long n, float *stereo)
{
  const double w = 2.0 * 3.14159265358979323846 * 1000.0 / kInputRate;
  stereo[0] = (float)std::sin(w * (double)n);
  stereo[1] = (float)std::cos(w * (double)n);
}

/* The kernel has unit gain at DC on each channel by itself, and passes a
   1 kHz tone at its own level and frequency. */
void check_response(double rate)
{
  struct JvResampler rs;
  assert(jv_resampler_init(&rs, kInputRate, rate));
  const size_t frames = (size_t)(rate / 10.0);
  std::vector<float> dc = convert(&rs, unit_frame, frames, 100u);
  for (size_t f = frames / 2u; f < frames; ++f) {
    assert(std::fabs(dc[f * 2u] - 1.0f) < 1e-5f);
    assert(std::fabs(dc[f * 2u + 1u] + 0.5f) < 1e-5f);
  }
  jv_resampler_reset(&rs);
  std::vector<float> tone = convert(&rs, sine_frame, frames, 100u);
  /* Output frame f sits at input time f * ratio, the converter's time
     zero being the input's. */
  const double w = 2.0 * 3.14159265358979323846 * 1000.0 / rate;
  for (size_t f = frames / 2u; f < frames; ++f) {
    assert(std::fabs(tone[f * 2u] - std::sin(w * (double)f)) < 2e-3);
    assert(std::fabs(tone[f * 2u + 1u] - std::cos(w * (double)f)) < 2e-3);
  }
  jv_resampler_free(&rs);
}

/* A pool only decides which thread computes an output frame: the bytes
   are those of the calling thread alone, at every thread count and for
   requests both under and over the size a pool is used from. */
void check_pool(double rate)
{
  const size_t frames = 6000u;
  struct JvResampler rs;
  assert(jv_resampler_init(&rs, kInputRate, rate));
  std::vector<float> serial = convert(&rs, noise_frame, frames, frames);
  const unsigned threads[] = { 1u, 2u, 3u, 4u };
  for (unsigned count : threads) {
    WorkerPool pool(count);
    const size_t chunks[] = { 40u, 65u, 512u };
    for (size_t chunk : chunks) {
      jv_resampler_reset(&rs);
      assert(same_bytes(serial,
                        convert(&rs, noise_frame, frames, chunk, &pool)));
    }
  }
  jv_resampler_free(&rs);
}

/* A reset is the state at init. */
void check_reset(double rate)
{
  struct JvResampler rs;
  assert(jv_resampler_init(&rs, kInputRate, rate));
  std::vector<float> first = convert(&rs, noise_frame, 3000u, 97u);
  jv_resampler_reset(&rs);
  assert(same_bytes(first, convert(&rs, noise_frame, 3000u, 97u)));
  jv_resampler_free(&rs);
}

}  // namespace

int main()
{
  for (double rate : kRates) {
    check_chunking(rate);
    check_response(rate);
    check_pool(rate);
    check_reset(rate);
  }
  struct JvResampler rs;
  assert(!jv_resampler_init(&rs, 0.0, 44100.0));
  assert(!jv_resampler_init(&rs, 32000.0, 0.0));
  std::puts("xp_jv1080_resample_test: ok");
  return 0;
}
