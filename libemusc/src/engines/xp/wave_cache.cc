/* SPDX-License-Identifier: CC0-1.0 */
#include "wave_cache.h"

#include "common/worker_pool.h"

#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace EmuSC { namespace Xp {

namespace {

/* The preconditions fce_decode_storage and fce_decoder_read would refuse,
   checked before the cache is consulted so a descriptor the decoder
   rejects is rejected on a hit too. */
bool decodable(const struct XpDeviceProfile *profile, const uint8_t *bank,
               size_t bankSize, const struct xp_wave_descriptor *desc)
{
  return profile && bank && desc && bankSize >= profile->waveBankSize &&
    desc->address_a <= desc->address_c &&
    desc->address_c < profile->waveBankSize;
}

int32_t *decodeNew(const struct XpDeviceProfile *profile, const uint8_t *bank,
                   size_t bankSize, const struct xp_wave_descriptor *desc,
                   uint32_t *base, size_t *count)
{
  uint32_t first = desc->address_a & ~UINT32_C(0x0f);
  size_t capacity = (size_t)(desc->address_c - first) + 1;
  if (capacity > SIZE_MAX / sizeof(int32_t))
    return nullptr;
  int32_t *pcm = (int32_t *)std::malloc(capacity * sizeof *pcm);
  if (!pcm)
    return nullptr;
  if (!fce_decode_storage(profile, bank, bankSize, desc, pcm, capacity,
                           base, count)) {
    std::free(pcm);
    return nullptr;
  }
  return pcm;
}

/* Holds the cache's lock for one call, where it has one. */
struct Guard {
  EmuSC::Xp::BackgroundWorker *worker;
  explicit Guard(const struct xp_wave_cache *cache)
    : worker(cache ? cache->guard : nullptr)
  {
    if (worker)
      worker->lock();
  }
  ~Guard()
  {
    if (worker)
      worker->unlock();
  }
};

unsigned keyBucket(const uint8_t *bank, uint32_t first, uint32_t last)
{
  uint32_t h = first * UINT32_C(2654435761) ^ last * UINT32_C(40503) ^
    (uint32_t)((uintptr_t)bank >> 12);
  return (h ^ h >> 16) & (XP_WAVE_CACHE_BUCKETS - 1);
}

unsigned pcmBucket(const int32_t *pcm)
{
  uintptr_t p = (uintptr_t)pcm >> 4;
  return (unsigned)(p ^ p >> 8 ^ p >> 16) & (XP_WAVE_CACHE_BUCKETS - 1);
}

struct xp_wave_cache_entry *findEntry(struct xp_wave_cache *cache,
                                      const uint8_t *bank, uint32_t first,
                                      uint32_t last)
{
  for (unsigned at = cache->by_key[keyBucket(bank, first, last)]; at;) {
    struct xp_wave_cache_entry *entry = cache->entries + (at - 1u);
    if (entry->bank == bank && entry->base == first && entry->last == last)
      return entry;
    at = entry->key_next;
  }
  return nullptr;
}

struct xp_wave_cache_entry *findBuffer(struct xp_wave_cache *cache,
                                       const int32_t *pcm)
{
  for (unsigned at = cache->by_pcm[pcmBucket(pcm)]; at;) {
    struct xp_wave_cache_entry *entry = cache->entries + (at - 1u);
    if (entry->pcm == pcm)
      return entry;
    at = entry->pcm_next;
  }
  return nullptr;
}

/* Puts an entry whose key and buffer have just been set on both chains. */
void chain(struct xp_wave_cache *cache, struct xp_wave_cache_entry *entry)
{
  const uint16_t self = (uint16_t)(entry - cache->entries + 1);
  uint16_t *key =
    cache->by_key + keyBucket(entry->bank, entry->base, entry->last);
  uint16_t *pcm = cache->by_pcm + pcmBucket(entry->pcm);
  entry->key_next = *key;
  *key = self;
  entry->pcm_next = *pcm;
  *pcm = self;
}

/* Takes an occupied entry off both chains, before its key or buffer
   changes. */
void unchain(struct xp_wave_cache *cache, struct xp_wave_cache_entry *entry)
{
  const uint16_t self = (uint16_t)(entry - cache->entries + 1);
  uint16_t *at =
    cache->by_key + keyBucket(entry->bank, entry->base, entry->last);
  while (*at && *at != self)
    at = &cache->entries[*at - 1u].key_next;
  if (*at)
    *at = entry->key_next;
  at = cache->by_pcm + pcmBucket(entry->pcm);
  while (*at && *at != self)
    at = &cache->entries[*at - 1u].pcm_next;
  if (*at)
    *at = entry->pcm_next;
  entry->key_next = entry->pcm_next = 0;
}

/* Buffers the cache has let go of, freed once its lock is released: a
   free can be a system call, and the lock is the one a render thread
   waits on. */
struct Discard {
  enum { kHeld = 32 };
  int32_t *held[kHeld];
  unsigned count = 0;

  /* A buffer past what this holds is freed at once. */
  void add(int32_t *pcm)
  {
    if (count < (unsigned)kHeld)
      held[count++] = pcm;
    else
      std::free(pcm);
  }
  ~Discard()
  {
    for (unsigned i = 0; i < count; ++i)
      std::free(held[i]);
  }
};

/* Lets unreferenced entries go, least recently used first, until the
   cache is within its byte budget or nothing unreferenced is left. */
void trimToBudget(struct xp_wave_cache *cache, struct Discard *discard)
{
  while (cache->bytes > XP_WAVE_CACHE_BYTES) {
    struct xp_wave_cache_entry *oldest = nullptr;
    for (unsigned i = 0; i < XP_WAVE_CACHE_ENTRIES; ++i) {
      struct xp_wave_cache_entry *entry = cache->entries + i;
      if (entry->pcm && entry->refs == 0 &&
          (!oldest || entry->last_use < oldest->last_use))
        oldest = entry;
    }
    if (!oldest)
      return;
    cache->bytes -= oldest->count * sizeof *oldest->pcm;
    unchain(cache, oldest);
    discard->add(oldest->pcm);
    std::memset(oldest, 0, sizeof *oldest);
  }
}

/* The entry a new decode may take: an empty one, else the least recently
   used unreferenced one, else none.

   LIFETIME INVARIANT: an entry with live references is never chosen for
   replacement. A voice reads its PCM until it releases it, and several
   voices can hold the same entry at once, so replacing a referenced entry
   frees memory a sounding voice is still reading. */
struct xp_wave_cache_entry *chooseVictim(struct xp_wave_cache *cache)
{
  struct xp_wave_cache_entry *victim = nullptr;
  for (unsigned i = 0; i < XP_WAVE_CACHE_ENTRIES; ++i) {
    struct xp_wave_cache_entry *entry = cache->entries + i;
    if (!entry->pcm)
      return entry;
    if (entry->refs == 0 &&
        (!victim || entry->last_use < victim->last_use))
      victim = entry;
  }
  return victim;
}

/* Gives `victim` to a fresh decode holding `refs` references. */
void install(struct xp_wave_cache *cache, struct xp_wave_cache_entry *victim,
             int32_t *fresh, const uint8_t *bank, uint32_t base,
             uint32_t last, size_t count, unsigned refs,
             struct Discard *discard)
{
  assert(victim->refs == 0);
  if (victim->pcm) {
    cache->bytes -= victim->count * sizeof *victim->pcm;
    unchain(cache, victim);
    discard->add(victim->pcm);
  }
  cache->bytes += count * sizeof *fresh;
  victim->pcm = fresh;
  victim->bank = bank;
  victim->base = base;
  victim->last = last;
  victim->count = count;
  victim->refs = refs;
  victim->last_use = ++cache->clock;
  chain(cache, victim);
  trimToBudget(cache, discard);
}

}  // namespace

bool wave_cache_acquire(struct xp_wave_cache *cache,
                         const struct XpDeviceProfile *profile,
                         const uint8_t *bank, size_t bankSize,
                         const struct xp_wave_descriptor *desc,
                         const int32_t **pcm, uint32_t *base,
                         size_t *count)
{
  if (!pcm || !base || !count)
    return false;
  *pcm = nullptr;
  *base = 0;
  *count = 0;
  if (!decodable(profile, bank, bankSize, desc))
    return false;
  if (!cache) {
    *pcm = decodeNew(profile, bank, bankSize, desc, base, count);
    return *pcm != nullptr;
  }

  struct Discard discard;
  Guard guard(cache);
  const uint32_t first = desc->address_a & ~UINT32_C(0x0f);
  struct xp_wave_cache_entry *entry =
    findEntry(cache, bank, first, desc->address_c);
  if (entry) {
    ++entry->refs;
    entry->last_use = ++cache->clock;
    *pcm = entry->pcm;
    *base = entry->base;
    *count = entry->count;
    return true;
  }

  uint32_t decodedBase;
  size_t decodedCount;
  int32_t *fresh = decodeNew(profile, bank, bankSize, desc, &decodedBase,
                             &decodedCount);
  if (!fresh)
    return false;
  /* With no victim every entry is referenced: `fresh` stays private to
     this caller and wave_cache_release frees it, since no entry holds
     it. */
  struct xp_wave_cache_entry *victim = chooseVictim(cache);
  if (victim)
    install(cache, victim, fresh, bank, decodedBase, desc->address_c,
            decodedCount, 1u, &discard);
  *pcm = fresh;
  *base = decodedBase;
  *count = decodedCount;
  return true;
}

bool wave_cache_prefetch(struct xp_wave_cache *cache,
                          const struct XpDeviceProfile *profile,
                          const uint8_t *bank, size_t bankSize,
                          const struct xp_wave_descriptor *desc)
{
  if (!cache || !decodable(profile, bank, bankSize, desc))
    return false;
  const uint32_t first = desc->address_a & ~UINT32_C(0x0f);
  {
    Guard guard(cache);
    if (findEntry(cache, bank, first, desc->address_c))
      return false;
  }
  uint32_t decodedBase;
  size_t decodedCount;
  int32_t *fresh = decodeNew(profile, bank, bankSize, desc, &decodedBase,
                             &decodedCount);
  if (!fresh)
    return false;
  struct Discard discard;
  Guard guard(cache);
  /* A note may have asked for it while it was decoding. */
  struct xp_wave_cache_entry *victim =
    findEntry(cache, bank, first, desc->address_c)
      ? nullptr : chooseVictim(cache);
  if (!victim) {
    discard.add(fresh);
    return false;
  }
  install(cache, victim, fresh, bank, decodedBase, desc->address_c,
          decodedCount, 0u, &discard);
  return true;
}

void wave_cache_release(struct xp_wave_cache *cache, const int32_t *pcm)
{
  if (!pcm)
    return;
  struct Discard discard;
  Guard guard(cache);
  struct xp_wave_cache_entry *entry =
    cache ? findBuffer(cache, pcm) : nullptr;
  if (!entry) {
    /* A private decode: no entry holds it. */
    discard.add(const_cast<int32_t *>(pcm));
    return;
  }
  assert(entry->refs > 0);
  if (entry->refs > 0)
    --entry->refs;
  if (entry->refs == 0)
    trimToBudget(cache, &discard);
}

void wave_cache_clear(struct xp_wave_cache *cache)
{
  if (!cache)
    return;
  EmuSC::Xp::BackgroundWorker *guard = cache->guard;
  if (guard)
    guard->lock();
  for (unsigned i = 0; i < XP_WAVE_CACHE_ENTRIES; ++i) {
    assert(cache->entries[i].refs == 0);
    std::free(cache->entries[i].pcm);
  }
  std::memset(cache, 0, sizeof *cache);
  cache->guard = guard;
  if (guard)
    guard->unlock();
}

}}  // namespace EmuSC::Xp
