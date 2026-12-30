// SPDX-License-Identifier: MIT
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { TIMED_MAX_WRITES = 32768, TIMED_CHUNK_WRITES = 64, TIMED_BLOCK_WRITES = 32, TIMED_PREFILL = 8192 };
enum {
    TARGET_AY, TARGET_OPL3_A, TARGET_OPL3_B, TARGET_OPNA_A, TARGET_OPNA_B,
    TARGET_AUDIO_C0, TARGET_AUDIO_C2, TARGET_OPLL_IO, TARGET_OPLL_SLOT_FIRST,
    TARGET_OPLL_SLOT_END = TARGET_OPLL_SLOT_FIRST + 20,
    TARGET_OPL3_AUDIO_A = TARGET_OPLL_SLOT_END, TARGET_OPL3_AUDIO_B,
    TARGET_OPN_12, TARGET_OPN_14, TARGET_OPM_SLOT, TARGET_SCC_SLOT,
    TARGET_SCCI_SLOT, TARGET_OPNB_SLOT, TARGET_SCC_FIRST,
    TARGET_SCCI_FIRST = TARGET_SCC_FIRST + 20,
    TARGET_OPM_FIRST = TARGET_SCCI_FIRST + 20,
    TARGET_COUNT = TARGET_OPM_FIRST + 20
};
enum { CHIP_AY, CHIP_OPL3, CHIP_OPNA, CHIP_AUDIO_C0, CHIP_AUDIO_C2, CHIP_OPLL, CHIP_OPN, CHIP_OPL3_AUDIO, CHIP_COUNT };
#define TIMED_MAX_DURATION_US UINT32_C(1800000000)

typedef struct {
    uint32_t at[TIMED_MAX_WRITES];
    uint8_t target[TIMED_MAX_WRITES], reg[TIMED_MAX_WRITES], data[TIMED_MAX_WRITES];
    unsigned expected, received, consumed, counts[CHIP_COUNT];
    uint32_t duration, ticket, onset, next_due, last_at;
    uint8_t chips, declared_chips;
    bool streaming;
} TimedPsg;

typedef struct {
    uint8_t bytes[5 + 2 * TIMED_BLOCK_WRITES];
    unsigned writes, size, chip;
    uint32_t due;
} TimedFrame;

typedef struct {
    uint8_t bytes[TIMED_CHUNK_WRITES * 7];
    unsigned count;
} TimedChunk;

unsigned timed_free(const TimedPsg *track);
// An empty queue before the next advertised timestamp is a valid wait.
bool timed_starved(const TimedPsg *track, uint32_t now, uint32_t epoch);
const char *timed_decode(TimedChunk *chunk, const char *hex, size_t length);
const char *timed_store(TimedPsg *track, const TimedChunk *chunk, unsigned offset, uint32_t next_due);
const char *timed_append(TimedPsg *track, const char *hex, size_t length);
// Last timestamp with one distinct onset per chip and no intervening register writes.
// UINT32_MAX indicates that the track has no such timestamp.
uint32_t timed_final_onset(const TimedPsg *track);
// A contiguous run for one timestamp and target port. Never sort same-time writes.
TimedFrame timed_frame(const TimedPsg *track, unsigned index, uint8_t sequence);
static inline bool timed_due(uint32_t now, uint32_t epoch, uint32_t due) {
    return now - (epoch + due) < UINT32_C(0x80000000);
}
