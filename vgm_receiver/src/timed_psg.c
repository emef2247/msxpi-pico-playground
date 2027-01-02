// SPDX-License-Identifier: MIT
#include "timed_psg.h"
#include "usb_queue.h"

static unsigned target_chip(unsigned target) {
    if (target == TARGET_AY) return CHIP_AY;
    if (target <= TARGET_OPL3_B) return CHIP_OPL3;
    if (target <= TARGET_OPNA_B) return CHIP_OPNA;
    if (target == TARGET_AUDIO_C0) return CHIP_AUDIO_C0;
    if (target == TARGET_AUDIO_C2) return CHIP_AUDIO_C2;
    if (target < TARGET_OPLL_SLOT_END) return CHIP_OPLL;
    if (target <= TARGET_OPL3_AUDIO_B) return CHIP_OPL3_AUDIO;
    return CHIP_OPN;
}

static bool valid_register(unsigned target, unsigned reg) {
    if (target == TARGET_AY) return reg <= 13;
    if (target <= TARGET_OPL3_B) return true;
    if (target == TARGET_OPNA_A) return reg >= 0x20;
    if (target == TARGET_OPNA_B) return reg >= 0x30;
    if (target <= TARGET_AUDIO_C2) return reg == 1 || reg == 0xe3 || (reg >= 0x20 && reg <= 0xc8);
    if (target < TARGET_OPLL_SLOT_END) return reg <= 7 || reg == 0x0e || (reg >= 0x10 && reg <= 0x38);
    if (target <= TARGET_OPL3_AUDIO_B) return true;
    if (target <= TARGET_OPN_14) return reg == 0x28 || (reg >= 0x30 && reg <= 0xb2);
    if (target == TARGET_OPM_SLOT) return reg == 8 || reg >= 0x20;
    if (target == TARGET_SCC_SLOT) return reg < 0x20 || (reg >= 0x80 && reg <= 0x8f);
    if (target == TARGET_SCCI_SLOT) return reg < 0x20 || (reg >= 0xa0 && reg <= 0xaf);
    if (target == TARGET_OPNB_SLOT) return reg <= 0x0d;
    if (target < TARGET_SCCI_FIRST) return reg <= 0x8f || reg >= 0xe0;
    if (target < TARGET_OPM_FIRST) return reg <= 0xaf || reg >= 0xe0;
    return target < TARGET_COUNT && (reg == 8 || reg >= 0x20);
}

static int nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

const char *timed_decode(TimedChunk *chunk, const char *hex, size_t length) {
    // Per write: unsigned time in microseconds, little endian, target, register, value.
    enum { WIRE_BYTES = 7, HEX_RECORD = 14, CRC_HEX = 4 };
    if (length < HEX_RECORD + 1 + CRC_HEX || (length - 5) % HEX_RECORD || hex[length - 5] != ' ')
        return "expected LDATA <hex> <CRC16>";
    const unsigned count = (unsigned)((length - 5) / HEX_RECORD);
    if (count > TIMED_CHUNK_WRITES) return "unexpected number of timed writes";
    uint8_t *bytes = chunk->bytes;
    for (unsigned i = 0; i < count * WIRE_BYTES; ++i) {
        const int a = nibble(hex[2*i]), b = nibble(hex[2*i+1]);
        if (a < 0 || b < 0) return "invalid VDATA hex";
        bytes[i] = (uint8_t)(a * 16 + b);
    }
    uint16_t expected_crc = 0;
    for (size_t i = length - CRC_HEX; i < length; ++i) {
        const int v = nibble(hex[i]);
        if (v < 0) return "invalid CRC16";
        expected_crc = (uint16_t)((expected_crc << 4) | v);
    }
    if (psg_crc16(bytes, count * WIRE_BYTES) != expected_crc) return "CRC16 mismatch";
    chunk->count = count;
    return NULL;
}

_Static_assert((TIMED_MAX_WRITES & (TIMED_MAX_WRITES - 1)) == 0, "ring size must be a power of two");

unsigned timed_free(const TimedPsg *track) {
    return TIMED_MAX_WRITES - (track->received - track->consumed);
}

bool timed_starved(const TimedPsg *track, uint32_t now, uint32_t epoch) {
    return track->streaming && track->received == track->consumed &&
        track->received < track->expected && timed_due(now, epoch, track->next_due);
}

const char *timed_store(TimedPsg *track, const TimedChunk *chunk, unsigned offset, uint32_t next_due) {
    const unsigned count = chunk->count;
    if (offset != track->received) return "timed chunk offset mismatch";
    if (!count || count > track->expected - track->received || count > timed_free(track))
        return "unexpected number of timed writes";
    uint32_t previous = track->last_at;
    uint8_t chips = track->chips;
    unsigned counts[CHIP_COUNT] = {0};
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t *row = chunk->bytes + i * 7;
        const uint32_t at = row[0] | (uint32_t)row[1]<<8 | (uint32_t)row[2]<<16 | (uint32_t)row[3]<<24;
        if (at < previous || at > track->duration) return "timestamps must be ordered and inside the duration";
        if (!valid_register(row[4], row[5])) return "invalid timed chip target or register";
        if (track->streaming && !i && track->received && at != track->next_due)
            return "timed chunk does not match its advertised timestamp";
        const unsigned target = (track->received + i) & (TIMED_MAX_WRITES - 1);
        track->at[target] = previous = at;
        track->target[target] = row[4];
        track->reg[target] = row[5];
        track->data[target] = row[6];
        const unsigned chip = target_chip(row[4]);
        chips |= 1u << chip;
        ++counts[chip];
    }
    if (track->streaming) {
        if ((chips & ~track->declared_chips) ||
            (track->received + count == track->expected && chips != track->declared_chips))
            return "timed chip mask mismatch";
        if (next_due < previous || next_due > track->duration ||
            (track->received + count == track->expected && next_due != track->duration))
            return "invalid next timed timestamp";
        track->next_due = next_due;
    }
    track->last_at = previous;
    track->received += count;
    track->chips = chips;
    for (unsigned i = 0; i < CHIP_COUNT; ++i) track->counts[i] += counts[i];
    return NULL;
}

const char *timed_append(TimedPsg *track, const char *hex, size_t length) {
    TimedChunk chunk;
    const char *error = timed_decode(&chunk, hex, length);
    return error ? error : timed_store(track, &chunk, track->received, track->duration);
}

uint32_t timed_final_onset(const TimedPsg *track) {
    bool ay[3] = {0}, opl[2][9] = {{0}}, opna[8] = {0};
    uint32_t onset = UINT32_MAX;
    for (unsigned start = 0; start < track->received;) {
        unsigned end = start, starts = 0;
        do {
            const unsigned target = track->target[end], reg = track->reg[end], value = track->data[end];
            bool *active = NULL, on = false;
            if (target == TARGET_AY && reg >= 8 && reg <= 10) {
                active = &ay[reg - 8];
                on = (value & 0x1f) != 0;
            } else if ((target == TARGET_OPL3_A || target == TARGET_OPL3_B) && reg >= 0xb0 && reg <= 0xb8) {
                active = &opl[target - TARGET_OPL3_A][reg - 0xb0];
                on = (value & 0x20) != 0;
            } else if (target == TARGET_OPNA_A && reg == 0x28 && (value & 3) != 3) {
                active = &opna[value & 7];
                on = (value & 0xf0) != 0;
            }
            if (active) {
                if (!*active && on) starts |= 1u << target_chip(target);
                *active = on;
            }
            ++end;
        } while (end < track->received && track->at[end] == track->at[start]);
        if (end - start == 3 && starts == ((1u << (CHIP_OPNA + 1)) - 1))
            onset = track->at[start];
        start = end;
    }
    return onset;
}

TimedFrame timed_frame(const TimedPsg *track, unsigned index, uint8_t sequence) {
    TimedFrame frame = {.bytes = {PSG_FRAME_MARKER, 0, sequence}, .size = 3, .due = track->duration};
    if (index == track->received && index < track->expected)
        return (TimedFrame){0};

    if (index < track->received) {
        unsigned slot = index & (TIMED_MAX_WRITES - 1);
        frame.due = track->at[slot];
        const unsigned target = track->target[slot];
        frame.chip = target_chip(target);
        frame.bytes[frame.size++] = (uint8_t)target;
        while (index < track->received && frame.writes < TIMED_BLOCK_WRITES &&
               track->at[slot] == frame.due && track->target[slot] == target) {
            frame.bytes[frame.size++] = track->reg[slot];
            frame.bytes[frame.size++] = track->data[slot];
            slot = ++index & (TIMED_MAX_WRITES - 1);
            ++frame.writes;
        }
    }
    frame.bytes[1] = (uint8_t)frame.writes;
    frame.bytes[frame.size++] = 0x5a;
    return frame;
}
