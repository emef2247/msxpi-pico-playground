// SPDX-License-Identifier: MIT
#include "../src/timed_psg.h"
#include "../src/usb_queue.h"
#include <assert.h>
#include <stdio.h>

static TimedPsg track;

static void encode(char *text, const uint8_t *bytes, unsigned size) {
    for (unsigned i = 0; i < size; ++i) snprintf(text + 2*i, 3, "%02x", bytes[i]);
    snprintf(text + 2*size, 6, " %04x", psg_crc16(bytes, size));
}

static uint32_t timestamp(unsigned index) {
    return index / 6 * 5000;
}
static unsigned stream_target(unsigned index) {
    return (index / 2) % 3 == 0 ? TARGET_AY :
           (index / 2) % 3 == 1 ? TARGET_OPL3_A : TARGET_OPNA_A;
}
static unsigned stream_reg(unsigned index) {
    return stream_target(index) == TARGET_AY ? 8 : stream_target(index) == TARGET_OPL3_A ? 0x40 : 0x28;
}

static void test_stream(void) {
    const unsigned total = 150000;
    track = (TimedPsg){.expected = total, .duration = timestamp(total) + 1000, .declared_chips = 7,
                       .streaming = true};
    unsigned frames = 0, rejected = 0;
    bool filled = false;
    while (track.consumed < total) {
        while (track.received < total) {
            const unsigned start = track.received;
            const unsigned left = total - start;
            TimedChunk chunk = {.count = left < TIMED_CHUNK_WRITES ? left : TIMED_CHUNK_WRITES};
            for (unsigned i = 0; i < chunk.count; ++i) {
                const unsigned n = start + i;
                const uint32_t due = timestamp(n);
                uint8_t *row = chunk.bytes + i * 7;
                for (unsigned j = 0; j < 4; ++j) row[j] = (uint8_t)(due >> (8 * j));
                row[4] = (uint8_t)stream_target(n);
                row[5] = (uint8_t)stream_reg(n);
                row[6] = (uint8_t)n;
            }
            const unsigned end = start + chunk.count;
            const uint32_t next = end == total ? track.duration : timestamp(end);
            if (timed_free(&track) < chunk.count) {
                filled = true;
                assert(timed_store(&track, &chunk, start, next));
                assert(track.received == start);
                break;
            }
            if (start && !rejected) {
                assert(timed_store(&track, &chunk, start - 1, next));
                assert(track.received == start);
                assert(timed_store(&track, &chunk, start, timestamp(start)-1));
                assert(track.received == start);
                ++rejected;
            }
            assert(!timed_store(&track, &chunk, start, next));
        }
        const unsigned until = track.received - track.consumed > 1000 ? track.consumed + 1000 : track.received;
        while (track.consumed < until) {
            const TimedFrame frame = timed_frame(&track, track.consumed, (uint8_t)frames);
            assert(frame.size && frame.writes && frame.bytes[2] == (uint8_t)frames);
            for (unsigned i = 0; i < frame.writes; ++i) {
                const unsigned n = track.consumed++;
                assert(frame.due == timestamp(n) && frame.bytes[3] == stream_target(n));
                assert(frame.bytes[4 + 2*i] == stream_reg(n) && frame.bytes[5 + 2*i] == (uint8_t)n);
            }
            ++frames;
        }
    }
    assert(filled && rejected && track.counts[0] == total/3 && track.counts[1] == total/3 && track.counts[2] == total/3);
    assert(timed_free(&track) == TIMED_MAX_WRITES);
    const TimedFrame end = timed_frame(&track, total, (uint8_t)frames);
    assert(end.size == 4 && end.writes == 0 && end.due == track.duration);
    assert(!timed_starved(&track, track.duration, 0));

    track = (TimedPsg){.expected = 100, .received = 64, .consumed = 64, .next_due = 50000, .streaming = true};
    assert(!timed_frame(&track, 64, 0).size);
    assert(!timed_starved(&track, UINT32_MAX - 5, 100));
    assert(!timed_starved(&track, 50099, 100));
    assert(timed_starved(&track, 50100, 100));
}

int main(void) {
    test_stream();
    track = (TimedPsg){.expected = 2, .duration = 1000, .declared_chips = 1 << CHIP_OPN, .streaming = true};
    TimedChunk scc = {.count = 2, .bytes = {
        0, 0, 0, 0, TARGET_SCC_FIRST + 11, 0x8f, 1,
        0, 0, 0, 0, TARGET_SCCI_FIRST + 12, 0xaf, 1
    }};
    assert(!timed_store(&track, &scc, 0, 1000));
    const TimedFrame first_scc = timed_frame(&track, 0, 0);
    const TimedFrame second_scc = timed_frame(&track, 1, 1);
    assert(first_scc.due == 0 && first_scc.writes == 1 && first_scc.bytes[3] == TARGET_SCC_FIRST + 11);
    assert(second_scc.due == 0 && second_scc.writes == 1 && second_scc.bytes[3] == TARGET_SCCI_FIRST + 12);
    track = (TimedPsg){0};
    track.expected = 37;
    track.duration = 20000;
    uint8_t rows[37 * 7] = {0};
    for (unsigned i = 0; i < 37; ++i) rows[7*i + 6] = (uint8_t)i;
    rows[7*33 + 4] = TARGET_OPL3_A;
    rows[7*34 + 4] = TARGET_OPNA_B;
    rows[7*34 + 5] = 0x30;
    rows[7*36] = 1;
    char wire[sizeof rows * 2 + 6];
    encode(wire, rows, sizeof rows);
    wire[11] = 'f';
    assert(timed_append(&track, wire, sizeof wire - 1) && track.received == 0);
    rows[5] = 14;
    encode(wire, rows, sizeof rows);
    assert(timed_append(&track, wire, sizeof wire - 1) && track.received == 0);
    rows[5] = 7;
    encode(wire, rows, sizeof rows);
    assert(!timed_append(&track, wire, sizeof wire - 1) && track.received == 37);
    assert(track.chips == 7 && track.counts[CHIP_AY] == 35 && track.counts[CHIP_OPL3] == 1 &&
           track.counts[CHIP_OPNA] == 1);
    const TimedFrame first = timed_frame(&track, 0, 0);
    assert(first.due == 0 && first.writes == 32 && first.size == 69);
    assert(first.bytes[0] == 0xa5 && first.bytes[1] == 32 && first.bytes[2] == 0);
    assert(first.bytes[3] == TARGET_AY && first.bytes[4] == 7 && first.bytes[5] == 0 &&
           first.bytes[67] == 31 && first.bytes[68] == 0x5a);
    const TimedFrame same = timed_frame(&track, 32, 1);
    assert(same.writes == 1 && same.due == 0 && same.bytes[5] == 32);
    const TimedFrame opl3 = timed_frame(&track, 33, 2);
    const TimedFrame opna = timed_frame(&track, 34, 3);
    const TimedFrame ay = timed_frame(&track, 35, 4);
    assert(opl3.writes == 1 && opl3.due == 0 && opl3.chip == CHIP_OPL3 && opl3.bytes[3] == TARGET_OPL3_A);
    assert(opna.writes == 1 && opna.due == 0 && opna.chip == CHIP_OPNA && opna.bytes[3] == TARGET_OPNA_B);
    assert(ay.writes == 1 && ay.due == 0 && ay.chip == CHIP_AY && ay.bytes[5] == 35);
    const TimedFrame later = timed_frame(&track, 36, 5);
    assert(later.writes == 1 && later.due == 1 && later.bytes[5] == 36);
    const TimedFrame end = timed_frame(&track, 37, 6);
    assert(end.due == 20000 && end.writes == 0 && end.size == 4 && end.bytes[3] == 0x5a);
    assert(!timed_due(UINT32_MAX, UINT32_MAX - 20, 21));
    assert(timed_due(0, UINT32_MAX - 20, 21));
    assert(timed_due(25, UINT32_MAX - 20, 21));

    track = (TimedPsg){.received = 9,
        .at = {10, 10, 10, 20, 20, 20, 30, 30, 30},
        .target = {TARGET_AY, TARGET_OPL3_A, TARGET_OPNA_A,
                   TARGET_OPNA_A, TARGET_OPL3_A, TARGET_AY,
                   TARGET_AY, TARGET_OPL3_A, TARGET_OPNA_A},
        .reg = {8, 0xb0, 0x28, 0x28, 0xb0, 8, 8, 0xb0, 0x28},
        .data = {15, 0x20, 0x10, 0x10, 0x20, 14, 0, 0, 0}};
    assert(timed_final_onset(&track) == 10);
    track.at[0] = 9;
    assert(timed_final_onset(&track) == UINT32_MAX);

    track = (TimedPsg){.expected = 4, .duration = 100};
    uint8_t diagnostics[][7] = {
        {0, 0, 0, 0, TARGET_AUDIO_C2, 0xb0, 0x32},
        {0, 0, 0, 0, TARGET_OPLL_SLOT_FIRST + 6, 0x20, 0x19},
        {0, 0, 0, 0, TARGET_SCCI_SLOT, 0xaf, 1},
        {0, 0, 0, 0, TARGET_OPL3_AUDIO_B, 5, 1}
    };
    char probe_wire[sizeof diagnostics * 2 + 6];
    diagnostics[2][5] = 0xfe;
    encode(probe_wire, &diagnostics[0][0], sizeof diagnostics);
    assert(timed_append(&track, probe_wire, sizeof probe_wire - 1) && !track.received);
    diagnostics[2][5] = 0xaf;
    encode(probe_wire, &diagnostics[0][0], sizeof diagnostics);
    assert(!timed_append(&track, probe_wire, sizeof probe_wire - 1) && track.received == 4);
    assert(track.chips == ((1u << CHIP_AUDIO_C2) | (1u << CHIP_OPLL) | (1u << CHIP_OPN) | (1u << CHIP_OPL3_AUDIO)));
    for (unsigned i = 0; i < 4; ++i) {
        const TimedFrame frame = timed_frame(&track, i, i);
        assert(frame.writes == 1 && frame.bytes[3] == diagnostics[i][4]);
    }
}
