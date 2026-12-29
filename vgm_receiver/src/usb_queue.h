// SPDX-License-Identifier: MIT
#pragma once
#include <stddef.h>
#include <stdint.h>

enum {
    PSG_BLOCKS = 8, PSG_RECORDS = 32, PSG_RECORD_BYTES = 3, PSG_FRAME_MARKER = 0xa5,
    PSG_MAX_WRITES = PSG_BLOCKS * PSG_RECORDS, PSG_LOAD_LINE = 5 + 4 * PSG_MAX_WRITES + 1 + 4,
    PSG_MAX_FRAME = 3 + PSG_RECORDS * PSG_RECORD_BYTES
};

typedef struct {
    uint8_t data[PSG_MAX_FRAME];
    size_t size;
} PsgUsbFrame;

typedef struct {
    PsgUsbFrame frame[PSG_BLOCKS + 1];
    unsigned records, blocks;
} PsgUsbData;
uint16_t psg_crc16(const uint8_t *data, size_t length);

// Returns NULL on success. Input is an entire line without CR/LF.
const char *psg_parse_load(const char *line, size_t length, PsgUsbData *out);
