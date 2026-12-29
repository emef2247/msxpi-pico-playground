// SPDX-License-Identifier: MIT
#include "usb_queue.h"
#include <string.h>

static int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int hex_byte(const char *text) {
    const int high = hex_digit(text[0]), low = hex_digit(text[1]);
    return high < 0 || low < 0 ? -1 : high * 16 + low;
}

static uint16_t crc_update(uint16_t crc, uint8_t b) {
    crc ^= (uint16_t)b << 8;
    for (unsigned i = 0; i < 8; ++i)
        crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    return crc;
}

uint16_t psg_crc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < length; ++i) crc = crc_update(crc, data[i]);
    return crc;
}

const char *psg_parse_load(const char *line, size_t length, PsgUsbData *out) {
    if (length < 14 || length > PSG_LOAD_LINE || memcmp(line, "LOAD ", 5) ||
        line[length - 5] != ' ' || (length - 10) % 4)
        return "expected LOAD <register/value hex> <CRC16>";
    const unsigned count = (unsigned)(length - 10) / 4;
    const int crc_hi = hex_byte(line + length - 4), crc_lo = hex_byte(line + length - 2);
    if (crc_hi < 0 || crc_lo < 0) return "invalid CRC16";
    uint16_t crc = 0xffff;
    out->records = count;
    out->blocks = (count + PSG_RECORDS - 1) / PSG_RECORDS;
    for (unsigned b = 0; b < out->blocks; ++b) {
        PsgUsbFrame *frame = &out->frame[b];
        const unsigned left = count - b * PSG_RECORDS;
        const unsigned records = left < PSG_RECORDS ? left : PSG_RECORDS;
        frame->data[0] = PSG_FRAME_MARKER;
        frame->data[1] = (uint8_t)records;
        uint8_t check = (uint8_t)records;
        for (unsigned i = 0; i < records; ++i) {
            const unsigned seq = b * PSG_RECORDS + i;
            const int reg = hex_byte(line + 5 + 4 * seq), value = hex_byte(line + 7 + 4 * seq);
            if (reg < 0 || value < 0) return "invalid register/value hex";
            if (reg > 13) return "PSG registers must be 0 through 13";
            uint8_t *entry = frame->data + 2 + i * PSG_RECORD_BYTES;
            entry[0] = (uint8_t)seq;
            entry[1] = (uint8_t)reg;
            entry[2] = (uint8_t)value;
            check ^= entry[0] ^ entry[1] ^ entry[2];
            crc = crc_update(crc_update(crc, entry[1]), entry[2]);
        }
        frame->size = 3 + records * PSG_RECORD_BYTES;
        frame->data[frame->size - 1] = check;
    }
    if (crc != (uint16_t)(crc_hi * 256 + crc_lo)) return "CRC16 mismatch";
    out->frame[out->blocks].data[0] = PSG_FRAME_MARKER;
    out->frame[out->blocks].data[1] = 0;
    out->frame[out->blocks].data[2] = 0x5a;
    out->frame[out->blocks].size = 3;
    return NULL;
}
