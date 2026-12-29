// SPDX-License-Identifier: MIT
#include "../src/usb_queue.h"
#include <assert.h>
#include <string.h>

int main(void) {
    PsgUsbData out;
    const char clean[] = "LOAD 073e007001000806 1f7e";
    assert(!psg_parse_load(clean, sizeof clean - 1, &out));
    assert(out.records == 4 && out.blocks == 1);
    const uint8_t data[] = {0xa5, 4, 0, 7, 0x3e, 1, 0, 0x70, 2, 1, 0, 3, 8, 6, 0x42};
    assert(out.frame[0].size == sizeof data && !memcmp(out.frame[0].data, data, sizeof data));
    const uint8_t end[] = {0xa5, 0, 0x5a};
    assert(out.frame[1].size == sizeof end && !memcmp(out.frame[1].data, end, sizeof end));
    const char port[] = "LOAD 0e00 3e00";
    assert(psg_parse_load(port, sizeof port - 1, &out));
    const char damaged[] = "LOAD 073e007001000807 1f7e";
    assert(psg_parse_load(damaged, sizeof damaged - 1, &out));
    assert(psg_parse_load(clean, sizeof clean - 2, &out));
    char full[PSG_LOAD_LINE + 1];
    memcpy(full, "LOAD ", 5);
    memset(full + 5, '0', PSG_MAX_WRITES * 4);
    memcpy(full + 5 + PSG_MAX_WRITES * 4, " 1634", 6); // CRC16 of 512 zero bytes
    assert(!psg_parse_load(full, sizeof full - 1, &out));
    assert(out.records == PSG_MAX_WRITES && out.blocks == PSG_BLOCKS);
    for (unsigned i = 0; i < PSG_BLOCKS; ++i) {
        assert(out.frame[i].size == PSG_MAX_FRAME && out.frame[i].data[1] == PSG_RECORDS);
        assert(out.frame[i].data[2] == i * PSG_RECORDS);
    }
    assert(out.frame[PSG_BLOCKS].size == sizeof end);
}
