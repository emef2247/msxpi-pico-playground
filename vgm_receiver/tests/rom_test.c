// SPDX-License-Identifier: MIT
// Exercise the assembled ROM with synthetic USB FIFO data and BIOS stubs.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <z80ex/z80ex.h>

enum Scenario {
    CLEAN, DUPLICATE, CORRUPT, REORDERED, ABSENT, LEGACY, EMPTY_FIFO, NO_V_KEY,
    USB_CLEAN, USB_CORRUPT, USB_EMPTY, VGM_CLEAN, VGM_BAD_TAIL, VGM_STOP, VGM_BUSY, VGM_OPLL, VGM_AUDIO,
    VGM_OPM, VGM_SCC, VGM_SCCI, VGM_OPNB, VGM_LONG
};
enum Scan { NO_SCAN, SCAN_MOON, SCAN_AUDIO, SCAN_ABSENT, SCAN_CANCEL,
            SCAN_DUAL_OPN, SCAN_OPN_AND_OPNA, SCAN_NO_TIMER, SCAN_NO_SSG, SCAN_STUCK_BUSY,
            SCAN_Y8950_SECOND, SCAN_OPL_LEGACY, SCAN_OPN3, SCAN_OPN3_COMPAT, SCAN_OPL4,
            TRACE_AUDIO, TRACE_MOON, ASSIGN_AUDIO, BULK_SCAN, CORE_SCAN, CORE_CANCEL, CORE_UNEXPANDED };
enum AutoMode { OLD_PICO, AUTO_BOOT, AUTO_RESCAN, AUTO_SHIFT, AUTO_SCC, AUTO_OPM2, AUTO_CORE };
enum OplKind { OPL_NONE, OPL_LEGACY, OPL3_L, OPL4, Y8950 };
enum { REQUEST = 0x10, BEGIN = 0x11, READ_DONE = 0x12, BLOCK_DONE = 0x13, FINISH = 0x14, ABORT = 0x15,
       FIRST_WRITE = 0x16, BAD_FRAME = 0x17, VGM_INFO = 0x18, VGM_START = 0x19, BUSY_TIMEOUT = 0x1a };

typedef struct { uint8_t target, reg, value; } SoundWrite;
enum { LONG_FRAMES = 2049, LONG_WRITES_PER_FRAME = 32 };
static SoundWrite long_write(unsigned index) {
    const unsigned chip = index / LONG_WRITES_PER_FRAME % 7;
    const uint8_t targets[] = {0, 1, 28, 2, 29, 3, 4}, regs[] = {0, 0x40, 0xa0, 0x41, 0xa1, 0x30, 0x31};
    return (SoundWrite){targets[chip], regs[chip], (uint8_t)index};
}
typedef struct {
    uint8_t reg, ssg, timer_hi, timer_lo;
    unsigned overflow_at, timer_writes;
} OpnProbe;
typedef struct {
    uint8_t address, timer, status, waveform, level;
    unsigned accesses, key_ons, tone_waveforms;
    bool pcm_active;
} OplProbe;
static const SoundWrite layered[] = {
    {0,7,0xbe}, {0,0,0x40}, {2,5,1}, {3,0x28,0x10}, {1,0xb0,0x31}, {4,0xb4,0xc0}, {0,0,0x50}
};
static const unsigned starts[] = {0, 2, 3, 4, 5, 6, 7};
static const SoundWrite opll[] = {{7, 0x20, 0x19}, {14, 0x20, 0x18}, {15, 0x20, 0x1b}};
static const SoundWrite core_opll[] = {{7, 0x20, 0x19}, {16, 0x20, 0x18}, {16, 0x21, 0x1b}};
static const SoundWrite dual_opm[] = {{87,0x28,0x49},{88,0x28,0x59},{87,8,0x78}};
static const SoundWrite dual_scc[] = {{47,0,0x12},{47,0x8f,1},{68,0,0x34},{47,1,0x42}};
static const unsigned scc_starts[] = {0,2,3,4};
static const SoundWrite y8950[] = {{6, 0xb0, 0x32}, {6, 0xb0, 0x12}, {6, 0x43, 0x10}};
static const SoundWrite slot_tones[][3] = {
    {{32, 0x20, 0xc7}, {32, 8, 0x78}, {32, 8, 0}},
    {{33, 0, 0x5a}, {33, 0x8f, 1}, {33, 0x8f, 0}},
    {{34, 0, 0x5a}, {34, 0xaf, 1}, {34, 0xaf, 0}},
    {{35, 0, 0x69}, {35, 8, 10}, {35, 8, 0}},
};

typedef struct {
    uint8_t mem[65536], psg[16], frame[99], reg;
    unsigned selected, requested, received, next, writes, aborted, finished;
    unsigned phase, cycles, at, read_cycles, psg_cycles, frame_size;
    unsigned ready_at, first_writes, bad_frames;
    unsigned busy_timeouts, profile_bytes, profile_retries, profile_headers, profile_acks, profile_polls;
    bool profile, profile_select;
    bool direct, stuck;
    uint8_t opm_keyoffs[2];
    bool scc_on[2], scci_on, scci_mode;
    uint8_t scc_wave[2], scci_wave;
    enum AutoMode auto_mode;
    bool auto_select, auto_live;
    uint8_t mailbox;
    unsigned scans, polls, core_announcements;
    uint8_t primary, secondary;
    unsigned maps, restores, secondary_writes, direct_writes;
    enum Scan scan;
    unsigned keys, scan_accesses;
    OpnProbe opn[2];
    OplProbe opl[3];
    uint8_t moon_upper_reg, moon_mode, wave_reg, pcm_level;
    bool pcm_playing;
    uint8_t fm_regs[7], opll_reg[3], gates[2], assigned;
    uint8_t cart_regs[256], cart_reg;
    bool cart_bank_open, cart_scci;
    uint8_t inventory[26];
    unsigned inventory_count;
    bool inventory_active;
    SoundWrite timed_writes[12];
    enum Scenario scenario;
    char screen[4096];
    bool repeat;
    unsigned repeated;
    size_t screen_len;
} Machine;

static uint8_t initial_primary(enum AutoMode mode) {
    return mode == AUTO_SCC ? 0xf4 : 0xe4;
}

static bool opn_present(enum Scan scan, unsigned bank) {
    return bank == 0 ? scan >= SCAN_DUAL_OPN && scan <= SCAN_STUCK_BUSY :
                       scan == SCAN_DUAL_OPN || scan == SCAN_MOON || scan == SCAN_OPN_AND_OPNA ||
                       scan == SCAN_OPN3 || scan == SCAN_OPN3_COMPAT || scan == BULK_SCAN;
}

static enum OplKind opl_kind(enum Scan scan, unsigned bank) {
    if (scan == SCAN_MOON || scan == BULK_SCAN) return bank == 2 ? OPL3_L : bank == 0 ? Y8950 : OPL_NONE;
    if (scan == SCAN_AUDIO && bank == 0) return OPL3_L;
    if (scan == SCAN_Y8950_SECOND && bank == 1) return Y8950;
    if ((scan == SCAN_OPL4 || scan == TRACE_MOON) && bank == 2) return OPL4;
    if (scan == TRACE_AUDIO && bank == 0) return Y8950;
    if (scan == ASSIGN_AUDIO && bank == 1) return Y8950;
    if (scan == SCAN_OPL_LEGACY && bank == 0) return OPL_LEGACY;
    return OPL_NONE;
}

static void write_timed(Machine *m, unsigned target, uint8_t reg, uint8_t val) {
    if (m->phase != 2) return;
    if (m->scenario == VGM_LONG) {
        const SoundWrite expected = long_write(m->writes++);
        assert(target == expected.target && reg == expected.reg && val == expected.value);
        return;
    }
    assert(m->writes < sizeof m->timed_writes / sizeof m->timed_writes[0]);
    m->timed_writes[m->writes++] = (SoundWrite){target, reg, val};
}

static Z80EX_BYTE memory_read(Z80EX_CONTEXT *cpu, Z80EX_WORD addr, int fetch, void *arg) {
    Machine *m = arg;
    if (m->primary != initial_primary(m->auto_mode)) {
        assert(!z80ex_get_reg(cpu, regIFF1));
        if (addr == 0xffff) {
            assert(m->primary >> 6 == 2 || (m->scenario==VGM_OPLL && m->primary >> 6 == 1));
            return (uint8_t)~m->secondary;
        }
        if (addr == 0x3ff1) {
            assert(m->phase == 2);
            return m->stuck && m->direct_writes ? 0x80 : 0;
        }
        if (fetch || m->primary >> 6 != 3) {
            const bool page1_writer = (m->scenario==VGM_OPLL || m->scenario==VGM_OPNB) &&
                                       m->primary >> 6 == 3 && addr>=0xc400 && addr<0xc480;
            assert(page1_writer || (addr >= 0x4000 && addr < 0x8000));
        }
    }
    if (fetch && addr == 0xa2 && m->screen_len + 1 < sizeof m->screen)
        m->screen[m->screen_len++] = z80ex_get_reg(cpu, regAF) >> 8;
    if (fetch && addr == 0x141 && m->auto_mode != OLD_PICO) {
        const unsigned row = z80ex_get_reg(cpu, regAF) >> 8;
        z80ex_set_reg(cpu, regAF, row == 6 && m->auto_mode != AUTO_SHIFT ? 0x100 : 0);
        return 0xc9;
    }
    if (fetch && addr == 0x9c) {
        assert(m->auto_mode == AUTO_BOOT || m->auto_mode == AUTO_RESCAN || m->auto_mode == AUTO_SCC ||
               m->auto_mode == AUTO_OPM2 || m->auto_mode == AUTO_CORE);
        // Mirror the actual Pico: OUT (40h),0 clears AUTO until a new 6Bh/69h handshake.
        assert(m->auto_live);
        const bool done = m->finished && (m->repeated || m->auto_mode == AUTO_SCC ||
                                         m->auto_mode == AUTO_OPM2 || m->auto_mode == AUTO_CORE);
        z80ex_set_reg(cpu, regAF, done || m->bad_frames || m->aborted ? 0 : 0x40);
        return 0xc9;
    }
    if (fetch && addr == 0x9f) {
        if (m->auto_mode == AUTO_BOOT || m->auto_mode == AUTO_RESCAN) assert(m->finished && m->repeated);
        int key = m->scenario >= VGM_CLEAN ? 'P' : m->scenario >= USB_CLEAN ? 'U' : 'D';
        if (m->scenario == ABSENT || m->scenario == LEGACY) key = 27;
        if (!m->scan && m->scenario == VGM_OPLL && m->keys++ == 0) key = 'L';
        if (!m->scan && m->scenario >= VGM_OPM && m->scenario <= VGM_OPNB && m->keys < 4) {
            const char choice[] = {'S', "OCIN"[m->scenario - VGM_OPM], '3', 'Y'};
            key = choice[m->keys++];
        }
        if (m->scan) {
            if (m->keys == 0) key = m->scan == BULK_SCAN ? 'B' : m->scan == ASSIGN_AUDIO ? 'A' : m->scan >= TRACE_AUDIO ? 'I' : 'C';
            if (m->keys == 1) key = m->scan == ASSIGN_AUDIO ? '2' : m->scan == TRACE_AUDIO ? '0' :
                                   m->scan == TRACE_MOON ? '4' : m->scan == SCAN_CANCEL ? 'N' : 'Y';
            if (m->scan == ASSIGN_AUDIO && m->keys >= 2 && m->keys <= 4)
                key = "21Y"[m->keys - 2];
            if (m->scan == CORE_SCAN && m->keys < 5) key = "K1YBY"[m->keys];
            if (m->scan == CORE_CANCEL && m->keys < 5) key = "K1NBY"[m->keys];
            if (m->scan == CORE_UNEXPANDED && m->keys < 4) key = "K3BY"[m->keys];
            ++m->keys;
        }
        if (m->scenario>=VGM_CLEAN && (m->finished || m->aborted || m->bad_frames || m->busy_timeouts)) {
            key=27;
            if (m->repeat && m->finished && !m->repeated) {
                ++m->repeated;
                m->requested=m->received=m->writes=m->finished=m->first_writes=0;
                key = 'P';
            }
        }
        z80ex_set_reg(cpu, regAF, key << 8);
    }
    if (fetch && (addr == 0x000c || addr == 0x0014)) {
        const uint8_t slot = z80ex_get_reg(cpu, regAF) >> 8;
        const uint16_t hl = z80ex_get_reg(cpu, regHL);
        const uint8_t value = z80ex_get_reg(cpu, regDE);
        if (m->auto_mode == AUTO_SCC && (slot == 0x82 || slot == 0x86) && hl >= 0x9000 && hl < 0xc000) {
            const bool second = slot == 0x86;
            if (addr == 0x000c) {
                const uint8_t result = hl == 0x9800 && m->scc_on[second] ? m->scc_wave[second] :
                                       second && hl == 0xb800 && m->scci_on ? m->scci_wave : 0xff;
                z80ex_set_reg(cpu, regAF, result << 8);
            } else if (hl == 0x9000) {
                m->scc_on[second] = value == 0x3f;
            } else if (second && hl == 0xbffe) {
                m->scci_mode = value == 0x20;
            } else if (second && hl == 0xb000) {
                m->scci_on = m->scci_mode && value == 0x80;
            } else if (second && m->scci_on && hl >= 0xb800 && hl < 0xb900) {
                if (hl == 0xb800) m->scci_wave = value;
                assert(m->phase != 2);
                write_timed(m,68,hl & 0xff,value);
            } else if (m->scc_on[second] && hl >= 0x9800 && hl < 0x9900) {
                if (hl == 0x9800) m->scc_wave[second] = value;
                assert(m->phase != 2);
                write_timed(m,47,hl & 0xff,value);
            }
            return 0xc9;
        }
        if (m->auto_mode == AUTO_SCC && hl >= 0x9000 && hl < 0xc000) {
            if (addr == 0x000c) z80ex_set_reg(cpu, regAF, 0xff00);
            return 0xc9;
        }
        if (hl == 0x3ff0 || hl == 0x3ff1)
            assert(!m->direct || m->phase != 2 || m->repeated);
        if (addr == 0x000c) {
            uint8_t result = 0xff;
            if (m->scan == BULK_SCAN) {
                if (slot==0x89 && hl>=0x4018 && hl<=0x401f)
                    result="PAC2OPLL"[hl-0x4018];
                if ((slot==0x86 || (m->auto_mode==AUTO_OPM2 && slot==0x82)) && hl>=0x0080 && hl<=0x0085) result="MCHFM0"[hl-0x0080];
                if (m->scan==BULK_SCAN && (slot==0x86 || (m->auto_mode==AUTO_OPM2 && slot==0x82)) && hl==0x3ff1)
                    result=m->cart_regs[0x14]==0x0a ? 2 : 0;
            }
            if (m->scenario == VGM_OPLL) {
                if (slot == 0 && hl >= 0x401c && hl <= 0x401f) result = "OPLL"[hl - 0x401c];
                if (m->scan==CORE_SCAN && slot==0x89 && hl==0x7ff6) result=m->gates[0];
                if (!m->scan && (slot == 0x81 || slot == 0x85)) {
                    if (hl >= 0x4018 && hl <= 0x401f) result = "PAC2OPLL"[hl - 0x4018];
                    if (hl == 0x7ff6) result = m->gates[slot == 0x85];
                }
            }
            if (!m->scan && m->scenario >= VGM_OPM && m->scenario <= VGM_OPNB) {
                assert(slot == 3);
                if (hl == 0x3ff1) result = m->cart_regs[0x14] == 0x0a ? 2 : 0;
                if (hl == 0x7c01 && m->cart_bank_open)
                    result = m->cart_reg == 0xff ? 1 : m->cart_regs[m->cart_reg];
                if ((hl == 0x9800 || hl == 0xb800) && m->cart_bank_open) result = m->cart_regs[0];
            }
            z80ex_set_reg(cpu, regAF, result << 8);
        } else if (m->scan == BULK_SCAN && (slot==0x86 || (m->auto_mode==AUTO_OPM2 && slot==0x82)) && (hl==0x3ff0 || hl==0x3ff1)) {
            if (hl==0x3ff0) m->cart_reg=value;
            else {
                m->cart_regs[m->cart_reg]=value;
                if (m->auto_mode==AUTO_OPM2 && m->finished && m->cart_reg==8)
                    m->opm_keyoffs[slot==0x86] |= 1u << (value&7);
                write_timed(m,32,m->cart_reg,value);
            }
        } else if (m->scan == ASSIGN_AUDIO) {
            assert(slot == 0x86 && hl == 0x7fff && value == 2);
            m->assigned = value;
        } else if (m->scenario >= VGM_OPM) {
            assert(slot == 3);
            if (hl == 0x3ff0 || hl == 0x7c00) m->cart_reg = value;
            else if (hl == 0x3ff1 || hl == 0x7c01) {
                if (hl == 0x7c01) assert(m->cart_bank_open);
                m->cart_regs[m->cart_reg] = value;
                write_timed(m, hl == 0x3ff1 ? 32 : 35, m->cart_reg, value);
            } else if (hl == 0xbffe) {
                m->cart_scci = value == 0x20;
            } else if (hl == 0x7000 || hl == 0x9000 || hl == 0xb000) {
                if (hl == 0xb000 && value) assert(m->cart_scci);
                m->cart_bank_open = value != 0;
            } else {
                assert(m->cart_bank_open && (hl >> 8) == (m->cart_scci ? 0xb8 : 0x98));
                m->cart_regs[hl & 255] = value;
                write_timed(m, m->cart_scci ? 34 : 33, hl & 255, value);
            }
        } else {
            assert(m->scenario == VGM_OPLL &&
                   (m->scan==CORE_SCAN ? slot==0x89 : (slot==0x81 || slot==0x85)));
            const unsigned index = (slot == 0x85);
            if (hl == 0x7ff6) m->gates[index] = value;
            else if (hl == 0x7ff4) m->opll_reg[index + 1] = value;
            else {
                assert(hl == 0x7ff5 && !(m->gates[index] & 1));
                write_timed(m, m->scan==CORE_SCAN ? 16 : 14 + index, m->opll_reg[index + 1], value);
            }
        }
    }
    return m->mem[addr];
}

static void memory_write(Z80EX_CONTEXT *cpu, Z80EX_WORD addr, Z80EX_BYTE val, void *arg) {
    (void)cpu;
    Machine *m = arg;
    if (m->primary >> 6 != 3) {
        assert(addr == 0xffff && (m->primary >> 6 == 2 || (m->scenario==VGM_OPLL && m->primary >> 6 == 1)));
        m->secondary = val;
        ++m->secondary_writes;
        return;
    }
    if (m->primary != 0xe4 && (addr == 0x3ff0 || addr == 0x3ff1)) {
        assert(m->phase == 2 && m->direct);
        if (m->auto_mode == AUTO_OPM2) assert(m->primary == 0xe6 && (m->secondary & 0xfe) == 0xa8);
        else if (m->scan == BULK_SCAN) assert(m->primary == 0xe6 && m->secondary == 0xa9);
        else assert(m->primary == 0xe7 && m->secondary == 0xaa);
        if (addr == 0x3ff0) m->cart_reg = val;
        else {
            ++m->direct_writes;
            write_timed(m, m->auto_mode==AUTO_OPM2 ? 87 + (m->secondary & 1) : 32, m->cart_reg, val);
        }
        return;
    }
    if (m->phase==2) {
        if (m->scenario==VGM_OPLL && (addr==0x7ff4 || addr==0x7ff5)) {
            assert(!z80ex_get_reg(cpu, regIFF1) && ((m->primary>>2)&3)==1);
            const unsigned subslot=(m->secondary>>2)&3;
            const bool core=m->scan==CORE_SCAN;
            assert(core ? subslot==2 : subslot<2);
            const unsigned index=core?0:subslot;
            if (addr==0x7ff4) m->opll_reg[index+1]=val;
            else {
                assert(!(m->gates[index]&1));
                write_timed(m,core?16:14+index,m->opll_reg[index+1],val);
                ++m->direct_writes;
            }
            return;
        }
        if (m->scenario==VGM_OPNB && (addr==0x7c00 || addr==0x7c01)) {
            assert(!z80ex_get_reg(cpu, regIFF1) && ((m->primary>>2)&3)==3 && m->cart_bank_open);
            if (addr==0x7c00) m->cart_reg=val;
            else {
                m->cart_regs[m->cart_reg]=val;
                write_timed(m,35,m->cart_reg,val);
                ++m->direct_writes;
            }
            return;
        }
    }
    if ((m->scenario == VGM_SCC || m->scenario == VGM_SCCI) && m->phase == 2 &&
        m->primary != initial_primary(m->auto_mode) && addr >= 0x8000 && addr < 0xc000) {
        assert(!z80ex_get_reg(cpu, regIFF1) && ((m->primary >> 4) & 3) == 3);
        assert(m->cart_bank_open && (addr >> 8) == (m->scenario == VGM_SCCI ? 0xb8 : 0x98));
        m->cart_regs[addr & 255] = val;
        write_timed(m, m->scenario == VGM_SCCI ? 34 : 33, addr & 255, val);
        ++m->direct_writes;
        return;
    }
    if (m->auto_mode == AUTO_SCC && m->phase == 2 && addr >= 0x8000 && addr < 0xc000) {
        assert(!z80ex_get_reg(cpu, regIFF1) && ((m->primary >> 4) & 3) == 2);
        const unsigned subslot = (m->secondary >> 4) & 3;
        if (addr >= 0x9800 && addr < 0x9900) {
            assert(subslot == 0 && m->scc_on[0]);
            write_timed(m,47,addr & 0xff,val);
        } else {
            assert(addr >= 0xb800 && addr < 0xb900 && subslot == 1 && m->scci_on);
            write_timed(m,68,addr & 0xff,val);
        }
        ++m->direct_writes;
        return;
    }
    m->mem[addr] = val;
}

static Z80EX_BYTE port_read(Z80EX_CONTEXT *cpu, Z80EX_WORD port, void *arg) {
    (void)cpu;
    Machine *m = arg;
    const unsigned low = port & 0xff;
    if (low == 0xa8) return m->primary;
    if (m->scan && low >= 0x12 && low <= 0x15) {
        assert(port == low);
        const unsigned bank = (low - 0x12) / 2;
        const OpnProbe *chip = &m->opn[bank];
        if (!opn_present(m->scan, bank)) return 0xff;
        if (!(low & 1)) {
            if (!bank && m->scan == SCAN_STUCK_BUSY) return 0x80;
            return chip->overflow_at && m->cycles >= chip->overflow_at ? 1 : 0;
        }
        if (bank && chip->reg == 0xff) {
            if (m->scan == SCAN_OPN3) return 2;
            if (m->scan == SCAN_MOON || m->scan == SCAN_OPN_AND_OPNA || m->scan == SCAN_OPN3_COMPAT || m->scan == BULK_SCAN) return 1;
        }
        if (chip->reg == 0 && m->scan != SCAN_NO_SSG) return chip->ssg;
        return 0xff;
    }
    switch (port & 0xff) {
        case 0x40: return m->selected && m->scenario != ABSENT ? 0x96 : 0xff;
        case 0x41: return m->scenario == LEGACY ? 0x85 : 0xb8;
        case 0x14:
            if (m->profile && m->phase == 2 && (m->requested == 3 || m->requested == 5))
                return ++m->profile_polls <= 2 ? 0x80 : 0;
            return (m->scenario == VGM_BUSY && m->phase == 2 && m->requested == 3) ? 0x80 : 0;
        case 0x16: return m->pcm_playing ? 0x20 : 0;
        case 0x7f:
            return opl_kind(m->scan, 2) == OPL4 && m->moon_mode == 3 && m->wave_reg == 2 ? 0x20 : 0xff;
        case 0xc0: case 0xc1: case 0xc2: case 0xc3: case 0xc4: case 0xc5: {
            const unsigned bank = (low - 0xc0) / 2;
            const enum OplKind kind = opl_kind(m->scan, bank);
            const OplProbe *chip = &m->opl[bank];
            if (m->scan == ASSIGN_AUDIO && !m->assigned) return 0xff;
            if (kind == OPL_NONE) return 0xff;
            if (!(low & 1)) return chip->status | (chip->pcm_active ? 1 : 0);
            return kind == OPL3_L && chip->address == 2 ? chip->timer : 0xff;
        }
        case 0x42:
            if (m->mailbox) {
                const uint8_t reply = m->mailbox;
                m->mailbox = 0;
                return reply;
            }
            if (m->cycles < m->ready_at || m->next >= m->frame_size) return 0;
            if (m->scenario >= VGM_CLEAN && m->requested && m->next == 0 && m->frame[1] >= 1 && m->frame[1] <= 32) {
                m->phase = 2;
                m->at = m->cycles;
            }
            return m->frame[m->next++];
        case 0xa2: return m->psg[m->reg];
        default: return 0xff;
    }
}

static void port_write(Z80EX_CONTEXT *cpu, Z80EX_WORD port, Z80EX_BYTE val, void *arg) {
    (void)cpu;
    Machine *m = arg;
    const unsigned low = port & 0xff;
    if (low == 0xa8) {
        assert(m->phase == 2 && !z80ex_get_reg(cpu, regIFF1));
        const unsigned preserved = (m->auto_mode == AUTO_SCC || m->scenario == VGM_SCC ||
                                    m->scenario == VGM_SCCI) ? 0x0f :
                                    (m->scenario==VGM_OPLL || m->scenario==VGM_OPNB) ? 0x33 : 0x3c;
        assert((val & preserved) == (m->primary & preserved));
        if (m->primary == initial_primary(m->auto_mode)) ++m->maps;
        if (val == initial_primary(m->auto_mode)) ++m->restores;
        m->primary = val;
        return;
    }
    if (m->scan && (low == 0xc6 || low == 0xc7)) {
        if (low == 0xc6) m->moon_upper_reg = val;
        else {
            assert(m->moon_upper_reg == 5);
            m->moon_mode = val;
        }
        return;
    }
    if (m->scan && low == 0x7e) {
        m->wave_reg = val;
        return;
    }
    if (m->scan && (low == 0x16 || low == 0x17)) {
        if (low == 0x16) m->fm_regs[4] = val;
        else if (m->fm_regs[4] == 0x0b) m->pcm_level = val;
        else if (m->fm_regs[4] == 0) {
            if (val == 0x80) assert(!m->pcm_level);
            m->pcm_playing = val == 0x80 && m->scan != SCAN_OPN3_COMPAT;
        }
        return;
    }
    if (m->scan && low >= 0x12 && low <= 0x15) {
        assert(port == low);
        ++m->scan_accesses;
        const unsigned bank = (low - 0x12) / 2;
        if (!opn_present(m->scan, bank)) return;
        OpnProbe *chip = &m->opn[bank];
        if (!(low & 1)) chip->reg = val;
        else if (chip->reg == 0) chip->ssg = val;
        else if (chip->reg == 0x24) chip->timer_hi = val;
        else if (chip->reg == 0x25) chip->timer_lo = val;
        else if (chip->reg == 0x27) {
            ++chip->timer_writes;
            if (val == 0x30) chip->overflow_at = 0;
            if (val == 5 && chip->timer_hi == 0xff && chip->timer_lo == 3 && m->scan != SCAN_NO_TIMER)
                chip->overflow_at = m->cycles + 128;
        }
        return;
    }
    if (m->scan && low >= 0xc0 && low <= 0xc5) {
        ++m->scan_accesses;
        const unsigned bank = (low - 0xc0) / 2;
        const enum OplKind kind = opl_kind(m->scan, bank);
        OplProbe *chip = &m->opl[bank];
        ++chip->accesses;
        if (kind == OPL_NONE) return;
        if (!(low & 1)) chip->address = val;
        else if (chip->address == 2) chip->timer = val;
        else if (chip->address == 4) chip->status = val == 0x21 ? 0xc0 : 0;
        else if (chip->address == 0x12) chip->level = val;
        else if (chip->address == 7 && kind == Y8950) {
            assert(val == 0x80 || val == 0 || val == 1);
            if (val == 0x80) assert(chip->level == 0);
            chip->pcm_active = val == 0x80;
        } else if (chip->address == 0xe3) chip->waveform = val;
        else if (chip->address == 0xb0 && (val & 0x20)) {
            chip->tone_waveforms = (chip->tone_waveforms << 4) | chip->waveform;
            ++chip->key_ons;
        }
        return;
    }
    switch (port & 0xff) {
        case 0x40:
            if (val == 0x6a) m->profile_select = true;
            if (val != 0x69 && val != 0x6a) m->auto_live = false;
            if (m->auto_select && val == 0x69) {
                m->mailbox = 0x5a;
                m->auto_live = true;
            }
            m->auto_select = val == 0x6b && m->auto_mode != OLD_PICO;
            m->selected = val == 0x69;
            break;
        case 0xa0: m->reg = val & 15; break;
        case 0x7c: m->opll_reg[0] = val; break;
        case 0x7d:
            assert(!(m->gates[0] & 1) && !(m->gates[1] & 1));
            write_timed(m, 7, m->opll_reg[0], val);
            break;
        case 0xc0: case 0xc2: m->fm_regs[5 + (low - 0xc0) / 2] = val; break;
        case 0xc1: case 0xc3: {
            const unsigned target = 5 + (low - 0xc1) / 2;
            write_timed(m, m->scenario == VGM_LONG ? 28 + (target - 5) : target, m->fm_regs[target], val);
            break;
        }
        case 0xa1:
            m->psg[m->reg] = val;
            if (m->scenario == VGM_LONG) {
                write_timed(m, 0, m->reg, val);
                break;
            }
            if (m->phase == 2) {
                if (m->scenario >= VGM_CLEAN)
                    m->timed_writes[m->writes] = (SoundWrite){0, m->reg, val};
                if (m->scenario < USB_CLEAN) {
                    assert(m->reg == 0 && val >= 0x40 && val <= 0x7f);
                } else if (m->reg == 7) {
                    assert(val == 0x7e); // previous I/O directions preserved
                } else {
                    assert(m->reg == 0 && val >= 0x40 && val <= 0x7f);
                }
                ++m->writes;
            }
            break;
        case 0xc4: m->fm_regs[1] = val; break;
        case 0xc6: m->fm_regs[2] = val; break;
        case 0x14: m->fm_regs[3] = val; break;
        case 0x16: m->fm_regs[4] = val; break;
        case 0xc5: case 0xc7: case 0x15: case 0x17: {
            const unsigned low = port & 0xff;
            const unsigned target = low >= 0xc5 ? 1 + (low - 0xc5) / 2 : 3 + (low - 0x15) / 2;
            write_timed(m, target, m->fm_regs[target], val);
            break;
        }
        case 0x43:
            assert(m->selected);
            if (m->profile_bytes) {
                if (m->profile_bytes == 2) m->profile_retries += val;
                else m->profile_retries += val * 256u;
                --m->profile_bytes;
                break;
            }
            if (m->inventory_active) {
                m->inventory[m->inventory_count++]=val;
                if (m->inventory_count==sizeof m->inventory) m->inventory_active=false;
                break;
            }
            if (val == 0x24) {
                ++m->core_announcements;
                break;
            }
            if (val == 0x20) {
                assert(m->auto_live);
                assert(m->auto_mode == AUTO_BOOT || m->auto_mode == AUTO_RESCAN || m->auto_mode == AUTO_SCC ||
                       m->auto_mode == AUTO_OPM2 || m->auto_mode == AUTO_CORE);
                assert(m->scans && !m->mailbox && !m->phase);
                ++m->polls;
                if (m->polls == 1) m->mailbox = m->auto_mode==AUTO_CORE ? 0 : 0x5a;
                else if (m->auto_mode == AUTO_RESCAN && m->scans == 1) m->mailbox = 0x42;
                else if (m->auto_mode == AUTO_SCC && m->scans == 1) m->mailbox = 0x47;
                else if (m->auto_mode == AUTO_CORE && m->scans == 1) m->mailbox = 0x61;
                else {
                    if (m->finished) {
                        assert(!m->repeated && m->writes == 3);
                        assert(!memcmp(m->timed_writes, slot_tones[0], sizeof opll));
                        ++m->repeated;
                        m->requested=m->received=m->writes=m->finished=m->first_writes=0;
                    }
                    m->mailbox = 0x50;
                }
                break;
            }
            if (val==0x1b || val==0x21 || val==0x61) {
                assert(val==0x1b || (val==0x21 && m->auto_mode==AUTO_SCC && m->scans==1) ||
                       (val==0x61 && m->auto_mode==AUTO_CORE && m->scans==1 && m->core_announcements==1));
                if (m->auto_mode==AUTO_CORE && val==0x61) assert(m->inventory[5+8]==0);
                ++m->scans;
                m->inventory_count=0;
                m->inventory_active=true;
                break;
            }
            switch (val) {
                case REQUEST:
                    assert(m->next == m->frame_size &&
                           m->requested < (m->scenario == VGM_LONG ? LONG_FRAMES + 1 : 8));
                    ++m->requested;
                    if (m->scenario == EMPTY_FIFO || m->scenario == USB_EMPTY) break;
                    m->frame[0] = 0xa5;
                    if (m->scenario == VGM_LONG) {
                        const unsigned group = m->requested - 1;
                        const unsigned count = group < LONG_FRAMES ? LONG_WRITES_PER_FRAME : 0;
                        const unsigned start = group * LONG_WRITES_PER_FRAME;
                        m->frame[1] = (uint8_t)count;
                        m->frame[2] = (uint8_t)group;
                        if (count) {
                            m->frame[3] = long_write(start).target;
                            for (unsigned i = 0; i < count; ++i) {
                                const SoundWrite row = long_write(start + i);
                                m->frame[4 + 2*i] = row.reg;
                                m->frame[5 + 2*i] = row.value;
                            }
                        }
                        m->frame_size = count ? 5 + 2*count : 4;
                        m->frame[m->frame_size - 1] = 0x5a;
                        m->ready_at = m->cycles + 100;
                        m->next = 0;
                        break;
                    }
                    if (m->scenario >= VGM_CLEAN) {
                        const bool extra = m->scenario >= VGM_OPLL;
                        const SoundWrite *rows = m->scenario >= VGM_OPM ? slot_tones[m->scenario - VGM_OPM] :
                                                 m->scenario == VGM_OPLL ? (m->scan==CORE_SCAN ? core_opll : opll) :
                                                 m->scenario == VGM_AUDIO ? y8950 : layered;
                        static const SoundWrite psg_only[] = {{0,0,0x40},{0,0,0x41},{0,0,0x42}};
                        if ((m->auto_mode == AUTO_BOOT || m->auto_mode == AUTO_RESCAN) && m->repeated)
                            rows = psg_only;
                        if (m->auto_mode == AUTO_SCC) rows = dual_scc;
                        if (m->auto_mode == AUTO_OPM2) rows = dual_opm;
                        const bool grouped = m->direct && m->auto_mode!=AUTO_OPM2;
                        const unsigned group = m->requested - 1;
                        const unsigned frames = m->auto_mode == AUTO_SCC ? 3 : grouped ? 1 : extra ? 3 : sizeof starts / sizeof starts[0] - 1;
                        const bool stop = m->scenario == VGM_STOP && (m->auto_mode != AUTO_SCC || group > 0);
                        const unsigned n = group >= frames ? 0 : m->auto_mode == AUTO_SCC ? scc_starts[group + 1] - scc_starts[group] :
                                           grouped ? 3 : extra ? 1 : starts[group + 1] - starts[group];
                        const unsigned start = m->auto_mode == AUTO_SCC ? scc_starts[group] : extra ? group : starts[group];
                        m->frame[1] = stop ? 0xff : n;
                        m->frame[2] = group;
                        if (n) {
                            m->frame[3] = rows[start].target | (m->profile && m->profile_select ? 0x80 : 0);
                            m->profile_polls = 0;
                            for (unsigned i = 0; i < n; ++i) {
                                const SoundWrite row = rows[start + i];
                                m->frame[4 + 2*i] = row.reg;
                                m->frame[5 + 2*i] = row.value;
                            }
                        }
                        m->frame_size = stop ? 3 : n ? 5 + 2*n : 4;
                        m->frame[m->frame_size - 1] = m->scenario == VGM_BAD_TAIL || (m->auto_mode == AUTO_SCC && m->stuck) ? 0 : 0x5a;
                        m->next = 0;
                        m->ready_at = m->cycles + 4096 * m->requested;
                        break;
                    }
                    if (m->scenario >= USB_CLEAN) {
                        const unsigned count = m->requested == 1 ? 32 : m->requested == 2 ? 3 : 0;
                        uint8_t check = count ? count : 0x5a;
                        m->frame[1] = count;
                        for (unsigned i = 0; i < count; ++i) {
                            unsigned seq = (m->requested - 1) * 32 + i;
                            const uint8_t reg = seq == 0 ? 7 : 0, value = seq == 0 ? 0xbe : 0x40 + seq;
                            m->frame[2+3*i] = seq;
                            m->frame[3+3*i] = reg;
                            m->frame[4+3*i] = value;
                            check ^= seq ^ reg ^ value;
                        }
                        if (m->scenario == USB_CORRUPT && m->requested == 2) check ^= 1;
                        m->frame[2+3*count] = check;
                        m->frame_size = 3+3*count;
                        m->next = 0;
                        break;
                    }
                    m->frame_size = 97;
                    for (unsigned i = 0; i < 32; ++i) {
                        unsigned seq = (m->requested - 1) * 32 + i;
                        if (m->requested == 1 && m->scenario == DUPLICATE && i == 1) seq = 0;
                        if (m->requested == 1 && m->scenario == REORDERED && i < 2) seq = 1 - i;
                        m->frame[3*i+1] = seq;
                        m->frame[3*i+2] = (m->requested == 1 && i == 1 && m->scenario == CORRUPT) ? 14 : 0;
                        m->frame[3*i+3] = 0x40 | (seq & 0x3f);
                    }
                    m->next = 0;
                    break;
                case BEGIN:
                    assert(m->next == (m->scenario >= USB_CLEAN ? 2 : 1) && m->phase == 0);
                    m->phase = 1; m->at = m->cycles;
                    break;
                case READ_DONE:
                    assert(m->next == m->frame_size && m->phase == 1);
                    m->phase = 2; m->read_cycles += m->cycles - m->at; m->at = m->cycles;
                    break;
                case 0x1e:
                    assert(m->profile && m->next == 4);
                    ++m->profile_headers;
                    break;
                case 0x1d:
                    assert(m->profile && m->next == m->frame_size - 1);
                    m->profile_bytes = 2;
                    break;
                case 0x1f:
                    assert(m->profile && m->next == m->frame_size - 1);
                    ++m->profile_acks;
                    break;
                case BLOCK_DONE:
                    assert(m->phase == 2);
                    if (m->auto_mode == AUTO_SCC) assert(m->primary == initial_primary(m->auto_mode) && m->secondary == 0xaa);
                    m->phase = 0; m->psg_cycles += m->cycles - m->at; ++m->received;
                    break;
                case FINISH: ++m->finished; break;
                case ABORT: ++m->aborted; m->phase = 0; break;
                case FIRST_WRITE:
                    assert(m->scenario >= VGM_CLEAN && m->phase == 2 && m->cycles >= m->ready_at);
                    ++m->first_writes;
                    break;
                case BAD_FRAME:
                    if (m->auto_mode == AUTO_SCC) assert(m->primary == initial_primary(m->auto_mode) && m->secondary == 0xaa);
                    ++m->bad_frames; m->phase = 0; break;
                case BUSY_TIMEOUT: ++m->busy_timeouts; m->phase = 0; break;
                case VGM_INFO:
                    assert(m->scenario >= VGM_CLEAN && m->requested == 0);
                    m->frame[0] = 0xa5;
                    m->frame[1] = m->scenario == VGM_LONG ? 0x87 : m->scenario >= VGM_OPM ? 64 : m->scenario == VGM_OPLL ? 32 : m->scenario == VGM_AUDIO ? 16 :
                                  (m->scenario == VGM_CLEAN || m->scenario == VGM_BUSY) ? 7 : 1;
                    if (m->auto_mode == AUTO_SCC)
                        m->frame[1] = 64;
                    if ((m->auto_mode == AUTO_BOOT || m->auto_mode == AUTO_RESCAN) && m->repeated)
                        m->frame[1] = 1;
                    m->frame[2] = 0x5a;
                    m->frame_size = 3;
                    m->next = 0;
                    break;
                case VGM_START: assert(m->next == m->frame_size && m->requested == 0); break;
                default: assert(val == (m->scenario >= VGM_CLEAN ? 3 : m->scenario >= USB_CLEAN ? 2 : 1));
            }
            break;
    }
}

static Z80EX_BYTE interrupt_bus(Z80EX_CONTEXT *cpu, void *arg) {
    (void)cpu; (void)arg;
    return 0xff; // RST 38h (IM0).
}

static void run_case(const uint8_t *rom, enum Scenario scenario, enum Scan scan, bool repeat, bool profile, bool direct, bool stuck, enum AutoMode auto_mode) {
    Machine m = {.scenario = scenario, .scan = scan, .repeat = repeat, .profile = profile,
                 .direct = direct || scenario == VGM_OPM,
                 .stuck = stuck, .auto_mode = auto_mode, .primary = initial_primary(auto_mode), .secondary = 0xaa,
                 .psg = {[7] = 0x40}, .opn = {{.ssg = 0x21}, {.ssg = 0x43}}};
    memcpy(m.mem + 0x4000, rom, 16384);
    m.mem[0x141] = 0x3e; m.mem[0x142] = scenario == NO_V_KEY ? 8 : 0; m.mem[0x143] = 0xc9;
    m.mem[0x38] = 0xfb; m.mem[0x39] = 0xc9; // EI; RET.
    m.mem[0x0c] = m.mem[0x14] = m.mem[0x6c] = m.mem[0xa2] = m.mem[0x156] = m.mem[0x9f] = 0xc9;
    m.mem[0xfcc2] = m.mem[0xfcc3] = 0x80;
    if (scenario == VGM_OPLL) m.gates[0] = 0x11, m.gates[1] = 0x10;
    m.mem[0xff01] = 0x30;
    Z80EX_CONTEXT *cpu = z80ex_create(memory_read, &m, memory_write, &m,
                                     port_read, &m, port_write, &m, interrupt_bus, &m);
    assert(cpu);
    z80ex_set_reg(cpu, regPC, rom[2] + 256 * rom[3]);
    z80ex_set_reg(cpu, regSP, 0xff00);
    const unsigned limit = scenario == VGM_LONG ? 100000000 : 3000000;
    while (m.cycles < limit && z80ex_get_reg(cpu, regPC) != 0x3000) {
        m.cycles += z80ex_step(cpu);
        if (z80ex_doing_halt(cpu)) m.cycles += z80ex_int(cpu);
    }
    assert(z80ex_get_reg(cpu, regPC) == 0x3000 && !m.selected);
    z80ex_destroy(cpu);
    if (auto_mode == AUTO_OPM2) {
        assert(m.scans==1 && m.keys==1 && m.finished==1 && m.received==3 && m.writes==3);
        assert(m.inventory[5+11]==0x44 && m.inventory[5+12]==0x44);
        assert(m.maps==3 && m.restores==3 && m.primary==0xe4 && m.secondary==0xaa);
        assert(!memcmp(m.timed_writes,dual_opm,sizeof dual_opm));
        assert(m.opm_keyoffs[0]==0xff && m.opm_keyoffs[1]==0xff);
        puts("Dual direct OPM: two timer-verified slots with ordered writes and key-off");
        return;
    }
    if (auto_mode == AUTO_CORE) {
        assert(m.scans==2 && m.core_announcements==1 && m.inventory[5+8]==1);
        assert(m.keys==1 && m.finished==1 && m.received==3 && m.writes==3);
        assert(!memcmp(m.timed_writes, core_opll, sizeof core_opll));
        assert(m.direct_writes==2 && m.primary==initial_primary(auto_mode) && m.secondary==0xaa);
        assert(m.gates[0]==0x11 && m.gates[1]==0x10);
        puts("Automatic SoundCoreSLOT after boot: targets 7 and 16, no setup keys");
        return;
    }
    if (auto_mode == AUTO_SCC) {
        const bool stopped = scenario == VGM_STOP;
        const unsigned scc_blocks = stuck || stopped ? 1 : 3;
        assert(m.scans == 2 && m.finished == (!stuck && !stopped));
        assert(m.bad_frames == stuck && m.aborted == stopped);
        assert(m.received == (stuck ? 0u : scc_blocks) && m.writes == (scc_blocks == 1 ? 2u : 4u));
        assert(m.inventory[5+11] == 0x10 && m.inventory[5+12] == 0x74);
        assert(!memcmp(m.timed_writes, dual_scc, m.writes * sizeof(SoundWrite)));
        assert(m.direct_writes == m.writes);
        assert(m.secondary_writes == 2 * scc_blocks);
        assert(m.maps == scc_blocks && m.restores == m.maps);
        assert(m.primary == initial_primary(auto_mode) && m.secondary == 0xaa);
        assert(!m.scc_on[0] && !m.scc_on[1] && !m.scci_on && !m.scci_mode);
        assert(strstr(m.screen, "Special thanks to Niga") && strstr(m.screen, "Special thanks to ITOKEN"));
        assert(m.keys == 1 && strstr(m.screen, "G: Scan SCC  T: Auto/manual\r\n"));
        assert(!strstr(m.screen, "F: SCC") && !strstr(m.screen, "SCC write mode:"));
        assert(!strstr(m.screen,"Inventory sent") && !strstr(m.screen,"VGM playback"));
        printf("Indexed SCC/SCC-I Direct: ordered writes, mapping restored, cleanup OK (%u writes)\n", m.writes);
        return;
    }
    if (auto_mode == AUTO_BOOT || auto_mode == AUTO_RESCAN) {
        assert(m.scans == (auto_mode == AUTO_RESCAN ? 2u : 1u) && m.repeated == 1 && m.keys == 1);
        assert(m.finished == 1 && m.writes == 3 && m.received == 1 && m.timed_writes[2].value == 0x42);
        assert(m.mem[0xc3a0] == 0x86 && m.mem[0xc323] == 1);
        puts("USB automatic boot/scan/play: OPM then PSG, slot inventory retained");
        return;
    }
    if (auto_mode == AUTO_SHIFT) {
        assert(m.scans == 1 && !m.polls && m.keys >= 4);
        puts("Automatic receiver with Shift boot: manual B -> Y and P verified");
    }
    if (m.direct) {
        assert(m.primary == 0xe4 && m.secondary == 0xaa && m.maps == 1 && m.restores == 1);
        assert(m.secondary_writes == (scan == BULK_SCAN ? 2u : 0u));
        assert(m.direct_writes == (stuck ? 1u : 3u));
        assert(m.first_writes == 1 && !m.aborted);
        assert(!memcmp(m.timed_writes, slot_tones[0], m.direct_writes * sizeof(SoundWrite)));
        assert(strstr(m.screen, "OPM Direct"));
        if (stuck) {
            assert(m.busy_timeouts == 1 && m.writes == 1 && !m.finished);
            assert(strstr(m.screen, "OPM BUSY timeout. Writes (hex): 0001"));
        } else {
            assert(m.received == 1 && m.finished == 1 && m.writes == 3);
            assert(m.profile_headers == (profile ? (repeat ? 2u : 1u) : 0u));
            assert(m.profile_acks == m.profile_headers);

        }
        printf("Direct OPM slot %s: %u writes in one map/restore, BUSY timeout=%u\n",
               scan == BULK_SCAN ? "expanded" : "primary", m.direct_writes, m.busy_timeouts);
        return;
    }
    if (repeat) {
        assert(m.repeated==1 && m.finished==1 && m.received==3 && m.writes==3);
        assert(m.inventory_count==26 && m.mem[0xc3a0]==0x86);
        puts("repeat playback: two OPM tracks finished with one scan");
    }
    if (scenario == VGM_LONG) {
        assert(m.finished == 1 && m.received == LONG_FRAMES && m.writes == LONG_FRAMES * LONG_WRITES_PER_FRAME);
        assert(m.first_writes == LONG_FRAMES && !m.aborted && !m.bad_frames);
        assert(strstr(m.screen, "VGM OK. Writes (hex): 0020"));
        printf("long ROM playback: %u confirmed writes, %u frames\n", m.writes, m.received);
        return;
    }
    if (scenario == CLEAN && !scan) {
        assert(strstr(m.screen, "MSXpi hardware design by Piigaa\r\n"
                      "Special thanks to Niga\r\n"
                      "Special thanks to ITOKEN\r\n"
                         "Receiver: VGMSCCK3.ROM (OPM Direct)\r\n"));
    }
    if (scan) {
        if (scan != ASSIGN_AUDIO) assert(strstr(m.screen, "Check that I/O ports do not overlap."));
        if (scan == SCAN_CANCEL) {
            assert(!m.scan_accesses && !strstr(m.screen, "Chip       I/O      Result"));
        } else if (scan == TRACE_MOON) {
            assert(strstr(m.screen, "OPL4 (wave ID)") && strstr(m.screen, "7Fh ID raw NEW2 off/on FF 20"));
            assert(m.moon_mode == 0);
        } else if (scan == TRACE_AUDIO || scan == ASSIGN_AUDIO) {
            assert(strstr(m.screen, "Y8950 ADPCM compat") && strstr(m.screen, "00   00   C0   00   00   01   00"));
            if (scan == ASSIGN_AUDIO) assert(m.assigned == 2 && !m.opl[0].accesses && !m.opl[2].accesses);
        } else if (scan == BULK_SCAN) {
            assert(m.inventory_count==26 && m.inventory[0]==0 && m.inventory[1]==2 &&
                   m.inventory[2]==1 && m.inventory[3]==3 && m.inventory[4]==0);
            assert(m.inventory[5+8]==1 && m.inventory[5+12]==0x44 && m.inventory[25]==0x5a);
            assert(strstr(m.screen,"Inventory sent to MSXpi USB."));
            assert(m.mem[0xc3a0]==0x86);
        } else if (scan >= CORE_SCAN) {
            assert(m.inventory_count==26 && m.inventory[25]==0x5a);
            for (unsigned i=0;i<20;i++)
                assert((m.inventory[5+i]&1)==(scan==CORE_SCAN && i==8 ? 1 : 0));
            assert((strstr(m.screen,"OPLL Core     Manual    Slot 89")!=NULL)==(scan==CORE_SCAN));
        } else {
            assert(strstr(m.screen, "Chip       I/O      Result\r\n"
                          "---------- -------- -----------------\r\n"
                          "OPN        12h-13h  "));
            for (unsigned i = 0; i < 3; ++i) assert(!m.opl[i].status && !m.opl[i].pcm_active);
            const bool low_opn = scan == SCAN_DUAL_OPN || scan == SCAN_OPN_AND_OPNA;
            const bool high_opna = scan == SCAN_MOON || scan == SCAN_OPN_AND_OPNA;
            assert(strstr(m.screen, low_opn ? "OPN        12h-13h  OPN compatible" :
                                    scan == SCAN_NO_SSG ? "OPN        12h-13h  SSG 5A got FF" :
                                    scan == SCAN_NO_TIMER ? "OPN        12h-13h  No timer flag 00" :
                                    scan == SCAN_STUCK_BUSY ? "OPN        12h-13h  Status timeout 80" :
                                                              "OPN        12h-13h  Status timeout FF"));
            assert(strstr(m.screen, high_opna ? "OPN/OPNA   14h-17h  OPNA (ADPCM-B)" :
                                    scan == SCAN_DUAL_OPN ? "OPN/OPNA   14h-17h  OPN compatible" :
                                    scan == SCAN_OPN3 ? "OPN/OPNA   14h-17h  OPN3-L (ID02)" :
                                    scan == SCAN_OPN3_COMPAT ? "OPN/OPNA   14h-17h  ID01 PCM unproven" :
                                                              "OPN/OPNA   14h-17h  Status timeout FF"));
            if (high_opna) assert(strstr(m.screen, "Status1 idle/start/stop 00 20 00"));
            if (scan == SCAN_OPN3_COMPAT) assert(strstr(m.screen, "Status1 idle/start/stop 00 00 00"));
            assert(!m.opn[0].overflow_at && !m.opn[1].overflow_at);
            if (high_opna) assert(!m.opn[1].timer_writes && m.opn[1].ssg == 0x43);
            if (scan == SCAN_NO_TIMER || low_opn) assert(m.opn[0].ssg == 0x21 && m.opn[0].timer_writes == 3);
            if (scan == SCAN_NO_SSG || scan == SCAN_STUCK_BUSY) assert(!m.opn[0].timer_writes);
            if (scan == SCAN_DUAL_OPN) assert(m.opn[1].ssg == 0x43 && m.opn[1].timer_writes == 3);
            assert(strstr(m.screen, scan == SCAN_MOON ? "OPL3 MOON  C4h-C7h  OPL3-L confirmed" :
                                    scan == SCAN_OPL4 ? "OPL3 MOON  C4h-C7h  OPL4 (wave ID)" :
                                                       "OPL3 MOON  C4h-C7h  Not confirmed"));
            assert(strstr(m.screen, scan == SCAN_AUDIO ? "OPL AUDIO  C0h-C1h  OPL3-L confirmed" :
                                    scan == SCAN_MOON ? "OPL AUDIO  C0h-C1h  Y8950 ADPCM compat" :
                                    scan == SCAN_OPL_LEGACY ? "OPL AUDIO  C0h-C1h  OPL family only" :
                                                             "OPL AUDIO  C0h-C1h  Not confirmed"));
            if (scan == SCAN_AUDIO || scan == SCAN_OPL_LEGACY) {
                assert(!m.opl[1].accesses && !strstr(m.screen, "OPL AUDIO2"));
            } else {
                assert(strstr(m.screen, scan == SCAN_Y8950_SECOND ? "OPL AUDIO2 C2h-C3h  Y8950 ADPCM compat" :
                                                                   "OPL AUDIO2 C2h-C3h  Not confirmed"));
            }
        }
        printf("scan %d OK\n", scan);
    }
    if (scenario <= REORDERED) {
        assert(m.received == 8 && m.finished == 1);
        assert(m.writes == (scenario == CORRUPT ? 255u : 256u));
        assert(strstr(m.screen, scenario == DUPLICATE || scenario == CORRUPT ?
                      "Missing        0001" : "Missing        0000"));
        assert(strstr(m.screen, scenario == DUPLICATE ? "Duplicates     0001" : "Duplicates     0000"));
        assert(strstr(m.screen, scenario == CORRUPT ? "Bad records    0001" : "Bad records    0000"));
        assert(strstr(m.screen, scenario == REORDERED ? "Out of order   0002" :
                                scenario == DUPLICATE ? "Out of order   0001" : "Out of order   0000"));
    } else if (scenario == NO_V_KEY) {
        assert(m.writes == 0 && m.requested == 0 && !m.screen_len);
    } else if (scenario >= VGM_CLEAN) {
        assert(m.psg[7] == 0x40);
        if (scenario >= VGM_OPLL) {
            if (m.finished!=1 || m.received!=3 || m.writes!=3 || m.first_writes!=3)
                fprintf(stderr,"scenario %d: finish=%u received=%u writes=%u first=%u bad=%u\n%s\n",
                        scenario,m.finished,m.received,m.writes,m.first_writes,m.bad_frames,m.screen);
            assert(m.finished == 1 && m.received == 3 && m.writes == 3 && m.first_writes == 3);
            const SoundWrite *rows = scenario >= VGM_OPM ? slot_tones[scenario - VGM_OPM] :
                                     scenario == VGM_OPLL ? (scan==CORE_SCAN ? core_opll : opll) : y8950;
            assert(!memcmp(m.timed_writes, rows, sizeof opll));
            if (scenario == VGM_OPLL) {
                assert(m.direct_writes==2 && m.primary==initial_primary(auto_mode) && m.secondary==0xaa);
                assert(strstr(m.screen, "PSG A0-A2     SSG R0 readback 5A A5"));
                assert(strstr(m.screen, "OPLL 7C/7D    OPLL      Slot 00"));
                if (!scan) {
                    assert(strstr(m.screen, "OPLL FM-PAC   PAC2OPLL  Slot 81"));
                    assert(strstr(m.screen, "OPLL FM-PAC   PAC2OPLL  Slot 85"));
                }
                assert(m.gates[0] == 0x11 && m.gates[1] == 0x10);
            }
            if (scenario >= VGM_OPM) {
                if (scenario == VGM_SCC || scenario == VGM_SCCI || scenario == VGM_OPNB)
                    assert(m.direct_writes==3 && m.maps==m.restores && m.primary==initial_primary(auto_mode));
                assert(!m.cart_bank_open && !m.cart_scci);
                assert(strstr(m.screen, scenario == VGM_OPM && scan == BULK_SCAN ? "VGM OK. Writes (hex): 0003" :
                                        scenario == VGM_OPM ? "OPM timer ok  Idle/On/Off 00 02 00" :
                                        scenario == VGM_OPNB ? "OPNB compatible  ID/5A/A5 01 5A A5" :
                                        scenario == VGM_SCCI ? "SCC-I mode ok  Saved/5A/A5 00 5A A5" :
                                                               "SCC mode ok  Saved/5A/A5 00 5A A5"));
            }
        } else if (scenario == VGM_CLEAN) {
            assert(m.finished == 1 && m.requested == 7 && m.received == 6 && m.writes == 7 && m.first_writes == 6);
            for (unsigned i = 0; i < sizeof layered / sizeof layered[0]; ++i) {
                assert(m.timed_writes[i].target == layered[i].target && m.timed_writes[i].reg == layered[i].reg);
                assert(m.timed_writes[i].value == (i ? layered[i].value : 0x7e));
            }
            assert(strstr(m.screen, "VGM OK. Writes (hex): 0007"));
            assert(m.profile_headers == (profile ? 6u : 0u));
            assert(m.profile_acks == m.profile_headers && m.profile_retries == (profile ? 4u : 0u));
            if (profile) puts("Profiled writes and both OPNA retry counts verified");
        } else if (scenario == VGM_BUSY) {
            assert(m.finished == 0 && m.busy_timeouts == 1 && m.writes == 3 && m.received == 2);
            assert(strstr(m.screen, "OPNA BUSY timeout. Writes (hex): 0003"));
        } else if (scenario == VGM_BAD_TAIL) {
            assert(m.finished == 0 && m.bad_frames == 1 && m.received == 0);
            assert(strstr(m.screen, "VGM frame error. Writes (hex): 0000"));
        } else {
            assert(m.finished == 0 && m.aborted == 1 && m.writes == 0);
            assert(strstr(m.screen, "VGM stopped. Writes (hex): 0000"));
        }
    } else if (scenario >= USB_CLEAN) {
        assert(m.psg[7] == 0x40);
        if (scenario == USB_CLEAN) {
            assert(m.finished == 1 && m.requested == 3 && m.received == 2 && m.writes == 35);
            assert(strstr(m.screen, "USB OK. PSG writes (hex): 0023"));
        } else if (scenario == USB_CORRUPT) {
            assert(m.finished == 0 && m.aborted == 1 && m.received == 1 && m.writes == 32);
            assert(strstr(m.screen, "Bad USB frame. PSG writes (hex): 0020"));
        } else {
            assert(m.finished == 0 && m.aborted == 1 && m.received == 0 && m.writes == 0);
            assert(strstr(m.screen, "USB not ready. PSG writes (hex): 0000"));
        }
    } else {
        assert(m.writes == 0 && m.finished == 0);
        assert(m.aborted == (scenario == EMPTY_FIFO));
        assert(strstr(m.screen, scenario == LEGACY ? "ID 96 OK. Batch signature was 85" :
                                scenario == ABSENT ? "ID failed. Expected 96; got FF" : "FIFO marker timeout"));
    }
    printf("scenario %d OK: %u writes, read %u T, write phase %u T\n",
           scenario, m.writes, m.read_cycles, m.psg_cycles);
}

static void run(const uint8_t *rom, enum Scenario scenario, enum Scan scan) {
    run_case(rom,scenario,scan,false,false,false,false,OLD_PICO);
}

int main(int argc, char **argv) {
    assert(argc == 2);
    uint8_t rom[16384];
    FILE *file = fopen(argv[1], "rb");
    assert(file && fread(rom, 1, sizeof rom, file) == sizeof rom && fgetc(file) == EOF);
    fclose(file);
    assert(rom[0] == 'A' && rom[1] == 'B');
    for (enum Scenario s = CLEAN; s <= VGM_OPNB; ++s) run(rom, s, NO_SCAN);
    for (enum Scan s = SCAN_MOON; s <= CORE_UNEXPANDED; ++s) run(rom, CLEAN, s);
    run(rom, VGM_OPLL, CORE_SCAN);
    run(rom, ABSENT, SCAN_DUAL_OPN);
    run(rom, VGM_LONG, NO_SCAN);
    run(rom, VGM_OPM, BULK_SCAN);
    run_case(rom,VGM_CLEAN,NO_SCAN,false,true,false,false,OLD_PICO);
    run_case(rom,VGM_OPM,NO_SCAN,false,false,true,false,OLD_PICO);
    run_case(rom,VGM_OPM,BULK_SCAN,false,true,true,false,OLD_PICO);
    run_case(rom,VGM_OPM,BULK_SCAN,false,false,true,true,OLD_PICO);
    run_case(rom,VGM_OPM,BULK_SCAN,false,false,false,false,AUTO_BOOT);
    run_case(rom,VGM_OPM,BULK_SCAN,false,false,false,false,AUTO_RESCAN);
    run_case(rom,VGM_OPM,BULK_SCAN,false,false,false,false,AUTO_SHIFT);
    run_case(rom,VGM_AUDIO,BULK_SCAN,false,false,false,false,AUTO_SCC);
    run_case(rom,VGM_AUDIO,BULK_SCAN,false,false,false,true,AUTO_SCC);
    run_case(rom,VGM_STOP,BULK_SCAN,false,false,false,false,AUTO_SCC);
    run_case(rom,VGM_OPM,BULK_SCAN,false,false,true,false,AUTO_OPM2);
    run_case(rom,VGM_OPLL,CORE_SCAN,false,false,false,false,AUTO_CORE);
}
