// SPDX-License-Identifier: MIT
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/dma.h"
#include "hardware/pio.h"
#include "pico/critical_section.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "bus.pio.h"
#include "usb_queue.h"
#include "timed_psg.h"

enum {
    PIN_DATA = 16, PIN_RD = 24, PIN_WR = 25, PIN_IORQ = 26, PIN_WAIT = 28, PIN_BUSDIR = 29,
    PORT_SELECT = 0x40, DEVICE_ID = 0x69, PROBE_ID = 0x96, BATCH_SIGNATURE = 0xb8,
    SESSION = 0x01, USB_SESSION = 0x02, VGM_SESSION = 0x03, REQUEST = 0x10,
    BEGIN = 0x11, READ_DONE = 0x12, BLOCK_DONE = 0x13, FINISH = 0x14, ABORT = 0x15,
    FIRST_WRITE = 0x16, BAD_FRAME = 0x17, VGM_INFO = 0x18, VGM_START = 0x19, BUSY_TIMEOUT = 0x1a,
    SETUP_REQUIRED = 0x1c, PROFILE_DATA = 0x1d, PROFILE_HEADER = 0x1e, PROFILE_ACK = 0x1f,
    PROFILE_SELECT = 0x6a, PROFILE_PERIOD = 16,
    AUTO_SELECT = 0x6b, AUTO_POLL = 0x20, AUTO_IDLE = 0x5a,
    AUTO_PLAY = 0x50, AUTO_SCAN = 0x42, AUTO_SCAN_SCC = 0x47,
    CORE_CAPABLE = 0x24, CORE_MANUAL = 0x25, CORE_SCAN_FIRST = 0x60, CORE_SCAN_SCC_FIRST = 0x65,
    CORE_SCAN_END = 0x6a, CORE_OFF = 4,
    BLOCKS = PSG_BLOCKS, RECORDS = PSG_RECORDS, RECORD_BYTES = PSG_RECORD_BYTES
};
enum { READ_SM = 0, CONTROL_SM = 0, PROBE_SM = 1 };

typedef struct {
    uint32_t read_us, write_us;
} Timing;

typedef struct {
    unsigned records, sent, acknowledged, blocks, late, fifo_pending, frame_errors, busy;
    uint32_t max_first_us, max_done_us;
} ChipReport;

typedef struct {
    uint32_t selects, select69, id_reads, signature_reads, errors, pending, session_us, upload_id;
    uint8_t last_select;
    bool selected, finished, aborted, usb;
    unsigned completed, expected_blocks, usb_records;
    bool timed;
    unsigned sent, acknowledged, late, frame_errors, busy;
    unsigned received, underruns, buffer_min, usb_errors;
    bool setup_required;
    bool streaming;
    uint32_t max_first_us, max_done_us;
    uint32_t onset, onset_at[CHIP_COUNT];
    unsigned onset_seen;
    ChipReport chips[CHIP_COUNT];
    Timing block[BLOCKS];
} Report;

static Report published;
enum { TRACE_BINS = 32, TRACE_US = 1000000 };
typedef struct {
    uint32_t second, max_first[CHIP_COUNT], max_done[CHIP_COUNT];
    unsigned writes[CHIP_COUNT], late[CHIP_COUNT];
    unsigned blocks;
} TraceBin;
static TraceBin trace_bins[TRACE_BINS];
static unsigned trace_next;
static uint32_t trace_ticket;
typedef struct {
    uint32_t start_ms, end_ms;
} ProfileRange;
typedef struct {
    unsigned samples, read_ops, opna_writes, retries;
    uint32_t header_total, header_max, payload_total, payload_max, ack_total, ack_max;
} ProfileChip;
enum { PROFILE_RANGES = 2 };
static ProfileRange profile_ranges[PROFILE_RANGES];
static ProfileChip profile_totals[PROFILE_RANGES][CHIP_COUNT];
static uint32_t profile_ticket, profile_request_ticket;
static bool profile_supported;

enum { SCAN_BEGIN = 0x1b, SCAN_BEGIN_SCC = 0x21, SCAN_BYTES = 25 };
static uint8_t inventory[SCAN_BYTES];
static bool scan_ready;
static bool core_rom;
static uint8_t scan_requested;
static bool core_scan(uint8_t command) {
    return command >= CORE_SCAN_FIRST && command < CORE_SCAN_END;
}
static critical_section_t report_lock;
static critical_section_t upload_lock;
static enum { UPLOAD_EMPTY, UPLOAD_READY, UPLOAD_ACTIVE } upload_state;
static PsgUsbData upload, upload_candidate;
static uint32_t upload_id;
static TimedPsg timeline;
static enum { TRACK_EMPTY, TRACK_LOADING, TRACK_READY, TRACK_ACTIVE } track_state;
static uint32_t track_id;
static bool stop_timed;
static unsigned stream_errors;
static unsigned read_offset, dma;
static pio_sm_config read_config;
static uint8_t frames[BLOCKS][1 + RECORDS * RECORD_BYTES];

static void init_bus(void) {
    // Match the original-board initialization already used by v2.
    const unsigned released[] = {PIN_RD, PIN_WR, PIN_WAIT};
    for (unsigned i = 0; i < sizeof released / sizeof released[0]; ++i) {
        gpio_init(released[i]);
        gpio_put(released[i], 1);
        gpio_set_dir(released[i], GPIO_OUT);
    }
    gpio_pull_up(PIN_WAIT);  // never handed to PIO or asserted
    for (unsigned pin = 0; pin < PIN_DATA + 8; ++pin) pio_gpio_init(pio0, pin);
    gpio_init(PIN_IORQ);
    pio_gpio_init(pio0, PIN_BUSDIR);
    for (unsigned block = 0; block < BLOCKS; ++block) {
        frames[block][0] = PSG_FRAME_MARKER;
        for (unsigned i = 0; i < RECORDS; ++i) {
            const unsigned seq = block * RECORDS + i;
            uint8_t *record = &frames[block][1 + i * RECORD_BYTES];
            record[0] = (uint8_t)seq;
            record[1] = 0;                // PSG tone A period low
            record[2] = 0x40 | (seq & 0x3f);
        }
    }
}

static void release_reader(void) {
    pio_sm_set_enabled(pio0, READ_SM, false);
    dma_channel_abort(dma);
    pio_sm_set_pins_with_mask(pio0, READ_SM, 1u << PIN_BUSDIR, 1u << PIN_BUSDIR);
    pio_sm_set_pindirs_with_mask(pio0, READ_SM, 1u << PIN_BUSDIR,
                                  (1u << PIN_BUSDIR) | (0xffu << PIN_DATA));
    pio_sm_clear_fifos(pio0, READ_SM);
}

static void select_reader(void) {
    pio_sm_init(pio0, READ_SM, read_offset, &read_config);
    pio_sm_put(pio0, READ_SM, PROBE_ID | (BATCH_SIGNATURE << 8));
    pio_sm_set_enabled(pio0, READ_SM, true);
}

static void send_frame(const uint8_t *data, size_t length) {
    dma_channel_config cfg = dma_channel_get_default_config(dma);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio0, READ_SM, true));
    dma_channel_configure(dma, &cfg, &pio0->txf[READ_SM], data, length, true);
}

static bool take_upload(Report *report) {
    critical_section_enter_blocking(&upload_lock);
    const bool ready = upload_state == UPLOAD_READY;
    if (ready) {
        upload_state = UPLOAD_ACTIVE;
        report->expected_blocks = upload.blocks;
        report->usb_records = upload.records;
        report->upload_id = upload_id;
    }
    critical_section_exit(&upload_lock);
    return ready;
}

static void release_upload(void) {
    critical_section_enter_blocking(&upload_lock);
    if (upload_state == UPLOAD_ACTIVE) upload_state = UPLOAD_EMPTY;
    critical_section_exit(&upload_lock);
}

static bool fifo_pending(void) {
    return dma_channel_is_busy(dma) || !pio_sm_is_tx_fifo_empty(pio0, READ_SM);
}

static bool take_timeline(Report *report) {
    critical_section_enter_blocking(&upload_lock);
    const bool ready = track_state == TRACK_READY;
    if (ready) {
        track_state = TRACK_ACTIVE;
        __atomic_store_n(&stop_timed, false, __ATOMIC_RELEASE);
        report->upload_id = timeline.ticket;
        report->usb_records = timeline.expected;
        report->received = timeline.received;
        report->buffer_min = timeline.received;
        report->streaming = timeline.streaming;
        report->onset = timeline.onset;
        for (unsigned i = 0; i < CHIP_COUNT; ++i) report->chips[i].records = timeline.counts[i];
    }
    critical_section_exit(&upload_lock);
    return ready;
}

static void release_timeline(Report *report) {
    critical_section_enter_blocking(&upload_lock);
    if (track_state == TRACK_ACTIVE) {
        report->received = timeline.received;
        report->usb_errors = stream_errors;
        for (unsigned i = 0; i < CHIP_COUNT; ++i) report->chips[i].records = timeline.counts[i];
        track_state = TRACK_EMPTY;
    }
    critical_section_exit(&upload_lock);
}

static void publish(const Report *report) {
    critical_section_enter_blocking(&report_lock);
    published = *report;
    critical_section_exit(&report_lock);
}

static void trace_flush(TraceBin *bin) {
    if (!bin->blocks) return;
    critical_section_enter_blocking(&report_lock);
    trace_bins[trace_next++ % TRACE_BINS] = *bin;
    critical_section_exit(&report_lock);
    *bin = (TraceBin){0};
}

static void trace_ack(TraceBin *bin, const TimedFrame *frame, uint32_t first, uint32_t done) {
    const uint32_t second = frame->due / TRACE_US;
    if (bin->blocks && bin->second != second) trace_flush(bin);
    bin->second = second;
    const unsigned chip = frame->chip;
    ++bin->blocks;
    bin->writes[chip] += frame->writes;
    bin->late[chip] += first > 250;
    if (first > bin->max_first[chip]) bin->max_first[chip] = first;
    if (done > bin->max_done[chip]) bin->max_done[chip] = done;
}

static void bus_worker(void) {
    Report report = {.expected_blocks = BLOCKS};
    enum {IDLE, REQUESTED, READING, WRITING, END_SENT, TIMED_SETUP, TIMED_WAIT, TIMED_FIRST, TIMED_STOP} stage = IDLE;
    uint32_t session_at = 0, started = 0, read_at = 0, epoch = 0, next_queue_check = 0;
    TimedFrame frame = {0};
    TraceBin trace = {0};
    uint32_t trace_first = 0;
    uint8_t metadata[] = {PSG_FRAME_MARKER, 0, 0x5a};
    bool session = false, profile_rom = false, profile_active = false, auto_rom = false;
    uint8_t previous_select = 0;
    ProfileRange ranges[PROFILE_RANGES] = {0};
    unsigned seen[PROFILE_RANGES][CHIP_COUNT] = {{0}};
    int profile_range = -1;
    unsigned profile_bytes = 0, profile_retries = 0;
    uint32_t profile_sent_at = 0, profile_header_us = 0, profile_payload_us = 0, profile_ack_at = 0;
    unsigned scan_count = SCAN_BYTES + 1;
    uint8_t scan_response = 0;
    uint8_t scan[SCAN_BYTES];
    uint32_t scan_started = 0;
    for (;;) {
        bool changed = false;
        if (!pio_sm_is_rx_fifo_empty(pio1, CONTROL_SM)) {
            const uint32_t now = time_us_32();
            const uint32_t sample = pio_sm_get(pio1, CONTROL_SM);
            const uint8_t port = sample, data = sample >> PIN_DATA;
            changed = true;
            if (port == PORT_SELECT) {
                const bool auto_boot = data == DEVICE_ID && previous_select == AUTO_SELECT;
                if (data == DEVICE_ID && !report.selected) profile_rom = previous_select == PROFILE_SELECT;
                previous_select = data;
                report.last_select = data;
                ++report.selects;
                if (data == DEVICE_ID) ++report.select69;
                if (data == DEVICE_ID && !report.selected) {
                    select_reader();
                    report.selected = true;
                    if (auto_boot) {
                        auto_rom = true;
                        critical_section_enter_blocking(&report_lock);
                        scan_ready = false;
                        core_rom = false;
                        if (!core_scan(scan_requested)) scan_requested = 0;
                        critical_section_exit(&report_lock);
                        pio_sm_put(pio0, READ_SM, AUTO_IDLE);
                    }
                } else if (data != DEVICE_ID && report.selected) {
                    scan_count = SCAN_BYTES + 1;
                    release_reader();
                    if (session && report.usb) release_upload();
                    if (session && report.timed) {
                        trace_flush(&trace);
                        release_timeline(&report);
                        report.aborted = true;
                        report.session_us = now - session_at;
                    }
                    report.selected = false;
                    // 6Ah reselects the same idle receiver for timing telemetry.
                    if (data != PROFILE_SELECT) {
                        auto_rom = false;
                        critical_section_enter_blocking(&report_lock);
                        core_rom = false;
                        critical_section_exit(&report_lock);
                    }
                    session = false;
                    stage = IDLE;
                }
            } else if (report.selected) {
                if (profile_bytes && report.timed && session && stage == WRITING) {
                    if (profile_bytes == 2) profile_retries = data;
                    else profile_retries |= (unsigned)data << 8;
                    --profile_bytes;
                    continue;
                }
                if (scan_count <= SCAN_BYTES && now - scan_started > 2000000)
                    scan_count = SCAN_BYTES + 1;
                if (scan_count < SCAN_BYTES) {
                    scan[scan_count++] = data;
                } else if (scan_count == SCAN_BYTES) {
                    ++scan_count;
                    if (data == 0x5a) {
                        critical_section_enter_blocking(&report_lock);
                        const bool matches = core_scan(scan_requested) ? scan_response == scan_requested
                            : scan_requested != AUTO_SCAN_SCC || scan_response == SCAN_BEGIN_SCC ||
                              (core_scan(scan_response) && scan_response >= CORE_SCAN_SCC_FIRST);
                        if (matches) {
                            memcpy(inventory, scan, sizeof inventory);
                            scan_ready = true;
                            scan_requested = 0;
                        }
                        critical_section_exit(&report_lock);
                    }
                } else if (data == AUTO_POLL && auto_rom && !session && stage == IDLE) {
                    if (fifo_pending()) continue;
                    critical_section_enter_blocking(&report_lock);
                    const uint8_t scan_command = !core_scan(scan_requested) || core_rom ? scan_requested : 0;
                    critical_section_exit(&report_lock);
                    critical_section_enter_blocking(&upload_lock);
                    const bool want_play = track_state == TRACK_READY;
                    const bool busy = track_state == TRACK_ACTIVE;
                    critical_section_exit(&upload_lock);
                    // Only the idle ROM polls. Keep the response out of the frame DMA path.
                    pio_sm_put(pio0, READ_SM, !busy && scan_command ? scan_command : want_play ? AUTO_PLAY : AUTO_IDLE);
                } else if ((data == CORE_CAPABLE || data == CORE_MANUAL) && auto_rom && !session && stage == IDLE) {
                    critical_section_enter_blocking(&report_lock);
                    core_rom = data == CORE_CAPABLE;
                    critical_section_exit(&report_lock);
                } else if ((data == SCAN_BEGIN || data == SCAN_BEGIN_SCC || core_scan(data)) &&
                           !session && stage == IDLE) {
                    scan_count = 0;
                    scan_response = data;
                    scan_started = now;
                } else if ((data == SESSION || data == USB_SESSION || data == VGM_SESSION) && stage == IDLE && !session) {
                    report.completed = report.errors = report.pending = 0;
                    report.session_us = 0;
                    session_at = now;
                    report.finished = report.aborted = false;
                    report.usb = data == USB_SESSION;
                    report.timed = data == VGM_SESSION;
                    report.expected_blocks = report.usb ? 0 : BLOCKS;
                    report.usb_records = 0;
                    report.upload_id = 0;
                    report.sent = report.acknowledged = report.late = report.frame_errors = 0;
                    report.busy = 0;
                    report.received = report.underruns = report.buffer_min = report.usb_errors = 0;
                    report.streaming = report.setup_required = false;
                    report.max_first_us = report.max_done_us = 0;
                    report.onset = UINT32_MAX;
                    report.onset_seen = 0;
                    memset(report.chips, 0, sizeof report.chips);
                    session = report.timed ? take_timeline(&report) : !report.usb || take_upload(&report);
                    frame.writes = 0;
                    if (report.timed && session) {
                        trace = (TraceBin){0};
                        critical_section_enter_blocking(&report_lock);
                        trace_next = 0;
                        trace_ticket = report.upload_id;
                        critical_section_exit(&report_lock);
                        critical_section_enter_blocking(&upload_lock);
                        const bool requested = profile_request_ticket == report.upload_id;
                        if (requested) memcpy(ranges, profile_ranges, sizeof ranges);
                        critical_section_exit(&upload_lock);
                        profile_active = requested && profile_rom;
                        memset(seen, 0, sizeof seen);
                        profile_range = -1;
                        profile_bytes = 0;
                        critical_section_enter_blocking(&report_lock);
                        memset(profile_totals, 0, sizeof profile_totals);
                        profile_ticket = requested ? report.upload_id : 0;
                        profile_supported = profile_active;
                        critical_section_exit(&report_lock);
                    }
                } else if (data == ABORT || (report.timed && (data == BAD_FRAME || data == BUSY_TIMEOUT || data == SETUP_REQUIRED))) {
                    release_reader();
                    select_reader();
                    report.aborted = true;
                    if (session) report.session_us = now - session_at;
                    if (session && report.usb) release_upload();
                    if (session && report.timed) {
                        trace_flush(&trace);
                        release_timeline(&report);
                    }
                    if (data == SETUP_REQUIRED) report.setup_required = true;
                    else if (data == BAD_FRAME) {
                        ++report.frame_errors;
                        if (frame.writes && (stage == TIMED_FIRST || stage == WRITING))
                            ++report.chips[frame.chip].frame_errors;
                    } else if (data == BUSY_TIMEOUT) {
                        ++report.busy;
                        if (frame.writes && (stage == TIMED_FIRST || stage == WRITING))
                            ++report.chips[frame.chip].busy;
                        else
                            ++report.chips[CHIP_OPNA].busy;
                    }
                    session = false;
                    stage = IDLE;
                } else if (report.timed) {
                    if (data == VGM_INFO && stage == IDLE) {
                        metadata[1] = session ? (report.streaming ? timeline.declared_chips : timeline.chips) : 0;
                        send_frame(metadata, sizeof metadata);
                        stage = TIMED_SETUP;
                    } else if (session && data == VGM_START && stage == TIMED_SETUP) {
                        if (fifo_pending()) {
                            ++report.pending;
                            release_reader();
                            select_reader();
                        }
                        epoch = now + 2000;
                        stage = IDLE;
                    } else if (data == REQUEST && stage == IDLE) {
                        frame.size = 0;
                        next_queue_check = now;
                        stage = TIMED_WAIT;
                    } else if (profile_range >= 0 && data == PROFILE_HEADER && stage == TIMED_FIRST) {
                        profile_header_us = now - profile_sent_at;
                    } else if (profile_range >= 0 && data == PROFILE_DATA && stage == WRITING) {
                        profile_payload_us = now - profile_sent_at - profile_header_us;
                        profile_bytes = 2;
                    } else if (profile_range >= 0 && data == PROFILE_ACK && stage == WRITING) {
                        profile_ack_at = now;
                    } else if (session && data == FIRST_WRITE && stage == TIMED_FIRST) {
                        const uint32_t delay = now - (epoch + frame.due);
                        ChipReport *chip = &report.chips[frame.chip];
                        if (frame.due == report.onset) {
                            report.onset_at[frame.chip] = now - epoch;
                            report.onset_seen |= 1u << frame.chip;
                        }
                        trace_first = delay;
                        if (delay > report.max_first_us) report.max_first_us = delay;
                        if (delay > chip->max_first_us) chip->max_first_us = delay;
                        if (delay > 250) {
                            ++report.late;
                            ++chip->late;
                        }
                        stage = WRITING;
                    } else if (session && data == BLOCK_DONE && stage == WRITING) {
                        const uint32_t delay = now - (epoch + frame.due);
                        ChipReport *chip = &report.chips[frame.chip];
                        if (delay > report.max_done_us) report.max_done_us = delay;
                        if (delay > chip->max_done_us) chip->max_done_us = delay;
                        if (fifo_pending()) {
                            ++report.pending;
                            ++chip->fifo_pending;
                            release_reader();
                            select_reader();
                        } else {
                            trace_ack(&trace, &frame, trace_first, delay);
                            if (profile_range >= 0 && profile_ack_at) {
                                const uint32_t ack_us = now - profile_ack_at;
                                critical_section_enter_blocking(&report_lock);
                                ProfileChip *p = &profile_totals[profile_range][frame.chip];
                                ++p->samples;
                                p->read_ops += 4 + 2 * frame.writes; // marker through payload; trailer belongs to ACK
                                p->header_total += profile_header_us;
                                if (profile_header_us > p->header_max) p->header_max = profile_header_us;
                                p->payload_total += profile_payload_us;
                                if (profile_payload_us > p->payload_max) p->payload_max = profile_payload_us;
                                p->ack_total += ack_us;
                                if (ack_us > p->ack_max) p->ack_max = ack_us;
                                if (frame.chip == CHIP_OPNA) {
                                    p->opna_writes += frame.writes;
                                    p->retries += profile_retries;
                                }
                                critical_section_exit(&report_lock);
                            }
                            report.acknowledged += frame.writes;
                            if (report.streaming) {
                                critical_section_enter_blocking(&upload_lock);
                                timeline.consumed = report.acknowledged;
                                const unsigned buffered = timeline.received - timeline.consumed;
                                if (timeline.received < timeline.expected && buffered < report.buffer_min)
                                    report.buffer_min = buffered;
                                critical_section_exit(&upload_lock);
                            }
                            chip->acknowledged += frame.writes;
                            ++chip->blocks;
                            ++report.completed;
                        }
                        stage = IDLE;
                    } else if (session && data == FINISH && stage == END_SENT) {
                        if (fifo_pending()) {
                            ++report.pending;
                            release_reader();
                            select_reader();
                        }
                        report.finished = !report.pending && !report.errors &&
                                          report.acknowledged == report.usb_records;
                        report.session_us = now - epoch;
                        trace_flush(&trace);
                        release_timeline(&report);
                        session = false;
                        stage = IDLE;
                    } else {
                        ++report.errors;
                        if (data == REQUEST) {
                            release_reader();
                            select_reader();
                            frame.size = 0;
                            next_queue_check = now;
                            stage = TIMED_WAIT;
                        }
                    }
                } else if (session && data == REQUEST && stage == IDLE && !report.pending) {
                    if (report.usb) {
                        const PsgUsbFrame *frame = &upload.frame[report.completed];
                        send_frame(frame->data, frame->size);
                        stage = report.completed < report.expected_blocks ? REQUESTED : END_SENT;
                    } else if (report.completed < BLOCKS) {
                        send_frame(frames[report.completed], sizeof frames[0]);
                        stage = REQUESTED;
                    } else {
                        ++report.errors;
                    }
                } else if (session && data == BEGIN && stage == REQUESTED) {
                    started = now;
                    stage = READING;
                } else if (session && data == READ_DONE && stage == READING) {
                    read_at = now;
                    if (fifo_pending()) ++report.pending;
                    stage = WRITING;
                } else if (session && data == BLOCK_DONE && stage == WRITING) {
                    report.block[report.completed++] = (Timing){read_at - started, now - read_at};
                    stage = IDLE;
                } else if (session && data == FINISH && report.completed == report.expected_blocks &&
                           (report.usb ? stage == END_SENT : stage == IDLE)) {
                    if (report.usb && fifo_pending()) {
                        release_reader();
                        select_reader();
                        ++report.pending;
                    }
                    report.finished = report.pending == 0 && report.errors == 0;
                    report.session_us = now - session_at;
                    if (report.usb) release_upload();
                    session = false;
                    stage = IDLE;
                } else {
                    ++report.errors;
                }
            }
        }
        if (stage == TIMED_WAIT) {
            if (session && !frame.size && timed_due(time_us_32(), next_queue_check, 0)) {
                critical_section_enter_blocking(&upload_lock);
                const uint32_t now = time_us_32();
                if (timed_starved(&timeline, now, epoch)) ++report.underruns;
                else frame = timed_frame(&timeline, report.acknowledged, (uint8_t)report.completed);
                critical_section_exit(&upload_lock);
                next_queue_check = now + 50;
            }
            if (!session || report.pending || report.errors || report.underruns ||
                __atomic_load_n(&stop_timed, __ATOMIC_ACQUIRE)) {
                static const uint8_t stop_frame[] = {PSG_FRAME_MARKER, 0xff, 0x5a};
                send_frame(stop_frame, sizeof stop_frame);
                stage = TIMED_STOP;
                changed = true;
            } else if (frame.size && timed_due(time_us_32(), epoch, frame.due)) {
                profile_range = -1;
                if (profile_active && frame.writes) {
                    const uint32_t due_ms = frame.due / 1000;
                    for (unsigned i = 0; i < PROFILE_RANGES; ++i) {
                        if (due_ms < ranges[i].start_ms || due_ms >= ranges[i].end_ms) continue;
                        unsigned *count = &seen[i][frame.chip];
                        if ((*count)++ % PROFILE_PERIOD == 0) {
                            profile_range = (int)i;
                            frame.bytes[3] |= 0x80;
                            profile_ack_at = profile_header_us = profile_payload_us = 0;
                            profile_retries = 0;
                            profile_sent_at = time_us_32();
                        }
                        break;
                    }
                }
                send_frame(frame.bytes, frame.size);
                report.sent += frame.writes;
                if (frame.writes) report.chips[frame.chip].sent += frame.writes;
                stage = frame.writes ? TIMED_FIRST : END_SENT;
                changed = true;
            }
        }
        while (!pio_sm_is_rx_fifo_empty(pio1, PROBE_SM)) {
            const uint32_t sample = pio_sm_get(pio1, PROBE_SM);
            if (sample & 1) ++report.signature_reads;
            else ++report.id_reads;
            changed = true;
        }
        // Keep USB and formatting off this core. In the measured phase the
        // report is only copied on control writes, never for FIFO data reads.
        if (changed) publish(&report);
        tight_loop_contents();
    }
}

static void show_report(void) {
    critical_section_enter_blocking(&report_lock);
    Report report = published;
    critical_section_exit(&report_lock);
    if (report.streaming) {
        critical_section_enter_blocking(&upload_lock);
        if (timeline.ticket == report.upload_id) {
            report.received = timeline.received;
            report.usb_errors = stream_errors;
            for (unsigned i = 0; i < CHIP_COUNT; ++i) report.chips[i].records = timeline.counts[i];
        }
        critical_section_exit(&upload_lock);
    }
    printf("PSG batch: WR40=%" PRIu32 " WR69=%" PRIu32 " last=%02X enabled=%u RD40=%" PRIu32 " RD41=%" PRIu32 "\n",
           report.selects, report.select69, report.last_select, report.selected, report.id_reads, report.signature_reads);
    if (report.timed) {
        printf("mode=vgm upload=%" PRIu32 " records=%u sent=%u ack=%u blocks=%u late250=%u"
               " max_first_us=%" PRIu32 " max_block_us=%" PRIu32 " fifo_pending=%" PRIu32
               " frame_errors=%u busy_timeouts=%u protocol_errors=%" PRIu32 " finish=%u abort=%u session_us=%" PRIu32,
               report.upload_id, report.usb_records, report.sent, report.acknowledged, report.completed, report.late,
               report.max_first_us, report.max_done_us, report.pending, report.frame_errors, report.busy, report.errors,
               report.finished, report.aborted, report.session_us);
        if (report.setup_required) printf(" setup_required=1");
        if (report.streaming) {
            printf(" stream=1 received=%u missing=%u underruns=%u buffer_min=%u usb_errors=%u",
                   report.received, report.usb_records - report.acknowledged, report.underruns,
                   report.buffer_min, report.usb_errors);
        }
        putchar('\n');
        static const char *const names[] = {"PSG", "OPL3", "OPNA", "AUDIO-C0", "AUDIO-C2", "OPLL", "OPN-or-slot", "OPL3-AUDIO"};
        uint32_t earliest = UINT32_MAX;
        for (unsigned i = 0; i < CHIP_COUNT; ++i)
            if ((report.onset_seen & (1u << i)) && report.onset_at[i] < earliest)
                earliest = report.onset_at[i];
        for (unsigned i = 0; i < CHIP_COUNT; ++i) {
            const ChipReport *c = &report.chips[i];
            if (i > CHIP_OPNA && !c->records) continue;
            printf("chip=%s records=%u sent=%u ack=%u blocks=%u late250=%u max_first_us=%" PRIu32
                   " max_block_us=%" PRIu32 " fifo_pending=%u frame_errors=%u busy_timeouts=%u",
                   names[i], c->records, c->sent, c->acknowledged, c->blocks, c->late, c->max_first_us,
                   c->max_done_us, c->fifo_pending, c->frame_errors, c->busy);
            if (report.onset != UINT32_MAX) {
                printf(" onset_due_us=%" PRIu32, report.onset);
                if (report.onset_seen & (1u << i))
                    printf(" onset_write_us=%" PRIu32 " onset_delta_us=%" PRIu32,
                           report.onset_at[i], report.onset_at[i] - earliest);
                else printf(" onset_write_us=- onset_delta_us=-");
            }
            putchar('\n');
        }
        return;
    }
    printf("mode=%s upload=%" PRIu32 " records=%u blocks=%u/%u protocol_errors=%" PRIu32 " fifo_pending=%" PRIu32
           " finish=%u abort=%u session=%" PRIu32 " us\n",
           report.usb ? "usb" : "fixed", report.upload_id, report.usb_records, report.completed, report.expected_blocks,
           report.errors, report.pending, report.finished, report.aborted, report.session_us);
    uint32_t read_total = 0, write_total = 0;
    for (unsigned i = 0; i < report.completed; ++i) {
        const Timing t = report.block[i];
        printf("block %u INIR=%" PRIu32 " us PSG=%" PRIu32 " us\n", i + 1, t.read_us, t.write_us);
        read_total += t.read_us;
        write_total += t.write_us;
    }
    if (report.completed)
        printf("total INIR=%" PRIu32 " us PSG=%" PRIu32 " us\n", read_total, write_total);
}

static void show_trace(uint32_t ticket, unsigned requested) {
    TraceBin bin;
    critical_section_enter_blocking(&report_lock);
    const unsigned next = trace_next;
    const unsigned oldest = next > TRACE_BINS ? next - TRACE_BINS : 0;
    const unsigned index = requested < oldest ? oldest : requested;
    const bool available = ticket == trace_ticket && index < next;
    if (available) bin = trace_bins[index % TRACE_BINS];
    critical_section_exit(&report_lock);
    if (!available) {
        puts("OK LTRACE WAIT");
        return;
    }
    printf("OK LTRACE %u window=%" PRIu32 "-%" PRIu32 "s blocks=%u trace_lost=%u",
           index + 1, bin.second, bin.second + 1, bin.blocks, index - requested);
    static const char *const names[] = {"PSG", "OPL3", "OPNA", "AUDIO-C0", "AUDIO-C2", "OPLL", "OPN-or-slot", "OPL3-AUDIO"};
    for (unsigned i = 0; i < CHIP_COUNT; ++i)
        if (bin.writes[i])
            printf(" %s[writes=%u,late250=%u,first_us=%" PRIu32 ",block_us=%" PRIu32 "]",
                   names[i], bin.writes[i], bin.late[i], bin.max_first[i], bin.max_done[i]);
    putchar('\n');
}

static bool timing_command(const char *line, size_t length) {
    if (length < 4 || line[0] != 'L') return false;
    if (length == 5 && !memcmp(line, "LINFO", 5)) {
        critical_section_enter_blocking(&report_lock);
        const bool capable = core_rom;
        critical_section_exit(&report_lock);
        printf("OK LINFO SCAN7 STREAM1 SETUP1 TRACE1 PROFILE1 AUTO1 SCC1 OPM2%s\n", capable ? " CORE1" : "");
        return true;
    }
    if (length >= 6 && !memcmp(line, "LCORE ", 6)) {
        uint8_t slot;
        const char *tail;
        if (length >= 7 && line[6] >= '0' && line[6] <= '3') {
            slot = line[6] - '0';
            tail = line + 7;
        } else if (length >= 9 && !memcmp(line + 6, "OFF", 3)) {
            slot = CORE_OFF;
            tail = line + 9;
        } else {
            puts("ERR invalid LCORE");
            return true;
        }
        const size_t remainder = (line + length) - tail;
        const bool scc = remainder == 4 && !memcmp(tail, " SCC", 4);
        if (remainder != 0 && !scc) {
            puts("ERR invalid LCORE");
            return true;
        }
        critical_section_enter_blocking(&report_lock);
        const bool capable = core_rom;
        if (capable) {
            scan_ready = false;
            scan_requested = (scc ? CORE_SCAN_SCC_FIRST : CORE_SCAN_FIRST) + slot;
        }
        critical_section_exit(&report_lock);
        puts(capable ? "OK LCORE 1" : "ERR LCORE requires compatible AUTO receiver");
        return true;
    }
    const bool scan_scc = length == 9 && !memcmp(line, "LSCAN SCC", 9);
    if (scan_scc || (length == 5 && !memcmp(line, "LSCAN", 5))) {
        critical_section_enter_blocking(&report_lock);
        scan_ready = false;
        scan_requested = scan_scc ? AUTO_SCAN_SCC : AUTO_SCAN;
        critical_section_exit(&report_lock);
        puts("OK LSCAN 1");
        return true;
    }
    const bool scan_opm = length == 7 && !memcmp(line, "LSCAN3?", 7);
    const bool scan_extended = length == 7 && !memcmp(line, "LSCAN2?", 7);
    if (scan_opm || scan_extended || (length == 6 && !memcmp(line, "LSCAN?", 6))) {
        uint8_t snapshot[SCAN_BYTES];
        critical_section_enter_blocking(&report_lock);
        const bool ready = scan_ready;
        if (ready) memcpy(snapshot, inventory, sizeof snapshot);
        critical_section_exit(&report_lock);
        if (!ready) puts("SCAN WAIT");
        else {
            printf("SCAN ");
            for (unsigned i = 0; i < SCAN_BYTES; ++i)
                printf("%02x", scan_opm || i < 5 ? snapshot[i] : snapshot[i] & (scan_extended ? 0x3f : 0x0f));
            putchar('\n');
        }
        return true;
    }
    if (length >= 10 && !memcmp(line, "LTRACE ", 7)) {
        char *tail;
        const char *ticket_text = line + 7;
        const unsigned long ticket = strtoul(ticket_text, &tail, 10);
        const char *cursor_text = *tail == ' ' ? tail + 1 : "";
        const unsigned long cursor = strtoul(cursor_text, &tail, 10);
        if (ticket_text[0] >= '0' && ticket_text[0] <= '9' &&
            cursor_text[0] >= '0' && cursor_text[0] <= '9' && tail == line + length)
            show_trace((uint32_t)ticket, (unsigned)cursor);
        else puts("ERR invalid LTRACE");
        return true;
    }
    if (length >= 7 && !memcmp(line, "LPROF ", 6)) {
        uint32_t ticket, start0, end0, start1, end1;
        int used = 0;
        if (sscanf(line + 6, "%" SCNu32 " %" SCNu32 " %" SCNu32 " %" SCNu32 " %" SCNu32 "%n",
                   &ticket, &start0, &end0, &start1, &end1, &used) != 5 ||
            used != (int)length - 6 || start0 >= end0 ||
            end0 > TIMED_MAX_DURATION_US / 1000 ||
            ((start1 || end1) && (start1 >= end1 || end0 > start1 || end1 > TIMED_MAX_DURATION_US / 1000))) {
            puts("ERR invalid LPROF ranges");
            return true;
        }
        critical_section_enter_blocking(&upload_lock);
        const bool ready = track_state == TRACK_LOADING && ticket == timeline.ticket;
        if (ready) {
            profile_ranges[0] = (ProfileRange){start0, end0};
            profile_ranges[1] = (ProfileRange){start1, end1};
            profile_request_ticket = ticket;
        }
        critical_section_exit(&upload_lock);
        puts(ready ? "OK LPROF" : "ERR LPROF requires the loading ticket");
        return true;
    }
    if (length >= 9 && !memcmp(line, "LPROF? ", 7)) {
        uint32_t ticket;
        unsigned index;
        int used = 0;
        if (sscanf(line + 7, "%" SCNu32 " %u%n", &ticket, &index, &used) != 2 ||
            used != (int)length - 7 || index >= PROFILE_RANGES * CHIP_COUNT) {
            puts("ERR invalid LPROF query");
            return true;
        }
        const unsigned range = index / CHIP_COUNT, chip = index % CHIP_COUNT;
        critical_section_enter_blocking(&report_lock);
        const bool available = ticket == profile_ticket;
        const bool rom = profile_supported;
        const ProfileChip p = profile_totals[range][chip];
        critical_section_exit(&report_lock);
        if (!available || !rom || !p.samples) {
            puts(!available ? "OK LPROF WAIT" : !rom ? "OK LPROF ROM_REQUIRED" : "OK LPROF EMPTY");
            return true;
        }
        const uint32_t read_t = 11 * p.read_ops;
        const uint32_t opna_wait_t = 50 * p.opna_writes + 36 * p.retries;
        const char *const names[] = {"PSG", "OPL3", "OPNA", "AUDIO-C0", "AUDIO-C2", "OPLL", "OPN-or-slot", "OPL3-AUDIO"};
        printf("OK LPROF range=%u chip=%s samples=%u fifo_reads=%u fifo_read_t=%" PRIu32
               " header_total_us=%" PRIu32 " header_max_us=%" PRIu32
               " payload_total_us=%" PRIu32 " payload_max_us=%" PRIu32 " ack_total_us=%" PRIu32
               " ack_max_us=%" PRIu32 " opna_writes=%u busy_retries=%u opna_wait_t=%" PRIu32 "\n",
               range + 1, names[chip], p.samples, p.read_ops, read_t, p.header_total, p.header_max,
               p.payload_total, p.payload_max,
               p.ack_total, p.ack_max, p.opna_writes, p.retries, opna_wait_t);
        return true;
    }
    const bool streaming = length >= 8 && !memcmp(line, "LSTREAM ", 8);
    if (streaming || (length >= 9 && !memcmp(line, "LBEGIN ", 7))) {
        char *tail;
        const char *count = line + (streaming ? 8 : 7);
        const unsigned long writes = strtoul(count, &tail, 10);
        bool ok = count[0] >= '0' && count[0] <= '9' && *tail == ' ' && writes &&
                  writes < UINT32_MAX && (streaming || writes <= TIMED_MAX_WRITES);
        const char *duration_text = ok ? tail + 1 : "";
        const unsigned long duration = strtoul(duration_text, &tail, 10);
        ok = ok && duration_text[0] >= '0' && duration_text[0] <= '9' && duration <= TIMED_MAX_DURATION_US;
        unsigned long mask = 0;
        if (streaming && ok && *tail == ' ') {
            const char *mask_text = tail + 1;
            mask = strtoul(mask_text, &tail, 10);
            ok = mask_text[0] >= '0' && mask_text[0] <= '9' && mask > 0 && mask <= UINT8_MAX;
        } else if (streaming) ok = false;
        ok = ok && tail == line + length;
        critical_section_enter_blocking(&upload_lock);
        const bool idle = track_state == TRACK_EMPTY;
        if (ok && idle) {
            timeline.expected = (unsigned)writes;
            timeline.duration = (uint32_t)duration;
            timeline.received = timeline.consumed = 0;
            timeline.last_at = timeline.next_due = 0;
            timeline.onset = UINT32_MAX;
            timeline.streaming = streaming;
            timeline.declared_chips = (uint8_t)mask;
            timeline.chips = 0;
            stream_errors = 0;
            memset(timeline.counts, 0, sizeof timeline.counts);
            timeline.ticket = ++track_id;
            profile_request_ticket = 0;
            track_state = TRACK_LOADING;
        }
        critical_section_exit(&upload_lock);
        if (!ok) puts("ERR invalid VGM length or write count");
        else if (!idle) puts("ERR VGM already queued or active");
        else if (streaming) printf("OK LSTREAM %" PRIu32 " %u %u\n", timeline.ticket, TIMED_MAX_WRITES, TIMED_PREFILL);
        else printf("OK LBEGIN %" PRIu32 "\n", timeline.ticket);
    } else if (length >= 5 && !memcmp(line, "LPUT ", 5)) {
        const char *offset_text = line + 5;
        char *tail;
        const unsigned long offset = strtoul(offset_text, &tail, 10);
        const char *due_text = *tail == ' ' ? tail + 1 : "";
        const unsigned long next_due = strtoul(due_text, &tail, 10);
        TimedChunk chunk;
        const char *error = "invalid LPUT offset or timestamp";
        if (offset_text[0] >= '0' && offset_text[0] <= '9' && offset < UINT32_MAX &&
            due_text[0] >= '0' && due_text[0] <= '9' && next_due <= TIMED_MAX_DURATION_US && *tail == ' ') {
            const char *hex = tail + 1;
            error = timed_decode(&chunk, hex, (size_t)(line + length - hex));
        }
        critical_section_enter_blocking(&upload_lock);
        if (track_state == TRACK_EMPTY || !timeline.streaming) error = "no active stream";
        else {
            if (!error) error = timed_store(&timeline, &chunk, (unsigned)offset, (uint32_t)next_due);
            if (error) ++stream_errors;
        }
        const unsigned total = timeline.received;
        critical_section_exit(&upload_lock);
        if (error) printf("ERR %s\n", error);
        else printf("OK LPUT %u\n", total);
    } else if (length == 6 && !memcmp(line, "LQUEUE", 6)) {
        critical_section_enter_blocking(&upload_lock);
        const unsigned phase = (unsigned)track_state;
        const uint32_t ticket = timeline.ticket;
        const unsigned received = timeline.received;
        const unsigned free = timed_free(&timeline);
        critical_section_exit(&upload_lock);
        printf("OK LQUEUE %" PRIu32 " %u %u %u\n", ticket, phase, received, free);
    } else if (length == 6 && !memcmp(line, "LSTART", 6)) {
        critical_section_enter_blocking(&upload_lock);
        const unsigned threshold = timeline.expected < TIMED_PREFILL ? timeline.expected : TIMED_PREFILL;
        const bool ready = track_state == TRACK_LOADING && timeline.streaming && timeline.received >= threshold;
        const uint32_t ticket = timeline.ticket;
        if (ready) track_state = TRACK_READY;
        critical_section_exit(&upload_lock);
        if (ready) printf("OK VREADY %" PRIu32 "\n", ticket);
        else puts("ERR stream prefill incomplete");
    } else if (length >= 6 && !memcmp(line, "LDATA ", 6)) {
        critical_section_enter_blocking(&upload_lock);
        const bool loading = track_state == TRACK_LOADING && !timeline.streaming;
        critical_section_exit(&upload_lock);
        const char *error = loading ? timed_append(&timeline, line + 6, length - 6) : "start with LBEGIN";
        if (error) printf("ERR %s\n", error);
        else printf("OK LDATA %u\n", timeline.received);
    } else if (length == 4 && !memcmp(line, "LEND", 4)) {
        critical_section_enter_blocking(&upload_lock);
        const bool complete = track_state == TRACK_LOADING && !timeline.streaming && timeline.received == timeline.expected;
        const uint32_t ticket = timeline.ticket;
        critical_section_exit(&upload_lock);
        if (complete) {
            timeline.onset = timed_final_onset(&timeline);
            critical_section_enter_blocking(&upload_lock);
            track_state = TRACK_READY;
            critical_section_exit(&upload_lock);
            printf("OK VREADY %" PRIu32 "\n", ticket);
        } else puts("ERR incomplete VGM");
    } else if (length == 5 && !memcmp(line, "LSTOP", 5)) {
        critical_section_enter_blocking(&upload_lock);
        if (track_state == TRACK_ACTIVE) __atomic_store_n(&stop_timed, true, __ATOMIC_RELEASE);
        else track_state = TRACK_EMPTY;
        critical_section_exit(&upload_lock);
        puts("OK LSTOP");
    } else {
        return false;
    }
    return true;
}

static void serial_command(const char *line, size_t length) {
    if (timing_command(line, length)) return;
    if (length == 5 && !memcmp(line, "CLEAR", 5)) {
        critical_section_enter_blocking(&upload_lock);
        const bool busy = upload_state == UPLOAD_ACTIVE;
        if (!busy) upload_state = UPLOAD_EMPTY;
        critical_section_exit(&upload_lock);
        puts(busy ? "ERR USB transfer active" : "OK CLEARED");
        return;
    }
    const char *error = psg_parse_load(line, length, &upload_candidate);
    if (error) {
        printf("ERR %s\n", error);
        return;
    }
    critical_section_enter_blocking(&upload_lock);
    const bool free = upload_state == UPLOAD_EMPTY;
    uint32_t id = 0;
    if (free) {
        upload = upload_candidate;
        upload_state = UPLOAD_READY;
        id = ++upload_id;
    }
    critical_section_exit(&upload_lock);
    if (free) printf("OK LOADED %u upload=%" PRIu32 "\n", upload_candidate.records, id);
    else puts("ERR USB upload already queued or active");
}

int main(void) {
    init_bus();
    critical_section_init(&report_lock);
    critical_section_init(&upload_lock);
    dma = dma_claim_unused_channel(true);
    read_offset = pio_add_program(pio0, &batch_read_program);
    read_config = batch_read_program_get_default_config(read_offset);
    sm_config_set_in_pins(&read_config, 0);
    sm_config_set_out_pins(&read_config, PIN_DATA, 8);
    sm_config_set_out_shift(&read_config, true, false, 32);
    sm_config_set_jmp_pin(&read_config, PIN_IORQ);
    sm_config_set_sideset_pins(&read_config, PIN_BUSDIR);
    sm_config_set_fifo_join(&read_config, PIO_FIFO_JOIN_TX);
    pio_sm_init(pio0, READ_SM, read_offset, &read_config);
    release_reader();
    const unsigned control = pio_add_program(pio1, &batch_control_program);
    const unsigned probe = pio_add_program(pio1, &batch_probe_program);
    pio_sm_config wr = batch_control_program_get_default_config(control);
    pio_sm_config rd = batch_probe_program_get_default_config(probe);
    sm_config_set_jmp_pin(&wr, PIN_IORQ);
    sm_config_set_jmp_pin(&rd, PIN_IORQ);
    sm_config_set_out_shift(&wr, true, false, 32);
    sm_config_set_out_shift(&rd, true, false, 32);
    sm_config_set_fifo_join(&wr, PIO_FIFO_JOIN_RX);
    sm_config_set_fifo_join(&rd, PIO_FIFO_JOIN_RX);
    pio_sm_init(pio1, CONTROL_SM, control, &wr);
    pio_sm_init(pio1, PROBE_SM, probe, &rd);
    multicore_launch_core1(bus_worker);
    pio_set_sm_mask_enabled(pio1, (1u << CONTROL_SM) | (1u << PROBE_SM), true);
    stdio_init_all();
    bool connected = false;
    static char line[PSG_LOAD_LINE + 1];
    size_t length = 0;
    bool too_long = false;
    for (;;) {
        const bool usb = stdio_usb_connected();
        const int key = getchar_timeout_us(100000);
        if (usb && !connected) show_report();
        if (!usb) {
            length = 0;
            too_long = false;
        } else if (key == '?' && !length && !too_long) {
            show_report();
        } else if (key == '\n' || key == '\r') {
            if (too_long) puts("ERR command too long");
            else if (length) {
                line[length] = 0;
                serial_command(line, length);
            }
            length = 0;
            too_long = false;
        } else if (key >= 0 && !too_long) {
            if (length == PSG_LOAD_LINE) too_long = true;
            else line[length++] = (char)key;
        }
        connected = usb;
    }
}
