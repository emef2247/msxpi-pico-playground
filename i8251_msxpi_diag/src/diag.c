/*
 * diag.c - i8251_msxpi 診断版の観測・記録まわり（diag.h 参照）
 *
 * 応答側には触らない。ここが行うのは、起きた出来事を固定長
 * レコードとして RAM に貯めること、PIO1 の受動オブザーバで
 * バスを観測すること、レコードをテキスト行に整形して
 * USB CDC へ出すことだけである。
 */

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "tusb.h"

#include "diag.h"
#include "diag_obs.pio.h"

/* ===== 記録リング ===== */
#define REC_N 1024            /* 1024 件 × 32 バイト = 32KB */

typedef struct {
    uint64_t t;               /* RP2040 タイマのマイクロ秒 */
    uint32_t a, b, c, d;
    uint16_t seq;
    uint8_t kind, sub;
    uint8_t pad[4];
} diag_rec_t;

static diag_rec_t rec_ring[REC_N];
static uint32_t rec_wr = 0;   /* 次に書く位置 */
static uint32_t rec_rd = 0;   /* 整形側が次に読む位置 */
static uint32_t rec_count = 0;
static uint16_t rec_seq = 0;
static uint32_t rec_dropped = 0;
static uint32_t rec_appended[256];

void diag_rec(uint8_t kind, uint8_t sub, uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
    if (rec_count >= REC_N) {
        rec_dropped++;
        return;
    }
    diag_rec_t *r = &rec_ring[rec_wr];
    r->t = time_us_64();
    r->a = a; r->b = b; r->c = c; r->d = d;
    r->seq = rec_seq++;
    r->kind = kind; r->sub = sub;
    rec_wr = (rec_wr + 1) & (REC_N - 1);
    rec_count++;
    rec_appended[kind]++;
}

uint32_t diag_rec_appended(uint8_t kind) { return rec_appended[kind]; }
uint32_t diag_rec_dropped(void) { return rec_dropped; }

/* ===== テキストリング ===== */
#define TXT_N 16384

static char txt_buf[TXT_N];
static uint32_t txt_wr = 0, txt_rd = 0, txt_used = 0;
static uint32_t txt_dropped = 0;

static void text_put(const char *line) {
    size_t len = strlen(line);
    if (len + 2 > TXT_N - txt_used) {
        txt_dropped++;
        return;
    }
    for (size_t i = 0; i < len; i++) {
        txt_buf[txt_wr] = line[i];
        txt_wr = (txt_wr + 1) & (TXT_N - 1);
    }
    txt_buf[txt_wr] = '\r'; txt_wr = (txt_wr + 1) & (TXT_N - 1);
    txt_buf[txt_wr] = '\n'; txt_wr = (txt_wr + 1) & (TXT_N - 1);
    txt_used += (uint32_t)len + 2;
}

void diag_text_write(const char *s) { text_put(s); }
uint32_t diag_text_dropped(void) { return txt_dropped; }

/* ===== 整形と集約 =====
 * 集約はタイムスタンプを除いた本文で比較する。直接出す行は
 * 「本文 t=<時刻>」、集約の吐き出しは「本文 xN t=<最後の時刻>」。 */
#define AGG_LIMIT 200

static uint32_t seen_kind[256];
static char pend_body[192];
static uint32_t pend_n = 0;
static uint64_t pend_t = 0;
static uint8_t pend_kind = 0;
static bool pend_on = false;

static void agg_flush(void) {
    if (!pend_on) return;
    char out[224];
    if (pend_n > 1) {
        snprintf(out, sizeof(out), "%s x%lu t=%llu", pend_body,
                 (unsigned long)pend_n, (unsigned long long)pend_t);
    } else {
        snprintf(out, sizeof(out), "%s t=%llu", pend_body,
                 (unsigned long long)pend_t);
    }
    text_put(out);
    pend_on = false;
    pend_n = 0;
}

void diag_flush_aggregation(void) { agg_flush(); }

static void emit_line(uint8_t kind, const char *body, uint64_t t) {
    bool agg_kind = (kind == DK_CPUWR || kind == DK_OBS_WR ||
                     kind == DK_OBS_RD || kind == DK_FEED);
    if (agg_kind) {
        seen_kind[kind]++;
        if (seen_kind[kind] > AGG_LIMIT) {
            if (pend_on && pend_kind == kind && strcmp(pend_body, body) == 0) {
                pend_n++;
                pend_t = t;
                return;
            }
            agg_flush();
            strncpy(pend_body, body, sizeof(pend_body) - 1);
            pend_body[sizeof(pend_body) - 1] = '\0';
            pend_kind = kind;
            pend_n = 1;
            pend_t = t;
            pend_on = true;
            return;
        }
    }
    agg_flush();   /* 順序を保つため、他の行の前に集約分を吐く */
    char out[224];
    snprintf(out, sizeof(out), "%s t=%llu", body, (unsigned long long)t);
    text_put(out);
}

static uint8_t sample_data(uint32_t s) { return (uint8_t)((s >> 16) & 0xFF); }
static uint8_t sample_port(uint32_t s) { return (uint8_t)(s & 0xFF); }

static void format_rec(const diag_rec_t *r) {
    char body[192];
    switch (r->kind) {
    case DK_BOOT: {
        static const char *names[] = {
            "BOOT SAFE", "BOOT CLK250", "BOOT PIO",
            "BOOT OBS", "BOOT USB", "BOOT ENUM",
        };
        const char *n = (r->sub <= DB_ENUM) ? names[r->sub] : "BOOT ?";
        snprintf(body, sizeof(body), "%s", n);
        break;
    }
    case DK_CPUWR:
        snprintf(body, sizeof(body), "CWR %02X=%02X", r->sub, (unsigned)(r->a & 0xFF));
        break;
    case DK_EN:
        snprintf(body, sizeof(body), "EN %u", r->sub);
        break;
    case DK_FEED:
        snprintf(body, sizeof(body), "FEED %02X=%02X lvl=%lu>%lu pc=%lu",
                 r->sub, (unsigned)(r->a & 0xFF),
                 (unsigned long)(r->b & 0xFFFF),
                 (unsigned long)((r->b >> 16) & 0xFFFF),
                 (unsigned long)r->c);
        break;
    case DK_OBS_RD: {
        /* a..d = ph1, ph2, ph3, post の生サンプル */
        char busdir = (r->b & (1u << 29)) ? 'H' : 'L';
        snprintf(body, sizeof(body),
                 "RD %02X ph1=%02X ph2=%02X ph3=%02X latch=%02X busdir=%c",
                 r->sub, sample_data(r->a), sample_data(r->b),
                 sample_data(r->c), sample_data(r->d), busdir);
        break;
    }
    case DK_OBS_WR:
        if (sample_data(r->a) == sample_data(r->b)) {
            snprintf(body, sizeof(body), "WR %02X=%02X", r->sub, sample_data(r->b));
        } else {
            snprintf(body, sizeof(body), "WR %02X fall=%02X rise=%02X",
                     r->sub, sample_data(r->a), sample_data(r->b));
        }
        break;
    case DK_OBS_PART:
        snprintf(body, sizeof(body), "OBS%c PART n=%lu first=%08lX",
                 (char)r->sub, (unsigned long)r->a, (unsigned long)r->b);
        break;
    default:
        snprintf(body, sizeof(body), "EV %u %u", r->kind, r->sub);
        break;
    }
    emit_line(r->kind, body, r->t);
}

void diag_format_step(void) {
    int budget = 4;   /* 応答ループを飢えさせないよう上限を付ける */
    while (budget-- > 0 && rec_count > 0) {
        diag_rec_t r = rec_ring[rec_rd];
        rec_rd = (rec_rd + 1) & (REC_N - 1);
        rec_count--;
        format_rec(&r);
    }
}

/* ===== CDC への送出 ===== */
static bool enum_marked = false;

void diag_text_pump(void) {
    if (!tud_cdc_n_connected(0)) {
        return;
    }
    if (!enum_marked) {
        enum_marked = true;
        diag_rec(DK_BOOT, DB_ENUM, 0, 0, 0, 0);
    }
    uint32_t budget = 512;
    while (txt_used > 0 && budget > 0) {
        uint32_t avail = tud_cdc_n_write_available(0);
        if (avail == 0) break;
        uint32_t chunk = TXT_N - txt_rd;          /* 連続領域の長さ */
        if (chunk > txt_used) chunk = txt_used;
        if (chunk > avail) chunk = avail;
        if (chunk > budget) chunk = budget;
        uint32_t w = tud_cdc_n_write(0, &txt_buf[txt_rd], chunk);
        if (w == 0) break;
        txt_rd = (txt_rd + w) & (TXT_N - 1);
        txt_used -= w;
        budget -= w;
    }
    tud_cdc_n_write_flush(0);
}

/* ===== PIO1 オブザーバ ===== */
#define OBS_PIO pio1
#define OBS_SM_RD 0
#define OBS_SM_WR 1

static uint32_t obs_io_rd = 0, obs_io_wr = 0;
static uint32_t obs_rd40 = 0, obs_rd41 = 0, obs_rd42 = 0;
static uint32_t obs_stall_rd = 0, obs_stall_wr = 0;

typedef struct {
    uint32_t w[8];
    uint8_t n;
    bool tainted;
} obs_group_t;

static obs_group_t g_rd, g_wr;

void diag_obs_totals(uint32_t *io_rd, uint32_t *io_wr,
                     uint32_t *rd40, uint32_t *rd41, uint32_t *rd42,
                     uint32_t *stall) {
    *io_rd = obs_io_rd; *io_wr = obs_io_wr;
    *rd40 = obs_rd40; *rd41 = obs_rd41; *rd42 = obs_rd42;
    *stall = obs_stall_rd + obs_stall_wr;
}

void diag_init_observer(void) {
    uint off_rd = pio_add_program(OBS_PIO, &diag_obs_rd_program);
    uint off_wr = pio_add_program(OBS_PIO, &diag_obs_wr_program);

    /* 入力のみ。pio_gpio_init は呼ばない（ピンの機能は PIO0 側が
     * 持ち、PIO 入力は機能選択によらずパッドから読める）。
     * プログラムに out / side-set は無く、方向を駆動することも無い。 */
    pio_sm_config c_rd = diag_obs_rd_program_get_default_config(off_rd);
    sm_config_set_in_pins(&c_rd, 0);
    sm_config_set_jmp_pin(&c_rd, 26);
    sm_config_set_in_shift(&c_rd, false, true, 32);
    sm_config_set_fifo_join(&c_rd, PIO_FIFO_JOIN_RX);
    pio_sm_init(OBS_PIO, OBS_SM_RD, off_rd, &c_rd);

    pio_sm_config c_wr = diag_obs_wr_program_get_default_config(off_wr);
    sm_config_set_in_pins(&c_wr, 0);
    sm_config_set_jmp_pin(&c_wr, 26);
    sm_config_set_in_shift(&c_wr, false, true, 32);
    sm_config_set_fifo_join(&c_wr, PIO_FIFO_JOIN_RX);
    pio_sm_init(OBS_PIO, OBS_SM_WR, off_wr, &c_wr);

    pio_sm_set_enabled(OBS_PIO, OBS_SM_RD, true);
    pio_sm_set_enabled(OBS_PIO, OBS_SM_WR, true);
}

static void obs_finish_rd(obs_group_t *g) {
    obs_io_rd++;
    uint8_t port = sample_port(g->w[0]);
    if (port == 0x40) obs_rd40++;
    if (port == 0x41) obs_rd41++;
    if (port == 0x42) obs_rd42++;
    if (port >= 0x40 && port <= 0x43) {
        if (g->n == 4 && !g->tainted) {
            diag_rec(DK_OBS_RD, port, g->w[0], g->w[1], g->w[2], g->w[3]);
        } else {
            diag_rec(DK_OBS_PART, 'R', g->n, g->w[0], 0, 0);
        }
    }
    g->n = 0;
    g->tainted = false;
}

static void obs_finish_wr(obs_group_t *g) {
    obs_io_wr++;
    uint8_t port = sample_port(g->w[0]);
    if (port >= 0x40 && port <= 0x43) {
        if (g->n == 2 && !g->tainted) {
            diag_rec(DK_OBS_WR, port, g->w[0], g->w[1], 0, 0);
        } else {
            diag_rec(DK_OBS_PART, 'W', g->n, g->w[0], 0, 0);
        }
    }
    g->n = 0;
    g->tainted = false;
}

static void obs_push_word(obs_group_t *g, uint32_t word, bool is_rd) {
    if (g->n >= 8) {
        /* 終端が来ないまま溢れた分は PART として残して仕切り直す */
        diag_rec(DK_OBS_PART, is_rd ? 'R' : 'W', g->n, g->w[0], 0, 0);
        if (is_rd) obs_io_rd++; else obs_io_wr++;
        g->n = 0;
        g->tainted = false;
    }
    g->w[g->n++] = word;
    bool end = is_rd ? ((word >> 24) & 1u) : ((word >> 25) & 1u);
    if (end) {
        if (is_rd) obs_finish_rd(g); else obs_finish_wr(g);
    }
}

void diag_service(void) {
    /* FIFO ストール（RXSTALL）の検出。立っていたら次に完成する
     * グループを「欠けあり」として扱い、数えてクリアする。 */
    uint32_t fd = OBS_PIO->fdebug;
    uint32_t stall = (fd >> PIO_FDEBUG_RXSTALL_LSB) & 0xFu;
    if (stall & (1u << OBS_SM_RD)) { obs_stall_rd++; g_rd.tainted = true; }
    if (stall & (1u << OBS_SM_WR)) { obs_stall_wr++; g_wr.tainted = true; }
    if (stall) {
        OBS_PIO->fdebug = stall << PIO_FDEBUG_RXSTALL_LSB;
    }

    int budget = 96;   /* 1回で取り込むワード数の上限 */
    while (budget > 0) {
        bool progressed = false;
        while (budget > 0 && !pio_sm_is_rx_fifo_empty(OBS_PIO, OBS_SM_RD)) {
            obs_push_word(&g_rd, pio_sm_get(OBS_PIO, OBS_SM_RD), true);
            budget--;
            progressed = true;
        }
        while (budget > 0 && !pio_sm_is_rx_fifo_empty(OBS_PIO, OBS_SM_WR)) {
            obs_push_word(&g_wr, pio_sm_get(OBS_PIO, OBS_SM_WR), false);
            budget--;
            progressed = true;
        }
        if (!progressed) break;
    }
}
