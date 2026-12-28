/*
 * diag.c - i8251_msxpi 診断版3（diag3）の観測・記録まわり
 * （diag.h 参照）
 *
 * 応答側には触らない。ここが行うのは、起きた出来事を固定長
 * レコードとして RAM に貯めること、PIO1 の受動オブザーバで
 * バスを観測すること、レコードをテキスト行に整形して
 * USB CDC へ出すことだけである。
 *
 * diag 版からの変更（diag3）:
 *   - 個別記録はポート 40h-42h に関わる出来事だけに絞り、
 *     それ以外は数えるだけにした（通常の MSX の書き込みが
 *     秒間数万件あり、リングが1秒以内に溢れて起動直後の
 *     判定場面が流れていたため）。集約は廃止。
 *   - 初回ラッチを追加: 判定場面の6種の出来事の最初の一回を
 *     専用変数に保持し（上書きしない）、ハートビートの FST
 *     欄に出す。リングやテキストが溢れても残る。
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

/* ===== 初回ラッチ（diag3） =====
 * 起動直後の判定場面の出来事6種について、最初の一回だけを
 * 専用変数に保持する。記録リングにもテキストにも入れず、
 * 上書きもしない。ハートビートの FST 欄に毎回出すことで、
 * USB をいつ繋いでも起動直後の話が読めるようにする。
 * 時刻は全て RP2040 タイマのマイクロ秒（CPU が取り込んだ時刻。
 * バス上の瞬間そのものではないのは記録リングと同じ）。 */
static bool     fst_wr40_on = false;   /* (a) バス上で見た最初の 40h 書き込み */
static uint8_t  fst_wr40_val = 0;
static uint64_t fst_wr40_t = 0;
static bool     fst_cwr40_on = false;  /* (b) CPU が処理した最初の 40h 書き込みサンプル */
static uint8_t  fst_cwr40_val = 0;
static uint64_t fst_cwr40_t = 0;
static bool     fst_en_on = false;     /* (c) 有効フラグが最初にラッチした時刻 */
static uint64_t fst_en_t = 0;
static bool     fst_rd40_on = false;   /* (d) 最初の 40h 読み（4時点のバス値と BUSDIR） */
static uint8_t  fst_rd40_ph[4];
static char     fst_rd40_bd = '?';
static uint64_t fst_rd40_t = 0;
static bool     fst_feed40_on = false; /* (e) 最初の 40h への応答投入 */
static uint8_t  fst_feed40_val = 0;
static uint64_t fst_feed40_t = 0;
static bool     fst_dis_on = false;    /* (f) 有効化の後に来た最初の 69h 以外の 40h 書き込み */
static uint8_t  fst_dis_val = 0;
static uint64_t fst_dis_t = 0;

void diag_rec(uint8_t kind, uint8_t sub, uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
    uint64_t now = time_us_64();
    /* 初回ラッチ（CPU 側の出来事分。バス側の (a)(d) は
     * オブザーバのグループ完成時にラッチする） */
    if (kind == DK_CPUWR && sub == 0x40) {
        if (!fst_cwr40_on) {
            fst_cwr40_on = true;
            fst_cwr40_val = (uint8_t)a;
            fst_cwr40_t = now;
        }
        /* (f) は「有効化の後」が条件。有効化そのものは、この
         * 書き込みサンプルの直後に DK_EN として記録されるため、
         * ここでは既にラッチ済みの有効化だけを見る */
        if (fst_en_on && !fst_dis_on && (uint8_t)a != 0x69) {
            fst_dis_on = true;
            fst_dis_val = (uint8_t)a;
            fst_dis_t = now;
        }
    } else if (kind == DK_EN && sub == 1) {
        if (!fst_en_on) {
            fst_en_on = true;
            fst_en_t = now;
        }
    } else if (kind == DK_FEED && sub == 0x40) {
        if (!fst_feed40_on) {
            fst_feed40_on = true;
            fst_feed40_val = (uint8_t)a;
            fst_feed40_t = now;
        }
    }
    rec_appended[kind]++;
    /* 個別記録は 40h-42h に関わる出来事だけ。それ以外の
     * CWR / FEED は数えるだけでリングに入れない */
    if ((kind == DK_CPUWR || kind == DK_FEED) && (sub < 0x40 || sub > 0x42)) {
        return;
    }
    if (rec_count >= REC_N) {
        rec_dropped++;
        return;
    }
    diag_rec_t *r = &rec_ring[rec_wr];
    r->t = now;
    r->a = a; r->b = b; r->c = c; r->d = d;
    r->seq = rec_seq++;
    r->kind = kind; r->sub = sub;
    rec_wr = (rec_wr + 1) & (REC_N - 1);
    rec_count++;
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

/* ===== 初回ラッチの整形（ハートビートの FST 欄） =====
 * 形式: FST wr40=69@8123 cwr40=69@8130 en@8131
 *       rd40=FF/96/96/96 bd=L@9001 feed40=96@8135 dis=-
 * 起きていない項目は "-"。時刻はマイクロ秒。 */
void diag_fst_format(char *buf, size_t n) {
    size_t off = 0;
    int w;
    w = snprintf(buf, n, "FST ");
    off = (w > 0) ? (size_t)w : 0;
#define FST_ADD(...) do { \
        if (off < n) { \
            w = snprintf(buf + off, n - off, __VA_ARGS__); \
            if (w > 0) off += (size_t)w; \
        } \
    } while (0)
    if (fst_wr40_on) {
        FST_ADD("wr40=%02X@%llu ", fst_wr40_val, (unsigned long long)fst_wr40_t);
    } else {
        FST_ADD("wr40=- ");
    }
    if (fst_cwr40_on) {
        FST_ADD("cwr40=%02X@%llu ", fst_cwr40_val, (unsigned long long)fst_cwr40_t);
    } else {
        FST_ADD("cwr40=- ");
    }
    if (fst_en_on) {
        FST_ADD("en@%llu ", (unsigned long long)fst_en_t);
    } else {
        FST_ADD("en=- ");
    }
    if (fst_rd40_on) {
        FST_ADD("rd40=%02X/%02X/%02X/%02X bd=%c@%llu ",
                fst_rd40_ph[0], fst_rd40_ph[1], fst_rd40_ph[2], fst_rd40_ph[3],
                fst_rd40_bd, (unsigned long long)fst_rd40_t);
    } else {
        FST_ADD("rd40=- ");
    }
    if (fst_feed40_on) {
        FST_ADD("feed40=%02X@%llu ", fst_feed40_val, (unsigned long long)fst_feed40_t);
    } else {
        FST_ADD("feed40=- ");
    }
    if (fst_dis_on) {
        FST_ADD("dis=%02X@%llu", fst_dis_val, (unsigned long long)fst_dis_t);
    } else {
        FST_ADD("dis=-");
    }
#undef FST_ADD
    (void)off;
}

/* ===== 整形 =====
 * diag3 では集約しない。個別記録を 40h-42h に絞ったため、
 * 出る行はそのまま全部出す。 */
void diag_flush_aggregation(void) { /* 集約は廃止。互換のため空 */ }

static void emit_line(uint8_t kind, const char *body, uint64_t t) {
    (void)kind;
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
    if (port >= 0x40 && port <= 0x42) {
        if (g->n == 4 && !g->tainted) {
            /* 初回ラッチ (d): 最初の 40h 読み。欠けの無い
             * グループからのみ取る */
            if (port == 0x40 && !fst_rd40_on) {
                fst_rd40_on = true;
                fst_rd40_ph[0] = sample_data(g->w[0]);
                fst_rd40_ph[1] = sample_data(g->w[1]);
                fst_rd40_ph[2] = sample_data(g->w[2]);
                fst_rd40_ph[3] = sample_data(g->w[3]);
                fst_rd40_bd = (g->w[1] & (1u << 29)) ? 'H' : 'L';
                fst_rd40_t = time_us_64();
            }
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
    if (port >= 0x40 && port <= 0x42) {
        if (g->n == 2 && !g->tainted) {
            /* 初回ラッチ (a): バス上で見た最初の 40h 書き込み。
             * 値は /WR 立ち上がり時点のサンプル（記録行の WR と
             * 同じ値） */
            if (port == 0x40 && !fst_wr40_on) {
                fst_wr40_on = true;
                fst_wr40_val = sample_data(g->w[1]);
                fst_wr40_t = time_us_64();
            }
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
