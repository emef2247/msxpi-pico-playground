#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "hardware/pio.h"
#include "pico/multicore.h"

#include "vsif_relay.pio.h"

/* ピン配置 : msx_bus_logger と同じ（MSXpi 互換ハード）
 * https://github.com/piigaa-densetu-two-dai/MSXpi/blob/main/MSX%CF%80.pdf */
#define PIN_A0    0
#define PIN_D0   16
#define PIN_D7   23
#define PIN_RD    24  // /RD
#define PIN_WR    25  // /WR
#define PIN_IORQ  26  // /IORQ
#define PIN_SLTSL 27  // /SLTSL
#define PIN_WAIT  28  // /WAIT

/* ===== プロトコル定数（DESIGN.md 参照）===== */
#define RELAY_ID        0x52    /* 'R': ポート40h の選択 ID */
#define PORT_ID         0x40
#define PORT_TGT        0x41
#define PORT_DAT        0x42
#define PORT_STAT       0x43

#define PSG_PORT_ADDR   0xA0
#define PSG_PORT_DATA   0xA1

/* PC→Pico テスト形式のレコード種別 */
#define REC_IO_WRITE    0x10
#define REC_PSG_WRITE   0x11
#define REC_WAIT        0x20
#define REC_END         0xFF

/* ===== FIFO（core0 が入れ、core1 が出す）===== */
#define FIFO_ENTRIES 2048
#define FIFO_MASK    (FIFO_ENTRIES - 1)

typedef struct {
    uint8_t  port;        /* 宛先ポート番号 */
    uint8_t  data;        /* データ */
    uint32_t release_us;  /* この時刻（time_us_32 基準）まで Z80 へ出さない */
} FifoEntry;

static FifoEntry fifo[FIFO_ENTRIES];
static volatile uint32_t fifo_wr = 0;   /* core0 のみが進める */
static volatile uint32_t fifo_rd = 0;   /* core1 のみが進める */

static bool fifo_push(uint8_t port, uint8_t data, uint32_t release_us) {
    uint32_t wr = fifo_wr;
    if (wr - fifo_rd >= FIFO_ENTRIES) return false;    /* 満杯 */
    FifoEntry *e = &fifo[wr & FIFO_MASK];
    e->port = port;
    e->data = data;
    e->release_us = release_us;
    __atomic_store_n(&fifo_wr, wr + 1u, __ATOMIC_RELEASE);
    return true;
}

/* 満杯なら空くまで待つ（USB 側の読みが止まることで PC 側が自然に待つ） */
static void fifo_push_blocking(uint8_t port, uint8_t data, uint32_t release_us) {
    while (!fifo_push(port, data, release_us)) {
        tight_loop_contents();
    }
}

static bool fifo_head(FifoEntry *out) {
    uint32_t rd = __atomic_load_n(&fifo_rd, __ATOMIC_ACQUIRE);
    if (rd == __atomic_load_n(&fifo_wr, __ATOMIC_ACQUIRE)) return false;
    *out = fifo[rd & FIFO_MASK];
    return true;
}

static void fifo_pop(void) {
    uint32_t rd = __atomic_load_n(&fifo_rd, __ATOMIC_ACQUIRE);
    __atomic_store_n(&fifo_rd, rd + 1u, __ATOMIC_RELEASE);
}

static uint32_t fifo_count(void) {
    return __atomic_load_n(&fifo_wr, __ATOMIC_ACQUIRE) -
           __atomic_load_n(&fifo_rd, __ATOMIC_ACQUIRE);
}

/* 時刻の到来判定（uint32 の折り返しに安全な形） */
static bool time_due(uint32_t release_us) {
    return (int32_t)(time_us_32() - release_us) >= 0;
}

/* ===== バス初期状態（msx_bus_logger の enter_safe_state と同じ考え方）===== */
static void enter_safe_state(void) {
    gpio_init(PIN_RD);    gpio_set_dir(PIN_RD,    GPIO_OUT); gpio_put(PIN_RD,    1);
    gpio_init(PIN_WR);    gpio_set_dir(PIN_WR,    GPIO_OUT); gpio_put(PIN_WR,    1);
    gpio_init(PIN_WAIT);  gpio_set_dir(PIN_WAIT,  GPIO_OUT); gpio_pull_up(PIN_WAIT); gpio_put(PIN_WAIT, 1);
    gpio_init(PIN_IORQ);  gpio_set_dir(PIN_IORQ,  GPIO_IN);  gpio_disable_pulls(PIN_IORQ);
    gpio_init(PIN_SLTSL); gpio_set_dir(PIN_SLTSL, GPIO_IN);  gpio_disable_pulls(PIN_SLTSL);
    /* データバスは通常は入力（ハイインピーダンス）。アドレスバスも入力 */
    for (int i = PIN_A0; i <= 15; i++) { gpio_init(i); gpio_set_dir(i, GPIO_IN); gpio_disable_pulls(i); }
    for (int i = PIN_D0; i <= PIN_D7; i++) { gpio_init(i); gpio_set_dir(i, GPIO_IN); gpio_disable_pulls(i); }
}

/* ===== データバス駆動（core1 専用）===== */
#define DATA_BUS_MASK (0xFFu << PIN_D0)

static inline void bus_drive(uint8_t v) {
    gpio_put_masked(DATA_BUS_MASK, ((uint32_t)v) << PIN_D0);
    gpio_set_dir_masked(DATA_BUS_MASK, DATA_BUS_MASK);
}

static inline void bus_release(void) {
    gpio_set_dir_masked(DATA_BUS_MASK, 0);
}

/* ===== PIO 初期化 ===== */
static PIO  relay_pio = pio0;
static uint relay_sm  = 0;

static void pio_init_relay(void) {
    uint offset = pio_add_program(relay_pio, &vsif_relay_program);
    pio_sm_config c = vsif_relay_program_get_default_config(offset);

    sm_config_set_in_pins(&c, PIN_A0);
    sm_config_set_jmp_pin(&c, PIN_RD);          /* 読み/書きの振り分け */
    sm_config_set_in_shift(&c, true, false, 32); /* 手動 push、threshold 32 */
    sm_config_set_out_shift(&c, true, false, 32);/* OSR は下位から out（A0 が先） */
    sm_config_set_sideset(&c, 1, true, false);  /* side-set 1bit, opt */
    sm_config_set_sideset_pins(&c, PIN_WAIT);

    /* アドレスバス＋データバスを PIO 入力に（サンプリング用）。
     * /RD・/WR・/IORQ はロガーと同様 pio_gpio_init しない
     * （enter_safe_state の設定を維持し、wait/jmp pin はパッド入力で読む）。 */
    for (int i = PIN_A0; i <= PIN_D7; i++) {
        pio_gpio_init(relay_pio, i);
        pio_sm_set_consecutive_pindirs(relay_pio, relay_sm, i, 1, false);
    }
    pio_sm_init(relay_pio, relay_sm, offset, &c);   /* SM はまだ有効化しない */

    /* /WAIT の引き継ぎ: ピンを PIO の出力にする前に、side-set の出力値を
     * 先に 1（解放）へしておく。SM 停止中に pio_sm_exec で先頭命令
     * （nop side 1）を1回実行すると side-set 出力が 1 になるので、
     * 出力へ切り替えた瞬間に /WAIT が Low へ落ちることはない。
     * ピンがまだ入力の間は enter_safe_state のプルアップが High を保ち、
     * それまではロガーと同じく SIO 出力 High で解放を維持している。 */
    pio_sm_exec(relay_pio, relay_sm, vsif_relay_program_instructions[0]);
    pio_gpio_init(relay_pio, PIN_WAIT);
    pio_sm_set_consecutive_pindirs(relay_pio, relay_sm, PIN_WAIT, 1, true);

    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, 0);
}

/* core1 がサンプルを受け取れるようになってから SM を動かす。
 * SM を先に有効化すると、有効化から core1 起動までの間に来た
 * 自ポート宛の読みが、応答者不在のまま /WAIT で駐車してしまう。 */
static void relay_start(void) {
    pio_sm_set_enabled(relay_pio, relay_sm, true);
}

/* ===== core1: バス応答 =====
 * PIO からサンプルを受け取り、ポートごとに処理する。
 * 読みサイクルでは PIO が /WAIT を保持したまま解放トークンを待っているので、
 * ここでの処理時間はバスの正しさに影響しない。 */
static volatile bool relay_enabled = false;

static void core1_responder(void) {
    while (1) {
        uint32_t raw = pio_sm_get_blocking(relay_pio, relay_sm);
        uint8_t addr = (uint8_t)(raw & 0xFF);
        uint8_t data = (uint8_t)((raw >> 16) & 0xFF);
        bool is_write = !(raw & (1u << 25));    /* /WR が Low（書き込みサンプルの印） */

        if (is_write) {
            /* 書き込みは PIO が /WAIT をかけていないので、ここは素通し処理のみ。
             * 40h への選択書き込みだけ扱う（反映は次の読みまでに間に合えばよい）。 */
            if (addr == PORT_ID) {
                relay_enabled = (data == RELAY_ID);
            }
            continue;
        }

        /* ここに来た読みは、PIO が 40h-43h と完全デコードして /WAIT で
         * 駐車させたものだけ。サンプルのビット判定で読みに見えない場合
         * でも、解放トークンは必ず返すこと。返し忘れると Z80 が /WAIT で
         * 止まり続け、本体ごとハングする。駆動しない場合（未有効化など）
         * も、値を出さずにトークンだけ返して解放する。 */
        bool    drive = false;
        bool    pop_after = false;
        uint8_t byte = 0;

        if (relay_enabled) {
            switch (addr) {
            case PORT_ID:
                byte = RELAY_ID;
                drive = true;
                break;
            case PORT_TGT: {
                /* 先頭の件が来て、解放時刻になるまで待つ（Z80 は /WAIT で駐車中）。
                 * ステージ1ではここで素直に待つ。長時間駐車の逃げはステージ2。 */
                FifoEntry e;
                while (!fifo_head(&e)) tight_loop_contents();
                while (!time_due(e.release_us)) tight_loop_contents();
                byte = e.port;
                drive = true;
                break;
            }
            case PORT_DAT: {
                FifoEntry e;
                while (!fifo_head(&e)) tight_loop_contents();
                while (!time_due(e.release_us)) tight_loop_contents();
                byte = e.data;
                drive = true;
                pop_after = true;               /* データ読みで1件確定 */
                break;
            }
            case PORT_STAT: {
                uint32_t n = fifo_count();
                byte = (uint8_t)((n > 0 ? 0x01 : 0) |
                                 (n >= FIFO_ENTRIES / 2 ? 0x02 : 0) |
                                 (relay_enabled ? 0x04 : 0));
                drive = true;
                break;
            }
            default:
                break;
            }
        }

        if (drive) bus_drive(byte);
        pio_sm_put_blocking(relay_pio, relay_sm, 0);    /* 解放トークン */
        if (drive) {
            /* /RD が戻るまで駆動を続け、戻ったら直ちにバスを離す */
            while (gpio_get(PIN_RD) == 0) tight_loop_contents();
            bus_release();
        }
        if (pop_after) fifo_pop();
    }
}

/* ===== core0: USB CDC 取り込みとテスト形式の解釈 ===== */
typedef enum {
    PS_MAGIC1, PS_MAGIC2, PS_VERSION,
    PS_RECORD, PS_IO_PORT, PS_IO_DATA,
    PS_PSG_REG, PS_PSG_DATA,
    PS_WAIT_LO, PS_WAIT_HI,
} ParseState;

static void core0_ingress(void) {
    ParseState st = PS_MAGIC1;
    uint32_t stream_clock_us = 0;   /* 現在のストリームの音楽的時刻（絶対時刻 µs） */
    uint8_t  tmp_port = 0, tmp_reg = 0, tmp_lo = 0;

    while (1) {
        int ch = getchar_timeout_us(0);
        if (ch < 0) {
            gpio_put(PICO_DEFAULT_LED_PIN, fifo_count() > 0 ? 1 : 0);
            tight_loop_contents();
            continue;
        }
        uint8_t b = (uint8_t)ch;
        switch (st) {
        case PS_MAGIC1:
            if (b == 'V') st = PS_MAGIC2;
            break;
        case PS_MAGIC2:
            st = (b == 'R') ? PS_VERSION : PS_MAGIC1;
            break;
        case PS_VERSION:
            if (b == 1) {
                stream_clock_us = time_us_32();
                st = PS_RECORD;
            } else {
                st = PS_MAGIC1;
            }
            break;
        case PS_RECORD:
            switch (b) {
            case REC_IO_WRITE:  st = PS_IO_PORT;  break;
            case REC_PSG_WRITE: st = PS_PSG_REG;  break;
            case REC_WAIT:      st = PS_WAIT_LO;  break;
            case REC_END:       st = PS_MAGIC1;   break;
            default:            st = PS_MAGIC1;   break;  /* 同期ずれ: 次の開始を探す */
            }
            break;
        case PS_IO_PORT:
            tmp_port = b;
            st = PS_IO_DATA;
            break;
        case PS_IO_DATA:
            fifo_push_blocking(tmp_port, b, stream_clock_us);
            st = PS_RECORD;
            break;
        case PS_PSG_REG:
            tmp_reg = b;
            st = PS_PSG_DATA;
            break;
        case PS_PSG_DATA:
            fifo_push_blocking(PSG_PORT_ADDR, tmp_reg, stream_clock_us);
            fifo_push_blocking(PSG_PORT_DATA, b,       stream_clock_us);
            st = PS_RECORD;
            break;
        case PS_WAIT_LO:
            tmp_lo = b;
            st = PS_WAIT_HI;
            break;
        case PS_WAIT_HI: {
            uint32_t samples = (uint32_t)tmp_lo | ((uint32_t)b << 8);
            /* 44100Hz のサンプル数を µs へ（割り算はここだけ） */
            stream_clock_us += (uint32_t)(((uint64_t)samples * 1000000u) / 44100u);
            st = PS_RECORD;
            break;
        }
        }
    }
}

int main(void) {
    stdio_init_all();
    sleep_ms(250);
    enter_safe_state();
    pio_init_relay();
    multicore_launch_core1(core1_responder);
    relay_start();              /* 応答者（core1）が立ってから SM を有効化 */
    core0_ingress();
    return 0;
}
