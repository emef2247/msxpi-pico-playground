#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "hardware/pio.h"
#include "pico/multicore.h"   /* multicore_launch_core1() に必要 */

#include "vsif_relay.pio.h"

/* ピン配置 : msx_bus_logger と同じ（MSXpi 互換ハード）
 * https://github.com/piigaa-densetu-two-dai/MSXpi/blob/main/MSX%CF%80.pdf */

#define PIN_A0    0
#define PIN_A1    1
#define PIN_A2    2
#define PIN_A3    3
#define PIN_A4    4
#define PIN_A5    5
#define PIN_A6    6
#define PIN_A7    7
#define PIN_A8    8
#define PIN_A9    9
#define PIN_A10  10
#define PIN_A11  11
#define PIN_A12  12
#define PIN_A13  13
#define PIN_A14  14
#define PIN_A15  15

#define PIN_D0   16
#define PIN_D1   17
#define PIN_D2   18
#define PIN_D3   19
#define PIN_D4   20
#define PIN_D5   21
#define PIN_D6   22
#define PIN_D7   23

#define PIN_RD    24  // /RD
#define PIN_WR    25  // /WR
#define PIN_IORQ  26  // /IORQ
#define PIN_SLTSL 27  // /SLTSL
#define PIN_WAIT  28  // /WAIT
#define PIN_BUSDIR 29 // BUSDIR（未使用）

/* ===== プロトコル定数（DESIGN.md 参照）===== */
#define RELAY_ID        0x52    /* 'R': ポート40h の選択 ID */
#define PORT_ID         0x40
#define PORT_STAT       0x41
#define PORT_TGT        0x42
#define PORT_DAT        0x43

#define PSG_PORT_ADDR   0xA0
#define PSG_PORT_DATA   0xA1

/* PC→Pico テスト形式のレコード種別 */
#define REC_IO_WRITE    0x10
#define REC_PSG_WRITE   0x11
#define REC_WAIT        0x20
#define REC_END         0xFF

/* oe_gate SM の OSR に保持させるパターン
 * （下位バイト 0FFh = 出力にする、第2バイト 00h = 入力へ戻す） */
#define OE_PATTERN      0x000000FFu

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

/* ===== バス初期状態（msx_bus_logger の enter_safe_state と同一）=====
 * /WAIT はここで OUT+High（解放）に固定したまま、PIO には渡さない。
 * ロガーと同じく、本ファームウェアは /WAIT を一切駆動しない。 */
void enter_safe_state(void) {
    /* /RD と /WR は OUT+High（MSXロゴ表示のために必須） */
    gpio_init(PIN_RD);    gpio_set_dir(PIN_RD,    GPIO_OUT); gpio_put(PIN_RD,    1);
    gpio_init(PIN_WR);    gpio_set_dir(PIN_WR,    GPIO_OUT); gpio_put(PIN_WR,    1);
    /* /WAIT は OUT+High+プルアップ */
    gpio_init(PIN_WAIT);  gpio_set_dir(PIN_WAIT,  GPIO_OUT); gpio_pull_up(PIN_WAIT); gpio_put(PIN_WAIT, 1);
    /* その他の制御線は入力（Hi-Z） */
    gpio_init(PIN_IORQ);  gpio_set_dir(PIN_IORQ,  GPIO_IN);  gpio_disable_pulls(PIN_IORQ);
    gpio_init(PIN_SLTSL); gpio_set_dir(PIN_SLTSL, GPIO_IN);  gpio_disable_pulls(PIN_SLTSL);
}

/* ===== PIO 初期化 =====
 * GPIO の初期化の型はロガーの pio_init_logger と同じ:
 *   GPIO0-23（A0-A15, D0-D7）だけ pio_gpio_init して入力にし、
 *   GPIO24-28（/RD, /WR, /IORQ, /SLTSL, /WAIT）は pio_gpio_init しない
 *   （enter_safe_state の設定を維持し、PIO はパッド入力として読む）。
 * ロガーとの差分:
 *   - SM を2つ使う（vsif_relay 本体 + oe_gate）。oe_gate は
 *     データバスの OE だけを担う補助 SM。
 *   - SM の有効化はここでは行わない。事前配置ワードの初期投入と
 *     core1 の起動が済んでから main() が両 SM を有効化する
 *     （最初の読みから事前配置ワードで応答するため）。
 *     oe_gate も選択を待たずバス応答の開始と同時に有効化する:
 *     ポート 40h の ID 応答は選択状態に依存しない基本応答であり、
 *     未選択でも 40h-43h と確定した読みには事前配置ワードで
 *     応答する（選択が制御するのは ack の受理と状態 bit2 だけ）。 */
PIO  relay_pio = pio0;
uint relay_sm  = 0;
uint oe_sm     = 1;

void pio_init_relay(void) {
    uint offset = pio_add_program(relay_pio, &vsif_relay_program);
    pio_sm_config c = vsif_relay_program_get_default_config(offset);

    /* in_base = GPIO0 (A0): in pins, 32 でアドレス+データ+制御線を一括取り込む */
    sm_config_set_in_pins(&c, PIN_A0);
    /* jmp_pin = /RD: 読み/書きの振り分け（ロガーは /WR を設定するが
     * 自プログラムでは使っていない。本機は /RD を実際に使う） */
    sm_config_set_jmp_pin(&c, PIN_RD);
    /* 右シフト、autopush 無効（.pio が手動 push するため）、threshold=32
     * （ロガーは左シフト。こちらは OSR の下位ビット側からアドレスを
     *   判定し、事前配置ワードのバイト選択も下位から行うため右シフト） */
    sm_config_set_in_shift(&c, true, false, 32);
    /* out_base = GPIO16 (D0), 8本: データバスの値ラッチ用 */
    sm_config_set_out_pins(&c, PIN_D0, 8);
    sm_config_set_out_shift(&c, true, false, 32);

    /* GPIO0-23（A0-A15, D0-D7）を PIO 入力として初期化
     * GPIO24-28（/RD, /WR, /IORQ, /SLTSL, /WAIT）は pio_gpio_init() しない
     * （enter_safe_state() の設定を維持するため） */
    for (int i = PIN_A0; i <= PIN_D7; i++) {
        pio_gpio_init(relay_pio, i);
        pio_sm_set_consecutive_pindirs(relay_pio, relay_sm, i, 1, false);
    }

    pio_sm_init(relay_pio, relay_sm, offset, &c);

    /* oe_gate: データバスの OE 専用 SM */
    uint offset2 = pio_add_program(relay_pio, &oe_gate_program);
    pio_sm_config c2 = oe_gate_program_get_default_config(offset2);
    sm_config_set_out_pins(&c2, PIN_D0, 8);
    sm_config_set_out_shift(&c2, true, false, 32);
    pio_sm_init(relay_pio, oe_sm, offset2, &c2);
    pio_sm_set_consecutive_pindirs(relay_pio, oe_sm, PIN_D0, 8, false);

    /* オンボードLED初期化 */
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, 0);
}

/* ===== core1: バス係 =====
 * 役割は2つだけ。読みサイクルの応答そのものは PIO が事前配置ワードで
 * 行うので、ここは読み経路には入らない。
 *   1. PIO から書き込みイベントを受け、40h への選択書き込み
 *      （転送経路の有効化/無効化。効くのは 43h への ack の受理と
 *        状態 bit2 だけで、バス駆動の可否は選択に依存しない）と、
 *      43h への ack 書き込み（FIFO 先頭の1件を確定させる）を処理する。
 *   2. 事前配置ワード（40h-43h の読み値4バイト）を組み立てて、
 *      変化したら PIO の TX FIFO へ投入する。40h のバイトは
 *      ID (52h) の定数で、選択状態・USB・FIFO のいずれにも
 *      依存しない（デバイス存在の基本応答）。FIFO 先頭の件は
 *      release_us が到来するまで「データあり」を立てない
 *      （時刻の管理はここで行い、Z80 側はポーリングするだけ）。
 * ack の直後は、先に「データなし」のワード（ギャップ）を必ず1回
 * 投入してから次の件を出す。Z80 側は ready の立ち下がりを観測して
 * 初めて次の ready を信じるので、古いワードの読み直しによる
 * 二重配送が起きない。 */
static void core1_bus_tender(void) {
    bool     relay_enabled = false;
    bool     gap_pending = false;   /* 次に投入するワードは ready=0 のギャップ */
    uint32_t last_word = RELAY_ID;  /* 初期投入した ID のみのワードと同じ */

    while (1) {
        /* 書き込みイベントを全て処理する */
        while (!pio_sm_is_rx_fifo_empty(relay_pio, relay_sm)) {
            uint32_t raw = pio_sm_get(relay_pio, relay_sm);
            uint8_t addr = (uint8_t)(raw & 0xFF);
            uint8_t data = (uint8_t)((raw >> 16) & 0xFF);
            bool is_write = !(raw & (1u << 25));    /* /WR が Low */

            if (!is_write) continue;    /* 割込み応答サイクル等の拾い物は無視 */
            if (addr == PORT_ID) {
                relay_enabled = (data == RELAY_ID);
            } else if (addr == PORT_DAT && relay_enabled) {
                /* ack: 表示中の先頭1件を確定させる */
                FifoEntry e;
                if (fifo_head(&e) && time_due(e.release_us)) {
                    fifo_pop();
                    gap_pending = true;
                }
            }
        }

        /* 事前配置ワードを組み立てる */
        FifoEntry head;
        bool has = fifo_head(&head);
        bool ready = relay_enabled && has && time_due(head.release_us) && !gap_pending;
        uint32_t n = fifo_count();
        uint8_t b_id   = RELAY_ID;  /* 定数: 選択状態に依存しない基本応答 */
        uint8_t b_stat = relay_enabled
            ? (uint8_t)((ready ? 0x01 : 0x00) |
                        (n >= FIFO_ENTRIES / 2 ? 0x02 : 0x00) | 0x04)
            : 0x00;
        uint8_t b_tgt  = ready ? head.port : 0x00;
        uint8_t b_dat  = ready ? head.data : 0x00;
        uint32_t word = (uint32_t)b_id |
                        ((uint32_t)b_stat << 8) |
                        ((uint32_t)b_tgt << 16) |
                        ((uint32_t)b_dat << 24);
        if (word != last_word && !pio_sm_is_tx_fifo_full(relay_pio, relay_sm)) {
            pio_sm_put(relay_pio, relay_sm, word);
            last_word = word;
            gap_pending = false;    /* ギャップでも通常ワードでも、投入できたら次へ */
        }

        tight_loop_contents();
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

/* ===== メイン =====
 * 初期化の順序はロガーと意図的に違う。ロガーは stdio 初期化と
 * sleep_ms(250) の後にバス側を立ち上げるが、本機はバス応答を
 * 最優先で立ち上げる: MSX の BIOS は電源投入後すぐにカートリッジの
 * INIT を呼ぶので、バス側が応答できるようになるまでの時間が
 * そのまま ID ハンドシェイクの成否を決める。USB (stdio) の
 * 初期化はバス応答の後でよい（列挙が遅れても core0 の取り込みが
 * 少し遅れるだけ）。 */
int main(void) {
    enter_safe_state();

    pio_init_relay();

    /* 事前配置の初期投入（SM 有効化の前に済ませる）:
     * oe_gate には OE パターン、本体には ID のみのワードを入れる。
     * これで SM を有効化した瞬間から、40h の読みには 52h で
     * 応答できる（選択も core1 の組み立ても待たない）。 */
    pio_sm_put_blocking(relay_pio, oe_sm, OE_PATTERN);
    pio_sm_put_blocking(relay_pio, relay_sm, (uint32_t)RELAY_ID);

    /* core1 をバス係として起動 */
    multicore_launch_core1(core1_bus_tender);

    /* 両 SM を有効化する。oe_gate を先に有効化しておくと、
     * 本体が最初の読みで立てた IRQ を oe_gate 側の
     * 「古い合図のクリア」に食われずに済む。 */
    pio_sm_set_enabled(relay_pio, oe_sm, true);
    pio_sm_set_enabled(relay_pio, relay_sm, true);

    /* バス応答が立ち上がってから USB を初期化する */
    stdio_init_all();

    core0_ingress();
    return 0;
}
