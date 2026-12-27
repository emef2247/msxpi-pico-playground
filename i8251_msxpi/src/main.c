/*
 * i8251_msxpi - 疑似 i8251 ファームウェア（無印 MSXpi 対応版）
 *
 * MSX 側からは拡張 I/O ポート 40h-42h の i8251 互換デバイスに、
 * PC 側からは USB CDC デバイスに見える。
 * 土台は msx_bus_logger（本人の無印 MSXpi で実証済み）で、
 * ピン配置と enter_safe_state() はそのまま使っている。
 *
 * ピーガー氏の i8251.uf2（typeA 向け）を本人の基板で使うと MSX が
 * 起動しなかった原因は、/RD・/WR・/WAIT を一度も駆動せず入力＋
 * プルダウンのままにしていたこと（リバースエンジニアリングで確認）。
 * 本ファームウェアではロガーと同じく、この 3 本を最初に SIO 出力 High
 * にし、そのまま保持し続ける。
 *
 * /BUSDIR（GPIO29）はロガーと違い駆動する。MSX の仕様では、
 * カートリッジがデータを送る間 /BUSDIR を Low にして本体（および
 * 拡張スロット）のデータバスバッファの向きを切り替える必要がある
 * （観測だけのロガーには不要だった）。読み応答 SM のサイドセットで、
 * データバスを駆動している間だけ Low、それ以外は High にする。
 * ピーガー氏の i8251.uf2 も同じサイドセットの形である。
 *
 * プロトコル（ピーガー氏の i8251 readme および実装の解析どおり）:
 *   初期状態は無効。40h へ 69h を書くと有効、それ以外を書くと無効。
 *   有効時: 40h 読み = 96h、41h 読み = 状態、42h 読み = 受信データ。
 *   41h 書き込みは無視。42h 書き込みは有効時のみ USB 側へ送る。
 *   状態 = 80h | TXEMPTY(bit2) | RXRDY(bit1) | TXRDY(bit0)
 *     TXEMPTY: MSX→PC リングが空
 *     RXRDY  : PC→MSX リングにデータあり
 *     TXRDY  : MSX→PC リングに空きあり（占有が 255 でない）
 *   リングはどちらも 256 バイト、添字は uint8（元の実装と同じ意味論）。
 *
 * バス応答は USB の接続状態に依存しない（元の実装と同じ）。
 *
 * 構成:
 *   core0: USB CDC ポンプ（PC <-> リング）
 *   core1: バス応答係（PIO イベント処理とステージングワードの維持）
 *   PIO0 SM1: 読み応答（i8251_rd_server）
 *   PIO1 SM0: 書き込みサンプラ（i8251_wr_sampler）
 */

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"
#include "pico/multicore.h"

#include "i8251_msxpi.pio.h"

/* ピン配置 : https://github.com/piigaa-densetu-two-dai/MSXpi/blob/main/MSX%CF%80.pdf
 * （msx_bus_logger と同一） */
#define PIN_A0    0
#define PIN_D0   16
#define PIN_D7   23
#define PIN_RD    24  // /RD
#define PIN_WR    25  // /WR
#define PIN_IORQ  26  // /IORQ
#define PIN_SLTSL 27  // /SLTSL
#define PIN_WAIT  28  // /WAIT
#define PIN_BUSDIR 29 // /BUSDIR（読み応答 SM のサイドセットで駆動）

#define PIO_RD pio0
#define SM_RD  1
#define PIO_WR pio1
#define SM_WR  0

/* ===== リングバッファ（各 256 バイト、添字 uint8、SPSC） ===== */
/* PC→MSX: 書き込みは core0（USB 受信）、読み（消費）は core1 */
static uint8_t pc2msx_buf[256];
static volatile uint8_t pc2msx_wr = 0;
static volatile uint8_t pc2msx_rd = 0;
/* MSX→PC: 書き込みは core1（42h 書き込みイベント）、読みは core0（USB 送信） */
static uint8_t msx2pc_buf[256];
static volatile uint8_t msx2pc_wr = 0;
static volatile uint8_t msx2pc_rd = 0;

static inline uint8_t ring_occupancy(volatile uint8_t *wr, volatile uint8_t *rd) {
    return (uint8_t)(*wr - *rd);
}

/* 有効フラグ（core1 のみが書き換える） */
static volatile bool dev_enabled = false;

/* ロガーと同じ安全状態。main の最初に、stdio よりも sleep よりも前に呼ぶ。
 * /RD・/WR・/WAIT はこの後もずっとこの状態を保つ
 * （PIO 化するのは GPIO0-23 だけ。GPIO24-28 は SIO のまま）。 */
void enter_safe_state(void) {
    /* /RD と /WR は OUT+High（MSXロゴ表示のために必須） */
    gpio_init(PIN_RD);    gpio_set_dir(PIN_RD,    GPIO_OUT); gpio_put(PIN_RD,    1);
    gpio_init(PIN_WR);    gpio_set_dir(PIN_WR,    GPIO_OUT); gpio_put(PIN_WR,    1);
    /* /WAIT は OUT+High+プルアップ */
    gpio_init(PIN_WAIT);  gpio_set_dir(PIN_WAIT,  GPIO_OUT); gpio_pull_up(PIN_WAIT); gpio_put(PIN_WAIT, 1);
    /* その他の制御線は入力（Hi-Z） */
    gpio_init(PIN_IORQ);  gpio_set_dir(PIN_IORQ,  GPIO_IN);  gpio_disable_pulls(PIN_IORQ);
    gpio_init(PIN_SLTSL); gpio_set_dir(PIN_SLTSL, GPIO_IN);  gpio_disable_pulls(PIN_SLTSL);
    /* /BUSDIR（GPIO29）はここでは触らない。pio_init_i8251() で読み応答
     * SM のサイドセット出力にし、SM 有効化前に High へ初期化する。 */
}

/* 現在の状態からステージングワードを作る（core1 からのみ呼ぶ）。
 * 形式は i8251_rd_server のコメント参照:
 *   byte0=40h の値(96h), byte1=41h の値(状態), byte2=42h の値(先頭バイト),
 *   byte3=有効マーク(FFh)。無効時は 0。 */
static uint32_t compute_staged_word(void) {
    if (!dev_enabled) return 0u;

    uint8_t status = 0x80;
    if (ring_occupancy(&msx2pc_wr, &msx2pc_rd) == 0)   status |= 0x04; /* TXEMPTY */
    if (ring_occupancy(&pc2msx_wr, &pc2msx_rd) != 0)   status |= 0x02; /* RXRDY */
    if (ring_occupancy(&msx2pc_wr, &msx2pc_rd) != 255) status |= 0x01; /* TXRDY */

    uint8_t data = pc2msx_buf[pc2msx_rd]; /* 先頭バイト（消費はしない） */

    return 0x96u
         | ((uint32_t)status << 8)
         | ((uint32_t)data << 16)
         | (0xFFu << 24);
}

void pio_init_i8251(void) {
    /* GPIO0-23（A0-A15, D0-D7）を PIO0 の入力として初期化し、方向は入力。
     * GPIO24-26（/RD, /WR, /IORQ）は pio_gpio_init() しない
     * （enter_safe_state() の設定を維持するため。ロガーと同じ）。
     * 読み応答 SM の out pindirs が D0-D7 の方向だけを切り替える。 */
    for (int i = PIN_A0; i <= PIN_D7; i++) {
        pio_gpio_init(PIO_RD, i);
        pio_sm_set_consecutive_pindirs(PIO_RD, SM_RD, i, 1, false);
    }

    /* 読み応答（PIO0 SM1） */
    uint off_rd = pio_add_program(PIO_RD, &i8251_rd_server_program);
    pio_sm_config c = i8251_rd_server_program_get_default_config(off_rd);
    sm_config_set_in_pins(&c, PIN_A0);
    sm_config_set_out_pins(&c, PIN_D0, 8);
    sm_config_set_jmp_pin(&c, PIN_IORQ);
    /* サイドセットは /BUSDIR（GPIO29）。count/opt は .pio の
     * .side_set 1 opt から生成された既定設定に入っている。 */
    sm_config_set_sideset_pins(&c, PIN_BUSDIR);
    /* in: 左シフト、autopush 無効（手動 push） */
    sm_config_set_in_shift(&c, false, false, 32);
    /* out: 右シフト、autopull 無効、pull threshold=24（!osre で 43h を排除） */
    sm_config_set_out_shift(&c, true, false, 24);
    pio_sm_init(PIO_RD, SM_RD, off_rd, &c);

    /* /BUSDIR を PIO0 の出力にし、SM 有効化前に High へ初期化する。
     * サイドセットのレジスタはリセット値 0（Low）なので、そのまま
     * 有効化すると最初の読みサイクルが終わるまで Low のままになる。
     * side 1 の nop を exec して High にしておく。
     * 命令語の side ビットは delay/side フィールド（bit12-8）の上位
     * 2 ビットで、opt 形式の side 1 は 0b11 << 11
     * （ピーガー氏の i8251.uf2 の解放命令 0x7888 と同じ符号化）。 */
    pio_gpio_init(PIO_RD, PIN_BUSDIR);
    pio_sm_set_consecutive_pindirs(PIO_RD, SM_RD, PIN_BUSDIR, 1, true);
    pio_sm_exec(PIO_RD, SM_RD, pio_encode_nop() | (0b11u << 11));

    /* 書き込みサンプラ（PIO1 SM0）。GPIO の入力は全ペリフェラルへ
     * 常時供給されるので、機能選択が PIO0 のピンも PIO1 から観測できる
     * （ロガーが SIO 機能のピンを PIO から読めているのと同じ仕組み）。 */
    uint off_wr = pio_add_program(PIO_WR, &i8251_wr_sampler_program);
    c = i8251_wr_sampler_program_get_default_config(off_wr);
    sm_config_set_in_pins(&c, PIN_A0);
    sm_config_set_jmp_pin(&c, PIN_IORQ);
    sm_config_set_in_shift(&c, false, false, 32);
    pio_sm_init(PIO_WR, SM_WR, off_wr, &c);

    /* 初期ステージングワード（無効 = 0）を SM 起動前に投入しておく。
     * 最初の pull noblock は必ずこれを拾う（FIFO が空でないため、
     * 鏡像 X の初期値に依存しない）。 */
    pio_sm_put(PIO_RD, SM_RD, 0u);

    /* 注意: オンボード LED（PICO_DEFAULT_LED_PIN = GPIO25）は
     * この基板では /WR そのものなので、LED としては一切使わない。 */
}

/* ===== core1: バス応答係 =====
 * PIO のイベントを処理し、状態が変わったら新しいステージングワードを
 * 読み応答 SM の TX FIFO へ置く。FIFO には最大 1 ワードだけ置く
 * （空のときだけ置く）ので、SM が次に拾うワードは常に最新の状態。 */
void core1_responder(void) {
    uint8_t last_pc2msx_wr = 0;
    uint8_t last_msx2pc_rd = 0;
    bool dirty = false;

    while (1) {
        /* 読み応答イベント: 値はポート番号 k（40h→0, 41h→1, 42h→2） */
        while (!pio_sm_is_rx_fifo_empty(PIO_RD, SM_RD)) {
            uint32_t ev = pio_sm_get(PIO_RD, SM_RD);
            if (ev == 2) {
                /* 42h が読まれた: 先頭バイトを消費する */
                if (ring_occupancy(&pc2msx_wr, &pc2msx_rd) != 0) {
                    pc2msx_rd++;
                }
            }
            dirty = true;
        }

        /* 書き込みイベント: [15:0]=A0-A15, [23:16]=D0-D7 */
        while (!pio_sm_is_rx_fifo_empty(PIO_WR, SM_WR)) {
            uint32_t ev = pio_sm_get(PIO_WR, SM_WR);
            uint8_t addr = (uint8_t)(ev & 0xFF);
            uint8_t data = (uint8_t)((ev >> 16) & 0xFF);
            if (addr == 0x40) {
                dev_enabled = (data == 0x69);
                dirty = true;
            } else if (addr == 0x42 && dev_enabled) {
                if (ring_occupancy(&msx2pc_wr, &msx2pc_rd) != 255) {
                    msx2pc_buf[msx2pc_wr] = data;
                    msx2pc_wr++;
                }
                dirty = true;
            }
            /* 41h への書き込みは無視（状態は変わらない） */
        }

        /* USB 側の動き（状態バイトに影響する添字の変化）を拾う */
        if (pc2msx_wr != last_pc2msx_wr || msx2pc_rd != last_msx2pc_rd) {
            last_pc2msx_wr = pc2msx_wr;
            last_msx2pc_rd = msx2pc_rd;
            dirty = true;
        }

        if (dirty && pio_sm_get_tx_fifo_level(PIO_RD, SM_RD) == 0) {
            pio_sm_put(PIO_RD, SM_RD, compute_staged_word());
            dirty = false;
        }

        tight_loop_contents();
    }
}

/* ===== メイン ===== */
int main(void) {
    /* 安全状態を最初に作る（stdio 初期化や sleep より前） */
    enter_safe_state();

    stdio_init_all();

    pio_init_i8251();

    multicore_launch_core1(core1_responder);

    pio_sm_set_enabled(PIO_WR, SM_WR, true);
    pio_sm_set_enabled(PIO_RD, SM_RD, true);

    /* core0: USB CDC ポンプ */
    uint8_t txbuf[64];
    while (1) {
        /* PC → MSX リング */
        int ch;
        uint32_t n_rx = 0;
        while (n_rx < 64 && (ch = getchar_timeout_us(0)) >= 0) {
            if (ring_occupancy(&pc2msx_wr, &pc2msx_rd) != 255) {
                pc2msx_buf[pc2msx_wr] = (uint8_t)ch;
                pc2msx_wr++;
            }
            /* 満杯時は捨てる（CDC 側へフロー制御を返す手段が無いため） */
            n_rx++;
        }

        /* MSX → PC リング */
        uint32_t n = 0;
        while (ring_occupancy(&msx2pc_wr, &msx2pc_rd) != 0 && n < sizeof(txbuf)) {
            txbuf[n++] = msx2pc_buf[msx2pc_rd];
            msx2pc_rd++;
        }
        if (n > 0 && stdio_usb_connected()) {
            fwrite(txbuf, 1, n, stdout);
            fflush(stdout);
        }
        /* 未接続時もリングは読み捨てて滞留させない（ロガーと同じ方針）。
         * バスへの応答自体は USB の接続状態に依存しない。 */

        tight_loop_contents();
    }

    return 0;
}
