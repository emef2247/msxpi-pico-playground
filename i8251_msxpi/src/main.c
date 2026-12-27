/*
 * i8251_msxpi - 疑似 i8251 ファームウェア（無印 MSXpi 対応版）v2
 *
 * MSX 側からは拡張 I/O ポート 40h-42h の i8251 互換デバイスに、
 * PC 側からは USB CDC デバイスに見える。相手は VGM_mpi.rom。
 *
 * 方針（2026-12-28 本人指示）: ピーガー氏の i8251.uf2（typeA 向け）
 * をバイナリから復元した実装そのままにし、意図的な違いは
 * 「ロガーの安全な初期化」だけにする。v1 の自前設計
 * （ステージングワード方式）は実機で有無判定（40h へ 69h 書き込み
 * → 40h 読みで 96h）を通過しなかったため廃止した。
 *
 * 彼の実装に合わせているもの:
 *   - PIO プログラム（PIO0 SM0 = 書き込みサンプラ、SM1 = 読み応答）
 *     は彼の命令語と一語単位で同一（ビルド時に照合する）。
 *     配置も彼と同じく、サンプラがオフセット 0、読み応答が 4。
 *   - SM 設定レジスタ値（pinctrl 0x00807410 / 0x40807410、
 *     shiftctrl 0x01890000、clkdiv 1.0、jmp_pin = GPIO26）。
 *   - 起動手順: コア電圧 1.20V → 10ms → check_sys_clock_khz
 *     (250000) → 失敗時は彼の文面を表示 → 成否によらず
 *     set_sys_clock_pll で適用（彼の main の命令順どおり）。
 *   - CPU 側は単一コアのポーリングループで、書き込みサンプルを
 *     処理し、読みサンプル1つにつき応答ワードをちょうど1つ
 *     SM1 の TX FIFO へ生書きする（彼のループと同じ意味論）。
 *     応答ワードは 0xFFFFFF00 | 値（40h は 96h）。
 *   - USB は TinyUSB の CDC アプリケーション。ディスクリプタは
 *     彼のバイナリから抽出したバイト列そのまま
 *     （usb_descriptors.c）。リングは送受信とも 256 バイト、
 *     添字 uint8、格納時の占有チェック無し（彼の実装どおり）。
 *   - ビルド形式は彼と同じ copy-to-RAM。
 *
 * 意図的な違いは、次の「安全な初期化」だけ:
 *   - 起動直後（他の初期化より前）にロガーの enter_safe_state()
 *     を実行し、/RD（GPIO24）・/WR（GPIO25）・/WAIT（GPIO28）を
 *     SIO 出力 High に保持し続ける。GPIO24・25・28 は彼の初期化
 *     と違い PIO 機能へ切り替えない（PIO の入力は機能選択に
 *     よらずパッドから読める。ロガーが実証済み）。
 *   - 彼の main は初期化で GPIO28・29 の値と方向を設定する
 *     （set_pins/set_pindirs_with_mask）。この基板では GPIO28 =
 *     /WAIT が値 0・方向=出力となり、/WAIT が Low に駆動されて
 *     Z80 が止まる。ここでは GPIO29（/BUSDIR、値 1・方向=出力）
 *     の分だけを再現し、GPIO28 には触らない。これも上の
 *     安全初期化の一部である。
 *
 * なお、USB スタックの駆動は彼の割り込みハンドラ方式ではなく
 * メインループ内の tud_task() で行う（MSX から見える振る舞い
 * ＝ CDC のバイト列とリングの意味論は同じ）。Pico SDK は
 * 2.3.1 を使用（彼は 2.2.0）。この2点はビルド環境の都合で
 * 残る差異として明記する。
 *
 * プロトコル（ピーガー氏の i8251 readme および実装の解析どおり）:
 *   初期状態は無効。40h へ 69h を書くと有効、それ以外を書くと無効。
 *   有効時: 40h 読み = 96h、41h 読み = 状態、42h 読み = 受信データ。
 *   41h 書き込みは無視。42h 書き込みは有効時のみ USB 側へ送る。
 *   状態 = 80h | TXEMPTY(bit2) | RXRDY(bit1) | TXRDY(bit0)
 *     TXEMPTY: MSX→PC リングが空
 *     RXRDY  : PC→MSX リングにデータあり
 *     TXRDY  : MSX→PC リングに空きあり（占有が 255 でない）
 *   42h 読みには占有チェックが無く、読み添字は応答ワードを
 *   作る時点で進む（彼の実装どおり）。
 *
 * バス応答は USB の接続状態に依存しない（彼の実装と同じ）。
 */

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/vreg.h"
#include "hardware/clocks.h"
#include "tusb.h"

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

#define PIO_BUS pio0
#define SM_WR   0     /* 書き込みサンプラ（彼の SM0） */
#define SM_RD   1     /* 読み応答（彼の SM1） */

/* 彼の SM 設定レジスタ値（バイナリから抽出） */
#define HIS_PINCTRL_WR   0x00807410u  /* SM0: in_base=0, out_base=16 */
#define HIS_PINCTRL_RD   0x40807410u  /* SM1: 同上 + sideset_base=29, count=2 */
#define HIS_SHIFTCTRL    0x01890000u  /* autopush 24bit, out 右シフト */

/* ===== リングバッファ（各 256 バイト、添字 uint8） =====
 * 彼の実装と同じ意味論: 格納時に占有チェックをしない。 */
static uint8_t pc2msx_buf[256];   /* PC→MSX */
static uint8_t pc2msx_wr = 0;
static uint8_t pc2msx_rd = 0;
static uint8_t msx2pc_buf[256];   /* MSX→PC */
static uint8_t msx2pc_wr = 0;
static uint8_t msx2pc_rd = 0;

/* 有効フラグ */
static bool dev_enabled = false;

/* ロガーと同じ安全状態。main の最初に、他の初期化よりも前に呼ぶ。
 * /RD・/WR・/WAIT はこの後もずっとこの状態を保つ。 */
void enter_safe_state(void) {
    /* /RD と /WR は OUT+High（MSXロゴ表示のために必須） */
    gpio_init(PIN_RD);    gpio_set_dir(PIN_RD,    GPIO_OUT); gpio_put(PIN_RD,    1);
    gpio_init(PIN_WR);    gpio_set_dir(PIN_WR,    GPIO_OUT); gpio_put(PIN_WR,    1);
    /* /WAIT は OUT+High+プルアップ */
    gpio_init(PIN_WAIT);  gpio_set_dir(PIN_WAIT,  GPIO_OUT); gpio_pull_up(PIN_WAIT); gpio_put(PIN_WAIT, 1);
    /* その他の制御線は入力（Hi-Z） */
    gpio_init(PIN_IORQ);  gpio_set_dir(PIN_IORQ,  GPIO_IN);  gpio_disable_pulls(PIN_IORQ);
    gpio_init(PIN_SLTSL); gpio_set_dir(PIN_SLTSL, GPIO_IN);  gpio_disable_pulls(PIN_SLTSL);
    /* /BUSDIR（GPIO29）はここでは触らない。pio_init_i8251() で
     * 読み応答 SM の出力として初期化する。 */
}

/* 状態バイト（彼の実装の真理値計算どおり） */
static uint8_t compute_status(void) {
    uint8_t status = 0x80;
    if ((uint8_t)(msx2pc_wr - msx2pc_rd) == 0)   status |= 0x04; /* TXEMPTY */
    if ((uint8_t)(pc2msx_wr - pc2msx_rd) != 0)   status |= 0x02; /* RXRDY */
    if ((uint8_t)(msx2pc_wr - msx2pc_rd) != 255) status |= 0x01; /* TXRDY */
    return status;
}

void pio_init_i8251(void) {
    /* GPIO の機能選択: 彼の main は GPIO0-29 を全て PIO0 にする。
     * ここでは安全初期化が担う GPIO24・25・28 を除いて PIO0 に
     * する（PIO の入力は機能選択によらずパッドから読める）。 */
    for (int i = PIN_A0; i <= PIN_D7; i++) {
        pio_gpio_init(PIO_BUS, i);
    }
    pio_gpio_init(PIO_BUS, PIN_IORQ);
    pio_gpio_init(PIO_BUS, PIN_SLTSL);
    pio_gpio_init(PIO_BUS, PIN_BUSDIR);

    /* プログラム配置: サンプラを先に置いてオフセット 0、
     * 読み応答を続けてオフセット 4 にする（彼の配置どおり。
     * 読み応答側の絶対ジャンプ先 0 はサンプラ先頭を指す）。 */
    uint off_wr = pio_add_program(PIO_BUS, &i8251_wr_sampler_program);
    uint off_rd = pio_add_program(PIO_BUS, &i8251_rd_server_program);

    /* SM0（書き込みサンプラ）の設定を組み立てる。
     * pinctrl / shiftctrl は彼のレジスタ値をそのまま使う。
     * clkdiv は生成既定 = 1.0（彼の値 0x00010000 と同じ）。 */
    pio_sm_config c_wr = i8251_wr_sampler_program_get_default_config(off_wr);
    sm_config_set_jmp_pin(&c_wr, PIN_IORQ);
    c_wr.pinctrl   = HIS_PINCTRL_WR;
    c_wr.shiftctrl = HIS_SHIFTCTRL;

    /* SM1（読み応答）の設定。execctrl の SIDE_EN（side_set opt の
     * 有効ビット）だけは彼の値に合わせて立てる
     * （最終的な execctrl = 0x5A010200、彼の値と一致）。 */
    pio_sm_config c_rd = i8251_rd_server_program_get_default_config(off_rd);
    sm_config_set_jmp_pin(&c_rd, PIN_IORQ);
    c_rd.execctrl |= PIO_SM0_EXECCTRL_SIDE_EN_BITS;
    c_rd.pinctrl   = HIS_PINCTRL_RD;
    c_rd.shiftctrl = HIS_SHIFTCTRL;

    /* /BUSDIR（GPIO29）: 彼の main が pio_sm_init の前に行う
     * set_pins_with_mask / set_pindirs_with_mask のうち、
     * GPIO29 に対する分（値 1、方向 = 出力）だけを読み応答 SM で
     * 再現する。サイドセットが BUSDIR を駆動するには方向が要る。
     * GPIO28（/WAIT）は安全初期化が担うため、彼の mask から
     * 外している。 */
    pio_sm_set_pins_with_mask(PIO_BUS, SM_RD,
                              1u << PIN_BUSDIR, 1u << PIN_BUSDIR);
    pio_sm_set_pindirs_with_mask(PIO_BUS, SM_RD,
                                 1u << PIN_BUSDIR, 1u << PIN_BUSDIR);

    /* 彼の順序どおり、SM ごとに初期化して有効化する */
    pio_sm_init(PIO_BUS, SM_WR, off_wr, &c_wr);
    pio_sm_set_enabled(PIO_BUS, SM_WR, true);
    pio_sm_init(PIO_BUS, SM_RD, off_rd, &c_rd);
    pio_sm_set_enabled(PIO_BUS, SM_RD, true);

    /* 注意: オンボード LED（PICO_DEFAULT_LED_PIN = GPIO25）は
     * この基板では /WR そのものなので、LED としては一切使わない。 */
}

/* 書き込みサンプル（SM0 の RX FIFO）の処理。彼のループと同じ:
 * [7:0]=A0-A7, [23:16]=D0-D7。 */
static void process_write_sample(uint32_t s) {
    uint8_t addr = (uint8_t)(s & 0xFF);
    uint8_t data = (uint8_t)((s >> 16) & 0xFF);
    if (addr == 0x40) {
        dev_enabled = (data == 0x69);
    } else if (addr == 0x42 && dev_enabled) {
        /* 彼の実装には占有チェックが無い（満杯時は古いデータを上書き） */
        msx2pc_buf[msx2pc_wr] = data;
        msx2pc_wr++;
    }
    /* 41h への書き込みは無視 */
}

/* 読みサンプル（SM1 の RX FIFO）1つにつき、応答ワードを
 * ちょうど1つ SM1 の TX FIFO へ生書きする（彼のループと同じ）。
 * 応答ワード形式: 応答する読みは 0xFFFFFF00 | 値
 * （40h の値 0x96 は、彼のコードの (addr - 0xAA) の下位バイト）。
 * 応答しない読み・無効時は 0。
 * 42h 読みの消費（読み添字の前進）は応答ワードを作る時点で
 * 行う（彼の実装どおり。占有チェックも無い）。 */
static void answer_read_sample(uint32_t s) {
    uint8_t addr = (uint8_t)(s & 0xFF);
    uint32_t word = 0;
    if (dev_enabled) {
        if (addr == 0x40) {
            word = 0xFFFFFF00u | 0x96u;
        } else if (addr == 0x41) {
            word = 0xFFFFFF00u | compute_status();
        } else if (addr == 0x42) {
            word = 0xFFFFFF00u | pc2msx_buf[pc2msx_rd];
            pc2msx_rd++;
        }
    }
    PIO_BUS->txf[SM_RD] = word;
}

/* USB CDC 受信分を PC→MSX リングへ移す（格納時の占有チェックは
 * 彼の MSX→PC 側と同じく無し）。 */
static void usb_rx_drain(void) {
    uint8_t buf[64];
    while (tud_cdc_n_available(0) > 0) {
        uint32_t n = tud_cdc_n_read(0, buf, sizeof(buf));
        for (uint32_t i = 0; i < n; i++) {
            pc2msx_buf[pc2msx_wr] = buf[i];
            pc2msx_wr++;
        }
    }
}

/* MSX→PC リングを USB CDC へ送る（書ける分だけ、非ブロッキング）。 */
static void usb_tx_pump(void) {
    if (!tud_cdc_n_connected(0)) {
        return;
    }
    while ((uint8_t)(msx2pc_wr - msx2pc_rd) != 0) {
        uint32_t avail = tud_cdc_n_write_available(0);
        if (avail == 0) break;
        uint32_t chunk = (msx2pc_wr >= msx2pc_rd)
            ? (uint32_t)(msx2pc_wr - msx2pc_rd)
            : (uint32_t)(256 - msx2pc_rd);
        if (chunk > avail) chunk = avail;
        uint32_t w = tud_cdc_n_write(0, &msx2pc_buf[msx2pc_rd], chunk);
        if (w == 0) break;
        msx2pc_rd = (uint8_t)(msx2pc_rd + w);
    }
    tud_cdc_n_write_flush(0);
}

/* ===== メイン ===== */
int main(void) {
    /* 安全初期化を最初に行う（これが彼の実装との意図的な違い） */
    enter_safe_state();

    /* ここから彼の起動手順: コア電圧 1.20V → 10ms →
     * 250MHz の可否を確認し、失敗時は彼の文面を表示して、
     * 成否によらず取得したパラメータで PLL を適用する
     * （彼の main の命令順どおり。250MHz は厳密に達成できる
     * ため、通常は確認が成功する）。 */
    vreg_set_voltage(VREG_VOLTAGE_1_20);
    sleep_ms(10);
    uint vco_freq, postdiv1, postdiv2;
    if (!check_sys_clock_khz(250000, &vco_freq, &postdiv1, &postdiv2)) {
        printf("System clock of %u kHz cannot be exactly achieved\n", 250000);
    }
    set_sys_clock_pll(vco_freq, postdiv1, postdiv2);

    pio_init_i8251();

    tusb_init();

    /* 彼のポーリングループ: 書き込みサンプルを処理し、
     * 読みサンプルに応答する。USB の処理（tud_task と
     * リングの出し入れ）も同じループで回す。 */
    while (1) {
        if (!pio_sm_is_rx_fifo_empty(PIO_BUS, SM_WR)) {
            process_write_sample(pio_sm_get(PIO_BUS, SM_WR));
        }
        if (!pio_sm_is_rx_fifo_empty(PIO_BUS, SM_RD)) {
            answer_read_sample(pio_sm_get(PIO_BUS, SM_RD));
        }
        tud_task();
        usb_rx_drain();
        usb_tx_pump();
    }

    return 0;
}
