/*
 * diag.h - i8251_msxpi 診断版3（diag3）の観測・記録まわり
 *
 * 応答側（PIO0 のプログラム、CPU の応答ループ、プロトコル、
 * クロック、初期化）は v2 と同一に保ち、診断はその周りに
 * 「追加」だけする。ここで提供するのは:
 *   - イベント記録リング（起動直後から RAM に貯め、USB 接続時に
 *     整形済みテキストとして流す）。ただし個別に記録するのは
 *     ポート 40h-42h に関わる出来事だけに絞る（diag3 の変更点。
 *     それ以外は diag_rec の呼び出し回数として数えるだけ）
 *   - 初回ラッチ: 起動直後の判定場面の出来事6種を、リングとは
 *     独立の専用変数に最初の一回だけ保持し（上書きしない）、
 *     ハートビートの FST 欄に毎回出す。リングが溢れても残る
 *   - PIO1 の受動オブザーバ（入力のみ。ピンを駆動しない）
 *   - テキストリングと CDC への送出
 * ハートビート行の生成は main.c 側（リング占有など main の
 * static が要るため）で、diag_text_write() 経由で出す。
 * FST 欄の整形は diag_fst_format() が担う。
 */
#ifndef I8251_MXP_DIAG_H
#define I8251_MXP_DIAG_H

#include <stdint.h>
#include <stdbool.h>

/* イベント種別 */
enum {
    DK_BOOT = 1, /* sub: マイルストーン番号（下記） */
    DK_CPUWR,    /* CPU が処理した書き込みサンプル。sub: ポート、a: データ */
    DK_EN,       /* 有効フラグの反転。sub: 新しい状態(0/1)、a: 40h へ書かれた値 */
    DK_FEED,     /* 応答ワードの投入。sub: ポート、a: ワード、
                    b: TX FIFO レベル（低位=投入前、高位=投入後)、c: 読み応答 SM の PC */
    DK_OBS_RD,   /* オブザーバの読みグループ。sub: ポート、a..d: ph1, ph2, ph3, post の生サンプル */
    DK_OBS_WR,   /* オブザーバの書き込みグループ。sub: ポート、a: fall、b: rise の生サンプル */
    DK_OBS_PART, /* 個数が合わない観測グループ（ストール等で欠けた）。
                    sub: 'R' か 'W'、a: ワード数、b: 先頭サンプル */
};

/* DK_BOOT のマイルストーン番号 */
enum {
    DB_SAFE = 0, /* enter_safe_state() 完了 */
    DB_CLK,      /* 250MHz 適用完了 */
    DB_PIO,      /* 応答側 PIO 初期化完了 */
    DB_OBS,      /* オブザーバ初期化完了 */
    DB_USB,      /* tusb_init() 完了 */
    DB_ENUM,     /* USB が初めて接続状態になった */
};

/* イベントを記録する。応答処理の邪魔をしないよう、これは
 * 固定長の追記だけを行う（整形は後段）。リングが満杯の場合は
 * 新しい方を捨てて数える（起動直後の出来事を優先して残す）。 */
void diag_rec(uint8_t kind, uint8_t sub, uint32_t a, uint32_t b, uint32_t c, uint32_t d);

/* オブザーバ（PIO1）の初期化。応答側の初期化の後に1回だけ呼ぶ。 */
void diag_init_observer(void);

/* オブザーバ FIFO の取り込み（1回の呼び出しで処理するワード数に
 * 上限あり）。取り込んだグループは diag_rec で記録される。 */
void diag_service(void);

/* 記録リングからテキストへの整形（上限あり）。 */
void diag_format_step(void);

/* テキストリングから CDC への送出（上限あり）。 */
void diag_text_pump(void);

/* diag3 では集約は行わない（個別記録を 40h-42h に絞ったため）。
 * 互換のため残す空関数。 */
void diag_flush_aggregation(void);

/* 初回ラッチ6種を "FST wr40=.. cwr40=.. en@.. rd40=.. bd=..
 * feed40=.. dis=.." の形に整形する（ハートビート用）。
 * 起きていない項目は "-" で示す。 */
void diag_fst_format(char *buf, size_t n);

/* 完成した1行をテキストリングへ入れる（ハートビート用）。 */
void diag_text_write(const char *s);

/* 統計の取得 */
uint32_t diag_rec_appended(uint8_t kind); /* 種別ごとの記録数（捨てた分は含まない） */
uint32_t diag_rec_dropped(void);          /* 記録リング満杯で捨てた数 */
uint32_t diag_text_dropped(void);         /* テキストリング満杯で捨てた行数 */
void diag_obs_totals(uint32_t *io_rd, uint32_t *io_wr,
                     uint32_t *rd40, uint32_t *rd41, uint32_t *rd42,
                     uint32_t *stall);    /* オブザーバの累計 */

#endif
