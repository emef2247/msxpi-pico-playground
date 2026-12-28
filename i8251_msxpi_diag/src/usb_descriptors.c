/*
 * USB ディスクリプタ（i8251_msxpi）
 *
 * ピーガー氏の i8251.uf2 のフラッシュイメージから抽出した
 * デバイスディスクリプタ（18 バイト）とコンフィギュレーション
 * ディスクリプタ（75 バイト）を、そのままのバイト列で返す。
 *
 *   VID 0xCAFE / PID 0x4001、bcdUSB 0x0100、クラス EF/02/01 (IAD)
 *   製造者 "MSX"、製品 "ピガー伝説のCDC for MSXpi v0.1"、
 *   シリアル "12345678"、インタフェース名 "MSX CDC"
 *   EP: 通知 0x81 (割込み, 8 バイト)、データ OUT 0x02 / IN 0x82
 *       (バルク, 64 バイト)、自己給電 (bmAttributes 0xC0)、100mA
 *
 * 文字列の変換は TinyUSB のサンプルと同じ方式（格納バイトを
 * そのまま 16bit へ広げる）で、彼の格納文字列を使う。
 */

#include "tusb.h"

/* ===== デバイスディスクリプタ（彼のバイト列そのまま） ===== */
static const uint8_t desc_device[18] = {
    0x12, 0x01, 0x00, 0x01, 0xEF, 0x02, 0x01, 0x40,
    0xFE, 0xCA, 0x01, 0x40, 0x00, 0x01, 0x01, 0x02,
    0x03, 0x01
};

uint8_t const *tud_descriptor_device_cb(void) {
    return desc_device;
}

/* ===== コンフィギュレーションディスクリプタ（彼のバイト列そのまま） ===== */
static const uint8_t desc_config[75] = {
    /* Config: 2 インタフェース、自己給電、100mA */
    0x09, 0x02, 0x4B, 0x00, 0x02, 0x01, 0x00, 0xC0, 0x32,
    /* IAD */
    0x08, 0x0B, 0x00, 0x02, 0x02, 0x02, 0x00, 0x00,
    /* Interface 0: CDC 通信クラス、EP 1 本、iInterface = 4 */
    0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x00, 0x04,
    /* CDC Header (1.20) */
    0x05, 0x24, 0x00, 0x20, 0x01,
    /* CDC Call Management */
    0x05, 0x24, 0x01, 0x00, 0x01,
    /* CDC ACM */
    0x04, 0x24, 0x02, 0x06,
    /* CDC Union */
    0x05, 0x24, 0x06, 0x00, 0x01,
    /* EP 0x81: 割込み IN, 8 バイト, 間隔 16 */
    0x07, 0x05, 0x81, 0x03, 0x08, 0x00, 0x10,
    /* Interface 1: データクラス、EP 2 本 */
    0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    /* EP 0x02: バルク OUT, 64 バイト */
    0x07, 0x05, 0x02, 0x02, 0x40, 0x00, 0x00,
    /* EP 0x82: バルク IN, 64 バイト */
    0x07, 0x05, 0x82, 0x02, 0x40, 0x00, 0x00
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_config;
}

/* ===== 文字列ディスクリプタ（彼の格納文字列） ===== */
static const char *string_desc_arr[] = {
    (const char[]){0x09, 0x04},              /* 0: 英語 (0x0409) */
    "MSX",                                   /* 1: 製造者 */
    "ピガー伝説のCDC for MSXpi v0.1",         /* 2: 製品 */
    "12345678",                              /* 3: シリアル */
    "MSX CDC",                               /* 4: インタフェース */
};

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t _desc_str[32];
    uint8_t chr_count;

    if (index == 0) {
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else {
        if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) {
            return NULL;
        }
        const char *str = string_desc_arr[index];
        chr_count = (uint8_t)strlen(str);
        if (chr_count > 31) chr_count = 31;
        for (uint8_t i = 0; i < chr_count; i++) {
            _desc_str[1 + i] = str[i];
        }
    }

    _desc_str[0] = (uint16_t)((0x03 << 8) | (2 * chr_count + 2));
    return _desc_str;
}
