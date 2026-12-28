/*
 * TinyUSB 設定（i8251_msxpi）
 *
 * ピーガー氏の i8251.uf2 は TinyUSB の CDC アプリケーションで、
 * ディスクリプタは usb_descriptors.c に彼のバイナリから抽出した
 * バイト列そのままで用意する。ここではクラス構成だけを定める
 * （CDC 1系統、バッファは彼のエンドポイントサイズに合わせて 64）。
 * CFG_TUSB_MCU / CFG_TUSB_OS は Pico SDK 側の定義を使う。
 */

#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE)

#define CFG_TUD_CDC             (1)
#define CFG_TUD_MSC             (0)
#define CFG_TUD_HID             (0)
#define CFG_TUD_MIDI            (0)
#define CFG_TUD_VENDOR          (0)

/* CDC FIFO / エンドポイント転送バッファ（彼の EP サイズ = 64） */
#define CFG_TUD_CDC_RX_BUFSIZE  64
#define CFG_TUD_CDC_TX_BUFSIZE  64
#define CFG_TUD_CDC_EP_BUFSIZE  64

#ifdef __cplusplus
}
#endif

#endif /* _TUSB_CONFIG_H_ */
