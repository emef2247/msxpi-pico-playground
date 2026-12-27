#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
send_psg_test.py - vsif_relay ステージ1用 PSG テストパタン送信スクリプト

使用方法:
    python send_psg_test.py [--port COM8] [--repeat 2]

オプション:
    --port      シリアルポート（デフォルト: COM8）
    --baud      ボーレート（デフォルト: 115200。USB CDC では実質無意味）
    --repeat    フレーズの繰り返し回数（デフォルト: 2）

依存ライブラリ:
    pip install pyserial

vsif_relay ファームウェア（ステージ1のテスト形式、DESIGN.md 参照）へ
USB CDC でバイト列を送る。内容は PSG チャンネルAの短いフレーズ
（C4 E4 G4 C5 A4 G4 E4 C4）で、1音 0.25 秒。

前提:
    - MSXpi に vsif_relay.uf2 を書き込み済みで、MSX に装着されていること
    - MSX 側では vsif_relay_stub.rom が駐車ループを回していること
    - MSXpi と PC を USB で接続する順序は README の注意事項に従うこと

テスト形式（先頭マジック 'V','R',1 の後にレコード列）:
    0x10 <port> <data>  I/O ポート書き込み
    0x11 <reg>  <data>  PSG レジスタ書き込み
    0x20 <lo>   <hi>    待ち（44100Hz サンプル数）
    0xFF                終端
待ちの解釈とタイミング管理は MSXpi 側が行う。このスクリプトは
全レコードを一気に送る（Pico 側の FIFO と USB フロー制御が受ける）。
"""

import argparse
import struct
import sys
import time

import serial

# PSG のクロック（MSX: 3.579545MHz / 2）と分周比から周期値を出す
PSG_CLOCK = 1789772.5


def tone_period(freq_hz: float) -> int:
    """周波数 → PSG 周期値（12bit）"""
    tp = round(PSG_CLOCK / (16.0 * freq_hz))
    return max(1, min(0x0FFF, tp))


def rec_psg(reg: int, data: int) -> bytes:
    return struct.pack("<BBB", 0x11, reg, data)


def rec_wait(samples: int) -> bytes:
    return bytes([0x20, samples & 0xFF, (samples >> 8) & 0xFF])


# フレーズ: (周波数Hz, 長さサンプル数)。0 は休符
NOTE_LEN = 11025  # 0.25 秒 @44100Hz
PHRASE = [
    (261.63, NOTE_LEN),  # C4
    (329.63, NOTE_LEN),  # E4
    (392.00, NOTE_LEN),  # G4
    (523.25, NOTE_LEN),  # C5
    (440.00, NOTE_LEN),  # A4
    (392.00, NOTE_LEN),  # G4
    (329.63, NOTE_LEN),  # E4
    (261.63, NOTE_LEN * 2),  # C4
]


def build_stream(repeat: int) -> bytes:
    out = bytearray()
    out += b"VR\x01"  # マジック + 版

    # 初期化: チャンネルAのトーンだけ有効、音量 12
    out += rec_psg(7, 0x3E)   # Mixer: トーンA 有効、B/C・ノイズ全て無効
    out += rec_psg(8, 12)     # チャンネルA 音量

    for _ in range(repeat):
        for freq, length in PHRASE:
            tp = tone_period(freq)
            out += rec_psg(0, tp & 0xFF)         # チャンネルA 周期 下位
            out += rec_psg(1, (tp >> 8) & 0x0F)  # チャンネルA 周期 上位
            out += rec_wait(length)
    # 終わりに消音して少し待つ
    out += rec_psg(8, 0)
    out += rec_wait(NOTE_LEN)
    out += b"\xFF"  # 終端
    return bytes(out)


def main() -> int:
    parser = argparse.ArgumentParser(description="vsif_relay PSG テストパタン送信")
    parser.add_argument("--port", default="COM8", help="シリアルポート（デフォルト: COM8）")
    parser.add_argument("--baud", type=int, default=115200, help="ボーレート（デフォルト: 115200）")
    parser.add_argument("--repeat", type=int, default=2, help="フレーズ繰り返し回数（デフォルト: 2）")
    args = parser.parse_args()

    stream = build_stream(args.repeat)
    print(f"送信データ: {len(stream)} バイト（繰り返し {args.repeat} 回）")

    with serial.Serial(args.port, args.baud, timeout=5) as ser:
        time.sleep(0.3)  # CDC の接続直後の安定待ち
        ser.write(stream)
        ser.flush()
    print("送信完了。MSX 側で PSG のフレーズが鳴ればステージ1の経路は成立です。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
