#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
read_diag_log.py - vsif_relay_diag の診断ログ受信スクリプト

使用方法:
    python read_diag_log.py [--port COM8] [--output FILE]

オプション:
    --port      COMポート指定（デフォルト: COM8）
    --output    保存ファイル名（デフォルト: vsif_relay_diag_YYYYMMDD_HHMMSS.log）

依存ライブラリ:
    pip install pyserial

Pico（vsif_relay_diag.uf2）が USB CDC に出すテキストログを1行ずつ読み、
経過時間（秒）を付けてコンソールに表示し、そのままファイルにも保存する。
ポートが開けない／途中で切れた場合は自動で再接続を試みる
（Pico の再列挙で COM ポートが現れるまで待つため、スクリプトを
先に起動してから MSX の電源を入れる使い方でよい）。

終了は Ctrl+C。
"""

import argparse
import sys
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial が必要です: pip install pyserial")


def main():
    ap = argparse.ArgumentParser(description="vsif_relay_diag 診断ログ受信")
    ap.add_argument("--port", default="COM8", help="COMポート（デフォルト: COM8）")
    ap.add_argument("--output", default=None, help="保存ファイル名")
    args = ap.parse_args()

    if args.output is None:
        args.output = "vsif_relay_diag_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".log"

    print(f"# port={args.port} output={args.output}")
    print("# Ctrl+C で終了します。MSX の電源はこの後に投入してください。")
    t_start = time.monotonic()

    with open(args.output, "w", encoding="utf-8", buffering=1) as f:
        while True:
            try:
                ser = serial.Serial(args.port, 115200, timeout=0.2)
            except serial.SerialException:
                time.sleep(0.5)   # Pico の列挙待ち
                continue
            try:
                buf = b""
                while True:
                    data = ser.read(256)
                    if not data:
                        continue
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode("utf-8", errors="replace").rstrip("\r")
                        elapsed = time.monotonic() - t_start
                        stamped = f"[{elapsed:9.3f}] {text}"
                        print(stamped, flush=True)
                        f.write(stamped + "\n")
            except serial.SerialException as e:
                print(f"# 切断されました。再接続します: {e}", flush=True)
            finally:
                try:
                    ser.close()
                except Exception:
                    pass


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n# 終了")
