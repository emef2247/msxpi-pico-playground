#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ihx2bin.py - Intel HEX を固定長バイナリへ変換する（ROM 作成用）

使用方法:
    python ihx2bin.py input.ihx output.rom [base_addr] [size]

デフォルト: base_addr=0x4000, size=16384 (16KB)
データの無い部分は 0xFF で埋める。
"""

import sys


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    src, dst = sys.argv[1], sys.argv[2]
    base = int(sys.argv[3], 0) if len(sys.argv) > 3 else 0x4000
    size = int(sys.argv[4], 0) if len(sys.argv) > 4 else 16384

    buf = bytearray([0xFF] * size)
    with open(src, "r", encoding="ascii") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(":"):
                continue
            raw = bytes.fromhex(line[1:])
            count = raw[0]
            addr = (raw[1] << 8) | raw[2]
            rectype = raw[3]
            if rectype == 0x00:  # データレコード
                data = raw[4:4 + count]
                off = addr - base
                if off < 0 or off + count > size:
                    print(f"範囲外のレコード: addr=0x{addr:04X}", file=sys.stderr)
                    return 1
                buf[off:off + count] = data
            elif rectype == 0x01:  # 終端レコード
                break

    with open(dst, "wb") as f:
        f.write(buf)
    print(f"{dst}: {size} バイト書き込み (base=0x{base:04X})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
