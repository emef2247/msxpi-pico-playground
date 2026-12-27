# vsif_relay Z80 スタブのビルド
# 必要ツール: SDCC 付属の sdasz80 / sdldz80, python3
#   sudo apt install sdcc python3

AS      = sdasz80
LD      = sdldz80
PYTHON  = python3

all: vsif_relay_stub.rom

vsif_relay_stub.rel: vsif_relay_stub.s
	$(AS) -o vsif_relay_stub.rel vsif_relay_stub.s

vsif_relay_stub.ihx: vsif_relay_stub.rel
	$(LD) -i -o vsif_relay_stub.ihx vsif_relay_stub.rel

vsif_relay_stub.rom: vsif_relay_stub.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py vsif_relay_stub.ihx vsif_relay_stub.rom 0x4000 16384

clean:
	rm -f vsif_relay_stub.rel vsif_relay_stub.ihx vsif_relay_stub.rom \
	      vsif_relay_stub.lst vsif_relay_stub.sym vsif_relay_stub.map

.PHONY: all clean
