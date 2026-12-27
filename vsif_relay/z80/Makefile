# vsif_relay Z80 スタブのビルド
# 必要ツール: SDCC 付属の sdasz80 / sdldz80, python3
#   sudo apt install sdcc python3

AS      = sdasz80
LD      = sdldz80
PYTHON  = python3

all: vsif_relay_stub.rom vsif_relay_stub_vkey.rom \
     vsif_relay_stub_diag.rom vsif_relay_stub_diag_vkey.rom

vsif_relay_stub.rel: vsif_relay_stub.s
	$(AS) -o vsif_relay_stub.rel vsif_relay_stub.s

vsif_relay_stub.ihx: vsif_relay_stub.rel
	$(LD) -i -o vsif_relay_stub.ihx vsif_relay_stub.rel

vsif_relay_stub.rom: vsif_relay_stub.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py vsif_relay_stub.ihx vsif_relay_stub.rom 0x4000 16384

vsif_relay_stub_vkey.rel: vsif_relay_stub_vkey.s
	$(AS) -o vsif_relay_stub_vkey.rel vsif_relay_stub_vkey.s

vsif_relay_stub_vkey.ihx: vsif_relay_stub_vkey.rel
	$(LD) -i -o vsif_relay_stub_vkey.ihx vsif_relay_stub_vkey.rel

vsif_relay_stub_vkey.rom: vsif_relay_stub_vkey.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py vsif_relay_stub_vkey.ihx vsif_relay_stub_vkey.rom 0x4000 16384

vsif_relay_stub_diag.rel: vsif_relay_stub_diag.s
	$(AS) -o vsif_relay_stub_diag.rel vsif_relay_stub_diag.s

vsif_relay_stub_diag.ihx: vsif_relay_stub_diag.rel
	$(LD) -i -o vsif_relay_stub_diag.ihx vsif_relay_stub_diag.rel

vsif_relay_stub_diag.rom: vsif_relay_stub_diag.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py vsif_relay_stub_diag.ihx vsif_relay_stub_diag.rom 0x4000 16384

vsif_relay_stub_diag_vkey.rel: vsif_relay_stub_diag_vkey.s
	$(AS) -o vsif_relay_stub_diag_vkey.rel vsif_relay_stub_diag_vkey.s

vsif_relay_stub_diag_vkey.ihx: vsif_relay_stub_diag_vkey.rel
	$(LD) -i -o vsif_relay_stub_diag_vkey.ihx vsif_relay_stub_diag_vkey.rel

vsif_relay_stub_diag_vkey.rom: vsif_relay_stub_diag_vkey.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py vsif_relay_stub_diag_vkey.ihx vsif_relay_stub_diag_vkey.rom 0x4000 16384

clean:
	rm -f vsif_relay_stub.rel vsif_relay_stub.ihx vsif_relay_stub.rom \
	      vsif_relay_stub.lst vsif_relay_stub.sym vsif_relay_stub.map \
	      vsif_relay_stub_vkey.rel vsif_relay_stub_vkey.ihx \
	      vsif_relay_stub_vkey.rom vsif_relay_stub_vkey.lst \
	      vsif_relay_stub_vkey.sym vsif_relay_stub_vkey.map \
	      vsif_relay_stub_diag.rel vsif_relay_stub_diag.ihx \
	      vsif_relay_stub_diag.rom vsif_relay_stub_diag.lst \
	      vsif_relay_stub_diag.sym vsif_relay_stub_diag.map \
	      vsif_relay_stub_diag_vkey.rel vsif_relay_stub_diag_vkey.ihx \
	      vsif_relay_stub_diag_vkey.rom vsif_relay_stub_diag_vkey.lst \
	      vsif_relay_stub_diag_vkey.sym vsif_relay_stub_diag_vkey.map

.PHONY: all clean
