# i8251_stub Z80 スタブのビルド
# 必要ツール: SDCC 付属の sdasz80 / sdldz80, python3
#   sudo apt install sdcc python3

AS      = sdasz80
LD      = sdldz80
PYTHON  = python3

all: i8251_stub.rom i8251_stub_vkey.rom \
     i8251_stub_diag.rom i8251_stub_diag_vkey.rom

i8251_stub.rel: i8251_stub.s
	$(AS) -o i8251_stub.rel i8251_stub.s

i8251_stub.ihx: i8251_stub.rel
	$(LD) -i -o i8251_stub.ihx i8251_stub.rel

i8251_stub.rom: i8251_stub.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py i8251_stub.ihx i8251_stub.rom 0x4000 16384

i8251_stub_vkey.rel: i8251_stub_vkey.s
	$(AS) -o i8251_stub_vkey.rel i8251_stub_vkey.s

i8251_stub_vkey.ihx: i8251_stub_vkey.rel
	$(LD) -i -o i8251_stub_vkey.ihx i8251_stub_vkey.rel

i8251_stub_vkey.rom: i8251_stub_vkey.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py i8251_stub_vkey.ihx i8251_stub_vkey.rom 0x4000 16384

i8251_stub_diag.rel: i8251_stub_diag.s
	$(AS) -o i8251_stub_diag.rel i8251_stub_diag.s

i8251_stub_diag.ihx: i8251_stub_diag.rel
	$(LD) -i -o i8251_stub_diag.ihx i8251_stub_diag.rel

i8251_stub_diag.rom: i8251_stub_diag.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py i8251_stub_diag.ihx i8251_stub_diag.rom 0x4000 16384

i8251_stub_diag_vkey.rel: i8251_stub_diag_vkey.s
	$(AS) -o i8251_stub_diag_vkey.rel i8251_stub_diag_vkey.s

i8251_stub_diag_vkey.ihx: i8251_stub_diag_vkey.rel
	$(LD) -i -o i8251_stub_diag_vkey.ihx i8251_stub_diag_vkey.rel

i8251_stub_diag_vkey.rom: i8251_stub_diag_vkey.ihx ihx2bin.py
	$(PYTHON) ihx2bin.py i8251_stub_diag_vkey.ihx i8251_stub_diag_vkey.rom 0x4000 16384

clean:
	rm -f i8251_stub.rel i8251_stub.ihx i8251_stub.rom \
	      i8251_stub.lst i8251_stub.sym i8251_stub.map \
	      i8251_stub_vkey.rel i8251_stub_vkey.ihx \
	      i8251_stub_vkey.rom i8251_stub_vkey.lst \
	      i8251_stub_vkey.sym i8251_stub_vkey.map \
	      i8251_stub_diag.rel i8251_stub_diag.ihx \
	      i8251_stub_diag.rom i8251_stub_diag.lst \
	      i8251_stub_diag.sym i8251_stub_diag.map \
	      i8251_stub_diag_vkey.rel i8251_stub_diag_vkey.ihx \
	      i8251_stub_diag_vkey.rom i8251_stub_diag_vkey.lst \
	      i8251_stub_diag_vkey.sym i8251_stub_diag_vkey.map

.PHONY: all clean
