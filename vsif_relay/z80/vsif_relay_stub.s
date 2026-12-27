; vsif_relay_stub.s - vsif_relay ステージ1用 Z80 駐車ループドライバ
;
; 16KB ROM (4000h-7FFFh) としてビルドする。
; INIT の動き:
;   1. ポート40h に ID (52h) を書いて MSXpi (vsif_relay) を有効化する
;   2. 40h を読み戻し、52h でなければ（相手がいない）そのまま戻る
;   3. 一致したら駐車ループに入る（戻らない。止めるには電源を切る）
;
; 駐車ループは DESIGN.md のとおり:
;   IN A,(41h) で FIFO 先頭の宛先ポート番号を受ける
;     （FIFO が空なら MSXpi が /WAIT をかけ、Z80 はこの IN の中で止まる）
;   IN A,(42h) でデータを受ける（この読みで FIFO が1件進む）
;   OUT (C),A で実チップへ書く
;
; ビルド: このディレクトリで make（sdasz80 + sdldz80 + ihx2bin.py）
;   → vsif_relay_stub.rom (16KB)

        .module vsif_relay_stub
        .area   ROM (ABS)
        .org    0x4000

        .ascii  "AB"            ; ROM ヘッダ
        .dw     init            ; INIT
        .dw     0               ; STATEMENT
        .dw     0               ; DEVICE
        .dw     0               ; TEXT
        .ds     6               ; 予約

init:
        di
        ld      a, #0x52
        out     (#0x40), a      ; デバイス選択（ID = 52h）
        in      a, (#0x40)      ; ID 読み戻し
        cp      #0x52
        jr      nz, absent
loop:
        in      a, (#0x41)      ; 宛先ポート番号（空なら /WAIT で駐車）
        ld      c, a
        in      a, (#0x42)      ; データ（1件確定）
        out     (c), a          ; 実チップへの書き込み
        jr      loop
absent:
        ei
        ret
