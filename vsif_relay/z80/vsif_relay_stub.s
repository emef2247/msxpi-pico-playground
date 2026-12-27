; vsif_relay_stub.s - vsif_relay ステージ1用 Z80 駐車ループドライバ
;
; 16KB ROM (4000h-7FFFh) としてビルドする。
; INIT の動き:
;   1. ポート40h に ID (52h) を書いて MSXpi (vsif_relay) を有効化する
;   2. 40h を読み戻し、52h でなければ（相手がいない）"MSXpi not found!"
;      を表示して戻る。本体は通常起動を続ける
;   3. 一致したら起動メッセージを表示して駐車ループに入る
;      （戻らない。止めるには電源を切る）
;
; 画面表示は MAmidiMEmo のドライバ ROM と同じ流儀で、BIOS の INITXT
; (006Ch) でテキスト画面を初期化し、CHPUT (00A2h) で文字列を出す。
; 横幅は LINL40 (F3AEh) に 40 を入れてから INITXT を呼ぶ
; （URL の行が 39 文字あるため）。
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
        jr      nz, notfound
        call    scrinit
        ld      hl, #msgboot
        call    print
loop:
        in      a, (#0x41)      ; 宛先ポート番号（空なら /WAIT で駐車）
        ld      c, a
        in      a, (#0x42)      ; データ（1件確定）
        out     (c), a          ; 実チップへの書き込み
        jr      loop
notfound:
        call    scrinit
        ld      hl, #msgnotfound
        call    print
        ei
        ret

; テキスト画面を 40 桁で初期化する
scrinit:
        ld      a, #40
        ld      (0xf3ae), a     ; LINL40 = 40
        call    0x006c          ; INITXT
        ret

; HL の指す 0 終端文字列を CHPUT で表示する
print:
        ld      a, (hl)
        or      a
        ret     z
        call    0x00a2          ; CHPUT
        inc     hl
        jr      print

msgboot:
        .ascii  "eme vsif_fetcher"
        .db     0x0d, 0x0a
        .ascii  "Runs on MSXpi-compatible hardware"
        .db     0x0d, 0x0a
        .ascii  "designed by piigaa-densetu-two-dai"
        .db     0x0d, 0x0a
        .ascii  "github.com/piigaa-densetu-two-dai/MSXpi"
        .db     0x0d, 0x0a
        .db     0x0d, 0x0a
        .ascii  "waiting for data..."
        .db     0x0d, 0x0a
        .db     0

msgnotfound:
        .ascii  "MSXpi not found!"
        .db     0x0d, 0x0a
        .db     0
