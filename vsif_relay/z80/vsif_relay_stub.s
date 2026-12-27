; vsif_relay_stub.s - vsif_relay ステージ1用 Z80 転送ループドライバ
;
; 16KB ROM (4000h-7FFFh) としてビルドする。
; INIT の動き:
;   1. ポート40h に ID (52h) を書いて MSXpi (vsif_relay) を有効化する
;   2. 40h を読み戻し、52h になるまでリトライする（8192回、約117ms）。
;      40h の ID 応答は MSXpi 側の基本応答で、選択状態には依存しない。
;      それでも電源投入直後は MSXpi 側のバス応答自体が立ち上がるまで
;      時間がかかるので、その分をこの窓で待つ。52h が返らなければ
;      相手がいない
;   3. 一致しなければ "MSXpi not found!" を表示して戻る。
;      本体は通常起動を続ける（不在のときの起動遅延の増加は、
;      この窓の分＝最大で約117ms）
;   4. 一致したら選択書き込みをもう一度出してから、起動メッセージを
;      表示して転送ループに入る（戻らない。止めるには電源を切る）。
;      手順1の書き込みは MSXpi の応答開始前に出ていることがあり、
;      その場合は届いていない。ID が返った今なら確実に届く
;
; 画面表示は MAmidiMEmo のドライバ ROM と同じ流儀で、BIOS の INITXT
; (006Ch) でテキスト画面を初期化し、CHPUT (00A2h) で文字列を出す。
; 横幅は LINL40 (F3AEh) に 40 を入れてから INITXT を呼ぶ
; （URL の行が 39 文字あるため）。
;
; 転送ループは DESIGN.md のとおり（/WAIT は使わずポーリングで同調する）:
;   IN A,(41h) の bit0（データあり）が立つまで回す
;   IN A,(42h) で宛先ポート番号を受ける
;   IN A,(43h) でデータを受ける
;   OUT (C),A で実チップへ書く
;   OUT (43h),A で MSXpi へ消費確定（ack）を返す
;   IN A,(41h) の bit0 が落ちるまで待ってから次へ
;     （ready の立ち下がりを見て初めて、次の ready を新しい件と信じる）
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
        ld      bc, #8192       ; ID 読み直しのリトライ回数（1周 51T、約117ms）
idchk:
        in      a, (#0x40)      ; ID 読み戻し
        cp      #0x52
        jr      z, found
        dec     bc
        ld      a, b
        or      c
        jr      nz, idchk
        jr      notfound
found:
        ld      a, #0x52
        out     (#0x40), a      ; 選択の確定（上記 4. の理由による）
        ld      b, #0           ; OUT (C),A の上位アドレス（B）を 0 に固定
        call    scrinit
        ld      hl, #msgboot
        call    print
loop:
        in      a, (#0x41)      ; 状態: bit0 = データあり
        and     #0x01
        jr      z, loop
        in      a, (#0x42)      ; 宛先ポート番号
        ld      c, a
        in      a, (#0x43)      ; データ
        out     (c), a          ; 実チップへの書き込み
        out     (#0x43), a      ; 消費確定（ack）
loop2:
        in      a, (#0x41)      ; ready が落ちるまで待つ
        and     #0x01
        jr      nz, loop2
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
