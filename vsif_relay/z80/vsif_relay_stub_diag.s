; vsif_relay_stub_diag.s - vsif_relay ステージ1用 Z80 転送ループドライバ（動画診断版）
;
; vsif_relay_stub.s の動画診断版。通常版との違いは画面表示だけで、
; ポートアクセスの並び・リトライ回数（8192回）は通常版と同一。
; 通信の並びを動画で読み取れるよう、INIT の最初から全ての手順を
; 画面に表示する:
;
;   1. 画面を初期化し、最初に "STUB START" と表示する
;      （どのポートにも触れる前。ここまで来たかどうかが動画で分かる）
;   2. ポート40h へ ID (52h) を書く。画面に "W40=52" と表示
;   3. 40h を読み、読んだ値を全て16進で表示する（"R40=FF FF ... 52"）。
;      52h が返れば "FOUND #nnnn"（nnnn = 何回目の読みで返ったか、
;      16進）も表示する
;   4. 52h が返らなければ "LAST=xx"（最後に読んだ値）と
;      "MSXpi not found!" を表示して戻る（本体は通常起動を続ける）
;   5. 52h が返れば、選択の確定書き込み（"W40=52" と表示）を行い、
;      起動メッセージを表示して転送ループに入る（戻らない）
;
; 転送ループでも、受けた宛先・データと行った書き込みを全て表示する:
;   "R42=xx"（宛先） "R43=yy"（データ） "OUT xx=yy" "W43=yy"（ack）
; 41h の状態ポーリング自体は画面に出さない（溢れるため）。
;
; 画面は INIT の先頭で1回だけ初期化し、その後は消さない
; （途中で INITXT を呼ぶと確認の跡が消えてしまうため）。
; 表示の分だけリトライの窓は実時間で大きく伸びる（8192回分の
; 表示で数十秒規模）。それが診断版の意図である。
; 画面表示は BIOS の INITXT (006Ch) と CHPUT (00A2h) で行う。
; 横幅は LINL40 (F3AEh) = 40。
;
; ビルド: このディレクトリで make（sdasz80 + sdldz80 + ihx2bin.py）
;   → vsif_relay_stub_diag.rom (16KB)

        .module vsif_relay_stub_diag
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
        call    scrinit
        ld      hl, #msgstart
        call    print           ; "STUB START"
        ; --- デバイス選択: 40h へ 52h を書く ---
        ld      hl, #msgw40
        call    print           ; "W40="
        ld      a, #0x52
        out     (#0x40), a      ; デバイス選択（ID = 52h。OUT は A を変えない）
        call    puthex          ; "52"
        call    putcrlf
        ; --- ID 確認: 40h を読み、52h を待つ ---
        ld      hl, #msgr40
        call    print           ; "R40="
        ld      bc, #0          ; BC = 読みの試行回数
        ld      hl, #8192       ; HL = 残り回数（通常版と同じ 8192 回）
idchk:
        in      a, (#0x40)      ; ID 読み戻し
        inc     bc
        ld      e, a            ; E = 今回読んだ値（打ち切り時の LAST 用）
        push    de
        call    puthex          ; 読んだ値を表示
        ld      a, #0x20
        call    0x00a2          ; CHPUT: スペース
        pop     de
        ld      a, e
        cp      #0x52
        jr      z, found
        dec     hl
        ld      a, h
        or      l
        jr      nz, idchk
        jp      notfound
found:
        call    putcrlf
        ld      hl, #msgfound
        call    print           ; "FOUND #"
        ld      a, b
        call    puthex
        ld      a, c
        call    puthex          ; 試行回数（16進4桁）
        call    putcrlf
        ; --- 選択の確定: もう一度 40h へ 52h を書く ---
        ld      hl, #msgw40
        call    print           ; "W40="
        ld      a, #0x52
        out     (#0x40), a      ; 選択の確定（OUT は A を変えない）
        call    puthex          ; "52"
        call    putcrlf
        ld      hl, #msgboot
        call    print
loop:
        in      a, (#0x41)      ; 状態: bit0 = データあり
        and     #0x01
        jr      z, loop
        in      a, (#0x42)      ; 宛先ポート番号
        ld      e, a            ; E = 宛先
        push    de
        ld      hl, #msgr42
        call    print           ; "R42="
        pop     de
        push    de
        ld      a, e
        call    puthex
        call    putcrlf
        pop     de
        in      a, (#0x43)      ; データ
        ld      d, a            ; D = データ
        push    de
        ld      hl, #msgr43
        call    print           ; "R43="
        pop     de
        push    de
        ld      a, d
        call    puthex
        call    putcrlf
        pop     de
        ld      c, e
        ld      b, #0           ; OUT (C),A の上位アドレス（B）を 0 に固定
        ld      a, d
        out     (c), a          ; 実チップへの書き込み
        push    de
        ld      hl, #msgout
        call    print           ; "OUT "
        pop     de
        push    de
        ld      a, e
        call    puthex          ; 宛先
        ld      a, #0x3d        ; '='
        call    0x00a2          ; CHPUT
        pop     de
        ld      a, d
        call    puthex          ; データ
        call    putcrlf
        ld      a, d
        out     (#0x43), a      ; 消費確定（ack）
        push    de
        ld      hl, #msgw43
        call    print           ; "W43="
        pop     de
        ld      a, d
        call    puthex          ; ack に返したデータ
        call    putcrlf
loop2:
        in      a, (#0x41)      ; ready が落ちるまで待つ
        and     #0x01
        jr      nz, loop2
        jp      loop
notfound:
        call    putcrlf
        ld      hl, #msglast
        call    print           ; "LAST="
        ld      a, e            ; 最後に読んだ値
        call    puthex
        call    putcrlf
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

; A の値を16進2桁で表示する
puthex:
        push    af
        rrca
        rrca
        rrca
        rrca
        call    putnib          ; 上位ニブル
        pop     af
        call    putnib          ; 下位ニブル
        ret
putnib:
        and     #0x0f
        add     a, #0x30        ; '0'
        cp      #0x3a           ; '9'+1
        jr      c, putc1
        add     a, #0x07        ; 'A'-('9'+1)
putc1:
        jp      0x00a2          ; CHPUT

; 改行 (CR LF) を表示する
putcrlf:
        ld      a, #0x0d
        call    0x00a2          ; CHPUT
        ld      a, #0x0a
        jp      0x00a2          ; CHPUT

msgstart:
        .ascii  "STUB START"
        .db     0x0d, 0x0a
        .db     0

msgw40:
        .ascii  "W40="
        .db     0

msgr40:
        .ascii  "R40="
        .db     0

msgfound:
        .ascii  "FOUND #"
        .db     0

msglast:
        .ascii  "LAST="
        .db     0

msgr42:
        .ascii  "R42="
        .db     0

msgr43:
        .ascii  "R43="
        .db     0

msgout:
        .ascii  "OUT "
        .db     0

msgw43:
        .ascii  "W43="
        .db     0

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
