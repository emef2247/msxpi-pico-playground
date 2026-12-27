; i8251_stub_diag.s - MSXpi i8251 ファームウェア用 Z80 転送ループ
; ドライバ（動画診断版）
;
; i8251_stub.s との違いは次の2点だけで、ポートアクセスの並び・
; リトライ回数（256回）は同一:
;   - INIT の最初（どのポートにも触れる前）に画面を初期化し、
;     "STUB START" と表示する。相手のファームウェアが本体の起動を
;     止めてしまう構成でも、どこまで進んだかが動画で分かるように
;   - 打ち切り時は "LAST=xx"（最後に読んだ値）を not found の行と
;     併せて表示する
;
; 16KB ROM (4000h-7FFFh) としてビルドする。
; 相手は自作ファームウェアではなく、ピーガー氏の MSXpi_typeA/i8251
; ファームウェア（疑似 i8251）で、プロトコルはその readme の記載どおり:
;
;   ポート40h (write): 69h を書くと有効化、それ以外を書くと無効化。
;                      電源投入・リセット直後は無効状態
;   ポート40h (read) : 有効時に 96h（69h のビット反転）を返す＝有無判定
;   ポート41h (write): i8251 設定。ファームウェアは無視するので
;                      初期化書き込みは一切不要（MAmidiMEmo の
;                      VGM_mpi.rom も 41h へは書かない）
;   ポート41h (read) : 状態。D7=1 固定、D6-D3=0 固定、
;                      D2=TXEMPTY、D1=RXRDY、D0=TXRDY
;   ポート42h (read) : 受信データ。RXRDY=1 を確認してから読む
;   ポート42h (write): 送信データ（本スタブは使わない）
;
; INIT の動き:
;   0. 画面を初期化し、"STUB START" と表示する
;   1. 40h へ 69h を書く（画面に "W40=69" と表示）
;   2. 40h を読み、96h が返るまでリトライする（最大256回）。
;      読んだ値は全て画面に16進で表示する（"R40=FF FF ... 96"）。
;      96h が返れば "FOUND #nnnn"（nnnn = 何回目の読みで返ったか）も表示
;   3. 96h が返らなければ "LAST=xx"（最後に読んだ値）と
;      "MSXpi not found!" を表示して戻る（本体は通常起動を続ける）
;   4. 96h が返れば起動メッセージを表示して転送ループに入る
;      （戻らない。止めるには電源を切る）
;
; 転送ループ（PC 側が送るバイト列を「宛先ポート, データ」の対として解釈）:
;   41h の RXRDY (bit1) が立つまでポーリング
;   42h を読んで宛先ポート番号を受ける（画面に "R42=xx" と表示）
;   再度 RXRDY を待って 42h を読み、データを受ける（"R42=xx"）
;   OUT (C),A で宛先ポートへ書く（画面に "OUT xx=yy" と表示）
;   状態ポーリング自体は画面に出さない（溢れるため）
;   時刻・待ちの解釈はしない（送り側がペースを決める）
;
; これは動画診断版: 画面表示でループは遅くなるが、それでよい
; （通信の並びを動画で確定させるのが目的）。
;
; 画面表示は BIOS の INITXT (006Ch) でテキスト画面を初期化し、
; CHPUT (00A2h) で文字列を出す。横幅は LINL40 (F3AEh) に 40 を入れる
; （URL の行が 39 文字あるため）。
;
; ビルド: このディレクトリで make（sdasz80 + sdldz80 + ihx2bin.py）
;   → i8251_stub_diag.rom (16KB)

        .module i8251_stub_diag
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
        call    print           ; "STUB START"（ポートアクセスより前）
        ; --- 有効化: 40h へ 69h を書く ---
        ld      hl, #msgw40
        call    print           ; "W40="
        ld      a, #0x69
        out     (#0x40), a      ; 有効化（OUT は A を変えない）
        call    puthex          ; "69"
        call    putcrlf
        ; --- 存在確認: 40h を読み、96h を待つ ---
        ld      hl, #msgr40
        call    print           ; "R40="
        ld      bc, #0          ; BC = 読みの試行回数
        ld      hl, #256        ; HL = 残り回数
idchk:
        in      a, (#0x40)      ; 40h 読み
        inc     bc
        push    af
        call    puthex          ; 読んだ値を表示
        ld      a, #0x20
        call    0x00a2          ; CHPUT: スペース
        pop     af
        ld      e, a            ; E = 今回読んだ値（打ち切り時の LAST 用）
        cp      #0x96
        jr      z, found
        dec     hl
        ld      a, h
        or      l
        jr      nz, idchk
        jr      notfound
found:
        call    putcrlf
        ld      hl, #msgfound
        call    print           ; "FOUND #"
        ld      a, b
        call    puthex
        ld      a, c
        call    puthex          ; 試行回数（16進4桁）
        call    putcrlf
        ld      hl, #msgboot
        call    print
loop:
        ; --- 宛先バイトを受ける ---
        call    waitrx          ; RXRDY を待つ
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
        ; --- データバイトを受ける ---
        call    waitrx          ; RXRDY を待つ
        in      a, (#0x42)      ; データ
        ld      d, a            ; D = データ
        push    de
        ld      hl, #msgr42
        call    print           ; "R42="
        pop     de
        push    de
        ld      a, d
        call    puthex
        call    putcrlf
        pop     de
        ; --- 宛先ポートへ書く ---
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
        jr      loop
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

; 41h の RXRDY (bit1) が立つまでポーリングする
waitrx:
        in      a, (#0x41)      ; 状態: bit1 = RXRDY
        and     #0x02
        jr      z, waitrx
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

msgout:
        .ascii  "OUT "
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
