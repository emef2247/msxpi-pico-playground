; i8251_stub_diag_vkey.s - MSXpi i8251 ファームウェア用 Z80 転送
; ループドライバ（動画診断版・Vキー版）
;
; i8251_stub_diag.s の Vキー対応版で、動画診断版としての差分
; （INIT 先頭の "STUB START" と打ち切り時の "LAST=xx"）も含む。
; Vキー版では "STUB START" は V キーの確認を通過した直後に出る
; （V を押していなければ何も表示せずに戻る）。
;
; i8251_stub.s の Vキー対応版。MAmidiMEmo の VGM_mpi_VKey.rom と同じ流儀で、
; INIT の先頭でキーボードの「V」キーを確認する:
;   - V を押しながら電源を入れたときだけ、通常版と同じ起動
;     （存在確認 → 起動メッセージ表示 → 転送ループ）
;   - V を押していなければ INIT から即座に戻り、MSX は通常どおり起動する
;     （この場合は画面に何も表示しない）
; SoundCore SLOT 等に常駐させておき、使いたいときだけ V 押しで有効化する用途。
;
; チェック方法（参照 ROM と同一）:
;   ポート AAh の下位 4 ビットで行 5 を選択し、ポート A9h を読む。
;   行 5・ビット 3 が「V」キーで、MSX のキーは「押すと 0」。
;   ビットが立っている（= 押されていない）なら RET NZ で即座に戻る。
;
; それ以外の動きは通常版と同一。相手はピーガー氏の MSXpi_typeA/i8251
; ファームウェア（疑似 i8251）で、プロトコルはその readme の記載どおり:
;   40h (write) 69h で有効化、それ以外で無効化（初期状態は無効）
;   40h (read)  有効時に 96h を返す
;   41h (write) 設定（ファームウェアは無視。初期化書き込み不要）
;   41h (read)  状態: D7=1、D2=TXEMPTY、D1=RXRDY、D0=TXRDY
;   42h (read)  受信データ（RXRDY=1 を確認してから読む）
;
; INIT の動き:
;   1. 画面を初期化して "STUB START" と表示し、40h へ 69h を書く
;      （"W40=69" と表示）
;   2. 40h を読み、96h が返るまでリトライ（最大256回）。読んだ値は
;      全て画面に16進表示し、96h が返れば "FOUND #nnnn" も表示
;   3. 返らなければ "LAST=xx"（最後に読んだ値）と
;      "MSXpi not found!" を表示して戻る
;   4. 返れば起動メッセージを表示して転送ループに入る
;
; 転送ループは PC 側のバイト列を「宛先ポート, データ」の対として解釈し、
; 受けた宛先・データと、行った書き込みを全て画面に表示する（診断版）。
; 41h の RXRDY ポーリング自体は画面に出さない。
;
; ビルド: このディレクトリで make（sdasz80 + sdldz80 + ihx2bin.py）
;   → i8251_stub_diag_vkey.rom (16KB)

        .module i8251_stub_diag_vkey
        .area   ROM (ABS)
        .org    0x4000

        .ascii  "AB"            ; ROM ヘッダ
        .dw     init            ; INIT
        .dw     0               ; STATEMENT
        .dw     0               ; DEVICE
        .dw     0               ; TEXT
        .ds     6               ; 予約

init:
        ; --- V キーチェック（参照 ROM と同じ 14 バイト） ---
        in      a, (#0xaa)      ; PPI キーボード行選択レジスタを読む
        and     #0xf0
        or      #0x05           ; 行 5 を選択（上位ビットは保持）
        out     (#0xaa), a
        nop
        in      a, (#0xa9)      ; 行 5 を読む
        and     #0x08           ; ビット 3 = 「V」キー
        ret     nz              ; 押されていなければ即座に戻る（通常起動）
        ; --- ここから診断版と同一 ---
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
