; vsif_relay_stub_diag_vkey.s - vsif_relay ステージ1用 Z80 転送ループ
; ドライバ（動画診断版・Vキー版）
;
; vsif_relay_stub_diag.s の Vキー対応版。MAmidiMEmo の VGM_mpi_VKey.rom
; と同じ流儀で、INIT の先頭でキーボードの「V」キーを確認する:
;   - V を押しながら電源を入れたときだけ、診断版と同じ起動
;     （STUB START から全手順を表示）
;   - V を押していなければ INIT から即座に戻り、MSX は通常どおり
;     起動する（この場合は画面に何も表示しない。"STUB START" が
;     出るのは V キーの確認を通過した後である）
; SoundCore SLOT 等に常駐させておき、使いたいときだけ V 押しで有効化する用途。
;
; チェック方法（参照 ROM と同一）:
;   ポート AAh の下位 4 ビットで行 5 を選択し、ポート A9h を読む。
;   行 5・ビット 3 が「V」キーで、MSX のキーは「押すと 0」。
;   ビットが立っている（= 押されていない）なら RET NZ で即座に戻る。
;
; それ以外の動きは診断版（vsif_relay_stub_diag.s）と同一:
;   画面初期化 → "STUB START" → "W40=52" → 40h の読み値を全表示
;   （"R40=..."）→ "FOUND #nnnn" または "LAST=xx" ＋
;   "MSXpi not found!"、転送ループでも受けた値と書き込みを全表示。
; ポートアクセスの並び・リトライ回数（8192回）は通常版と同一で、
; 表示の分だけ実時間の窓が伸びる。
;
; ビルド: このディレクトリで make（sdasz80 + sdldz80 + ihx2bin.py）
;   → vsif_relay_stub_diag_vkey.rom (16KB)

        .module vsif_relay_stub_diag_vkey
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
