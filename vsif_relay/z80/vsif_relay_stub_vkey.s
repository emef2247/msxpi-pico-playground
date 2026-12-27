; vsif_relay_stub_vkey.s - vsif_relay ステージ1用 Z80 駐車ループドライバ（Vキー版）
;
; vsif_relay_stub.s の Vキー対応版。MAmidiMEmo の VGM_mpi_VKey.rom と同じ流儀で、
; INIT の先頭でキーボードの「V」キーを確認する:
;   - V を押しながら電源を入れたときだけ、通常版と同じ起動（ID 確認 → 駐車ループ）
;   - V を押していなければ INIT から即座に戻り、MSX は通常どおり起動する
; SoundCore SLOT 等に常駐させておき、使いたいときだけ V 押しで有効化する用途。
;
; チェック方法（参照 ROM と同一）:
;   ポート AAh の下位 4 ビットで行 5 を選択し、ポート A9h を読む。
;   行 5・ビット 3 が「V」キーで、MSX のキーは「押すと 0」。
;   ビットが立っている（= 押されていない）なら RET NZ で即座に戻る。
;
; それ以外の動きは通常版と同一:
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
;   → vsif_relay_stub_vkey.rom (16KB)

        .module vsif_relay_stub_vkey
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
        ; --- ここから通常版と同一 ---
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
