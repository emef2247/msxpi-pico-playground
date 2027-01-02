; SPDX-License-Identifier: MIT
        .module psg_batch
        .area ROM (ABS)
        .org 0x4000
        .ascii "AB"
        .dw init, 0, 0, 0
        .ds 6

BUF     = 0xc100
SEEN    = 0xc200
UNIQUE  = 0xc300
DUPES   = 0xc302
BAD     = 0xc304
ORDER   = 0xc306
EXPECT  = 0xc308
BLOCKS  = 0xc309
SAVED0  = 0xc30a
SAVED1  = 0xc30b
SAVED7  = 0xc30c
SAVED8  = 0xc30d
RESULT  = 0xc30e
LAST    = 0xc30f
UCOUNT  = 0xc310
UEXPECT = 0xc311
USAVED  = 0xc312
UTOTAL  = 0xc313
UREGS   = 0xc315
TMASK   = 0xc323
PLAY_OK = 0xc324
OPN_DETAIL = 0xc325
OPN_RAW = 0xc326
OPN_SAVED = 0xc327
OPL_RESULT = 0xc328
OPL_TRACE_LEN = 0xc329
OPL_TRACE = 0xc32a
OPNA_TRACE = 0xc331
OPL4_TRACE = 0xc334
OPN_USED = 0xc336
OPLL_USED = 0xc337              ; internal and 20 slot addresses
OPLL_SLOTS = 0xc34c             ; 20 FM-PAC signature results
SCAN_INDEX = 0xc360
SCAN_SLOT = 0xc361
SLOT_MODE = 0xc362
SLOT_TRACE = 0xc363
OPLL_GATE_SAVE = 0xc366
OPLL_SCAN_DONE = 0xc37a
OPLL_GATED = 0xc37b
SLOT_READY_MODE = 0xc37c
SLOT_READY_ID = 0xc37d
SLOT_PLAYING = 0xc37e
OPN_TIMER_TRACE = 0xc37f
OPL_FM_TRACE = 0xc382
OPL_PROBE_FLAGS = 0xc384
SCAN_BULK = 0xc385
SCAN_DATA = 0xc386           ; five I/O results followed by 20 slot flags
CORE_SLOT = 0xc39f           ; explicit SoundCoreSLOT override, FF if unset
AUTO_OPM_SLOT = 0xc3a0       ; SFG scan: FF none, FE multiple
PROFILE_ACTIVE = 0xc3a1
PROFILE_RETRIES = 0xc3a2
AUTO_ACTION = 0xc3a4
SOUND_PRIMARY = 0xc3a5
SOUND_SECONDARY = 0xc3a6
SOUND_TEMP_PRIMARY = 0xc3a7
AUTO_CAP = 0xc3a8
AUTO_ENABLE = 0xc3a9
SLOT_PLAY_ID = 0xc3aa
AUTO_INVENTORY = 0xc3ab
SCC_SCAN = 0xc3ac
SCC_INDEX = 0xc3ad
SCC_PAGE = 0xc3ae
CORE_SCAN = 0xc3af              ; echoed USB mailbox command for host-requested scans
SCC_SLOTS = 0xc3b0              ; 20 slots, 10h SCC or 30h SCC-I
SCC_USED = 0xc3c4               ; 20 slots, 43h SCC or 49h SCC-I
OPM_VERIFIED = 0xc3d8           ; 20 slots, 40h if timer verified
OPM_USED = 0xc3ec               ; 20 slots, encoded slot + 1 if used
PAGE1_BLOCK = 0xc400            ; timed register writer executes from RAM
SOUND_PAGE1 = 0xc480            ; PPI value with the destination in page 1

init:
        ld a,#5
        call 0x0141             ; SNSMAT, keyboard row 5
        and #8
        ret nz                 ; opt in with V at boot
        ld a,#40
        ld (0xf3ae),a
        call 0x006c            ; INITXT
        xor a
        ld hl,#OPLL_SLOTS
        ld (hl),a
        ld de,#OPLL_SLOTS+1
        ld bc,#19
        ldir
        ld (OPLL_SCAN_DONE),a
        ld (SLOT_READY_MODE),a
        ld (SCAN_BULK),a
        ld (SCC_SCAN),a
        ld (CORE_SCAN),a
        ld hl,#SCC_SLOTS
        ld (hl),a
        ld de,#SCC_SLOTS+1
        ld bc,#79
        ldir
        ld (AUTO_CAP),a
        ld (AUTO_ENABLE),a
        ld (AUTO_INVENTORY),a
        ld (AUTO_ACTION),a
        dec a
        ld (CORE_SLOT),a
        ld (AUTO_OPM_SLOT),a
        ld hl,#banner
        call puts
        xor a
        ld (PLAY_OK),a
        di
        ld de,#4096
probe:
        ld a,#0x69
        out (#0x40),a
        in a,(#0x40)
        ld (LAST),a
        cp #0x96
        jr z,id_ok
        dec de
        ld a,d
        or e
        jr nz,probe
        ld hl,#no_id
        jr show_probe
id_ok:
        in a,(#0x41)
        ld (LAST),a
        cp #0xb8
        jr z,choose
        ld hl,#id_only
show_probe:
        xor a
        out (#0x40),a
        ei
        call puts
        ld a,(LAST)
        call hex8
        call scan_newline
        jp show_menu

choose:
        ld a,#1
        ld (PLAY_OK),a
        ei
        ld hl,#menu_text
        call puts
        call 0x0156
        ld a,#0x6b             ; negotiate the idle mailbox without changing B8
        out (#0x40),a
        ld a,#0x69
        out (#0x40),a
        call auto_receive
        cp #0x5a
        jr nz,choose_key
        ld (AUTO_CAP),a
        ld a,#6
        call 0x0141             ; hold SHIFT during entry for a manual boot
        bit 0,a
        jr z,choose_key
        ld a,#1
        ld (AUTO_ENABLE),a
        ld a,#0x24              ; host-configurable SoundCoreSLOT in AUTO mode
        out (#0x43),a
        ld hl,#auto_enabled_text
        call puts
        jp scan_automatic

auto_receive:
        ld de,#1024
auto_receive_wait:
        in a,(#0x42)
        cp #0x5a
        ret z
        cp #0x42
        ret z
        cp #0x47
        ret z
        cp #0x50
        ret z
        cp #0x60
        jr c,auto_receive_retry
        cp #0x6a
        ret c
auto_receive_retry:
        dec de
        ld a,d
        or e
        jr nz,auto_receive_wait
        ret

choose_key:
        ld a,(AUTO_ENABLE)
        or a
        jr z,choose_read
        call 0x009c             ; CHSNS leaves Z set if the keyboard buffer is empty
        jr nz,choose_read
        ld a,#0x20
        out (#0x43),a
        call auto_receive
        cp #0x42
        jp z,scan_automatic
        cp #0x47
        jp z,scan_automatic_scc
        cp #0x50
        jp z,timed_automatic
        cp #0x5a
        jr z,auto_mailbox_idle
        cp #0x60
        jr c,auto_mailbox_idle
        cp #0x6a
        jp c,scan_core_requested
auto_mailbox_idle:
        halt                    ; poll at most once per video IRQ while idle
        jr choose_key
choose_read:
        call 0x009f
        and #0xdf
        cp #27
        jp z,leave_menu
        cp #0x43
        jp z,scan_sound
        cp #0x42
        jp z,scan_bulk
        cp #0x4b
        jp z,select_core_slot
        cp #0x49
        jp z,opl_trace_test
        cp #0x4c
        jp z,scan_local
        cp #0x53
        jp z,scan_slot_sound
        cp #0x41
        jp z,assign_audio
        ld b,a
        ld a,(PLAY_OK)
        or a
        jr z,choose_key
        ld a,b
        cp #0x54
        jp z,auto_toggle
        cp #0x47
        jp z,scan_manual_scc
        cp #0x55
        jp z,usb_run
        cp #0x50
        jp z,timed_run
        cp #0x44
        jp nz,choose_key
run:
        di
        ld hl,#SEEN
        ld de,#SEEN+1
        ld bc,#270             ; clear seen table and counters through RESULT
        ld (hl),#0
        ldir
        call setup_psg
        ld a,#0x01
        out (#0x43),a          ; start measurement session
next_block:
        ld a,#0x10
        out (#0x43),a          ; request next immutable DMA frame
        ld de,#8192
wait_marker:
        in a,(#0x42)
        cp #0xa5
        jr z,burst
        dec de
        ld a,d
        or e
        jr nz,wait_marker
        ld a,#1
        ld (RESULT),a
        ld a,#0x15
        out (#0x43),a
        jp done
burst:
        ld a,#0x11
        out (#0x43),a
        ld hl,#BUF
        ld bc,#0x6042          ; B=96 bytes, C=FIFO data port
        inir
        ld a,#0x12
        out (#0x43),a

        ld hl,#BUF
        ld b,#32
write_record:
        inc hl                 ; sequence check follows the timed transfer
        ld a,(hl)
        inc hl
        ld c,(hl)
        inc hl
        or a
        jr nz,next_write
        ld a,c
        and #0xc0
        cp #0x40
        jr nz,next_write
        xor a                  ; PSG register 0 only
        out (#0xa0),a
        ld a,c
        out (#0xa1),a
next_write:
        djnz write_record
        ld a,#0x13
        out (#0x43),a

        ld hl,#BUF
        ld b,#32
record:
        ld d,(hl)              ; sequence number
        inc hl
        ld e,(hl)              ; PSG register
        inc hl
        ld c,(hl)              ; PSG value
        inc hl
        ld a,(EXPECT)
        cp d
        call nz,add_order
        inc a
        ld (EXPECT),a
        ld a,e
        or a                   ; this payload may only write PSG register 0
        jr nz,bad_record
        ld a,d
        and #0x3f
        or #0x40
        cp c
        jr nz,bad_record
        push hl
        ld h,#0xc2
        ld l,d
        ld a,(hl)
        or a
        jr nz,duplicate
        inc (hl)
        ld hl,#UNIQUE
        jr count_record
duplicate:
        ld hl,#DUPES
count_record:
        call inc16
        pop hl
        jr next_record
bad_record:
        push hl
        ld hl,#BAD
        call inc16
        pop hl
next_record:
        djnz record
        ld a,(BLOCKS)
        inc a
        ld (BLOCKS),a
        cp #8
        jp nz,next_block
        ld a,#0x14
        out (#0x43),a

done:
        xor a
        out (#0x40),a          ; release the extended I/O window
        ld a,(RESULT)
        or a
        jr nz,quiet
        ld bc,#26000          ; about 190 ms at 3.58 MHz, no VBlank dependency
hold_tone:
        dec bc
        ld a,b
        or c
        jr nz,hold_tone
quiet:
        call restore_psg
        ei
        ld hl,#ok_id
        call puts
        ld hl,#n_blocks
        call puts
        ld a,(BLOCKS)
        call hex8
        ld hl,#n_missing
        call puts
        ld hl,#256
        ld de,(UNIQUE)
        or a
        sbc hl,de
        call hex16
        ld hl,#n_dupes
        call puts
        ld hl,(DUPES)
        call hex16
        ld hl,#n_bad
        call puts
        ld hl,(BAD)
        call hex16
        ld hl,#n_order
        call puts
        ld hl,(ORDER)
        call hex16
        ld a,(RESULT)
        or a
        jr z,show_exit
        ld hl,#timeout
        call puts
show_exit:
        ld hl,#prompt
        call puts
        call 0x0156            ; KILBUF
        call 0x009f            ; CHGET
        ret

usb_run:
        di
        xor a
        ld (UEXPECT),a
        ld (USAVED),a
        ld (UTOTAL),a
        ld (UTOTAL+1),a
        ld a,#0x02
        out (#0x43),a
usb_request:
        ld a,#0x10
        out (#0x43),a
        ld de,#8192
usb_wait:
        in a,(#0x42)
        cp #0xa5
        jr z,usb_header
        dec de
        ld a,d
        or e
        jr nz,usb_wait
        ld hl,#usb_timeout
        jp usb_abort
usb_header:
        in a,(#0x42)
        or a
        jp z,usb_end
        cp #33
        jp nc,usb_bad
        ld (UCOUNT),a
        ld a,#0x11
        out (#0x43),a
        ld a,(UCOUNT)
        ld b,a
        add a,a
        add a,b
        inc a
        ld b,a                 ; 3 bytes per record plus XOR
        ld c,#0x42
        ld hl,#BUF
        inir
        ld a,#0x12
        out (#0x43),a
        ld hl,#BUF
        ld a,(UCOUNT)
        ld b,a
        ld e,a
usb_verify:
        ld a,(UEXPECT)
        cp (hl)
        jp nz,usb_bad
        inc a
        ld (UEXPECT),a
        ld a,(hl)
        xor e
        ld e,a
        inc hl
        ld a,(hl)
        cp #14
        jp nc,usb_bad           ; never write the PSG I/O registers
        xor e
        ld e,a
        inc hl
        ld a,(hl)
        xor e
        ld e,a
        inc hl
        djnz usb_verify
        ld a,(hl)
        cp e
        jp nz,usb_bad
        ld a,(USAVED)
        or a
        call z,usb_save_psg
        ld hl,#BUF
        ld a,(UCOUNT)
        ld b,a
usb_write:
        inc hl
        ld a,(hl)
        out (#0xa0),a
        inc hl
        cp #7
        ld a,(hl)
        jr nz,usb_value
        and #0x3f
        ld c,a
        ld a,(UREGS+7)
        and #0xc0              ; keep both parallel-port directions
        or c
usb_value:
        out (#0xa1),a
        inc hl
        djnz usb_write
        ld a,#0x13
        out (#0x43),a
        ld a,(UCOUNT)
        ld e,a
        ld d,#0
        ld hl,(UTOTAL)
        add hl,de
        ld (UTOTAL),hl
        jp usb_request

usb_end:
        in a,(#0x42)
        cp #0x5a
        jr nz,usb_bad
        ld a,(USAVED)
        or a
        jr z,usb_bad
        ld a,#0x14
        out (#0x43),a
        ld hl,#usb_ok
        ld bc,#26000
usb_hold:
        dec bc
        ld a,b
        or c
        jr nz,usb_hold
        jr usb_result
usb_bad:
        ld hl,#usb_frame_fail
usb_abort:
        ld a,#0x15
        out (#0x43),a
usb_result:
        call usb_print_result
        jp show_exit
usb_print_result:
        xor a
        out (#0x40),a
print_result:
        push hl
        ld a,(USAVED)
        or a
        call nz,usb_restore_psg
        pop hl
        ei
        call puts
        ld hl,(UTOTAL)
        call hex16
        ret

usb_save_psg:
        ld hl,#UREGS
        xor a
usb_save_reg:
        out (#0xa0),a
        ld c,a
        in a,(#0xa2)
        ld (hl),a
        inc hl
        ld a,c
        inc a
        cp #14
        jr nz,usb_save_reg
        ld a,#1
        ld (USAVED),a
        ret

usb_restore_psg:
        ld hl,#UREGS
        xor a
usb_restore_reg:
        out (#0xa0),a
        ld c,a
        ld a,(hl)
        out (#0xa1),a
        inc hl
        ld a,c
        inc a
        cp #14
        jr nz,usb_restore_reg
        ret

timed_automatic:
        ld a,#1
        ld (AUTO_ACTION),a
timed_run:
        ld hl,#timed_playing
        call puts
        di
        ld hl,#page1_block_code
        ld de,#PAGE1_BLOCK
        ld bc,#page1_block_end-page1_block_code
        ldir
        ; Announce support before the session. Older firmware just reselects.
        ld a,#0x6a
        out (#0x40),a
        ld a,#0x69
        out (#0x40),a
        xor a
        ld (PROFILE_ACTIVE),a
        ld (USAVED),a
        ld (TMASK),a
        ld (UEXPECT),a
        ld (UTOTAL),a
        ld (UTOTAL+1),a
        ld (OPLL_GATED),a
        ld (SLOT_PLAYING),a
        ld hl,#SCC_USED
        ld (hl),a
        ld de,#SCC_USED+1
        ; Preserve the per-boot OPM verification table.
        ld bc,#19
        ldir
        ld hl,#OPM_USED
        ld (hl),a
        ld de,#OPM_USED+1
        ld bc,#19
        ldir
        ld hl,#OPN_USED
        ld (hl),a
        ld de,#OPLL_USED
        ld bc,#21
        ldir
        ld a,#0x03
        out (#0x43),a
        ld a,#0x18
        out (#0x43),a           ; get the set of active chips before starting the clock
        ld de,#8192
timed_meta_wait:
        in a,(#0x42)
        cp #0xa5
        jr z,timed_meta
        dec de
        ld a,d
        or e
        jr nz,timed_meta_wait
        jp timed_stop
timed_meta:
        in a,(#0x42)
        ld d,a
        in a,(#0x42)
        cp #0x5a
        jp nz,timed_bad
        ld a,d
        or a
        jp z,timed_stop
        ld (TMASK),a
        bit 0,a
        jr z,timed_init_opl3
        call usb_save_psg
        ld b,#3
        ld d,#8
timed_mute:
        ld a,d
        out (#0xa0),a
        xor a
        out (#0xa1),a
        inc d
        djnz timed_mute
timed_init_opl3:
        ld a,(TMASK)
        bit 1,a
        jr z,timed_init_opna
        ld a,#5
        out (#0xc6),a
        ld a,#1
        out (#0xc7),a           ; enable OPL3 mode at MOON ports
timed_init_opna:
        ld a,(TMASK)
        bit 2,a
        jr z,timed_init_opll
        call timed_wait_opna
        jp c,timed_busy
        ld a,#0x29
        out (#0x14),a
        ld a,#0x80
        out (#0x15),a           ; enable all six FM channels
timed_init_opll:
        ld a,(TMASK)
        bit 5,a
        jr z,timed_start_clock
        ld a,(OPLL_SCAN_DONE)
        or a
        jp z,timed_slot_bad
        xor a
        call opll_gate
        ld a,#1
        ld (OPLL_GATED),a
timed_start_clock:
        ld a,#0x19
        out (#0x43),a
timed_request:
        ld a,#0x10
        out (#0x43),a
timed_poll:
        ld de,#8192
timed_wait:
        in a,(#0x42)
        cp #0xa5
        jr z,timed_header
        dec de
        ld a,d
        or e
        jr nz,timed_wait
        ld a,#7
        call 0x0141             ; poll Esc directly during long VGM waits
        di
        and #0x04
        jr nz,timed_poll
        jp timed_stop
timed_header:
        in a,(#0x42)
        cp #0xff
        jp z,timed_stop_frame
        cp #33
        jp nc,timed_bad
        ld (UCOUNT),a
        in a,(#0x42)
        ld b,a
        ld a,(UEXPECT)
        cp b
        jp nz,timed_bad
        ld a,(UCOUNT)
        or a
        jp z,timed_end
        in a,(#0x42)            ; fixed target port for this frame
timed_dispatch:
        cp #7
        jr c,timed_regular_target
        cp #28
        jp c,timed_opll_frame
        cp #32
        jp nc,timed_slot_frame
        jp timed_extra_fm
timed_regular_target:
        ld d,a
        ld hl,#timed_ports
        ld e,d
        ld d,#0
        add hl,de
        ld c,(hl)
        ld a,e
        ld hl,#timed_min_register
        add hl,de
        ld l,(hl)
        or a
        jp z,timed_psg
        ld a,(UCOUNT)
        ld b,a
        ld e,#1
        ld a,c
        and #0xfd
        cp #0xc0
        jp z,timed_audio_fm
timed_fm:
        ld a,c
        cp #0x18               ; OPNA ports 14h/16h need BUSY; OPL3 ports C4h/C6h do not
        call c,timed_wait_opna
        jp c,timed_busy
        in a,(#0x42)
        cp l
        jp c,timed_bad
        out (c),a
        inc c
        in a,(#0x42)
        out (c),a
        dec c
        bit 0,e
        jr z,timed_fm_next
        dec e
        ld a,#0x16
        out (#0x43),a
timed_fm_next:
        djnz timed_fm
        jp timed_ack
timed_extra_fm:
        ld hl,#timed_extra_ports-28
        ld e,a
        ld d,#0
        add hl,de
        ld c,(hl)
        cp #30
        ld l,#0
        jr c,timed_load_extra
        ld l,#0x28
        jr z,timed_mark_opn12
        ld a,#2
        jr timed_mark_opn
timed_mark_opn12:
        ld a,#1
timed_mark_opn:
        ld h,a
        ld a,(OPN_USED)
        or h
        ld (OPN_USED),a
timed_load_extra:
        ld a,(UCOUNT)
        ld b,a
        ld e,#1
        jr timed_extra_write
timed_extra_next:
        djnz timed_extra_write
        jp timed_ack
timed_extra_write:
        call timed_audio_delay
        in a,(#0x42)
        cp l
        jp c,timed_bad
        out (c),a
        call timed_audio_delay
        inc c
        in a,(#0x42)
        out (c),a
        dec c
        bit 0,e
        jr z,timed_extra_next
        dec e
        ld a,#0x16
        out (#0x43),a
        jr timed_extra_next
timed_audio_fm:
        in a,(#0x42)
        cp #1
        jr z,timed_audio_register
        cp #0xe3
        jr z,timed_audio_register
        cp #0x20
        jp c,timed_bad
        cp #0xc9
        jp nc,timed_bad
timed_audio_register:
        out (c),a
        call timed_audio_delay
        inc c
        in a,(#0x42)
        out (c),a
        dec c
        bit 0,e
        jr z,timed_audio_next
        dec e
        ld a,#0x16
        out (#0x43),a
timed_audio_next:
        call timed_audio_delay
        djnz timed_audio_fm
        jp timed_ack
timed_audio_delay:
        push bc
        call scan_opl_io_delay
        pop bc
        ret
timed_opll_frame:
        sub #7
        ld (SCAN_INDEX),a
        or a
        jr z,timed_opll_prepare
        dec a
        ld e,a
        ld d,#0
        ld hl,#OPLL_SLOTS
        add hl,de
        ld a,(hl)
        or a
        jp z,timed_slot_bad
        ld a,e
        call local_slot_id
        ld (SCAN_SLOT),a
timed_opll_prepare:
        ld a,(SCAN_INDEX)
        ld e,a
        ld d,#0
        ld hl,#OPLL_USED
        add hl,de
        ld (hl),#1
        ld a,(SCAN_INDEX)
        or a
        jr z,timed_opll_io
        call sound_prepare_page1
        ld hl,#0x7ff4
        jp timed_page1_block
timed_opll_io:
        ld a,(UCOUNT)
        ld b,a
        ld c,#1
timed_opll_write:
        in a,(#0x42)
        cp #0x39
        jp nc,timed_bad
        ld d,a
        in a,(#0x42)
        ld e,a
        call opll_write
        bit 0,c
        jr z,timed_opll_next
        dec c
        ld a,#0x16
        out (#0x43),a
timed_opll_next:
        djnz timed_opll_write
        jp timed_ack
opll_write:
        push bc
        push de
        ld a,(SCAN_INDEX)
        or a
        jr nz,opll_slot_write
        ld a,d
        out (#0x7c),a
        call scan_opl_io_delay
        ld a,e
        out (#0x7d),a
        jr opll_write_done
opll_slot_write:
        ld hl,#0x7ff4
        push de
        ld e,d
        ld a,(SCAN_SLOT)
        call slot_write
        pop de
        call scan_opl_io_delay
        ld hl,#0x7ff5
        ld a,(SCAN_SLOT)
        call slot_write
opll_write_done:
        call scan_opl_io_delay
        pop de
        pop bc
        ret
timed_slot_bad:
        ld a,#0x1c             ; receiver setup required
        out (#0x43),a
        ld hl,#timed_slot_text
        jp timed_result
timed_slot_frame:
        cp #96
        jp nc,timed_profile_target
        cp #76
        jp nc,timed_opm_indexed
        cp #36
        jp nc,timed_scc_frame
        sub #32
        ld e,a
        ld d,#0
        ld hl,#timed_slot_kinds
        add hl,de
        ld a,(SLOT_READY_MODE)
        cp (hl)
        jr nz,timed_slot_auto
        ld e,a
        ld a,(SLOT_READY_ID)
        jr timed_slot_selected
timed_slot_auto:
        ld a,(hl)
        cp #0x4f
        jp nz,timed_slot_bad
        ld a,(AUTO_OPM_SLOT)
        cp #0xfe
        jp nc,timed_slot_bad
        ld e,#0x4f
timed_slot_selected:
        ld (SCAN_SLOT),a
        ld (SLOT_PLAY_ID),a
        ld a,e
        ld (SLOT_MODE),a
        ld a,(SLOT_PLAYING)
        or a
        jr nz,timed_slot_prepare
        ld a,(SLOT_MODE)
        ld (SLOT_PLAYING),a
        cp #0x4f
        jp z,timed_opm_direct
        cp #0x4e
        jr z,timed_slot_enable_opnb
        cp #0x49
        jr z,timed_slot_enable_scci
        ld hl,#0x9000
        ld e,#0x3f
        jr timed_slot_enable
timed_slot_enable_scci:
        ld hl,#0xbffe
        ld e,#0x20
        call selected_write
        ld hl,#0xb000
        ld e,#0x80
        jr timed_slot_enable
timed_slot_enable_opnb:
        ld hl,#0x7000
        ld e,#0x80
timed_slot_enable:
        call selected_write
timed_slot_prepare:
        ld a,(SLOT_MODE)
        cp #0x4f
        jp z,timed_opm_direct
        cp #0x4e
        jr z,timed_slot_opnb_prepare
        ld (SCC_PAGE),a
        jp timed_scc_direct
timed_slot_opnb_prepare:
        call sound_prepare_page1
        ld hl,#0x7c00
timed_page1_block:
        ld a,(UCOUNT)
        ld b,a
        ld c,#1
        call PAGE1_BLOCK
        push af
        call sound_restore_slot
        pop af
        jp c,timed_bad
        jp timed_ack

; Configure the expanded subslot while page 1 still contains the receiver.
; The RAM writer switches page 1 only after control has left the ROM.
sound_prepare_page1:
        in a,(#0xa8)
        ld (SOUND_PRIMARY),a
        ld c,a
        ld a,(SCAN_SLOT)
        ld d,a
        and #3
        ld e,a
        rlca
        rlca
        ld b,a
        ld a,c
        and #0xf3
        or b
        ld (SOUND_PAGE1),a
        bit 7,d
        ret z
        ld a,e
        rrca
        rrca
        ld h,a
        ld a,c
        and #0x3f
        or h
        ld h,a
        ld a,d
        and #0x0c
        ld l,a
        ld a,h
        out (#0xa8),a
        ld a,(#0xffff)
        cpl
        ld d,a
        and #0xf3
        or l
        ld (#0xffff),a
        ld a,c
        out (#0xa8),a
        ld a,h
        ld (SOUND_TEMP_PRIMARY),a
        ld a,d
        ld (SOUND_SECONDARY),a
        ret

; Copied to PAGE1_BLOCK. Branches inside this section must be relative.
page1_block_code:
        ld a,(SOUND_PAGE1)
        out (#0xa8),a
page1_block_next:
        in a,(#0x42)
        bit 7,l
        jr z,page1_block_register
        cp #0x39
        jr nc,page1_block_invalid
page1_block_register:
        ld (hl),a
        bit 7,l
        jr z,page1_block_data
        push bc
        ld b,#24
page1_block_address_wait:
        djnz page1_block_address_wait
        pop bc
page1_block_data:
        in a,(#0x42)
        inc l
        ld (hl),a
        dec l
        push bc
        ld b,#24
page1_block_data_wait:
        djnz page1_block_data_wait
        pop bc
        bit 0,c
        jr z,page1_block_more
        dec c
        ld a,#0x16
        out (#0x43),a
page1_block_more:
        djnz page1_block_next
        xor a
        jr page1_block_restore
page1_block_invalid:
        scf
page1_block_restore:
        ld a,(SOUND_PRIMARY)
        out (#0xa8),a
        ret
page1_block_end:
; With IRQs off, keep page 0 mapped for this entire OPM payload.
; Page 1 holds this code. Page 3 must be visible except during FFFFh access.
timed_opm_indexed:
        sub #76
        ld (SCC_INDEX),a
        ld hl,#OPM_VERIFIED
        call scc_index
        bit 6,(hl)
        jp z,timed_slot_bad
        ld a,(SCC_INDEX)
        call local_slot_id
        jp c,timed_slot_bad
        ld (SCAN_SLOT),a
        inc a
        ld d,a
        ld a,(SCC_INDEX)
        ld hl,#OPM_USED
        call scc_index
        ld (hl),d
timed_opm_direct:
        call opm_map_page0
        ld a,(UCOUNT)
        ld b,a
        ld c,#1
timed_opm_direct_next:
        ld hl,#256
timed_opm_direct_busy:
        ld a,(#0x3ff1)
        bit 7,a
        jr z,timed_opm_direct_ready
        dec hl
        ld a,h
        or l
        jr nz,timed_opm_direct_busy
        ld a,(UCOUNT)
        sub b
        ld e,a
        ld d,#0
        ld hl,(UTOTAL)
        add hl,de
        ld (UTOTAL),hl
        call sound_restore_slot
        ld a,#0x1a
        out (#0x43),a
        ld hl,#timed_opm_busy_text
        jp timed_result
timed_opm_direct_ready:
        in a,(#0x42)
        ld (#0x3ff0),a
        nop
        nop
        in a,(#0x42)
        ld (#0x3ff1),a
        bit 0,c
        jr z,timed_opm_direct_more
        dec c
        ld a,#0x16
        out (#0x43),a
timed_opm_direct_more:
        djnz timed_opm_direct_next
        call sound_restore_slot
        jp timed_ack

opm_map_page0:
        in a,(#0xa8)
        ld (SOUND_PRIMARY),a
        ld c,a
        ld a,(SCAN_SLOT)
        ld d,a
        and #3
        ld e,a
        ld a,c
        and #0xfc
        or e
        ld b,a
        bit 7,d
        jr z,sound_map_primary
        ld a,e
        rrca
        rrca
        ld h,a
        ld a,b
        and #0x3f
        or h
        ld h,a
        ld a,d
        rrca
        rrca
        and #3
        ld l,a
        ld a,h
        out (#0xa8),a
        ld a,(#0xffff)
        cpl
        ld d,a
        and #0xfc
        or l
        ld (#0xffff),a
        ld a,b
        out (#0xa8),a
        ld a,h
        ld (SOUND_TEMP_PRIMARY),a
        ld a,d
        ld (SOUND_SECONDARY),a
        ret
sound_map_primary:
        ld a,b
        out (#0xa8),a
        ret

sound_restore_slot:
        ld a,(SOUND_PRIMARY)
        ld b,a
        ld a,(SCAN_SLOT)
        bit 7,a
        jr z,sound_restore_primary
        ld a,(SOUND_SECONDARY)
        ld c,a
        ld a,(SOUND_TEMP_PRIMARY)
        out (#0xa8),a
        ld a,c
        ld (#0xffff),a
sound_restore_primary:
        ld a,b
        out (#0xa8),a
        ret

timed_slot_kinds: .ascii "OCIN"
; Address the physical slot directly in the protocol. 36..55 SCC;
; 56..75 SCC-I. Existing manual targets 33/34 remain available.
timed_scc_frame:
        ld d,#0x43
        sub #36
        cp #20
        jr c,timed_scc_index
        sub #20
        ld d,#0x49
timed_scc_index:
        ld (SCC_INDEX),a
        ld a,d
        ld (SCC_PAGE),a
        ld a,(SCC_INDEX)
        ld hl,#SCC_SLOTS
        call scc_index
        ld a,(hl)
        bit 4,a
        jp z,timed_slot_bad
        ld a,(SCC_PAGE)
        cp #0x49
        jr nz,timed_scc_resolve
        bit 5,(hl)
        jp z,timed_slot_bad
timed_scc_resolve:
        ld a,(SCC_INDEX)
        call local_slot_id
        jp c,timed_slot_bad
        ld (SCAN_SLOT),a
        ld a,(SCC_INDEX)
        ld hl,#SCC_USED
        call scc_index
        ld a,(SCC_PAGE)
        cp (hl)
        jr z,timed_scc_direct
        ld (hl),a
        call scc_enable
; Preserve FIFO order and restore the mapping before reading the trailer.
timed_scc_direct:
        call scc_map_page2
        ld a,(SCC_PAGE)
        cp #0x49
        ld h,#0x98
        jr nz,timed_scc_direct_window
        ld h,#0xb8
timed_scc_direct_window:
        ld a,(UCOUNT)
        ld b,a
        ld c,#1
timed_scc_direct_next:
        in a,(#0x42)
        ld l,a
        in a,(#0x42)
        ld (hl),a
        bit 0,c
        jr z,timed_scc_direct_more
        dec c
        ld a,#0x16
        out (#0x43),a
timed_scc_direct_more:
        djnz timed_scc_direct_next
        call sound_restore_slot
        jp timed_ack

scc_map_page2:
        in a,(#0xa8)
        ld (SOUND_PRIMARY),a
        ld c,a
        ld a,(SCAN_SLOT)
        ld d,a
        and #3
        ld e,a
        rlca
        rlca
        rlca
        rlca
        ld b,a
        ld a,c
        and #0xcf
        or b
        ld b,a
        bit 7,d
        jp z,sound_map_primary
        ; Do not access the stack or work RAM while page 3 is remapped.
        ld a,e
        rrca
        rrca
        ld h,a
        ld a,b
        and #0x3f
        or h
        ld h,a
        ld a,d
        and #0x0c
        rlca
        rlca
        ld l,a
        ld a,h
        out (#0xa8),a
        ld a,(#0xffff)
        cpl
        ld d,a
        and #0xcf
        or l
        ld (#0xffff),a
        ld a,b
        out (#0xa8),a
        ld a,h
        ld (SOUND_TEMP_PRIMARY),a
        ld a,d
        ld (SOUND_SECONDARY),a
        ret

scc_index:
        add a,l
        ld l,a
        ret                     ; SCC_SLOTS and SCC_USED do not cross a page

scc_enable:
        ld e,#0
        cp #0x49
        jr nz,scc_enable_compat
        ld hl,#0xbffe
        ld e,#0x20
        call selected_write
        ld hl,#0xb000
        ld e,#0x80
        jp selected_write
scc_enable_compat:
        ld a,(SCC_INDEX)
        ld hl,#SCC_SLOTS
        call scc_index
        bit 5,(hl)
        jr z,scc_enable_standard
        ld hl,#0xbffe
        call selected_write
scc_enable_standard:
        ld hl,#0x9000
        ld e,#0x3f
        jp selected_write

timed_scc_silence:
        xor a
        ld (SCC_INDEX),a
timed_scc_silence_next:
        ld a,(SCC_INDEX)
        ld hl,#SCC_USED
        call scc_index
        ld a,(hl)
        or a
        jr z,timed_scc_silence_step
        ld (SCC_PAGE),a
        ld a,(SCC_INDEX)
        call local_slot_id
        jr c,timed_scc_silence_step
        ld (SCAN_SLOT),a
        ld e,#0
        ld a,(SCC_PAGE)
        cp #0x49
        jr nz,timed_scc_silence_compat
        call timed_slot_scci_off
        jr timed_scc_silence_step
timed_scc_silence_compat:
        ld hl,#0x988f
        call selected_write
        ld hl,#0x9000
        call selected_write
timed_scc_silence_step:
        ld a,(SCC_INDEX)
        inc a
        ld (SCC_INDEX),a
        cp #20
        jr c,timed_scc_silence_next
        ret

timed_psg:
        ld a,(UCOUNT)
        ld b,a
        ld e,#1
timed_write:
        in a,(#0x42)
        cp #14
        jp nc,timed_bad
        out (#0xa0),a
        cp #7
        in a,(#0x42)            ; IN A,(n) leaves the register comparison flags
        jr nz,timed_value
        and #0x3f
        ld c,a
        ld a,(UREGS+7)
        and #0xc0
        or c
timed_value:
        out (#0xa1),a
        bit 0,e
        jr z,timed_next
        dec e
        ld a,#0x16
        out (#0x43),a           ; timestamp immediately after the first PSG data write
timed_next:
        djnz timed_write
timed_ack:
        ld a,(PROFILE_ACTIVE)
        or a
        call nz,timed_profile_ack
        in a,(#0x42)
        cp #0x5a
        jp nz,timed_bad
        ld a,#0x13
        out (#0x43),a
        ld a,(UEXPECT)
        inc a
        ld (UEXPECT),a
        ld a,(UCOUNT)
        ld e,a
        ld d,#0
        ld hl,(UTOTAL)
        add hl,de
        ld (UTOTAL),hl
        jp timed_request
timed_profile_target:
        sub #0x80
        cp #96
        jp nc,timed_bad
        push af
        ld a,#0x1e               ; header is in Z80 registers
        out (#0x43),a
        xor a
        ld (PROFILE_RETRIES),a
        ld (PROFILE_RETRIES+1),a
        inc a
        ld (PROFILE_ACTIVE),a
        pop af
        cp #3
        jr z,timed_profile_opna
        cp #4
        jp nz,timed_dispatch
timed_profile_opna:
        ld c,#0x14
        ld l,#0x20
        cp #3
        jr z,timed_profile_port
        ld c,#0x16
        ld l,#0x30
timed_profile_port:
        ld a,(UCOUNT)
        ld b,a
        ld e,#1
timed_profile_fm:
        call timed_wait_opna
        jp c,timed_busy
        ld a,#128
        sub h
        jr z,timed_profile_write
        push de
        push hl
        ld e,a
        ld d,#0
        ld hl,(PROFILE_RETRIES)
        add hl,de
        ld (PROFILE_RETRIES),hl
        pop hl
        pop de
timed_profile_write:
        in a,(#0x42)
        cp l
        jp c,timed_bad
        out (c),a
        inc c
        in a,(#0x42)
        out (c),a
        dec c
        bit 0,e
        jr z,timed_profile_next
        dec e
        ld a,#0x16
        out (#0x43),a
timed_profile_next:
        djnz timed_profile_fm
        jp timed_ack

timed_profile_ack:
        xor a
        ld (PROFILE_ACTIVE),a
        ld a,#0x1d
        out (#0x43),a
        ld a,(PROFILE_RETRIES)
        out (#0x43),a
        ld a,(PROFILE_RETRIES+1)
        out (#0x43),a
        ld a,#0x1f               ; immediately before checking the trailer and acknowledging
        out (#0x43),a
        ret

timed_end:
        in a,(#0x42)
        cp #0x5a
        jr nz,timed_bad
        ld a,#0x14
        out (#0x43),a
        ld hl,#timed_ok
        jr timed_result
timed_stop_frame:
        in a,(#0x42)
        cp #0x5a
        jr nz,timed_bad
timed_stop:
        ld hl,#timed_stopped
        ld a,#0x15
        out (#0x43),a
        jr timed_result
timed_bad:
        ld a,#0x17
        out (#0x43),a
        ld hl,#timed_bad_frame
        jr timed_result
timed_busy:
        ld a,#0x1a
        out (#0x43),a
        ld hl,#timed_busy_text
timed_result:
        push hl
        call timed_silence_fm
        pop hl
        ; Keep the Pico selected so its AUTO mailbox and CORE1 survive play/stop.
        call print_result
        jp show_menu

leave_menu:
        xor a
        out (#0x40),a
        ret

; Scan at boot or while idle. A confirmed manual scan uses the same probes.
scan_core_requested:
        ld (CORE_SCAN),a
        cp #0x65
        jr c,scan_core_fm
        sub #5
        ld b,a
        ld a,#1
        ld (SCC_SCAN),a
        ld a,b
scan_core_fm:
        sub #0x60
        cp #4
        jr z,scan_core_clear
        call core_slot_index
        jr nc,scan_core_store
scan_core_clear:
        ld a,#0xff
scan_core_store:
        ld (CORE_SLOT),a
        jr scan_automatic
scan_automatic_scc:
        ld a,#1
        ld (SCC_SCAN),a
        jr scan_automatic
scan_manual_scc:
        ld a,#1
        ld (SCC_SCAN),a
        jr scan_bulk
scan_automatic:
        ld a,#1
        ld (AUTO_ACTION),a
        ld (SCAN_BULK),a
        jr scan_confirmed
scan_bulk:
        ld a,(PLAY_OK)
        or a
        jp z,show_menu
        ld (SCAN_BULK),a
scan_sound:
        ld hl,#scan_prompt
        call puts
        call 0x009f
        and #0xdf
        cp #0x59
        jp nz,scan_finish
scan_confirmed:
        ld a,(SCAN_BULK)
        or a
        jr z,scan_clear_data
        ld a,#0xff
        ld (AUTO_OPM_SLOT),a
scan_clear_data:
        xor a
        ld hl,#SCAN_DATA
        ld (hl),a
        ld de,#SCAN_DATA+1
        ld bc,#24
        ldir
        ld hl,#scan_table
        call puts
        ld hl,#opn_low_scan_label
        call puts
        xor a
        ld (OPN_DETAIL),a
        ld bc,#0x12
        di
        call scan_opn
        ei
        call scan_opn_inventory
        ld (SCAN_DATA),a
        call scan_opn_print
        ld hl,#opn_high_scan_label
        call puts
        xor a
        ld (OPN_DETAIL),a
        ld bc,#0x14
        di
        call scan_opna_or_opn
        ei
        call scan_opn_inventory
        ld (SCAN_DATA+1),a
        call scan_opn_print

        ld hl,#moon_scan_label
        ld c,#0xc4
        call scan_opl_at
        ld a,(OPL_RESULT)
        ld (SCAN_DATA+2),a
        ld hl,#audio_scan_label
        ld c,#0xc0
        call scan_opl_at
        ld a,(OPL_RESULT)
        ld (SCAN_DATA+3),a
        cp #1
        jr z,scan_skip_audio2 ; C2h/C3h are OPL3 AUDIO's upper bank
        cp #2
        jr z,scan_skip_audio2 ; unknown C0h device may also own the upper bank
        ld hl,#audio2_scan_label
        ld c,#0xc2
        call scan_opl_at
        ld a,(OPL_RESULT)
        ld (SCAN_DATA+4),a
        jr scan_after_io
scan_skip_audio2:
        ld a,#0xff
        ld (SCAN_DATA+4),a
        ld hl,#slot_audio_skipped
        call puts
scan_after_io:
        ld a,(SCAN_BULK)
        or a
        jp nz,scan_local
scan_finish:
        xor a
        ld (SCC_SCAN),a
        ld (SCAN_BULK),a
        ld (CORE_SCAN),a
        jr show_menu
auto_toggle:
        ld a,(AUTO_CAP)
        or a
        jp z,show_menu
        ld a,(AUTO_ENABLE)
        xor #1
        ld (AUTO_ENABLE),a
        ld a,#0x25              ; manual mode no longer consumes the AUTO mailbox
        jr z,auto_core_capability
        ld a,#0x24
auto_core_capability:
        out (#0x43),a
        ld hl,#auto_manual_text
        jr z,auto_print_mode
        ld hl,#auto_enabled_text
        call puts
        ld a,(AUTO_INVENTORY)
        or a
        jp z,scan_automatic
        jp show_menu
auto_print_mode:
        call puts
        jp show_menu
show_menu:
        ld a,(AUTO_ACTION)
        or a
        jr z,show_key_menu
        xor a
        ld (AUTO_ACTION),a
        jp choose_key
show_key_menu:
        ld hl,#key_menu
        ld a,(PLAY_OK)
        or a
        jr nz,print_menu
        ld hl,#scan_only_menu
print_menu:
        call puts
        jp choose_key

scan_opn_inventory:
        push hl
        ld de,#opn_detected
        or a
        sbc hl,de
        ld a,#1
        jr z,scan_opn_inventory_done
        pop hl
        push hl
        ld de,#opna_detected
        or a
        sbc hl,de
        ld a,#2
        jr z,scan_opn_inventory_done
        pop hl
        push hl
        ld de,#opn3_detected
        or a
        sbc hl,de
        ld a,#3
        jr z,scan_opn_inventory_done
        pop hl
        push hl
        ld de,#opna_unknown
        or a
        sbc hl,de
        ld a,#4
        jr z,scan_opn_inventory_done
        xor a
scan_opn_inventory_done:
        pop hl
        ret

scan_opn_print:
        call puts
        ld a,(OPN_DETAIL)
        or a
        ret z
        cp #2
        jr z,scan_opna_print
        cp #3
        jr z,scan_opn_timer_print
        ld a,(OPN_RAW)
        call hex8
scan_newline:
        ld hl,#scan_eol
        jp puts
scan_opna_print:
        ld hl,#opna_trace_header
        call puts
        ld a,(OPNA_TRACE)
        call hex8
        ld a,(OPNA_TRACE+1)
        call trace_next_byte
        ld a,(OPNA_TRACE+2)
        call trace_next_byte
        jr scan_newline
trace_next_byte:
        push af
        ld a,#0x20
        call print_char
        pop af
        jp hex8
scan_opn_timer_print:
        ld hl,#opn_trace_header
        call puts
        ld a,(OPN_TIMER_TRACE)
        call hex8
        ld a,(OPN_TIMER_TRACE+1)
        call trace_next_byte
        ld a,(OPN_TIMER_TRACE+2)
        call trace_next_byte
        jp scan_newline

; Read-only discovery of the MSX-MUSIC and FM-PAC ROM signatures. The
; MSX BIOS interslot primitives only switch address mapping for the access.
scan_local:
        ld hl,#local_header
        call puts
        di
        xor a
        out (#0xa0),a
        in a,(#0xa2)
        ld (SLOT_TRACE),a
        ld a,#0x5a
        out (#0xa1),a
        in a,(#0xa2)
        ld (SLOT_TRACE+1),a
        ld a,#0xa5
        out (#0xa1),a
        in a,(#0xa2)
        ld (SLOT_TRACE+2),a
        ld a,(SLOT_TRACE)
        out (#0xa1),a
        ei
        ld hl,#local_psg
        call puts
        ld a,(SLOT_TRACE+1)
        call hex8
        ld a,(SLOT_TRACE+2)
        call trace_next_byte
        call scan_newline
        xor a
        ld hl,#OPLL_SLOTS
        ld (hl),a
        ld de,#OPLL_SLOTS+1
        ld bc,#19
        ldir
        ld (SCAN_INDEX),a
scan_local_loop:
        ld a,(SCAN_INDEX)
        call local_slot_id
        jp c,scan_local_next
        ld (SCAN_SLOT),a
        ld a,(SCAN_BULK)
        or a
        jr z,scan_local_scc
        call scan_slot_signatures
        call scan_opm_inventory_slot
scan_local_scc:
        ld a,(SCC_SCAN)
        or a
        call nz,scan_scc_slot
        ld a,(SCAN_INDEX)
        ld hl,#SCC_SLOTS
        call scc_index
        ld a,(hl)
        call scan_slot_record
        ld de,#signature_pac
        ld hl,#0x4018
        ld b,#8
        call local_signature
        jr z,scan_local_pac
        ld a,(SCAN_INDEX)
        ld b,a
        ld a,(CORE_SLOT)
        cp b
        jr nz,scan_local_music
        ; K explicitly confirms a SoundCoreSLOT MMIO route. Its identification
        ; ROM need not include either of the MSX-MUSIC signatures.
        ld hl,#local_core
        jr scan_local_mmio
scan_local_pac:
        ld hl,#local_pac
scan_local_mmio:
        push hl
        ld a,#1
        call scan_slot_record
        ld a,(SCAN_INDEX)
        ld e,a
        ld d,#0
        ld hl,#OPLL_SLOTS
        add hl,de
        ld (hl),#1
        pop hl
        jr scan_local_found
scan_local_music:
        ld de,#signature_music
        ld hl,#0x401c
        ld b,#4
        call local_signature
        jr nz,scan_local_next
        ld a,#2
        call scan_slot_record
        ld hl,#local_music
scan_local_found:
        ei
        call puts
        ld a,(SCAN_SLOT)
        call hex8
        call scan_newline
scan_local_next:
        ld a,(SCAN_INDEX)
        inc a
        ld (SCAN_INDEX),a
        cp #20
        jp c,scan_local_loop
        ld a,#1
        ld (OPLL_SCAN_DONE),a
        ei
        ld a,(SCAN_BULK)
        or a
        jp z,show_menu
        ld a,(CORE_SCAN)
        or a
        jr nz,scan_send_begin
        ld a,(SCC_SCAN)
        or a
        ld a,#0x1b
        jr z,scan_send_begin
        ld a,#0x21
scan_send_begin:
        out (#0x43),a
        ld hl,#SCAN_DATA
        ld b,#25
scan_send_loop:
        ld a,(hl)
        out (#0x43),a
        inc hl
        djnz scan_send_loop
        ld a,#0x5a
        out (#0x43),a
        ld a,#1
        ld (AUTO_INVENTORY),a
        ld hl,#scan_sent
        call puts
        jp scan_finish

; Active SCC mapper probe runs only on explicit G or LSCAN SCC.
; Exclude this receiver and slots whose waveform window is writable
; before enabling SCC. Every test byte is restored.
scan_scc_slot:
        di
        ld a,(SCAN_INDEX)
        ld hl,#SCC_SLOTS
        call scc_index
        ld (hl),#0
        ld de,#init
        ld hl,#init
        ld b,#8
        call local_signature
        jr z,scan_scc_exit
        ld hl,#0x9800
        call scc_try_wave
        jr z,scan_scc_exit       ; RAM or an already active mapper
        ld hl,#0x9000
        ld e,#0x3f
        call selected_write
        ld hl,#0x9800
        call scc_try_wave
        push af
        ld hl,#0x9000
        ld e,#0
        call selected_write
        pop af
        jr nz,scan_scc_exit
        ld hl,#0xb800
        call scc_try_wave
        jr z,scan_scc_original  ; do not enable SCC-I on writable memory
        ld hl,#0xbffe
        ld e,#0x20
        call selected_write
        ld hl,#0xb000
        ld e,#0x80
        call selected_write
        ld hl,#0xb800
        call scc_try_wave
        push af
        ld e,#0
        ld hl,#0xb000
        call selected_write
        ld hl,#0xbffe
        call selected_write
        pop af
        jr nz,scan_scc_original
        ld d,#0x30
        ld bc,#scan_scci_text
        jr scan_scc_store
scan_scc_original:
        ld d,#0x10
        ld bc,#scan_scc_text
scan_scc_store:
        ld a,(SCAN_INDEX)
        ld hl,#SCC_SLOTS
        call scc_index
        ld (hl),d
        push bc
        pop hl
        ei
        call puts
        ld a,(SCAN_SLOT)
        call hex8
        jp scan_newline
scan_scc_exit:
        ei
        ret
scc_try_wave:
        call selected_read
        ld d,a
        cpl
        ld e,a
        call selected_write
        call selected_read
        ld c,a
        ld e,d
        call selected_write
        ld a,d
        cpl
        cp c
        ret
scan_scc_text:
        .asciz "SCC detected at slot "
scan_scci_text:
        .asciz "SCC-I detected at slot "

scan_opm_inventory_slot:
        ld a,(SCAN_INDEX)
        ld hl,#OPM_VERIFIED
        call scc_index
        ld a,(hl)
        or a
        ret z
        call scan_slot_record
        ld a,(AUTO_OPM_SLOT)
        cp #0xff
        ld a,#0xfe
        jr nz,scan_opm_store_auto
        ld a,(SCAN_SLOT)
scan_opm_store_auto:
        ld (AUTO_OPM_SLOT),a
        ret

scan_slot_record:
        ld d,a
        ld a,(SCAN_BULK)
        or a
        ret z
        ld a,(SCAN_INDEX)
        ld e,a
        ld a,d
        ld d,#0
        ld hl,#SCAN_DATA+5
        add hl,de
        or (hl)
        ld (hl),a
        ret
scan_slot_signatures:
        ld de,#signature_sfg
        ld hl,#0x0080
        ld b,#6
        call local_signature
        jr nz,scan_slot_audio
        ld a,#4
        call scan_slot_record
        di
        call slot_opm_probe
        ei
        jr c,scan_slot_audio
        ld a,(SCAN_INDEX)
        ld hl,#OPM_VERIFIED
        call scc_index
        ld (hl),#0x40
scan_slot_audio:
        ld de,#signature_audio
        ld hl,#0x0080
        ld b,#5
        call local_signature
        ld a,#8
        call z,scan_slot_record
        ret

select_core_slot:
        ld hl,#core_prompt
        call puts
        call 0x009f
        sub #0x30
        cp #4
        jp nc,show_menu
        call core_slot_index
        jp c,show_menu
        push af
        ld hl,#core_confirm
        call puts
        call 0x009f
        ld b,a
        pop af
        ld c,a
        ld a,b
        and #0xdf
        cp #0x59
        jp nz,show_menu
        ld a,c
        ld (CORE_SLOT),a
        jp scan_local

; A = primary slot (0..3). Return its subslot-2 index in A, carry if unavailable.
core_slot_index:
        ld b,a
        add a,a
        add a,a
        add a,b
        add a,#3              ; index of secondary slot 2
        push af
        call local_slot_id
        pop bc
        ld a,b
        ret

; 0..19 gives primary groups in EXPTBL order, first primary then 0..3.
; Carry means the chosen primary/subslot form does not exist.
local_slot_id:
        ld b,#0
local_slot_divide:
        cp #5
        jr c,local_slot_remainder
        sub #5
        inc b
        jr local_slot_divide
local_slot_remainder:
        ld c,a
        ld hl,#0xfcc1
        ld e,b
        ld d,#0
        add hl,de
        ld a,c
        or a
        jr z,local_primary
        bit 7,(hl)
        jr z,local_slot_invalid
        dec a
        add a,a
        add a,a
        or b
        or #0x80
        ret
local_primary:
        bit 7,(hl)
        jr nz,local_slot_invalid
        ld a,b
        or a
        ret
local_slot_invalid:
        scf
        ret
local_signature:
        ld a,(SCAN_SLOT)
        call slot_read
        ld c,a
        ld a,(de)
        cp c
        ret nz
        inc hl
        inc de
        djnz local_signature
        ret
slot_read:
        push bc
        push de
        push hl
        call 0x000c             ; RDSLT
        pop hl
        pop de
        pop bc
        ret
slot_write:
        push bc
        push de
        push hl
        call 0x0014             ; WRSLT
        pop hl
        pop de
        pop bc
        ret

; Mapper probes are restricted to a user-selected cartridge and slot.
assign_audio:
        ld hl,#assign_audio_prompt
        call puts
        call 0x009f
        sub #0x30
        cp #3
        jp nc,show_menu
        add a,#0x30
        jr slot_probe_kind
scan_slot_sound:
        ld hl,#slot_probe_prompt
        call puts
        call 0x009f
        and #0xdf
        cp #0x4f
        jr z,slot_probe_kind
        cp #0x43
        jr z,slot_probe_kind
        cp #0x49
        jr z,slot_probe_kind
        cp #0x4d
        jr z,slot_probe_kind
        cp #0x4e
        jp nz,show_menu
slot_probe_kind:
        ld (SLOT_MODE),a
        ld hl,#slot_primary_prompt
        call puts
        call 0x009f
        sub #0x30
        cp #4
        jp nc,show_menu
        ld e,a
        ld d,#0
        ld hl,#0xfcc1
        add hl,de
        bit 7,(hl)
        jr z,slot_probe_confirm
        push de
        ld hl,#slot_secondary_prompt
        call puts
        call 0x009f
        pop de
        sub #0x30
        cp #4
        jp nc,show_menu
        add a,a
        add a,a
        or #0x80
        or e
        ld e,a
slot_probe_confirm:
        ld a,e
        ld (SCAN_SLOT),a
        call hex8
        ld hl,#slot_confirm_prompt
        call puts
        call 0x009f
        and #0xdf
        cp #0x59
        jp nz,show_menu
        di
        ld a,(SLOT_MODE)
        cp #0x33
        jr c,slot_audio
        xor a
        ld (SLOT_READY_MODE),a
        ld a,(SLOT_MODE)
        cp #0x4f
        jr z,slot_opm
        cp #0x4e
        jp z,slot_opnb
        jp slot_scc
slot_audio:
        sub #0x30
        ld e,a
        ld hl,#0x7fff
        call selected_write
        ei
        ld hl,#assign_audio_done
        call puts
        ld a,(SLOT_MODE)
        cp #0x30
        jp z,show_menu
        ld c,#0xc0
        cp #0x31
        jr z,slot_audio_trace
        ld c,#0xc2
slot_audio_trace:
        jp opl_trace_selected
slot_opm:
        call slot_opm_probe
        ld hl,#slot_opm_none
        jp c,slot_print_trace
        ; Convert the manually confirmed MSX slot ID to the inventory index.
        ld a,(SCAN_SLOT)
        ld b,a
        and #3
        ld c,a
        add a,a
        add a,a
        add a,c
        bit 7,b
        jr z,slot_opm_record
        ld c,a
        ld a,b
        rrca
        rrca
        and #3
        inc a
        add a,c
slot_opm_record:
        ld hl,#OPM_VERIFIED
        call scc_index
        ld (hl),#0x40
        ld hl,#slot_opm_ok
        jp slot_mark_ready
slot_opm_probe:
        ld hl,#0x3ff1
        call selected_read
        ld (SLOT_TRACE),a
        cp #0xff
        jr z,slot_opm_absent
        ld hl,#0x3ff0
        ld d,#0x14
        ld e,#0x30
        call selected_pair
        ld d,#0x12
        ld e,#0xff
        call selected_pair
        ld d,#0x14
        ld e,#0x0a
        call selected_pair
        ld b,#180
slot_opm_delay:
        djnz slot_opm_delay
        inc hl
        call selected_read
        ld (SLOT_TRACE+1),a
        dec hl
        ld e,#0x30
        call selected_pair
        inc hl
        call selected_read
        ld (SLOT_TRACE+2),a
        ld a,(SLOT_TRACE+1)
        and #0x7f
        cp #2
        jr nz,slot_opm_failed
        ld a,(SLOT_TRACE+2)
        and #0x7f
        ret z
        jr slot_opm_failed
slot_opm_absent:
        ld (SLOT_TRACE+1),a
        ld (SLOT_TRACE+2),a
slot_opm_failed:
        scf
        ret
slot_scc:
        cp #0x49
        jr z,slot_scci
        cp #0x4d
        jr nz,slot_scc_native
        ld hl,#0xbffe
        ld e,#0
        call selected_write
        ld a,#0x43
        ld (SLOT_MODE),a
slot_scc_native:
        ld hl,#0x9000
        ld e,#0x3f
        call selected_write
        ld hl,#0x9800
        jr slot_scc_wave
slot_scci:
        ld hl,#0xbffe
        ld e,#0x20
        call selected_write
        ld hl,#0xb000
        ld e,#0x80
        call selected_write
        ld hl,#0xb800
slot_scc_wave:
        call selected_read
        ld (SLOT_TRACE),a
        ld e,#0x5a
        call selected_write
        call selected_read
        ld (SLOT_TRACE+1),a
        ld e,#0xa5
        call selected_write
        call selected_read
        ld (SLOT_TRACE+2),a
        ld a,(SLOT_TRACE)
        ld e,a
        call selected_write
        ld e,#0
        ld a,(SLOT_MODE)
        cp #0x49
        jr nz,slot_scc_disable
        ld hl,#0xbffe
        call selected_write
        ld hl,#0xb000
        jr slot_scc_disabled
slot_scc_disable:
        ld hl,#0x9000
slot_scc_disabled:
        call selected_write
        ld hl,#slot_scc_none
        ld a,(SLOT_TRACE+1)
        cp #0x5a
        jr nz,slot_print_trace
        ld a,(SLOT_TRACE+2)
        cp #0xa5
        jr nz,slot_print_trace
        ld hl,#slot_scc_ok
        ld a,(SLOT_MODE)
        cp #0x49
        jr nz,slot_mark_ready
        ld hl,#slot_scci_ok
        jr slot_mark_ready
slot_opnb:
        ld hl,#0x7000
        ld e,#0x80
        call selected_write
        ld hl,#0x7c00
        ld e,#0xff
        call selected_write
        inc hl
        call selected_read
        ld (SLOT_TRACE),a
        dec hl
        ld e,#0
        call selected_write
        inc hl
        call selected_read
        ld d,a
        dec hl
        ld e,#0x5a
        call selected_data_probe
        ld (SLOT_TRACE+1),a
        ld e,#0xa5
        call selected_data_probe
        ld (SLOT_TRACE+2),a
        ld e,d
        call selected_data_probe
        ld hl,#0x7000
        ld e,#0
        call selected_write
        ld hl,#slot_opnb_none
        ld a,(SLOT_TRACE)
        cp #1
        jr nz,slot_print_trace
        ld a,(SLOT_TRACE+1)
        cp #0x5a
        jr nz,slot_print_trace
        ld a,(SLOT_TRACE+2)
        cp #0xa5
        jr nz,slot_print_trace
        ld hl,#slot_opnb_ok
slot_mark_ready:
        ld a,(SLOT_MODE)
        ld (SLOT_READY_MODE),a
        ld a,(SCAN_SLOT)
        ld (SLOT_READY_ID),a
slot_print_trace:
        ei
        call puts
        ld a,(SLOT_TRACE)
        call hex8
        ld a,(SLOT_TRACE+1)
        call trace_next_byte
        ld a,(SLOT_TRACE+2)
        call trace_next_byte
        call scan_newline
        jp show_menu
selected_data_probe:
        inc hl
        call selected_write
        dec hl
        ld e,#0
        call selected_write
        inc hl
        call selected_read
        dec hl
        ret
selected_pair:
        push de
        ld e,d
        call selected_write
        pop de
        inc hl
        call selected_write
        dec hl
        push bc
        call scan_opl_io_delay
        pop bc
        ret
selected_read:
        ld a,(SCAN_SLOT)
        jp slot_read
selected_write:
        ld a,(SCAN_SLOT)
        jp slot_write

scan_opna_or_opn:
        ld d,#0xff             ; OPNA family device ID register
        call scan_opn_read
        jp c,scan_opn_busy
        cp #1
        jr z,scan_opna_id
        cp #2
        jp nz,scan_opn
        call scan_opn_read
        jp c,scan_opn_busy
        cp #2
        jp nz,scan_opn
        ld hl,#opn3_detected
        ret
scan_opna_id:
        call scan_opn_read
        jp c,scan_opn_busy
        cp #1
        jr nz,scan_opn
        jp scan_opna_pcm

; ID 01h is shared by YM2608 and YMF288 in compatibility mode.
; CPU-fed, zero-level ADPCM-B only. Never enable external memory or recording.
scan_opna_pcm:
        ld bc,#0x16
        ld hl,#OPNA_TRACE
        in a,(c)
        ld (hl),a
        inc hl
        ld (hl),#0xff
        inc hl
        ld (hl),#0xff
        cp #0xff
        jr z,scan_opna_unknown
        bit 5,a
        jr nz,scan_opna_unknown
        ld d,#0x0b
        ld e,#0
        call scan_opn_write
        jr c,scan_opna_unknown
        ld d,#0
        ld e,#0x80
        call scan_opn_write
        jr c,scan_opna_unknown
        ld d,#8
        ld e,#0
        call scan_opn_write
        call scan_opn_wait
        jr c,scan_opna_pcm_stop
        in a,(c)
        dec hl
        ld (hl),a
        inc hl
scan_opna_pcm_stop:
        ld d,#0
        ld e,#0
        call scan_opn_write
        jr c,scan_opna_unknown
        inc e
        call scan_opn_write
        jr c,scan_opna_unknown
        dec e
        call scan_opn_write
        jr c,scan_opna_unknown
        call scan_opn_wait
        jr c,scan_opna_unknown
        in a,(c)
        ld (hl),a
        cp #0xff
        jr z,scan_opna_unknown
        bit 5,a
        jr nz,scan_opna_unknown
        dec hl
        ld a,(hl)
        cp #0xff
        jr z,scan_opna_unknown
        bit 5,a
        jr z,scan_opna_unknown
        ld hl,#opna_detected
        jr scan_opna_result
scan_opna_unknown:
        ld hl,#opna_unknown
scan_opna_result:
        ld a,#2
        ld (OPN_DETAIL),a
        ret

scan_opn:
        ; SSG channel A period low byte. Reselect before each read and
        ; restore the original value even if either pattern mismatches.
        ld d,#0
        call scan_opn_read
        jr c,scan_opn_busy
        ld (OPN_SAVED),a
        ld e,#0x5a
        call scan_opn_write
        jr c,scan_restore_busy
        call scan_opn_read
        jr c,scan_restore_busy
        cp #0x5a
        jr nz,scan_restore_ssg
        ld e,#0xa5
        call scan_opn_write
        jr c,scan_restore_busy
        call scan_opn_read
        jr c,scan_restore_busy
        cp #0xa5
        jr nz,scan_restore_ssg
        ld a,(OPN_SAVED)
        ld e,a
        call scan_opn_write
        jr c,scan_opn_busy
        jr scan_opn_timer
scan_restore_ssg:
        ld hl,#opn_ssg_5a
        bit 7,e
        jr z,scan_restore_initial
        ld hl,#opn_ssg_a5
        jr scan_restore_initial
scan_restore_busy:
        ld hl,#opn_busy
scan_restore_initial:
        push af
        ld a,(OPN_SAVED)
        ld e,a
        call scan_opn_write
        pop af
        jr scan_opn_detail
scan_opn_busy:
        ld hl,#opn_busy
scan_opn_detail:
        ld (OPN_RAW),a
        ld a,#1
        ld (OPN_DETAIL),a
        ret

scan_opn_timer:
        ld d,#0x27
        ld e,#0x30             ; stop timers, clear the two overflow flags
        call scan_opn_write
        jr c,scan_opn_busy
        call scan_opn_wait
        jr c,scan_opn_busy
        in a,(c)
        ld (OPN_TIMER_TRACE),a
        bit 0,a
        jr nz,scan_opn_clear_failed
        ld d,#0x24
        ld e,#0xff             ; 10-bit Timer A period: shortest setting
        call scan_opn_write
        jr c,scan_opn_busy
        inc d
        ld e,#3
        call scan_opn_write
        jr c,scan_opn_busy
        ld d,#0x27
        ld e,#5                ; load Timer A and enable its overflow flag
        call scan_opn_write
        jr c,scan_opn_busy
        ld b,#128
scan_opn_delay:
        djnz scan_opn_delay
        in a,(c)
        ld (OPN_TIMER_TRACE+1),a
        ld l,a
        ld e,#0x30
        call scan_opn_write
        jr c,scan_opn_busy
        ld a,l
        bit 0,a
        jr z,scan_opn_no_overflow
        call scan_opn_wait
        jr c,scan_opn_busy
        in a,(c)
        ld (OPN_TIMER_TRACE+2),a
        bit 0,a
        jr nz,scan_opn_clear_failed
        ld hl,#opn_detected
        ld a,#3
        ld (OPN_DETAIL),a
        ret
scan_opn_no_overflow:
        ld hl,#opn_timer_no_flag
        jr scan_opn_detail
scan_opn_clear_failed:
        ld hl,#opn_timer_stuck
        jr scan_opn_detail

; BC = address/status port, D = register, E = write data. Return carry on
; a BUSY timeout. Keep the high I/O address byte zero on the MSX bus.
scan_opn_write:
        call scan_opn_select
        ret c
        inc c
        out (c),e
        dec c
        ret
scan_opn_read:
        call scan_opn_select
        ret c
        inc c
        in a,(c)
        dec c
        ret
scan_opn_select:
        call scan_opn_wait
        ret c
        out (c),d
scan_opn_wait:
        push de
        ld e,#128
scan_opn_poll:
        in a,(c)
        rlca
        jr nc,scan_opn_ready
        dec e
        jr nz,scan_opn_poll
        rrca
        scf
scan_opn_ready:
        pop de
        ret

scan_opl_at:
        push bc
        call puts
        pop bc
        di
        call scan_opl
        ld (OPL_RESULT),a
        ei
        jp puts

scan_opl:
        ld b,#0
        xor a
        ld (OPL_TRACE_LEN),a
        ld (OPL_PROBE_FLAGS),a
        dec a
        ld (OPL4_TRACE),a
        ld (OPL4_TRACE+1),a
        ld (OPL_FM_TRACE),a
        ld (OPL_FM_TRACE+1),a
        call scan_opl_status
        cp #0xff
        jp z,scan_no_opl
        call scan_opl_reset
        call scan_opl_status
        and #0xe0
        jp nz,scan_no_opl
        ld d,#2
        ld e,#0xff             ; shortest Timer 1 period
        call scan_opl_write
        ld d,#4
        ld e,#0x21             ; start Timer 1, mask Timer 2
        call scan_opl_write
        ld b,#128
scan_opl_delay:
        djnz scan_opl_delay
        call scan_opl_status
        and #0xe0
        ld l,a
        call scan_opl_reset
        ld a,l
        cp #0xc0
        jp nz,scan_no_opl
        call scan_opl_status
        and #0xe0
        jp nz,scan_no_opl
        ld a,c
        cp #0xc4
        jr nz,scan_opl_fm
        call scan_opl4
        jr nz,scan_opl_fm
        ld hl,#opl4_detected
        ld a,#4
        ret

scan_opl_fm:
        ; An OPL timer response is also possible on Y8950. Confirm a readable
        ; FM register (YMF289B) using two values, reselecting the address
        ; before each read so a floating bus cannot simply echo the data.
        ld a,(OPL_PROBE_FLAGS)
        or #1
        ld (OPL_PROBE_FLAGS),a
        ld d,#2
        ld e,#0x5a
        call scan_opl_readback
        ld (OPL_FM_TRACE),a
        ld h,a
        ld e,#0xa5
        call scan_opl_readback
        ld (OPL_FM_TRACE+1),a
        ld l,a
        ld e,#0
        call scan_opl_write
        ld a,h
        cp #0x5a
        jr nz,scan_adpcm
        ld a,l
        cp #0xa5
        jr nz,scan_adpcm
        ld hl,#opl_detected
        ld a,#1
        ret

scan_adpcm:
        ; Test PCM BUSY in CPU-fed playback mode with the ADPCM level at
        ; zero. No external-memory access or recording is enabled.
        call scan_opl_status
        bit 0,a
        jr nz,scan_opl_unknown
        ld d,#4
        ld e,#0x78
        call scan_opl_write
        ld d,#0x12
        ld e,#0
        call scan_opl_write
        ld d,#7
        ld e,#0x80
        call scan_opl_write
        ld d,#0x0f
        ld e,#0                ; feed one byte to the CPU playback FIFO
        call scan_opl_write
        call scan_opl_status
        ld l,a
        ld d,#7
        ld e,#0
        call scan_opl_write
        inc e
        call scan_opl_write
        dec e
        call scan_opl_write
        ld d,#4
        ld e,#0x80
        call scan_opl_write     ; clear flags before restoring interrupts
        call scan_opl_status
        bit 0,l
        jr z,scan_opl_unknown
        bit 0,a
        jr nz,scan_opl_unknown
        ld hl,#adpcm_detected
        ld a,#3
        ret
scan_opl_unknown:
        ld hl,#opl_unknown
        ld a,#2
        ret
scan_no_opl:
        ld hl,#scan_unconfirmed
        xor a
        ret

; MOON FM and wave ports must both be free of address conflicts.
; Look for the wave ID to become available after setting NEW2.
scan_opl4:
        ld a,#2
        ld (OPL_PROBE_FLAGS),a
        ld c,#0xc6
        ld d,#5
        ld e,#0
        call scan_opl_write
        call scan_opl4_id
        ld (OPL4_TRACE),a
        ld c,#0xc6
        ld e,#3
        call scan_opl_write
        call scan_opl4_id
        ld (OPL4_TRACE+1),a
        ld c,#0xc6
        ld e,#0
        call scan_opl_write
        ld c,#0xc4
        ld a,(OPL4_TRACE)
        and #0xe0
        cp #0x20
        jr z,scan_opl4_ambiguous
        ld a,(OPL4_TRACE+1)
        and #0xe0
        cp #0x20
        ret
scan_opl4_ambiguous:
        or a
        ret nz
scan_opl4_id:
        ld c,#0x7e
        ld a,#2
        out (c),a
        call scan_opl_io_delay
        inc c
        in a,(c)
        ret

scan_opl_status:
        in a,(c)
        push hl
        push de
        push af
        ld a,(OPL_TRACE_LEN)
        ld l,a
        ld h,#0
        inc a
        ld (OPL_TRACE_LEN),a
        ld de,#OPL_TRACE
        add hl,de
        pop af
        ld (hl),a
        pop de
        pop hl
        ret

opl_trace_test:
        call select_opl_port
        jp c,show_menu
opl_trace_selected:
        di
        call scan_opl
        ei
        call puts
        ld hl,#opl_trace_header
        call puts
        ld hl,#OPL_TRACE
        ld a,(OPL_TRACE_LEN)
        ld b,a
        ld c,#7
opl_trace_print:
        push bc
        push hl
        ld a,b
        or a
        jr z,opl_trace_missing
        ld a,(hl)
        call hex8
        jr opl_trace_pad
opl_trace_missing:
        ld hl,#opl_trace_dash
        call puts
opl_trace_pad:
        ld hl,#opl_trace_gap
        call puts
        pop hl
        pop bc
        ld a,b
        or a
        jr z,opl_trace_next
        inc hl
        dec b
opl_trace_next:
        dec c
        jr nz,opl_trace_print
        call scan_newline
        ld a,(OPL_PROBE_FLAGS)
        bit 0,a
        jr z,opl_trace_wave_result
        ld hl,#opl_fm_trace_header
        call puts
        ld a,(OPL_FM_TRACE)
        call hex8
        ld a,(OPL_FM_TRACE+1)
        call trace_next_byte
        call scan_newline
opl_trace_wave_result:
        ld a,(OPL_PROBE_FLAGS)
        bit 1,a
        jp z,show_menu
        ld hl,#opl4_trace_header
        call puts
        ld a,(OPL4_TRACE)
        call hex8
        ld a,(OPL4_TRACE+1)
        call trace_next_byte
        call scan_newline
        jp show_menu

select_opl_port:
        ld hl,#wave_prompt
        call puts
        call 0x009f
        ld hl,#wave_audio
        cp #0x30
        jr z,select_opl_port_found
        ld hl,#wave_audio2
        cp #0x32
        jr z,select_opl_port_found
        ld hl,#wave_moon
        cp #0x34
        jr z,select_opl_port_found
        scf
        ret
select_opl_port_found:
        push af
        call puts
        pop af
        add a,#0x90
        ld bc,#0
        ld c,a
        or a
        ret
scan_opl_reset:
        ld d,#4
        ld e,#0x60             ; stop and mask both timers
        call scan_opl_write
        ld e,#0x80             ; clear interrupt and timer flags
scan_opl_write:
        out (c),d
        call scan_opl_io_delay
        inc c
        out (c),e
        dec c
        jp scan_opl_io_delay

scan_opl_readback:
        call scan_opl_write
        out (c),d
        call scan_opl_io_delay
        inc c
        in a,(c)
        dec c
        ret

scan_opl_io_delay:
        ld b,#24               ; also tolerates the longer Y8950 I/O delay
scan_opl_io_loop:
        djnz scan_opl_io_loop
        ret

timed_wait_opna:
        ld h,#128
opna_poll:
        in a,(#0x14)
        rlca
        ret nc
        dec h
        jr nz,opna_poll
        scf
        ret

timed_silence_fm:
        ld a,(TMASK)
        bit 1,a
        jr z,timed_keyoff_opna
        ld d,#0xb0
opl_keyoff:
        ld a,d
        out (#0xc4),a
        xor a
        out (#0xc5),a
        ld a,d
        out (#0xc6),a
        xor a
        out (#0xc7),a
        inc d
        ld a,d
        cp #0xb9
        jr nz,opl_keyoff
        ld a,#0xbd
        out (#0xc4),a
        xor a
        out (#0xc5),a
timed_keyoff_opna:
        ld a,(TMASK)
        bit 2,a
        jr z,timed_keyoff_audio
        ld d,#0
opna_keyoff:
        call timed_wait_opna
        jr c,timed_keyoff_audio
        ld a,#0x28
        out (#0x14),a
        ld a,d
        out (#0x15),a
        inc d
        ld a,d
        cp #3
        jr nz,opna_keyoff_next
        inc d
opna_keyoff_next:
        ld a,d
        cp #7
        jr nz,opna_keyoff
timed_keyoff_audio:
        ld a,(TMASK)
        bit 3,a
        jr z,timed_keyoff_audio2
        ld c,#0xc0
        call timed_audio_silence
timed_keyoff_audio2:
        ld a,(TMASK)
        bit 4,a
        jr z,timed_keyoff_audio3
        ld c,#0xc2
        call timed_audio_silence
timed_keyoff_audio3:
        ld a,(TMASK)
        bit 7,a
        jr z,timed_keyoff_opn
        ld c,#0xc0
        call timed_audio_silence
        ld c,#0xc2
        call timed_audio_silence
timed_keyoff_opn:
        ld a,(OPN_USED)
        bit 0,a
        jr z,timed_keyoff_opn14
        ld c,#0x12
        call timed_opn_silence
timed_keyoff_opn14:
        ld a,(OPN_USED)
        bit 1,a
        jr z,timed_keyoff_opll
        ld c,#0x14
        call timed_opn_silence
timed_keyoff_opll:
        call timed_slot_silence
        call timed_scc_silence
        call timed_opm_silence
        ld a,(OPLL_GATED)
        or a
        ret z
        xor a
        ld (SCAN_INDEX),a
timed_opll_off_next:
        ld a,(SCAN_INDEX)
        ld e,a
        ld d,#0
        ld hl,#OPLL_USED
        add hl,de
        ld a,(hl)
        or a
        jr z,timed_opll_off_advance
        ld a,e
        or a
        jr z,timed_opll_off_write
        dec a
        call local_slot_id
        ld (SCAN_SLOT),a
timed_opll_off_write:
        ld d,#0x20
        ld e,#0
timed_opll_off_channels:
        call opll_write
        inc d
        ld a,d
        cp #0x29
        jr c,timed_opll_off_channels
        ld d,#0x0e
        call opll_write
timed_opll_off_advance:
        ld a,(SCAN_INDEX)
        inc a
        ld (SCAN_INDEX),a
        cp #21
        jr c,timed_opll_off_next
        ld a,#1
        jp opll_gate

; Keep the shared 7Ch/7Dh bus isolated from detected FM-PACs. Save and
; restore only the data read from each matching cartridge's gate.
opll_gate:
        ld (SLOT_MODE),a
        xor a
        ld (SCAN_INDEX),a
opll_gate_next:
        ld a,(SCAN_INDEX)
        ld e,a
        ld d,#0
        ld hl,#OPLL_SLOTS
        add hl,de
        ld a,(hl)
        or a
        jr z,opll_gate_advance
        ld a,e
        call local_slot_id
        ld (SCAN_SLOT),a
        ld a,(SCAN_INDEX)
        ld e,a
        ld d,#0
        ld hl,#OPLL_GATE_SAVE
        add hl,de
        ex de,hl
        ld hl,#0x7ff6
        ld a,(SLOT_MODE)
        or a
        jr nz,opll_gate_restore
        call selected_read
        ld (de),a
        and #0xfe
        jr opll_gate_write
opll_gate_restore:
        ld a,(de)
opll_gate_write:
        ld e,a
        call selected_write
opll_gate_advance:
        ld a,(SCAN_INDEX)
        inc a
        ld (SCAN_INDEX),a
        cp #20
        jr c,opll_gate_next
        ret

timed_opn_silence:
        ld b,#3
        ld e,#0
timed_opn_keyoff:
        ld a,#0x28
        out (c),a
        call timed_audio_delay
        inc c
        out (c),e
        dec c
        call timed_audio_delay
        inc e
        djnz timed_opn_keyoff
        ret
timed_slot_silence:
        ld a,(SLOT_PLAYING)
        or a
        ret z
        ld a,(SLOT_PLAY_ID)
        ld (SCAN_SLOT),a
        ld a,(SLOT_PLAYING)
        ld e,#0
        cp #0x4f
        jr z,timed_slot_opm_off
        cp #0x4e
        jr z,timed_slot_opnb_off
        cp #0x49
        jr z,timed_slot_scci_off
        ld hl,#0x988f
        call selected_write
        ld hl,#0x9000
        jp selected_write
timed_slot_scci_off:
        ld hl,#0xb8af
        call selected_write
        ld hl,#0xbffe
        call selected_write
        ld hl,#0xb000
        jp selected_write
timed_opm_silence:
        xor a
        ld (SCC_INDEX),a
timed_opm_silence_next:
        ld a,(SCC_INDEX)
        ld hl,#OPM_USED
        call scc_index
        ld a,(hl)
        or a
        jr z,timed_opm_silence_step
        dec a
        ld (SCAN_SLOT),a
        call timed_slot_opm_off
timed_opm_silence_step:
        ld a,(SCC_INDEX)
        inc a
        ld (SCC_INDEX),a
        cp #20
        jr c,timed_opm_silence_next
        ret
timed_slot_opm_off:
        ld hl,#0x3ff0
        ld d,#8
        ld e,#0
        ld b,#8
timed_slot_opm_keyoff:
        call selected_pair
        inc e
        djnz timed_slot_opm_keyoff
        ret
timed_slot_opnb_off:
        ld hl,#0x7c00
        ld d,#8
        call selected_pair
        ld hl,#0x7000
        jp selected_write
timed_audio_silence:
        ld d,#0xb0
        ld e,#0
timed_audio_keyoff:
        call scan_opl_write
        inc d
        ld a,d
        cp #0xb9
        jr nz,timed_audio_keyoff
        ld d,#0xbd
        jp scan_opl_write

timed_ports: .db 0xa0,0xc4,0xc6,0x14,0x16,0xc0,0xc2
timed_min_register: .db 0,0,0,0x20,0x30,0x20,0x20
timed_extra_ports: .db 0xc0,0xc2,0x12,0x14

add_order:
        push hl
        ld hl,#ORDER
        call inc16
        pop hl
        ret
inc16:
        inc (hl)
        ret nz
        inc hl
        inc (hl)
        ret

setup_psg:
        ld a,#0
        out (#0xa0),a
        in a,(#0xa2)
        ld (SAVED0),a
        ld a,#1
        out (#0xa0),a
        in a,(#0xa2)
        ld (SAVED1),a
        ld a,#7
        out (#0xa0),a
        in a,(#0xa2)
        ld (SAVED7),a
        and #0xc0             ; preserve parallel-port directions
        or #0x3e
        out (#0xa1),a
        ld a,#8
        out (#0xa0),a
        in a,(#0xa2)
        ld (SAVED8),a
        xor a
        out (#0xa1),a
        out (#0xa0),a
        ld a,#0x70
        out (#0xa1),a
        ld a,#1
        out (#0xa0),a
        xor a
        out (#0xa1),a
        ld a,#8
        out (#0xa0),a
        ld a,#6
        out (#0xa1),a
        ret
restore_psg:
        ld a,#8
        out (#0xa0),a
        xor a
        out (#0xa1),a
        out (#0xa0),a
        ld a,(SAVED0)
        out (#0xa1),a
        ld a,#1
        out (#0xa0),a
        ld a,(SAVED1)
        out (#0xa1),a
        ld a,#7
        out (#0xa0),a
        ld a,(SAVED7)
        out (#0xa1),a
        ld a,#8
        out (#0xa0),a
        ld a,(SAVED8)
        out (#0xa1),a
        ret

puts:
        ld a,(AUTO_ACTION)
        or a
        jr z,puts_next
        xor a
        ret
puts_next:
        ld a,(hl)
        or a
        ret z
        push hl
        call 0x00a2            ; CHPUT
        pop hl
        inc hl
        jr puts_next
hex16:
        push hl
        ld a,h
        call hex8
        pop hl
        ld a,l
hex8:
        push af
        rrca
        rrca
        rrca
        rrca
        call nibble
        pop af
nibble:
        and #15
        add a,#0x30
        cp #0x3a
        jr c,print_digit
        add a,#7
print_digit:
print_char:
        push af
        ld a,(AUTO_ACTION)
        or a
        jr z,print_char_visible
        pop af
        ret
print_char_visible:
        pop af
        jp 0x00a2

banner:  .ascii "MSXpi VGM Receiver by EMEF2247"
         .db 13,10
         .ascii "MSXpi hardware design by Piigaa"
         .db 13,10
         .ascii "Special thanks to Niga"
         .db 13,10
         .ascii "Special thanks to ITOKEN"
         .db 13,10
         .ascii "Receiver: VGMSCCK3.ROM (OPM Direct)"
         .db 13,10
         .db 13,10,0
menu_text:
         .ascii "MSXpi detected (ID 96, protocol B8)"
         .db 13,10
key_menu:
         .ascii "D: Fixed test  U: USB test  P: VGM"
         .db 13,10
         .ascii "G: Scan SCC  T: Auto/manual"
         .db 13,10
scan_only_menu:
         .ascii "C: I/O scan  I: OPL trace  L: PSG/OPLL"
         .db 13,10
         .ascii "S: Slot test  A: Assign AUDIO  Esc: Exit"
         .db 13,10
         .ascii "B: PC setup scan  K: SoundCoreSLOT"
         .db 13,10,0
auto_manual_text:
         .ascii "Manual: P to play, B then Y to scan"
         .db 13,10,0
auto_enabled_text:
         .ascii "Auto: USB play and scan"
         .db 13,10,0
timed_opm_busy_text:
         .ascii "OPM BUSY timeout. Writes (hex): "
         .db 0
scan_sent:
         .ascii "Inventory sent to MSXpi USB."
         .db 13,10,0
core_prompt:
         .ascii "Known SoundCoreSLOT primary slot 0-3?"
         .db 13,10,0
core_confirm:
         .ascii "Use subslot 2 for OPLL MMIO? Y: Confirm"
         .db 13,10,0
signature_sfg:
         .ascii "MCHFM0"
signature_audio:
         .ascii "AUDIO"
local_header:
         .ascii "Source        Raw response / slot"
         .db 13,10,0
local_psg:
         .ascii "PSG A0-A2     SSG R0 readback "
         .db 0
local_pac:
         .ascii "OPLL FM-PAC   PAC2OPLL  Slot "
         .db 0
local_core:
         .ascii "OPLL Core     Manual    Slot "
         .db 0
local_music:
         .ascii "OPLL 7C/7D    OPLL      Slot "
         .db 0
signature_pac:
         .ascii "PAC2OPLL"
signature_music:
         .ascii "OPLL"
slot_probe_prompt:
         .ascii "O: OPM  N: OPNB  C: SCC  I: SCC-I"
         .db 13,10
         .ascii "M: SCC-I in SCC mode"
         .db 13,10,0
slot_primary_prompt:
         .ascii "Primary slot 0-3?"
         .db 13,10,0
slot_secondary_prompt:
         .ascii "Secondary slot 0-3?"
         .db 13,10,0
slot_confirm_prompt:
         .ascii "  Y only if cartridge/slot is known."
         .db 13,10,0
slot_opm_ok:
         .ascii "OPM timer ok  Idle/On/Off "
         .db 0
slot_opm_none:
         .ascii "OPM unconfirmed  Idle/On/Off "
         .db 0
slot_scc_ok:
         .ascii "SCC mode ok  Saved/5A/A5 "
         .db 0
slot_scci_ok:
         .ascii "SCC-I mode ok  Saved/5A/A5 "
         .db 0
slot_scc_none:
         .ascii "SCC unconfirmed  Saved/5A/A5 "
         .db 0
slot_opnb_ok:
         .ascii "OPNB compatible  ID/5A/A5 "
         .db 0
slot_opnb_none:
         .ascii "OPNB unconfirmed  ID/5A/A5 "
         .db 0
assign_audio_prompt:
         .ascii "MSX-AUDIO  0: OFF  1: C0  2: C2"
         .db 13,10,0
assign_audio_done:
         .ascii "Wrote slot 7FFFh. Check I/O below."
         .db 13,10,0
slot_audio_skipped:
         .ascii "C2h/C3h skipped: possible upper bank"
         .db 13,10,0
timed_slot_text:
         .ascii "Run L (OPLL) or S (slot) before P."
         .db 13,10,0
scan_eol:
         .db 13,10,0
scan_prompt:
         .ascii "Check that I/O ports do not overlap."
         .db 13,10
         .ascii "Y: Scan  Any other key: Cancel"
         .db 13,10,0
scan_table:
         .db 13,10
         .ascii "Chip       I/O      Result"
         .db 13,10
         .ascii "---------- -------- -----------------"
         .db 13,10,0
opn_low_scan_label:
         .ascii "OPN        12h-13h  "
         .db 0
opn_high_scan_label:
         .ascii "OPN/OPNA   14h-17h  "
         .db 0
moon_scan_label:
         .ascii "OPL3 MOON  C4h-C7h  "
         .db 0
audio_scan_label:
         .ascii "OPL AUDIO  C0h-C1h  "
         .db 0
audio2_scan_label:
         .ascii "OPL AUDIO2 C2h-C3h  "
         .db 0
opna_detected:
         .ascii "OPNA (ADPCM-B)"
         .db 13,10,0
opna_unknown:
         .ascii "ID01 PCM unproven"
         .db 13,10,0
opn3_detected:
         .ascii "OPN3-L (ID02)"
         .db 13,10,0
opna_trace_header:
         .ascii "  ID01 Status1 idle/start/stop "
         .db 0
opn_trace_header:
         .ascii "  SSG 5A A5; timer clear/on/off "
         .db 0
opl_trace_header:
         .ascii "Idle Reset T1   Stop P0   P1   P2"
         .db 13,10,0
opl_trace_dash:
         .ascii "--"
         .db 0
opl_trace_gap:
         .ascii "   "
         .db 0
opl4_trace_header:
         .ascii "7Fh ID raw NEW2 off/on "
         .db 0
opl_fm_trace_header:
         .ascii "FM R02 readback 5A/A5 "
         .db 0
opl4_detected:
         .ascii "OPL4 (wave ID)"
         .db 13,10,0
opn_detected:
         .ascii "OPN compatible"
         .db 13,10,0
opn_busy:
         .ascii "Status timeout "
         .db 0
opn_ssg_5a:
         .ascii "SSG 5A got "
         .db 0
opn_ssg_a5:
         .ascii "SSG A5 got "
         .db 0
opn_timer_no_flag:
         .ascii "No timer flag "
         .db 0
opn_timer_stuck:
         .ascii "Timer stuck "
         .db 0
opl_detected:
         .ascii "OPL3-L confirmed"
         .db 13,10,0
adpcm_detected:
         .ascii "Y8950 ADPCM compat"
         .db 13,10,0
opl_unknown:
         .ascii "OPL family only"
         .db 13,10,0
scan_unconfirmed:
         .ascii "Not confirmed"
         .db 13,10,0
wave_prompt:
         .ascii "Check that I/O ports do not overlap."
         .db 13,10
         .ascii "0: C0h/C1h  2: C2h/C3h  4: C4h/C5h"
         .db 13,10
         .ascii "Any other key: Cancel"
         .db 13,10,0
wave_audio:
         .ascii "Testing AUDIO 1 (C0h/C1h)"
         .db 13,10,0
wave_audio2:
         .ascii "Testing AUDIO 2 (C2h/C3h)"
         .db 13,10,0
wave_moon:
         .ascii "Testing MOON OPL3 (C4h/C5h)"
         .db 13,10,0
timed_playing:
         .ascii "VGM playback. Esc to stop."
         .db 13,10,0
timed_ok:
         .ascii "VGM OK. Writes (hex): "
         .db 0
timed_stopped:
         .ascii "VGM stopped. Writes (hex): "
         .db 0
timed_bad_frame:
         .ascii "VGM frame error. Writes (hex): "
         .db 0
timed_busy_text:
         .ascii "OPNA BUSY timeout. Writes (hex): "
         .db 0
usb_ok:  .ascii "USB OK. PSG writes (hex): "
         .db 0
usb_timeout:
         .ascii "USB not ready. PSG writes (hex): "
         .db 0
usb_frame_fail:
         .ascii "Bad USB frame. PSG writes (hex): "
         .db 0
no_id:   .ascii "ID failed. Expected 96; got "
         .db 0
id_only: .ascii "ID 96 OK. Batch signature was "
         .db 0
ok_id:   .ascii "ID 96 / batch B8 OK"
         .db 13,10,0
n_blocks:.ascii "Blocks (hex)   "
         .db 0
n_missing:
         .db 13,10
         .ascii "Missing        "
         .db 0
n_dupes: .db 13,10
         .ascii "Duplicates     "
         .db 0
n_bad:   .db 13,10
         .ascii "Bad records    "
         .db 0
n_order: .db 13,10
         .ascii "Out of order   "
         .db 0
timeout: .db 13,10
         .ascii "FIFO marker timeout"
         .db 0
prompt:  .db 13,10
         .ascii "Press a key to return"
         .db 13,10,0
