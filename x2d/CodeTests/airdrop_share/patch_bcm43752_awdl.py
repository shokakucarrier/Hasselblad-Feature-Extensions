#!/usr/bin/env python3
"""
patch_bcm43752_awdl.py — Patch stock BCM43752A2 firmware (fw_bcm43752a2_ag.bin)
with full bidirectional AWDL support:

  1. wlc_doiovar_patch hook (via pointer at 0x1F8FE8):
     - Magic "RD2X" (0x58324452): safe ROM/RAM memory read
     - Magic "AD2X" (0x58324441):
         subcmd 1: GET_TSF_STATS -> {tsf_low, tsf_high, maccontrol, mode, rx_cnts}
         subcmd 2: SET_MONITOR(mode) -> sets awdl_rx_mode (0=off,1=AWDL,2=all mgmt+AWDL data),
                   resets counters, calls wlc_mctrl(wlc, 0x05800000, mode?0x05800000:0)
         subcmd 3: TX_RAW_80211(flen, frame_bytes) -> allocates TX lbuf via
                   wlc_frame_get_raw (0x8A71C), copies raw 802.11 frame (24..1480 B),
                   transmits via wlc_send_raw_80211 (0x9291C), returns stats + tx_rc

  2. wlc_recv_mgmtctl hook (4-byte b.w at 0x1B7E88):
     - Captures Apple AWDL Action frames (fc[0]==0xD0, cat==0x7F, OUI 00:17:F2)
       (or all mgmt frames in mode==2) and delivers them to Linux AF_PACKET
       as EtherType 0x88B5 (flags=1) with hardware D11 TSF timestamp.

  3. wlc_recvdata hook (4-byte b.w at 0x1CEEE4):
     - When mode != 0, captures 802.11 Data frames carrying Apple AWDL BSSID
       00:25:00:FF:94:73 (at hdr + 16) and delivers them to Linux AF_PACKET
       as EtherType 0x88B5 (flags=2) with hardware D11 TSF timestamp.

Target firmware:
  4362a2-roml/config_sdio_release_dji Version=18.35.387.23.16801.1 (717,241 B)
"""

import os
import struct
import subprocess
import sys
import tempfile

RAM_BASE = 0x00170000
HOOK_VA = 0x001808E0
MEMCPY_VA = 0x0018329C
WLC_MCTRL_VA = 0x0019C28E
DOIOVAR_PATCH_VA = 0x0019C854
DOIOVAR_PTR_VA = 0x001F8FE8
EXPECTED_ORIG_PTR = 0x0019C855

RECV_MGMTCTL_VA = 0x001B7E88
RECV_MGMTCTL_CONT_VA = 0x001B7E8C
RECV_DATA_VA = 0x001CEEE4
RECV_DATA_CONT_VA = 0x001CEEE8
WLC_SENDPKT_HOOK_VA = 0x001D232A
WLC_SENDPKT_CONT_VA = 0x001D232E
EXPECTED_PUSH_INSN = bytes([0x2D, 0xE9, 0xF0, 0x4F])  # push.w {r4-r11, lr}

PKT_BUF_GET_RX_VA = 0x00011EA4
WLC_SENDUP_VA = 0x0011CFF4
WLC_FRAME_GET_RAW_VA = 0x0008A71C
WLC_SEND_RAW_VA = 0x0009291C
WLC_QUEUE_80211_FRAG_VA = 0x0008C0D0
OSL_PKTFREE_VA = 0x00184824
LBUF_TABLE_PTR_VA = 0x001701D0

# Route B (SCB + ADDBA + A-MPDU TX) verified ROM/RAM functions
WLC_SCBFIND_VA = 0x001D0D96
WLC_SCB_CREATE_VA = 0x001BB078
WLC_SCBFREE_VA = 0x001BAFA2
WLC_SCB_SETSTATEBIT_VA = 0x001BB134
WLC_AMPDU_TX_SCB_EN_VA = 0x0009912C
WLC_AMPDU_TX_SCB_DIS_VA = 0x00099124
WLC_AMPDU_SEND_ADDBA_VA = 0x0009803C
WLC_AMPDU_RECV_ADDBA_VA = 0x0019FAD4
WLC_SCB_RATESEL_INIT_VA = 0x001247C8
WLC_SEND_Q_VA = 0x001D1DA0

# 8 bytes of verified zero-padding between end of .data (0x1E0AD8) and .bss (0x1E0AE0)
STATE_MODE_VA = 0x001E0AD8
STATE_CNTS_VA = 0x001E0ADC

# 8 bytes of verified zero-padding at the end of .bss (0x1E1CA8+13=0x1E1CB5..0x1E1CC0, RW)
STATE_SCB_VA = 0x001E1CB8       # uint32_t awdl_peer_scb (0 when inactive)
STATE_AMPDU_VA = 0x001E1CBC     # lo16 = ampdu_tx_cnt, hi16 = addba_resp_rx_cnt
STATE_DIAG_VA = 0x001E1C60      # 8 bytes safe zero cave (0x1E1B50..0x1E1C80 unused .bss): txc_lo, txc_hi, txframeid, aqm|pktinfo
HOOK_MAX_CODE_BYTES = 0x0720    # 1,824 bytes (0x1808E0..0x181000, RX MPU region)

ASM_SRC = f"""
    .syntax unified
    .thumb
    .cpu cortex-r4

    .section .text.hook, "ax", %progbits

    .global iovar_hook
    .thumb_func
iovar_hook:
    cmp.w   r1, #280            @ IOV_GVAL(140) == chan_info_list GET
    bne.w   call_orig_iovar
    cmp     r3, #16             @ plen >= 16 bytes
    blo.w   call_orig_iovar
    push    {{r4, r5, r6, r7, lr}}  @ sp -= 20; a=[sp,#20], alen=[sp,#24]
    ldr.w   r12, [r2, #1]       @ magic at p+1 (4-byte aligned after "chan_info_list\\0" + pad)

    @ Check "RD2X" (0x58324452) — memory read
    movw    r4, #0x4452
    movt    r4, #0x5832
    cmp     r12, r4
    bne     check_ad2x
    ldr.w   r1, [r2, #5]        @ src = chip_addr
    ldr.w   r2, [r2, #9]        @ len = read_len
    ldr     r0, [sp, #20]       @ dst = a
    ldr     r4, [sp, #24]       @ alen
    cmp     r2, r4
    it      hi
    movhi   r2, r4
    bl      fw_memcpy
    movs    r0, #0
    pop     {{r4, r5, r6, r7, pc}}

check_ad2x:
    @ Check "AD2X" (0x58324441) — AWDL control / TSF / stats / raw TX
    movw    r4, #0x4441
    movt    r4, #0x5832
    cmp     r12, r4
    bne.w   restore_orig_iovar

    mov     r5, r0              @ r5 = wlc
    mov     r7, r2              @ r7 = p (input buffer)
    ldr.w   r4, [r2, #5]        @ r4 = subcmd
    ldr.w   r6, [r2, #9]        @ r6 = arg0 (mode or flen)
    ldr     r1, [sp, #24]       @ r1 = alen
    cmp     r1, #20
    blo.w   ad2x_badlen

    cmp     r4, #1
    beq     ad2x_get_stats
    cmp     r4, #2
    beq     ad2x_set_monitor
    cmp     r4, #3
    beq     ad2x_tx_raw
    cmp     r4, #4
    beq     ad2x_tx_raw_rate
    cmp     r4, #5
    beq     ad2x_tx_batch
    cmp     r4, #6
    beq.w   ad2x_ampdu_ctrl
    b.w     restore_orig_iovar

ad2x_tx_raw:
    @ r6 = flen (20..1560), frame bytes at r7 + 13 (20B allows 802.11 BAR)
    cmp     r6, #20
    blo.w   ad2x_badlen
    cmp.w   r6, #1560
    bhi.w   ad2x_badlen
    @ Ensure plen (r3) >= 13 + flen
    add.w   r0, r6, #13
    cmp     r3, r0
    blo.w   ad2x_badlen

    @ Allocate TX lbuf with 0xCC headroom: pkt = wlc_frame_get_raw(wlc, flen)
    mov     r0, r5
    mov     r1, r6
    bl      fw_frame_get_raw
    cmp     r0, #0
    beq     ad2x_tx_nomem
    mov     r4, r0              @ r4 = pkt

    @ Copy raw 802.11 frame into pkt->data
    ldr     r0, [r4, #8]        @ pkt->data
    add.w   r1, r7, #13         @ src = p + 13
    mov     r2, r6              @ len = flen
    bl      fw_memcpy

    @ Transmit raw 802.11 frame: rc = wlc_send_raw_80211(wlc, wlc->cfg, pkt, NULL)
    mov     r0, r5              @ wlc
    ldr.w   r1, [r5, #0x1c0]    @ wlc->cfg
    mov     r2, r4              @ pkt
    movs    r3, #0              @ scb = NULL
    bl      fw_send_raw
    @ Fall through to return stats (and store tx_rc in out[20..23] if alen >= 24)
    mov     r6, r0              @ r6 = tx_rc
ad2x_tx_done:
    ldr     r3, [sp, #20]
    ldr     r1, [sp, #24]
    cmp     r1, #24
    it      hs
    strhs   r6, [r3, #20]
    b       ad2x_get_stats

ad2x_tx_raw_rate:
    @ subcmd 4: r6 = flen (20..1560), rspec at r7+13, frame bytes at r7+17
    cmp     r6, #20
    blo.w   ad2x_badlen
    cmp.w   r6, #1560
    bhi.w   ad2x_badlen
    add.w   r0, r6, #17
    cmp     r3, r0
    blo.w   ad2x_badlen

    mov     r0, r5
    mov     r1, r6
    bl      fw_frame_get_raw
    cmp     r0, #0
    beq     ad2x_tx_nomem
    mov     r4, r0              @ r4 = pkt

    ldr     r0, [r4, #8]        @ pkt->data
    add.w   r1, r7, #17         @ src = p + 17
    mov     r2, r6              @ len = flen
    bl      fw_memcpy

    @ Set packet priority = 3 (matches wlc_send_raw_80211)
    ldrb.w  r3, [r4, #0x22]
    bic     r3, r3, #0xf
    orr     r3, r3, #3
    strb.w  r3, [r4, #0x22]

    @ rspec = [r7+13], default to 0x0001000C (6 Mbps 20MHz) if 0
    ldr.w   r12, [r7, #13]
    cmp.w   r12, #0
    bne     ad2x_rate_ok
    movw    r12, #0x000c
    movt    r12, #0x0001
ad2x_rate_ok:
    sub     sp, #16
    ldr.w   r0, [r5, #0x1c0]    @ wlc->cfg (bsscfg)
    movs    r1, #0
    str     r0, [sp, #0]
    str     r1, [sp, #4]
    str     r1, [sp, #8]
    str.w   r12, [sp, #12]      @ arg7 = rspec
    mov     r0, r5              @ arg0 = wlc
    mov     r1, r4              @ arg1 = pkt
    ldr.w   r2, [r5, #0x370]    @ arg2 = wlc->active_queue
    movs    r3, #0              @ arg3 = scb (NULL)
    bl      fw_queue_80211_frag
    add     sp, #16
    cmp     r0, #0
    ite     ne
    movne   r6, #0
    mvneq   r6, #0
    b       ad2x_tx_done

ad2x_tx_batch:
    @ subcmd 5: r6 = count (1..16), rspec at r7+13, packed frames at r7+17: [u16 flen][frame]
    cmp     r6, #1
    blo.w   ad2x_badlen
    cmp     r6, #16
    bhi.w   ad2x_badlen
    cmp     r3, #19
    blo.w   ad2x_badlen

    push    {{r8, r9, r10, r11}}
    add.w   r8, r7, #17         @ r8 = cur
    add.w   r9, r7, r3          @ r9 = end (p + plen)
    ldr.w   r10, [r7, #13]      @ r10 = rspec
    cmp.w   r10, #0
    bne     ad2x_batch_rate_ok
    movw    r10, #0x000c
    movt    r10, #0x0001
ad2x_batch_rate_ok:
    mov.w   r11, #0             @ r11 = sent_cnt

ad2x_batch_loop:
    cmp     r6, #0
    beq     ad2x_batch_done
    add.w   r0, r8, #2
    cmp     r0, r9
    bhi     ad2x_batch_done
    ldrh    r7, [r8]            @ r7 = flen
    cmp     r7, #24
    blo     ad2x_batch_done
    cmp.w   r7, #1560
    bhi     ad2x_batch_done
    add.w   r0, r8, #2
    add.w   r0, r0, r7
    cmp     r0, r9
    bhi     ad2x_batch_done

    mov     r0, r5              @ wlc
    mov     r1, r7              @ flen
    bl      fw_frame_get_raw
    cmp     r0, #0
    beq     ad2x_batch_done
    mov     r4, r0              @ r4 = pkt

    ldr     r0, [r4, #8]        @ pkt->data
    add.w   r1, r8, #2          @ src
    mov     r2, r7              @ len
    bl      fw_memcpy

    ldrb.w  r3, [r4, #0x22]
    bic     r3, r3, #0xf
    orr     r3, r3, #3
    strb.w  r3, [r4, #0x22]

    sub     sp, #16
    ldr.w   r0, [r5, #0x1c0]    @ wlc->cfg
    movs    r1, #0
    str     r0, [sp, #0]
    str     r1, [sp, #4]
    str     r1, [sp, #8]
    str.w   r10, [sp, #12]      @ arg7 = rspec
    mov     r0, r5
    mov     r1, r4
    ldr.w   r2, [r5, #0x370]    @ wlc->active_queue
    movs    r3, #0
    bl      fw_queue_80211_frag
    add     sp, #16
    cmp     r0, #0
    beq     ad2x_batch_done

    add.w   r8, r8, #2
    add.w   r8, r8, r7
    add.w   r11, r11, #1
    subs    r6, #1
    b       ad2x_batch_loop

ad2x_batch_done:
    mov     r6, r11             @ return sent_cnt in out[20..23]
    pop     {{r8, r9, r10, r11}}
    b       ad2x_tx_done

ad2x_tx_nomem:
    mvn     r0, #11             @ -12 (BCME_NOMEM)
    pop     {{r4, r5, r6, r7, pc}}

    @ =====================================================================
    @ Route B helper: awdl_scb_teardown(wlc=r5)
    @ Safely disables TXMOD_AMPDU and frees our temporary AWDL peer SCB.
    @ =====================================================================
awdl_scb_teardown:
    push    {{r4, r6, lr}}
    movw    r4, #{STATE_SCB_VA & 0xFFFF}
    movt    r4, #{(STATE_SCB_VA >> 16) & 0xFFFF}
    ldr     r6, [r4]            @ r6 = awdl_peer_scb
    cmp     r6, #0
    beq     awdl_td_done
    movs    r0, #0
    str     r0, [r4]            @ clear pointer first
    str     r0, [r4, #4]        @ clear ampdu counters
    ldr     r0, [r5, #0x78]     @ wlc->ampdu_tx
    cmp     r0, #0
    beq     awdl_td_free
    mov     r1, r6
    bl      fw_ampdu_tx_scb_dis @ wlc_ampdu_tx_scb_disable(ampdu_tx, scb)
awdl_td_free:
    mov     r0, r5
    mov     r1, r6
    bl      fw_wlc_scbfree      @ wlc_scbfree(wlc, scb)
awdl_td_done:
    pop     {{r4, r6, pc}}

    @ =====================================================================
    @ AD2X subcmd 6: AMPDU_PEER_SETUP (op in r6: 0=teardown, 1=setup, 2=query)
    @   op=0: tears down temporary AWDL peer SCB -> out[20..23]=0
    @   op=1: extra[0..5]=peer_mac -> creates SCB, enables TXMOD_AMPDU,
    @         starts ADDBA (tid=0) -> out[20..23]=(seq0<<16)|ba_state
    @   op=2: queries BA state -> out[20..23]=(tx<<24)|(rx<<16)|(wsize<<8)|state
    @ =====================================================================
ad2x_ampdu_ctrl:
    cmp     r6, #0
    bne     ad2x_ampdu_chk1
    bl      awdl_scb_teardown
    movs    r6, #0
    b       ad2x_tx_done

ad2x_ampdu_chk1:
    cmp     r6, #2
    beq     ad2x_ampdu_query
    cmp     r6, #1
    bne.w   ad2x_badlen
    cmp     r3, #19             @ plen >= 13 + 6 (peer_mac)
    blo.w   ad2x_badlen

    bl      awdl_scb_teardown
    ldr.w   r1, [r5, #0x1c0]    @ wlc->cfg
    cmp     r1, #0
    beq.w   ad2x_tx_nomem
    ldr     r0, [r5, #0x78]     @ wlc->ampdu_tx
    cmp     r0, #0
    beq.w   ad2x_tx_nomem

    @ Guard MTA/STA coexistence: never collide with an existing SCB
    mov     r0, r5
    add.w   r2, r7, #13         @ &peer_mac
    bl      fw_wlc_scbfind
    cmp     r0, #0
    beq     ad2x_ampdu_create
    mvn     r6, #15             @ -16 (-EBUSY)
    b       ad2x_tx_done

ad2x_ampdu_create:
    mov     r0, r5
    ldr.w   r1, [r5, #0x1c0]    @ wlc->cfg
    add.w   r2, r7, #13         @ &peer_mac
    ldr     r3, [r5, #0x30]     @ wlc->band
    bl      fw_wlc_scb_create
    cmp     r0, #0
    beq.w   ad2x_tx_nomem
    mov     r4, r0              @ r4 = scb

    @ Mark SCB_WMECAP (0x40) | SCB_HTCAP (0x10000) | SCB_AMPDUCAP (0x40000) = 0x00050040
    @ Without SCB_WMECAP|SCB_HTCAP (0x10040), wlc_queue_80211_frag rewrites TID 0 -> TID 7!
    ldr     r1, [r4, #0]
    movw    r2, #0x0040
    movt    r2, #0x0005
    orr     r1, r1, r2
    str     r1, [r4, #0]

    @ Mark SCB2_VHTCAP(0x0800)|HT_LDPC(0x80)|SGI20(1)|SGI40(2) = 0x0883 in scb->flags2
    ldr     r1, [r4, #4]
    movw    r2, #0x0883
    orr     r1, r1, r2
    str     r1, [r4, #4]

    @ Mark AUTH | ASSOC | AUTHORIZED (0x13)
    mov     r0, r5
    mov     r1, r4
    movs    r2, #0x13
    bl      fw_wlc_scb_setstate

    @ Populate HT MCS 0..15 ([scb+72..73]) + VHT 2SS MCS 0..9 ([scb_vht+2/4]) + init ratesel
    movw    r1, #0xFFFF
    strh.w  r1, [r4, #72]
    ldr.w   r0, [r5, #1064]     @ wlc->vhti
    cbz     r0, ad2x_ratesel_init
    ldr     r3, [r0, #4]
    ldr     r1, [r0, #8]
    mov     r0, r4
    blx     r3
    ldr     r0, [r0]            @ scb_vht
    cbz     r0, ad2x_ratesel_init
    movs    r1, #3              @ VHT LDPC | SGI80
    strh    r1, [r0, #2]
    movw    r1, #0xFFFA         @ VHT 2SS MCS 0..9
    strh    r1, [r0, #4]
ad2x_ratesel_init:
    mov     r0, r5
    mov     r1, r4
    bl      fw_scb_ratesel_init

    @ Hook wlc_sendampdu into scb->tx_path ([scb+0x94])
    ldr     r0, [r5, #0x78]     @ wlc->ampdu_tx
    mov     r1, r4
    bl      fw_ampdu_tx_scb_en

    @ Fetch scb_ampdu cubby and initiate ADDBA (tid=0, force=1)
    ldr     r6, [r5, #0x78]     @ r6 = ampdu_tx
    ldr     r3, [r6, #4]        @ scb_cubby_fn
    ldr     r1, [r6, #8]        @ scb_handle
    mov     r0, r4              @ scb
    blx     r3
    ldr     r1, [r0]            @ r1 = scb_ampdu
    cmp     r1, #0
    beq     ad2x_ampdu_store
    mov     r0, r6              @ ampdu_tx
    movs    r2, #0              @ tid = 0
    movs    r3, #1              @ force = 1
    bl      fw_ampdu_send_addba

ad2x_ampdu_store:
    movw    r0, #{STATE_SCB_VA & 0xFFFF}
    movt    r0, #{(STATE_SCB_VA >> 16) & 0xFFFF}
    str     r4, [r0]
    movs    r1, #0
    str     r1, [r0, #4]

    @ Return (scb->seqnum[0] << 16) | ba_state in out[20..23]
    ldrh.w  r6, [r4, #0x72]
    ubfx    r6, r6, #0, #12
    lsls    r6, r6, #16
    ldr     r0, [r5, #0x78]
    ldr     r3, [r0, #4]
    ldr     r1, [r0, #8]
    mov     r0, r4
    blx     r3
    ldr     r0, [r0]
    cmp     r0, #0
    beq.w   ad2x_tx_done
    @ Force full VHT A-MPDU aggregation limits on temporary AWDL SCB:
    @   [+44]=7 (1MB max_rx_ampdu_bytes), [+45]=64 (max_pdu), [+46]=0 (density), [+47]=0xFF
    movw    r1, #0x4007
    movt    r1, #0xFF00
    str     r1, [r0, #44]
    ldr     r0, [r0, #8]        @ ini[0]
    cmp     r0, #0
    beq.w   ad2x_tx_done
    ldrb    r1, [r0, #0]        @ ini->ba_state
    orr     r6, r6, r1
    b.w     ad2x_tx_done

ad2x_ampdu_query:
    movw    r7, #{STATE_SCB_VA & 0xFFFF}
    movt    r7, #{(STATE_SCB_VA >> 16) & 0xFFFF}
    ldr     r4, [r7]            @ r4 = awdl_peer_scb
    movs    r6, #0
    cmp     r4, #0
    beq.w   ad2x_tx_done
    ldr     r0, [r5, #0x78]
    cmp     r0, #0
    beq.w   ad2x_tx_done
    ldr     r3, [r0, #4]
    ldr     r1, [r0, #8]
    mov     r0, r4
    blx     r3
    ldr     r0, [r0]
    cmp     r0, #0
    beq     ad2x_ampdu_qcnt
    ldr     r0, [r0, #8]        @ ini[0]
    cmp     r0, #0
    beq     ad2x_ampdu_qcnt
    ldrb    r1, [r0, #0]        @ ba_state
    ldrb    r2, [r0, #1]        @ ba_wsize
    orr.w   r6, r1, r2, lsl #8
ad2x_ampdu_qcnt:
    ldrh    r1, [r7, #6]        @ addba_resp_rx_cnt
    uxtb    r1, r1
    orr.w   r6, r6, r1, lsl #16
    ldrh    r1, [r7, #4]        @ ampdu_tx_cnt
    uxtb    r1, r1
    orr.w   r6, r6, r1, lsl #24
    ldr     r3, [sp, #20]
    sub.w   r2, r7, #{STATE_SCB_VA - STATE_DIAG_VA}
    ldr     r0, [r2, #0]        @ logged MacTxControlLow|High<<16
    ldr     r1, [r2, #4]        @ logged diag45|pkt_flags_lo16<<16
    str     r0, [r3, #0]
    str     r1, [r3, #4]
    str     r6, [r3, #20]
    movs    r0, #0
    pop     {{r4, r5, r6, r7, pc}}

ad2x_set_monitor:
    movw    r0, #{STATE_MODE_VA & 0xFFFF}
    movt    r0, #{(STATE_MODE_VA >> 16) & 0xFFFF}
    str     r6, [r0]            @ STATE_MODE = arg0
    movs    r1, #0
    str     r1, [r0, #4]        @ reset rx_total / rx_awdl counters

    @ Always tear down temporary AWDL peer SCB when leaving monitor mode (MTA safety)
    cmp     r6, #0
    bne     ad2x_mon_mctrl
    bl      awdl_scb_teardown

ad2x_mon_mctrl:
    @ Call wlc_mctrl(wlc, 0x05800000, mode ? 0x05800000 : 0)
    mov     r0, r5
    mov.w   r1, #0x05800000
    cmp     r6, #0
    ite     ne
    movne.w r2, #0x05800000
    moveq   r2, #0
    bl      fw_wlc_mctrl

ad2x_get_stats:
    ldr     r3, [sp, #20]       @ out buf a
    ldr     r0, [r5, #24]       @ wlc->hw
    ldr     r0, [r0, #140]      @ wlc_hw->regs
    ldr.w   r1, [r0, #0x180]    @ tsf_timerlow
    ldr.w   r2, [r0, #0x184]    @ tsf_timerhigh
    ldr.w   r4, [r0, #0x120]    @ maccontrol
    str     r1, [r3, #0]
    str     r2, [r3, #4]
    str     r4, [r3, #8]
    movw    r0, #{STATE_MODE_VA & 0xFFFF}
    movt    r0, #{(STATE_MODE_VA >> 16) & 0xFFFF}
    ldr     r1, [r0, #0]        @ mode
    ldr     r2, [r0, #4]        @ rx_cnts (lo16=total, hi16=awdl)
    str     r1, [r3, #12]
    str     r2, [r3, #16]
    movs    r0, #0              @ BCME_OK
    pop     {{r4, r5, r6, r7, pc}}

ad2x_badlen:
    mvn     r0, #23             @ -24 (BCME_BUFTOOSHORT)
    pop     {{r4, r5, r6, r7, pc}}

restore_orig_iovar:
    pop     {{r4, r5, r6, r7, lr}}
call_orig_iovar:
    b.w     fw_doiovar_patch

    @ =====================================================================
    @ Shared RX-to-Host helper: rx_sendup_common(wlc=r8, osh=r9, hdr=r7, flen=r6, flags=r10)
    @ =====================================================================
    .align 2
    .thumb_func
rx_sendup_common:
    push    {{r4, r5, lr}}

    @ Increment rx_awdl_cnt (uint16 at STATE_CNTS_VA + 2)
    movw    r4, #{STATE_MODE_VA & 0xFFFF}
    movt    r4, #{(STATE_MODE_VA >> 16) & 0xFFFF}
    ldrh    r1, [r4, #6]
    adds    r1, #1
    strh    r1, [r4, #6]

    @ Clamp flen <= 1480 (fits 1514B Ethernet frame: 26B 0x88B5 hdr + 1480B = 1506B)
    cmp.w   r6, #1480
    it      hi
    movwhi  r6, #1480

    @ Allocate RX lbuf: pkt = pkt_buf_get_rx(osh, 0xCE + 26 + flen)
    mov     r0, r9
    add.w   r1, r6, #232
    bl      fw_pkt_buf_get_rx
    cmp     r0, #0
    beq     sendup_ret
    mov     r5, r0

    @ Advance pkt->data by 0xCE headroom, set pkt->len = 26 + flen
    ldr     r4, [r5, #8]
    add.w   r4, r4, #0xCE
    str     r4, [r5, #8]
    add.w   r1, r6, #26
    strh    r1, [r5, #12]

    @ Ethernet dst = FF:FF:FF:FF:FF:FF
    mvn     r0, #0
    str     r0, [r4, #0]
    strh    r0, [r4, #4]

    @ Ethernet src = 802.11 SA (hdr + 10)
    ldrh    r0, [r7, #10]
    strh    r0, [r4, #6]
    ldrh    r0, [r7, #12]
    strh    r0, [r4, #8]
    ldrh    r0, [r7, #14]
    strh    r0, [r4, #10]

    @ EtherType = 0x88B5
    movs    r0, #0x88
    strb    r0, [r4, #12]
    movs    r0, #0xB5
    strb    r0, [r4, #13]

    @ Metadata: tsf_low, tsf_high, flags (r10), flen (r6)
    ldr     r0, [r8, #24]       @ wlc->hw
    ldr     r0, [r0, #140]      @ wlc_hw->regs
    ldr.w   r1, [r0, #0x180]
    ldr.w   r2, [r0, #0x184]
    str     r1, [r4, #14]
    str     r2, [r4, #18]
    strh    r10, [r4, #22]
    strh    r6, [r4, #24]

    @ Copy raw 802.11 frame
    add.w   r0, r4, #26
    mov     r1, r7
    mov     r2, r6
    bl      fw_memcpy

    @ Send up to Linux netif_rx / AF_PACKET: wlc_sendup(wlc, wlc->cfg, NULL, pkt)
    mov     r0, r8
    ldr.w   r1, [r8, #0x1c0]
    cmp     r1, #0
    beq     sendup_ret
    movs    r2, #0
    mov     r3, r5
    bl      fw_wlc_sendup

sendup_ret:
    pop     {{r4, r5, pc}}

    @ =====================================================================
    @ Hook 2: wlc_recv_mgmtctl(wlc, osh, rxh, p, ...) @ 0x1B7E88
    @ =====================================================================
    .align 2
    .global rx_mgmt_hook
    .thumb_func
rx_mgmt_hook:
    push.w  {{r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, lr}}
    mov     r8, r0
    mov     r9, r1

    movw    r4, #{STATE_MODE_VA & 0xFFFF}
    movt    r4, #{(STATE_MODE_VA >> 16) & 0xFFFF}
    ldrh    r5, [r4, #4]
    adds    r5, #1
    strh    r5, [r4, #4]

    ldr     r5, [r4, #0]
    cmp     r5, #0
    beq     rx_mgmt_done

    ldrh    r6, [r3, #12]
    cmp     r6, #34
    blo     rx_mgmt_done
    ldr     r7, [r3, #8]
    adds    r7, #6
    subs    r6, #10

    cmp     r5, #2
    beq     rx_mgmt_fwd

    cmp     r6, #28
    blo     rx_mgmt_done
    ldrb    r1, [r7, #0]
    cmp     r1, #0xD0
    bne     rx_mgmt_done
    ldrb    r1, [r7, #24]
    cmp     r1, #0x03           @ BlockAck Action (ADDBA Response)?
    beq     rx_mgmt_chk_addba
    cmp     r1, #0x7F
    bne     rx_mgmt_done
    ldrb    r1, [r7, #25]
    cmp     r1, #0x00
    bne     rx_mgmt_done
    ldrb    r1, [r7, #26]
    cmp     r1, #0x17
    bne     rx_mgmt_done
    ldrb    r1, [r7, #27]
    cmp     r1, #0xF2
    bne     rx_mgmt_done
    b       rx_mgmt_fwd

rx_mgmt_chk_addba:
    @ Route B: intercept AWDL ADDBA Response (cat=3, act=1, BSSID=00:25:00:FF:94:73)
    cmp     r6, #33             @ 24B hdr + 9B ADDBA Resp body
    blo     rx_mgmt_done
    ldrb    r1, [r7, #25]
    cmp     r1, #0x01           @ ADDBA Response
    bne     rx_mgmt_done
    ldrb    r1, [r7, #16]
    cmp     r1, #0x00
    bne     rx_mgmt_done
    ldrb    r1, [r7, #17]
    cmp     r1, #0x25
    bne     rx_mgmt_done
    ldrb    r1, [r7, #18]
    cmp     r1, #0x00
    bne     rx_mgmt_done
    ldrb    r1, [r7, #19]
    cmp     r1, #0xFF
    bne     rx_mgmt_done
    ldrb    r1, [r7, #20]
    cmp     r1, #0x94
    bne     rx_mgmt_done
    ldrb    r1, [r7, #21]
    cmp     r1, #0x73
    bne     rx_mgmt_done
    movw    r4, #{STATE_SCB_VA & 0xFFFF}
    movt    r4, #{(STATE_SCB_VA >> 16) & 0xFFFF}
    ldr     r1, [r4]            @ r1 = awdl_peer_scb
    cmp     r1, #0
    beq     rx_mgmt_fwd
    ldr.w   r0, [r8, #0x78]     @ r0 = wlc->ampdu_tx
    cmp     r0, #0
    beq     rx_mgmt_fwd
    add.w   r2, r7, #24         @ r2 = body
    sub.w   r3, r6, #24         @ r3 = body_len
    bl      fw_ampdu_recv_addba @ wlc_ampdu_recv_addba_resp(ampdu_tx, scb, body, len)
    ldrh    r1, [r4, #6]        @ addba_resp_rx_cnt++
    adds    r1, #1
    strh    r1, [r4, #6]

rx_mgmt_fwd:
    mov.w   r10, #1             @ flags = 1 (mgmt)
    bl      rx_sendup_common

rx_mgmt_done:
    pop.w   {{r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, lr}}
    push.w  {{r4, r5, r6, r7, r8, r9, r10, r11, lr}}
    b.w     fw_recv_mgmtctl_cont

    @ =====================================================================
    @ Hook 3: wlc_recvdata(wlc, osh, rxh, p, ...) @ 0x1CEEE4
    @ Captures 802.11 Data frames with Apple AWDL BSSID 00:25:00:FF:94:73 (hdr + 16)
    @ =====================================================================
    .align 2
    .global rx_data_hook
    .thumb_func
rx_data_hook:
    push.w  {{r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, lr}}
    mov     r8, r0
    mov     r9, r1

    movw    r4, #{STATE_MODE_VA & 0xFFFF}
    movt    r4, #{(STATE_MODE_VA >> 16) & 0xFFFF}
    ldr     r5, [r4, #0]
    cmp     r5, #0
    beq     rx_data_done

    ldrh    r6, [r3, #12]
    cmp     r6, #42             @ >= 6 PLCP + 24 hdr + 8 LLC + 4 FCS
    blo     rx_data_done
    ldr     r7, [r3, #8]
    adds    r7, #6              @ hdr = p->data + 6
    subs    r6, #6              @ flen = p->len - 6 (keep trailing FCS; userspace trims via A-MSDU/IPv6 len)

    @ mode == 2: forward ALL data frames for diagnostics
    cmp     r5, #2
    beq     rx_data_fwd

    @ Check Apple AWDL BSSID 00:25:00:FF:94:73 at hdr + 16..21
    ldr     r1, [r7, #16]
    ldr     r2, rx_bssid_lo
    cmp     r1, r2
    bne     rx_data_done
    ldrh    r1, [r7, #20]
    movw    r2, #0x7394
    cmp     r1, r2
    bne     rx_data_done

rx_data_fwd:
    mov.w   r10, #2             @ flags = 2 (AWDL data)
    bl      rx_sendup_common

rx_data_done:
    pop.w   {{r0, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, lr}}
    push.w  {{r4, r5, r6, r7, r8, r9, r10, r11, lr}}
    b.w     fw_recv_data_cont
    .balign 4
rx_bssid_lo:
    .word   0xFF002500

    @ =====================================================================
    @ Hook 4: wlc_sendpkt(wlc, sdu, wlcif) @ 0x1D232A (after ldr r3, [pc,#0x298])
    @ Intercepts EtherType 0x88B6 frames when STATE_MODE != 0:
    @   [0..13]: Ethernet header (dst=ff:ff:ff:ff:ff:ff, src=self, type=0x88B6)
    @   [14..15]: reserved/flags (0)
    @   [16..19]: uint32_t rspec (little-endian, 0 -> 0x0001000C)
    @   [20..]:   raw 802.11 frame (24..1500 bytes)
    @ Zero impact on MTA / normal Wi-Fi when STATE_MODE == 0 or non-0x88B6.
    @ =====================================================================
    .align 2
    .global sendpkt_hook
    .thumb_func
sendpkt_hook:
    push    {{r3, r4}}
    movw    r4, #{STATE_MODE_VA & 0xFFFF}
    movt    r4, #{(STATE_MODE_VA >> 16) & 0xFFFF}
    ldr     r4, [r4]
    cmp     r4, #0
    beq     sendpkt_pass

    ldrh    r4, [r1, #12]       @ sdu->len
    cmp     r4, #44             @ >= 20 + 24
    blo     sendpkt_pass
    cmp.w   r4, #1520           @ <= 20 + 1500
    bhi     sendpkt_pass

    ldr     r3, [r1, #8]        @ sdu->data
    ldrh    r4, [r3, #12]       @ EtherType [0x88, 0xB6] -> LE 0xB688
    movw    r3, #0xB688
    cmp     r4, r3
    bne     sendpkt_pass

    pop     {{r3, r4}}
    push.w  {{r4, r5, r6, r7, r8, r9, r10, lr}}
    mov     r5, r0              @ r5 = wlc
    mov     r6, r1              @ r6 = sdu
    ldr     r7, [r6, #8]        @ r7 = sdu->data
    ldrh    r8, [r6, #12]       @ r8 = sdu->len
    sub.w   r8, r8, #20         @ r8 = flen
    ldrh.w  r10, [r7, #14]      @ r10 = flags (bit 0 = AMPDU SCB TX)
    ldr.w   r9, [r7, #16]       @ r9 = rspec
    cmp.w   r9, #0
    bne     sendpkt_rate_ok
    movw    r9, #0x000c
    movt    r9, #0x0001
sendpkt_rate_ok:

    mov     r0, r5
    mov     r1, r8
    bl      fw_frame_get_raw
    cmp     r0, #0
    beq     sendpkt_free_sdu
    mov     r4, r0              @ r4 = tx_pkt

    ldr     r0, [r4, #8]        @ tx_pkt->data
    add.w   r1, r7, #20         @ src = sdu->data + 20
    mov     r2, r8              @ len = flen
    bl      fw_memcpy

    @ Set priority = 3 (matches wlc_send_raw_80211)
    ldrb.w  r3, [r4, #0x22]
    bic     r3, r3, #0xf
    orr     r3, r3, #3
    strb.w  r3, [r4, #0x22]

    @ Route B: if flags & 1 and awdl_peer_scb != 0, route via SCB + TID 0
    movs    r3, #0              @ default scb = NULL (Route A)
    tst.w   r10, #1
    beq     sendpkt_queue
    movw    r0, #{STATE_SCB_VA & 0xFFFF}
    movt    r0, #{(STATE_SCB_VA >> 16) & 0xFFFF}
    ldr     r2, [r0]
    cmp     r2, #0
    beq     sendpkt_queue
    mov     r3, r2              @ scb = awdl_peer_scb (keep fixed rspec in r9)
    ldr     r1, [r4, #0x10]     @ PKTPRIO(tx_pkt) = TID 0
    bic     r1, r1, #7
    str     r1, [r4, #0x10]
    ldr     r1, [r4, #0x1c]     @ pkt->flags |= 0xc00 (WLF_AMPDU_MPDU | WLF_AMPDU_FIRST)
    orr     r1, r1, #0xc00
    str     r1, [r4, #0x1c]
    ldrh    r1, [r7, #42]       @ dot11->seq at sdu->data + 20 + 22
    lsrs    r1, r1, #4          @ 12-bit seqnum for wlc_ampdu_dotxstatus_aqm_complete
    strh    r1, [r4, #0x20]
    ldrh    r1, [r0, #4]        @ ampdu_tx_cnt++
    adds    r1, #1
    strh    r1, [r0, #4]

sendpkt_queue:
    ldr     r0, ampdu_diag_lit
    and.w   r1, r10, #2         @ FLAG_MORE (bit 1): hold wlc_send_q across packets until FLUSH
    str     r1, [r0, #12]
    sub     sp, #16
    ldr.w   r0, [r5, #0x1c0]    @ wlc->cfg
    movs    r1, #0
    str     r0, [sp, #0]
    str     r1, [sp, #4]
    str     r1, [sp, #8]
    str.w   r9, [sp, #12]       @ arg7 = rspec
    mov     r0, r5
    mov     r1, r4
    ldr.w   r2, [r5, #0x370]    @ wlc->active_queue
    bl      fw_queue_80211_frag
    add     sp, #16
    ldr     r0, ampdu_diag_lit
    movs    r1, #0
    str     r1, [r0, #12]       @ always clear tx_hold on return so wlc_send_q can never deadlock

sendpkt_free_sdu:
    movw    r7, #{LBUF_TABLE_PTR_VA & 0xFFFF}
    movt    r7, #{(LBUF_TABLE_PTR_VA >> 16) & 0xFFFF}
    movs    r8, #0
sendpkt_free_loop:
    ldr     r3, [r7]            @ lbuf_table
    ldrh    r2, [r6, #0x1a]     @ next_id = sdu->nextid
    ldr     r0, [r5, #4]        @ wlc->osh
    mov     r1, r6
    ldr.w   r4, [r3, r2, lsl #2] @ next_pkt
    movs    r2, #1              @ send = 1 (return WLFC/SDIO TX credit)
    strh    r8, [r6, #0x1a]
    mov     r6, r4
    bl      fw_osl_pktfree
    cmp     r6, #0
    bne     sendpkt_free_loop
    movs    r0, #0              @ BCME_OK
    pop.w   {{r4, r5, r6, r7, r8, r9, r10, pc}}

sendpkt_pass:
    pop     {{r3, r4}}
    push.w  {{r4, r5, r6, r7, r8, r9, r10, r11, lr}}
    b.w     fw_wlc_sendpkt_cont

    .global ampdu_txc_hook
    .thumb_func
ampdu_txc_hook:
    ldr     r0, ampdu_diag_lit
    ldr     r1, [r0, #{STATE_SCB_VA - STATE_DIAG_VA}]
    cmp     r9, r1
    bne     2f
    ldrh    r1, [r7, #2]
    tst.w   r1, #0x400
    beq     2f
    orr     r1, r1, #0x40
    movs    r2, #0x00           @ clear RTS/CTS bits in MacTxControlHigh to avoid RTS stalls on AWDL
    strh    r1, [r7, #2]
    strh    r2, [r7, #4]
    strh    r1, [r0, #0]
    strh    r2, [r0, #2]
    ldr     r1, [r7, #-4]
    bic     r1, r1, #0x60000
    str     r1, [r7, #-4]
2:
    ldrh    r3, [r7, #2]
    str     r3, [sp, #0x1c]
    b.w     fw_sendq_txh_cont

    .global sendq_gate_hook
    .thumb_func
sendq_gate_hook:
    ldr     r2, ampdu_diag_lit
    ldr     r3, [r2, #12]
    cbnz    r3, 3f
    b.w     fw_wlc_send_q_all
3:
    bx      lr
    .balign 4
ampdu_diag_lit:
    .word   {STATE_DIAG_VA}
"""

LD_SCRIPT = f"""
SECTIONS {{
    . = {hex(HOOK_VA)};
    .text : {{ *(.text*) }}
}}
PROVIDE(fw_memcpy = {hex(MEMCPY_VA | 1)});
PROVIDE(fw_wlc_mctrl = {hex(WLC_MCTRL_VA | 1)});
PROVIDE(fw_doiovar_patch = {hex(DOIOVAR_PATCH_VA | 1)});
PROVIDE(fw_pkt_buf_get_rx = {hex(PKT_BUF_GET_RX_VA | 1)});
PROVIDE(fw_wlc_sendup = {hex(WLC_SENDUP_VA | 1)});
PROVIDE(fw_frame_get_raw = {hex(WLC_FRAME_GET_RAW_VA | 1)});
PROVIDE(fw_send_raw = {hex(WLC_SEND_RAW_VA | 1)});
PROVIDE(fw_queue_80211_frag = {hex(WLC_QUEUE_80211_FRAG_VA | 1)});
PROVIDE(fw_osl_pktfree = {hex(OSL_PKTFREE_VA | 1)});
PROVIDE(fw_recv_mgmtctl_cont = {hex(RECV_MGMTCTL_CONT_VA | 1)});
PROVIDE(fw_recv_data_cont = {hex(RECV_DATA_CONT_VA | 1)});
PROVIDE(fw_wlc_sendpkt_cont = {hex(WLC_SENDPKT_CONT_VA | 1)});
PROVIDE(fw_wlc_scbfind = {hex(WLC_SCBFIND_VA | 1)});
PROVIDE(fw_wlc_scb_create = {hex(WLC_SCB_CREATE_VA | 1)});
PROVIDE(fw_wlc_scbfree = {hex(WLC_SCBFREE_VA | 1)});
PROVIDE(fw_wlc_scb_setstate = {hex(WLC_SCB_SETSTATEBIT_VA | 1)});
PROVIDE(fw_ampdu_tx_scb_en = {hex(WLC_AMPDU_TX_SCB_EN_VA | 1)});
PROVIDE(fw_ampdu_tx_scb_dis = {hex(WLC_AMPDU_TX_SCB_DIS_VA | 1)});
PROVIDE(fw_ampdu_send_addba = {hex(WLC_AMPDU_SEND_ADDBA_VA | 1)});
PROVIDE(fw_ampdu_recv_addba = {hex(WLC_AMPDU_RECV_ADDBA_VA | 1)});
PROVIDE(fw_scb_ratesel_init = {hex(WLC_SCB_RATESEL_INIT_VA | 1)});
PROVIDE(fw_wlc_send_q = {hex(WLC_SEND_Q_VA | 1)});
PROVIDE(fw_wlc_send_q_all = 0x1d1c75);
PROVIDE(fw_sendq_txh_cont = 0x1d1aaf);
"""


def encode_thumb2_bw(src_pc: int, dst_va: int) -> bytes:
    """Encode a 4-byte Thumb-2 unconditional branch B.W from src_pc to dst_va."""
    offset = dst_va - (src_pc + 4)
    if offset < -(1 << 24) or offset >= (1 << 24) or (offset & 1):
        raise ValueError(f"B.W target out of range: {hex(src_pc)} -> {hex(dst_va)} (off={offset})")
    S = (offset >> 24) & 1
    I1 = (offset >> 23) & 1
    I2 = (offset >> 22) & 1
    J1 = (~(I1 ^ S)) & 1
    J2 = (~(I2 ^ S)) & 1
    imm10 = (offset >> 12) & 0x3FF
    imm11 = (offset >> 1) & 0x7FF
    hw1 = 0xF000 | (S << 10) | imm10
    hw2 = 0x9000 | (J1 << 13) | (J2 << 11) | imm11
    return struct.pack("<HH", hw1, hw2)


def encode_thumb2_bl(src_pc: int, dst_va: int) -> bytes:
    """Encode a 4-byte Thumb-2 BL from src_pc to dst_va."""
    offset = dst_va - (src_pc + 4)
    if offset < -(1 << 24) or offset >= (1 << 24) or (offset & 1):
        raise ValueError(f"BL target out of range: {hex(src_pc)} -> {hex(dst_va)} (off={offset})")
    S = (offset >> 24) & 1
    I1 = (offset >> 23) & 1
    I2 = (offset >> 22) & 1
    J1 = (~(I1 ^ S)) & 1
    J2 = (~(I2 ^ S)) & 1
    imm10 = (offset >> 12) & 0x3FF
    imm11 = (offset >> 1) & 0x7FF
    hw1 = 0xF000 | (S << 10) | imm10
    hw2 = 0xD000 | (J1 << 13) | (J2 << 11) | imm11
    return struct.pack("<HH", hw1, hw2)


def build_hooks():
    with tempfile.TemporaryDirectory() as td:
        s_path = os.path.join(td, "hook.s")
        o_path = os.path.join(td, "hook.o")
        ld_path = os.path.join(td, "hook.ld")
        elf_path = os.path.join(td, "hook.elf")
        bin_path = os.path.join(td, "hook.bin")

        with open(s_path, "w") as f:
            f.write(ASM_SRC)
        with open(ld_path, "w") as f:
            f.write(LD_SCRIPT)

        ndk_bin = "/home/kaine/Android/Sdk/ndk/30.0.16138531/toolchains/llvm/prebuilt/linux-x86_64/bin"
        if not os.path.isdir(ndk_bin):
            ndk_bin = "/home/kaine/Android/Sdk/ndk/30.0.16138531/toolchains/llvm/prebuilt/linux-arm64/bin"
        clang = os.path.join(ndk_bin, "clang")
        lld = os.path.join(ndk_bin, "ld.lld")
        objcopy = os.path.join(ndk_bin, "llvm-objcopy")
        nm = os.path.join(ndk_bin, "llvm-nm")

        subprocess.run([clang, "--target=armv7r-none-eabi", "-mthumb", "-c", s_path, "-o", o_path], check=True)
        subprocess.run([lld, "-T", ld_path, o_path, "-o", elf_path], check=True)
        subprocess.run([objcopy, "-O", "binary", "-j", ".text", elf_path, bin_path], check=True)

        syms = {}
        nm_out = subprocess.run([nm, elf_path], text=True, capture_output=True, check=True).stdout
        for line in nm_out.splitlines():
            parts = line.split()
            if len(parts) >= 3:
                syms[parts[2]] = int(parts[0], 16)

        with open(bin_path, "rb") as f:
            return f.read(), syms


def main():
    in_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/fw_bcm43752a2_ag.bin"
    out_path = sys.argv[2] if len(sys.argv) > 2 else "/tmp/fw_bcm43752a2_awdl.bin"

    with open(in_path, "rb") as f:
        fw = bytearray(f.read())

    orig_ptr = struct.unpack_from("<I", fw, DOIOVAR_PTR_VA - RAM_BASE)[0]
    if orig_ptr != EXPECTED_ORIG_PTR:
        raise RuntimeError(f"Unexpected iovar pointer at {hex(DOIOVAR_PTR_VA)}: {hex(orig_ptr)}")

    mgmt_off = RECV_MGMTCTL_VA - RAM_BASE
    if bytes(fw[mgmt_off : mgmt_off + 4]) != EXPECTED_PUSH_INSN:
        raise RuntimeError(f"Unexpected insn at {hex(RECV_MGMTCTL_VA)}: {fw[mgmt_off:mgmt_off+4].hex()}")

    data_off = RECV_DATA_VA - RAM_BASE
    if bytes(fw[data_off : data_off + 4]) != EXPECTED_PUSH_INSN:
        raise RuntimeError(f"Unexpected insn at {hex(RECV_DATA_VA)}: {fw[data_off:data_off+4].hex()}")

    sendpkt_off = WLC_SENDPKT_HOOK_VA - RAM_BASE
    if bytes(fw[sendpkt_off : sendpkt_off + 4]) != EXPECTED_PUSH_INSN:
        raise RuntimeError(f"Unexpected insn at {hex(WLC_SENDPKT_HOOK_VA)}: {fw[sendpkt_off:sendpkt_off+4].hex()}")

    state_off = STATE_MODE_VA - RAM_BASE
    if any(b != 0 for b in fw[state_off : state_off + 8]):
        raise RuntimeError(f"State area at {hex(STATE_MODE_VA)} is not zero!")

    hook_bytes, syms = build_hooks()
    iovar_va = syms["iovar_hook"]
    rx_mgmt_va = syms["rx_mgmt_hook"]
    rx_data_va = syms["rx_data_hook"]
    sendpkt_va = syms["sendpkt_hook"]
    print(f"Hook blob: {len(hook_bytes)} bytes @ {hex(HOOK_VA)} "
          f"(iovar={hex(iovar_va)}, rx_mgmt={hex(rx_mgmt_va)}, rx_data={hex(rx_data_va)}, sendpkt={hex(sendpkt_va)})")

    if len(hook_bytes) > HOOK_MAX_CODE_BYTES:
        raise RuntimeError(f"Hook blob too large: {len(hook_bytes)} > {HOOK_MAX_CODE_BYTES}")

    hook_off = HOOK_VA - RAM_BASE
    if any(b != 0 for b in fw[hook_off : hook_off + len(hook_bytes)]):
        raise RuntimeError(f"Target cave at {hex(HOOK_VA)} is not zero-filled!")

    fw[hook_off : hook_off + len(hook_bytes)] = hook_bytes
    struct.pack_into("<I", fw, DOIOVAR_PTR_VA - RAM_BASE, iovar_va | 1)

    bw_mgmt = encode_thumb2_bw(RECV_MGMTCTL_VA, rx_mgmt_va)
    fw[mgmt_off : mgmt_off + 4] = bw_mgmt
    print(f"Patched {hex(RECV_MGMTCTL_VA)} (wlc_recv_mgmtctl) -> b.w {hex(rx_mgmt_va)} ({bw_mgmt.hex()})")

    bw_data = encode_thumb2_bw(RECV_DATA_VA, rx_data_va)
    fw[data_off : data_off + 4] = bw_data
    print(f"Patched {hex(RECV_DATA_VA)} (wlc_recvdata)     -> b.w {hex(rx_data_va)} ({bw_data.hex()})")

    bw_sendpkt = encode_thumb2_bw(WLC_SENDPKT_HOOK_VA, sendpkt_va)
    fw[sendpkt_off : sendpkt_off + 4] = bw_sendpkt
    print(f"Patched {hex(WLC_SENDPKT_HOOK_VA)} (wlc_sendpkt)      -> b.w {hex(sendpkt_va)} ({bw_sendpkt.hex()})")

    # Enable TXC_AMPDU + hardware AQM aggregation on pre-formatted 802.11 WLF_TXHDR|WLF_AMPDU_MPDU path:
    #   0x1C93EA: movs r7, #1 (01 27) -> movs r7, #0 (00 27) so 0x1C9282 branches to 0x1C94AE (TXC_AMPDU)
    #   0x1C9404: str r7, [sp,#28] (07 97) -> nop (00 bf) preserving [sp,#28]=1 (ba_state==1) for AQM
    #   0x1D1AAA (wlc_send_q_fifo): b.w ampdu_txc_hook (universal pre-DMA TXH + pkt->flags capture for awdl_peer_scb)
    off_r7 = 0x1C93EA - RAM_BASE
    off_sp = 0x1C9404 - RAM_BASE
    off_txc = 0x1D1AAA - RAM_BASE
    if bytes(fw[off_r7:off_r7+2]) != b"\x01\x27" or bytes(fw[off_sp:off_sp+2]) != b"\x07\x97":
        raise RuntimeError("Unexpected bytes in wlc_sendampdu WLF_TXHDR path")
    if bytes(fw[off_txc:off_txc+4]) != b"\x7b\x88\x07\x93":
        raise RuntimeError(f"Unexpected bytes at 0x1D1AAA: {bytes(fw[off_txc:off_txc+4]).hex()}")
    fw[off_r7:off_r7+2] = b"\x00\x27"
    fw[off_sp:off_sp+2] = b"\x00\xbf"
    off_clz = 0x1C9462 - RAM_BASE
    if bytes(fw[off_clz:off_clz+6]) != b"\xb7\xfa\x87\xf7\x7f\x09":
        raise RuntimeError(f"Unexpected bytes at 0x1C9462: {bytes(fw[off_clz:off_clz+6]).hex()}")
    # 0x1C9462: movs r7, #0 (00 27) + strh.w r9, [r5, #0xc] (a5 f8 0c 90) to keep ini->tx_seq synced on WLF_TXHDR path
    fw[off_clz:off_clz+6] = b"\x00\x27\xa5\xf8\x0c\x90"
    ampdu_txc_va = syms["ampdu_txc_hook"]
    bw_txc = encode_thumb2_bw(0x1D1AAA, ampdu_txc_va)
    fw[off_txc:off_txc+4] = bw_txc
    off_sq = 0x1D1DC2 - RAM_BASE
    if bytes(fw[off_sq:off_sq+4]) != b"\xff\xf7\x57\xbf":
        raise RuntimeError(f"Unexpected bytes at 0x1D1DC2: {bytes(fw[off_sq:off_sq+4]).hex()}")
    sendq_gate_va = syms["sendq_gate_hook"]
    bw_sq = encode_thumb2_bw(0x1D1DC2, sendq_gate_va)
    fw[off_sq:off_sq+4] = bw_sq
    print(f"Patched 0x1c93ea/0x1c9404 + 0x1d1aaa -> b.w {hex(ampdu_txc_va)} + 0x1d1dc2 -> b.w {hex(sendq_gate_va)} ({bw_sq.hex()})")

    with open(out_path, "wb") as f:
        f.write(fw)
    print(f"Wrote bidirectional AWDL firmware ({len(fw)} bytes) to {out_path}")


if __name__ == "__main__":
    main()
