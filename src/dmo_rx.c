/* SPDX-License-Identifier: GPL-3.0-or-later */

/*
 * DMO receiver: burst synchronisation and slot dispatch.
 * EN 300 396-2 clauses 7 and 9, EN 300 396-3 clause 8.2.
 */

#include <string.h>
#include <tetra/tetra_coding.h>
#include <tetra/tetra_dmo.h>
#include "dmo_int.h"
#include "l1/l1.h"
#include "l2/lmac.h"

/*
 * Correlation (per mille) needed to accept a training sequence. The DNB
 * sequences are short (22 bits) and DMO has idle slots full of noise, so
 * they need a stronger match than the 38-bit sync sequence.
 */
#define TRAIN_MIN_SYNC 600
#define TRAIN_MIN_NORMAL 750
#define TIMING_SEARCH 4
/* Correlation (per mille) accepted without trying other offsets. */
#define TRAIN_SURE 900

/* Burst offsets tried, nearest first. */
static const int8_t search_order[] = { 0, -2, 2, -4, 4 };
/* Empty slots before the timing reference is dropped (about 4 s). */
#define LOCK_LOSS_SLOTS 288

void dmo_emit(struct tetra_dmo_rx *rx, struct tetra_event *ev)
{
    ev->mode = TETRA_MODE_DMO;
    ev->time = rx->t;
    ev->time.mn = 0;
    if (rx->cfg.cb)
        rx->cfg.cb(rx->cfg.user, ev);
}

bool dmo_addressed(const struct tetra_dmo_rx *rx, uint32_t ssi)
{
    if (!ssi)
        return false;
    if (rx->cfg.issi && ssi == rx->cfg.issi)
        return true;
    for (unsigned i = 0; i < rx->cfg.ngroups; i++) {
        if (rx->cfg.groups[i] == ssi)
            return true;
    }
    return false;
}

void tetra_dmo_init(struct tetra_dmo_rx *rx, const struct tetra_rx_config *cfg)
{
    memset(rx, 0, sizeof(*rx));
    rx->cfg = *cfg;
    rx->t.tn = 1;
    rx->t.fn = 1;
}

enum tetra_dmo_chan_state tetra_dmo_channel(const struct tetra_dmo_rx *rx)
{
    return rx->chan;
}

bool tetra_dmo_locked(const struct tetra_dmo_rx *rx)
{
    return rx->locked;
}

uint32_t tetra_dmo_crc_ok(const struct tetra_dmo_rx *rx)
{
    return rx->crc_ok;
}

/*
 * A block passed its CRC: the channel is there. A training sequence alone
 * does not tell, a TMO downlink has the same ones.
 */
static void alive(struct tetra_dmo_rx *rx)
{
    rx->crc_ok++;
    rx->idle_slots = 0;
    rx->frames_idle = 0;
}

static void set_lock(struct tetra_dmo_rx *rx, bool locked)
{
    struct tetra_event ev;

    if (rx->locked == locked)
        return;
    rx->locked = locked;
    if (!locked)
        dmo_lost(rx);
    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_SYNC;
    ev.u.sync.locked = locked;
    dmo_emit(rx, &ev);
}

static void advance_time(struct tetra_dmo_rx *rx)
{
    if (++rx->t.tn > 4) {
        rx->t.tn = 1;
        if (++rx->t.fn > 18)
            rx->t.fn = 1;
        dmo_frame_tick(rx);
    }
}

static bool decode_sch_s(struct tetra_dmo_rx *rx, uint32_t s)
{
    int8_t *sb = rx->ws.in;

    rxcore_copy(&rx->core, s + DMO_DSB_SB, sb, 120);
    if (!lmac_decode(&rx->ws, LMAC_SCH_S, sb, tetra_scramb_init(0), rx->blk[0]))
        return false;
    /*
     * A TMO synchronisation burst looks the same: system code 0xxx
     * (EN 300 396-3 clause 9.3.29).
     */
    return bit_at(rx->blk[0], 0);
}

static void process_dsb(struct tetra_dmo_rx *rx, uint32_t s)
{
    int8_t *b = rx->ws.in;

    if (!decode_sch_s(rx, s))
        return;
    rxcore_copy(&rx->core, s + DMO_DSB_BLK2, b, 216);
    if (!lmac_decode(&rx->ws, LMAC_SCH_H, b, tetra_scramb_init(0), rx->blk[1]))
        return;
    alive(rx);
    /* DMAC-SYNC spans SCH/S (60 bits) and SCH/H (124 bits). */
    memset(rx->sync_pdu, 0, sizeof(rx->sync_pdu));
    bits_copy(rx->sync_pdu, 0, rx->blk[0], 0, 60);
    bits_copy(rx->sync_pdu, 60, rx->blk[1], 0, 124);
    dmo_mac_sync(rx, rx->sync_pdu);
}

static uint32_t dnb_scramb(const struct tetra_dmo_rx *rx, bool sch_f)
{
    if (sch_f && rx->frag.active)
        return tetra_scramb_init(rx->frag.dcc);
    return tetra_scramb_init(rx->dcc);
}

static bool decode_half(struct tetra_dmo_rx *rx, uint32_t pos, uint8_t *out)
{
    int8_t *b = rx->ws.in;

    rxcore_copy(&rx->core, pos, b, 216);
    if (!lmac_decode(&rx->ws, LMAC_SCH_H, b, dnb_scramb(rx, false), out))
        return false;
    alive(rx);
    return true;
}

static void process_dnb(struct tetra_dmo_rx *rx, uint32_t s, bool train_n)
{
    /* slot 1 of either link: the slave link's slot 1 is in the same frame */
    rx->link_fn = rx->t.fn;
    rx->link = rx->t.tn == 4;

    if (!rx->have_dcc && !dmo_frag(rx)->active)
        return; /* no colour code: cannot descramble */

    if (train_n) {
        if (rx->traffic && !dmo_frag(rx)->active) {
            rxcore_copy(&rx->core, s + DMO_DNB_BLK1, rx->tch, 216);
            rxcore_copy(&rx->core, s + DMO_DNB_BLK2, rx->tch + 216, 216);
            lmac_descramble(&rx->ws, rx->tch, TETRA_TCH_BITS,
                            tetra_scramb_init(rx->dcc));
            dmo_traffic(rx, TETRA_HALF_TCH, TETRA_HALF_TCH);
            return;
        }
        int8_t *b = rx->ws.in;
        bool ok;

        rxcore_copy(&rx->core, s + DMO_DNB_BLK1, b, 216);
        rxcore_copy(&rx->core, s + DMO_DNB_BLK2, b + 216, 216);
        ok = lmac_decode(&rx->ws, LMAC_SCH_F, b, dnb_scramb(rx, true),
                         rx->blk[0]);
        if (ok)
            alive(rx);
        if (!ok && dmo_repeated(rx) && rx->frag.active) {
            /* neither copy alone: both together */
            rxcore_copy(&rx->core, s + DMO_DNB_BLK1, b, 216);
            rxcore_copy(&rx->core, s + DMO_DNB_BLK2, b + 216, 216);
            if (rx->link == 0) {
                dmo_traffic_flush(rx);
                memcpy(rx->pend_tch, b, sizeof(rx->pend_tch));
                rx->pend_frag_fn = rx->t.fn;
            } else if (rx->pend_frag_fn == rx->t.fn) {
                soft_add(b, rx->pend_tch, 432);
                ok = lmac_decode(&rx->ws, LMAC_SCH_F, b, dnb_scramb(rx, true),
                                 rx->blk[0]);
                if (ok)
                    alive(rx);
            }
        }
        if (rx->link == 1)
            rx->pend_frag_fn = 0;
        if (dmo_repeated(rx) && rx->frag.active) {
            /* the other link's copy of this fragment, or none yet */
            if (rx->link == 1 && rx->frag.started &&
                rx->frag.done_fn == rx->t.fn)
                return;
            if (!ok) {
                rx->frag.miss = true;
                return;
            }
        }
        dmo_mac_dnb(rx, DMO_SCH_F, rx->blk[0], 268, ok);
        return;
    }

    /* Normal training sequence 2: the first half slot is STCH. */
    enum tetra_half h1 = TETRA_HALF_STOLEN_C, h2 = TETRA_HALF_TCH;
    bool ok1 = decode_half(rx, s + DMO_DNB_BLK1, rx->blk[0]);
    bool ok2 = false;
    int fl = 0;

    if (ok1) {
        if ((rx->blk[0][0] >> 6) == 3)
            h1 = TETRA_HALF_STOLEN_U;
        fl = dmo_mac_dnb(rx, DMO_STCH1, rx->blk[0], 124, true);
    }
    if (!ok1 || (fl & DMO_MAC_HALF2_STOLEN) || !rx->traffic) {
        ok2 = decode_half(rx, s + DMO_DNB_BLK2, rx->blk[1]);
        if (ok2) {
            h2 = (rx->blk[1][0] >> 6) == 3 ? TETRA_HALF_STOLEN_U
                                           : TETRA_HALF_STOLEN_C;
            dmo_mac_dnb(rx, DMO_STCH2, rx->blk[1], 124, true);
        } else if (fl & DMO_MAC_HALF2_STOLEN) {
            /* Stolen but undecodable: drop a pending STCH fragment. */
            dmo_mac_dnb(rx, DMO_STCH2, rx->blk[1], 124, false);
            h2 = TETRA_HALF_STOLEN_C;
        }
    }
    if (rx->traffic && h2 == TETRA_HALF_TCH) {
        memset(rx->tch, 0, 216);
        rxcore_copy(&rx->core, s + DMO_DNB_BLK2, rx->tch + 216, 216);
        lmac_descramble(&rx->ws, rx->tch + 216, 216,
                        tetra_scramb_init(rx->dcc));
        dmo_traffic(rx, h1, h2);
    }
}

static void locked_slot(struct tetra_dmo_rx *rx)
{
    int best = -2000, best_off = 0, kind = -1;

    /*
     * DM normal bursts only occur in slot 1 (EN 300 396-2 table 21; on
     * channel B the master's own slot numbering applies). Through a
     * repeater also in the slave link's slot 1, which is the master link's
     * slot 4 (EN 300 396-4 clause 8.4.1).
     */
    bool dnb_slot = rx->t.tn == 1 || (rx->t.tn == 4 && dmo_repeated(rx));

    for (unsigned i = 0; i < sizeof(search_order); i++) {
        int off = search_order[i];
        uint32_t s = rx->slot_start + (uint32_t)off;
        int cn = -2000, cp = -2000, cy;

        /* Timing usually holds: stop at a clear match. */
        if (best >= TRAIN_SURE)
            break;
        cy = rxcore_corr(&rx->core, s + DMO_DSB_TRAIN, tetra_seq_y, 38);

        if (dnb_slot) {
            cn = rxcore_corr(&rx->core, s + DMO_DNB_TRAIN, tetra_seq_n, 22);
            cp = rxcore_corr(&rx->core, s + DMO_DNB_TRAIN, tetra_seq_p, 22);
            if (cn < TRAIN_MIN_NORMAL)
                cn = -2000;
            if (cp < TRAIN_MIN_NORMAL)
                cp = -2000;
        }
        if (cy < TRAIN_MIN_SYNC)
            cy = -2000;

        if (cn > best) {
            best = cn;
            best_off = off;
            kind = 0;
        }
        if (cp > best) {
            best = cp;
            best_off = off;
            kind = 1;
        }
        if (cy > best) {
            best = cy;
            best_off = off;
            kind = 2;
        }
    }

    if (++rx->idle_slots >= LOCK_LOSS_SLOTS) {
        set_lock(rx, false);
        return;
    }
    if (kind >= 0) {
        rx->slot_start += (uint32_t)best_off;
        rx->burst_corr = best;
        if (kind == 2)
            process_dsb(rx, rx->slot_start);
        else
            process_dnb(rx, rx->slot_start, kind == 0);
    }
    /* A master link traffic slot without the repeater's copy */
    if (rx->t.tn == 4) {
        dmo_traffic_flush(rx);
        dmo_frag_frame_end(rx);
    }
}

/* True if a burst starting at s does not fit the current slot timing. */
static bool misaligned(const struct tetra_dmo_rx *rx, uint32_t s)
{
    int32_t d = (int32_t)(s - rx->slot_start) % SLOT_BITS;

    if (d < 0)
        d += SLOT_BITS;
    return d > TIMING_SEARCH && d < SLOT_BITS - TIMING_SEARCH;
}

/* Sync sequence found: start a candidate unless it fits the timing. */
static __attribute__((noinline)) void sync_hit(struct tetra_dmo_rx *rx)
{
    uint32_t cs = rx->core.wr - (DMO_DSB_TRAIN + 38);

    if (!rx->locked || misaligned(rx, cs)) {
        rx->cand_start = cs;
        rx->cand = true;
    }
}

/* Candidate complete: try its SCH/S. */
static __attribute__((noinline)) void cand_check(struct tetra_dmo_rx *rx)
{
    rx->cand = false;
    if (decode_sch_s(rx, rx->cand_start)) {
        /* New timing reference: the locked loop handles the slot. */
        rx->slot_start = rx->cand_start;
        rx->idle_slots = 0;
        set_lock(rx, true);
    }
}

static __attribute__((noinline)) void slots_due(struct tetra_dmo_rx *rx)
{
    while (rx->locked &&
           rx->core.wr >= rx->slot_start + SLOT_BITS + 2 * TIMING_SEARCH) {
        locked_slot(rx);
        if (!rx->locked)
            break;
        rx->slot_start += SLOT_BITS;
        advance_time(rx);
    }
}

/* Per bit fast path. The rare work is kept out of line. */
static inline void push_one(struct tetra_dmo_rx *rx, int8_t s)
{
    rxcore_push(&rx->core, s);

    if (!rx->cand && rxcore_sync_hit(&rx->core))
        sync_hit(rx);
    if (rx->cand &&
        rx->core.wr >= rx->cand_start + SLOT_BITS + 2 * TIMING_SEARCH)
        cand_check(rx);
    if (rx->locked &&
        rx->core.wr >= rx->slot_start + SLOT_BITS + 2 * TIMING_SEARCH)
        slots_due(rx);
}

void tetra_dmo_push_soft(struct tetra_dmo_rx *rx, const int8_t *soft, size_t n)
{
    for (size_t i = 0; i < n; i++)
        push_one(rx, soft[i]);
}

void tetra_dmo_push_bits(struct tetra_dmo_rx *rx, const uint8_t *bits, size_t n)
{
    for (size_t i = 0; i < n; i++)
        push_one(rx, bits[i] ? TETRA_SOFT_ONE : TETRA_SOFT_ZERO);
}

void tetra_dmo_push_dibits(struct tetra_dmo_rx *rx, const uint8_t *dibits,
                           size_t n)
{
    for (size_t i = 0; i < n; i++) {
        push_one(rx, (dibits[i] & 2) ? TETRA_SOFT_ONE : TETRA_SOFT_ZERO);
        push_one(rx, (dibits[i] & 1) ? TETRA_SOFT_ONE : TETRA_SOFT_ZERO);
    }
}
