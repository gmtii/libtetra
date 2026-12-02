/* SPDX-License-Identifier: GPL-3.0-or-later */

/*
 * DMO upper MAC, receive side: EN 300 396-3 clauses 8.5 and 9.1 - 9.3.
 */

#include <string.h>
#include <tetra/tetra_coding.h>
#include "dmo_int.h"

/* Address type value meaning "no address". */
#define ADDR_NONE 2

static void emit_encrypted(struct tetra_dmo_rx *rx, uint8_t type)
{
    struct tetra_event ev;

    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_PDU;
    ev.u.pdu.proto = TETRA_PROTO_DMCC;
    ev.u.pdu.type = type;
    ev.u.pdu.encrypted = true;
    dmo_emit(rx, &ev);
}

/*
 * Common part of the DMAC-SYNC (SCH/H) and DMAC-DATA headers, from the
 * destination address type up to and including the message type.
 */
static bool parse_addr(struct bitrd *b, struct tetra_dmo_hdr *h,
                       uint32_t default_src)
{
    h->dst_type = (uint8_t)br_get(b, 2);
    h->dst = h->dst_type != ADDR_NONE ? br_get(b, 24) : 0;
    h->src_type = (uint8_t)br_get(b, 2);
    h->src = h->src_type != ADDR_NONE ? br_get(b, 24) : default_src;
    /*
     * MNI: always present for direct MS-MS and repeater operation; through
     * a gateway only with a true address (EN 300 396-5 clause 8.5.2.3).
     */
    if (h->comm_type <= TETRA_DMO_REP || h->dst_type == 0 || h->src_type == 0)
        h->mni = br_get(b, 24);
    h->msg_type = (uint8_t)br_get(b, 5);
    /*
     * Colour code: from the MNI, or through a repeater or gateway from its
     * address (EN 300 396-4 and EN 300 396-5, clause 8.2.4).
     */
    h->ckey = h->comm_type != TETRA_DMO_DIRECT ? h->relay : h->mni;
    return !b->err;
}

void dmo_frag_abort(struct tetra_dmo_rx *rx)
{
    struct tetra_dmo_frag *f = dmo_frag(rx);

    if (!f->active)
        return;
    f->active = false;
    /* EN 300 396-3 8.5.4.2 case 2: report incomplete short data */
    if (f->hdr.msg_type == DM_SDS_DATA || f->hdr.msg_type == DM_SDS_UDATA)
        dmo_l3(rx, &f->hdr, f->buf, 0, f->nbits, false);
}

/*
 * End of a frame: the fragments come one per frame (not in frame 18), so
 * one that did not decode, on either link, is lost and the message with it.
 */
void dmo_frag_frame_end(struct tetra_dmo_rx *rx)
{
    struct tetra_dmo_frag *f = dmo_frag(rx);
    bool miss = f->miss;

    f->miss = false;
    if (!f->active || rx->t.fn == 18 || !f->hdr.nfrag)
        return;
    if (f->started && f->done_fn == rx->t.fn)
        return;
    if (f->idle < 0xff)
        f->idle++;
    if (miss || f->started)
        dmo_frag_abort(rx);
}

static void frag_start(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                       const uint8_t *buf, unsigned s, unsigned e)
{
    struct tetra_dmo_frag *f = dmo_frag(rx);

    if (e - s > TETRA_DMO_MAX_SDU_BITS)
        return;
    f->active = true;
    f->started = false;
    f->miss = false;
    f->count = 0;
    f->idle = 0;
    f->hdr = *h;
    f->dcc = tetra_dmo_colour_code(h->ckey, h->src);
    bits_copy(f->buf, 0, buf, s, e - s);
    f->nbits = (uint16_t)(e - s);
}

static bool frag_append(struct tetra_dmo_rx *rx, const uint8_t *buf, unsigned s,
                        unsigned e)
{
    struct tetra_dmo_frag *f = dmo_frag(rx);

    if (f->nbits + (e - s) > TETRA_DMO_MAX_SDU_BITS) {
        dmo_frag_abort(rx);
        return false;
    }
    bits_copy(f->buf, f->nbits, buf, s, e - s);
    f->nbits = (uint16_t)(f->nbits + (e - s));
    f->started = true;
    f->miss = false;
    f->count++;
    f->done_fn = rx->t.fn;
    f->idle = 0;
    return true;
}

/*
 * True if the master/slave link flag of a SYNC PDU has a meaning: operation
 * through a repeater, or a gateway's presence signal while it repeats.
 */
static bool has_links(unsigned comm, bool rep_function)
{
    return comm == TETRA_DMO_REP || comm == TETRA_DMO_REP_GATE ||
           (comm == TETRA_DMO_GATE && rep_function);
}

/*
 * Adopt the slot and frame numbers of a SYNC PDU. The receiver counts in
 * the master link's numbering: through a type 1 repeater the slave link
 * lags three slots behind it (EN 300 396-4 clause 8.4).
 */
static void set_time(struct tetra_dmo_rx *rx, unsigned slot, unsigned frame,
                     bool slave)
{
    unsigned idx;

    if (frame < 1 || frame > 18)
        return;
    rx->link_fn = (uint8_t)frame;
    idx = (frame - 1) * 4 + slot;
    if (slave)
        idx = (idx + 3) % 72;
    rx->t.tn = (uint8_t)(idx % 4 + 1);
    rx->t.fn = (uint8_t)(idx / 4 + 1);
}

/* Repeater link heard: DNBs may come in both links' slot 1. */
static void repeater_heard(struct tetra_dmo_rx *rx, unsigned comm,
                           bool rep_function)
{
    if (has_links(comm, rep_function))
        rx->rep_frames = 0;
}

/*
 * DPRES-SYNC, EN 300 396-4 tables 2 and 3 (DM-REP) and EN 300 396-5 tables
 * 5 and 6 (gateway). Both put the elements used here at the same places.
 */
static void mac_presence(struct tetra_dmo_rx *rx, const uint8_t *pdu)
{
    static const enum tetra_dmo_chan_state states[4] = {
        TETRA_DMO_FREE,
        TETRA_DMO_OCCUPIED,
        TETRA_DMO_RESERVED,
        TETRA_DMO_FREE, /* gateway registration phase: no call */
    };
    struct tetra_event ev;
    struct tetra_presence *p = &ev.u.presence;
    unsigned comm = bit_at(pdu, 6) << 1 | bit_at(pdu, 7);
    bool gw = comm >= TETRA_DMO_GATE;
    bool rep_function = gw ? bit_at(pdu, 10) : true;
    struct bitrd b;

    if (comm == TETRA_DMO_DIRECT)
        return; /* managed direct mode (EN 300 396-10) */
    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_PRESENCE;
    p->comm = (enum tetra_dmo_comm)comm;
    p->swmi_available = gw && bit_at(pdu, 9);
    p->rep_function = gw && rep_function;
    p->two_frequency =
        (!gw || comm == TETRA_DMO_REP_GATE || rep_function) && bit_at(pdu, 11);
    br_init(&b, pdu, 14, 184);
    p->uplink_spacing = (uint8_t)br_get(&b, 6);
    if (!p->two_frequency)
        p->uplink_spacing = 0;
    p->master_link = br_get(&b, 1) || !has_links(comm, rep_function);
    br_skip(&b, 2); /* channel usage */
    p->state = states[br_get(&b, 2)];
    unsigned slot = br_get(&b, 2);
    unsigned frame = br_get(&b, 5);
    br_init(&b, pdu, 60, 184);
    p->relay_addr = (uint16_t)br_get(&b, 10);
    p->mni = br_get(&b, 24);

    set_time(rx, slot, frame, !p->master_link);
    repeater_heard(rx, comm, rep_function);
    dmo_emit(rx, &ev);
}

/* DMAC-SYNC, tables 21 and 22. pdu holds SCH/S + SCH/H (184 bits). */
void dmo_mac_sync(struct tetra_dmo_rx *rx, const uint8_t *pdu)
{
    struct bitrd b;
    struct tetra_dmo_hdr h;
    unsigned fill, slot, frame, end = 184, type, link_flag, gw_flag;

    memset(&h, 0, sizeof(h));
    br_init(&b, pdu, 0, 184);
    br_skip(&b, 4); /* system code */
    type = br_get(&b, 2);
    if (type == 1) {
        mac_presence(rx, pdu);
        return;
    }
    if (type != 0)
        return;
    h.comm_type = (uint8_t)br_get(&b, 2);
    link_flag = br_get(&b, 1);
    gw_flag = br_get(&b, 1);
    h.master_link = !has_links(h.comm_type, false) || link_flag;
    h.from_gateway = h.comm_type >= TETRA_DMO_GATE && gw_flag;
    br_skip(&b, 2); /* A/B channel usage */
    slot = br_get(&b, 2);
    frame = br_get(&b, 5);
    h.aie = (uint8_t)br_get(&b, 2);
    br_skip(&b, 39);

    set_time(rx, slot, frame, !h.master_link);
    repeater_heard(rx, h.comm_type, false);
    rx->link = !h.master_link;

    /* SCH/H part */
    h.relay = (uint16_t)br_get(&b, 10); /* repeater or gateway address */
    fill = br_get(&b, 1);
    h.frag = br_get(&b, 1);
    if (h.frag)
        h.nfrag = (uint8_t)br_get(&b, 4);
    h.frame_countdown = (uint8_t)br_get(&b, 2);

    /* DNBs of this transaction are relayed the same way */
    rx->comm = h.comm_type;
    rx->relay = h.comm_type != TETRA_DMO_DIRECT ? h.relay : 0;
    rx->from_gateway = h.from_gateway;

    if (h.aie == 1) {
        /* DM-2-C: addressing and message type are encrypted */
        emit_encrypted(rx, 0xff);
        return;
    }
    if (!parse_addr(&b, &h, 0))
        return;
    if (fill)
        end = bits_strip_fill(pdu, b.pos, end);
    if (end < b.pos)
        return;

    unsigned msg_start = b.pos - 5;

    if (h.frag) {
        struct tetra_dmo_frag *f = dmo_frag(rx);

        /* Repetitions of the heading DMAC-SYNC are ignored. */
        if (f->active && (!f->started || dmo_repeated(rx)) &&
            f->hdr.src == h.src && f->hdr.dst == h.dst &&
            f->hdr.msg_type == h.msg_type) {
            f->hdr.frame_countdown = h.frame_countdown;
            return;
        }
        dmo_frag_abort(rx);
        frag_start(rx, &h, pdu, msg_start, end);
        return;
    }
    dmo_l3(rx, &h, pdu, msg_start, end, true);
}

/* DMAC-DATA, table 23. */
static int mac_data(struct tetra_dmo_rx *rx, enum dmo_lchan ch,
                    const uint8_t *blk, unsigned nbits)
{
    struct bitrd b;
    struct tetra_dmo_hdr h;
    unsigned fill, half2, end = nbits;
    int flags = 0;

    memset(&h, 0, sizeof(h));
    br_init(&b, blk, 2, nbits);
    fill = br_get(&b, 1);
    half2 = br_get(&b, 1);
    h.frag = br_get(&b, 1);
    if (ch == DMO_STCH1 && half2)
        flags |= DMO_MAC_HALF2_STOLEN;

    /* Any DMAC-DATA on SCH/F aborts a fragmented message. */
    if (ch == DMO_SCH_F)
        dmo_frag_abort(rx);

    if (br_get(&b, 1))
        return flags; /* null PDU */
    h.frame_countdown = (uint8_t)br_get(&b, 2);
    h.aie = (uint8_t)br_get(&b, 2);
    /* DMAC-DATA does not say how it is relayed: as the transaction's SYNC */
    h.comm_type = rx->comm;
    h.relay = rx->relay;
    h.from_gateway = rx->from_gateway;
    h.master_link = true;
    if (h.aie == 1) {
        emit_encrypted(rx, 0xff);
        return flags;
    }
    if (!parse_addr(&b, &h, rx->master_ssi))
        return flags;
    if (fill)
        end = bits_strip_fill(blk, b.pos, end);
    if (end < b.pos)
        return flags;

    unsigned msg_start = b.pos - 5;

    if (h.frag && ch == DMO_STCH1 && half2) {
        /* DMAC-DATA + DMAC-END in one stolen slot */
        dmo_frag_abort(rx);
        frag_start(rx, &h, blk, msg_start, end);
        dmo_frag(rx)->dcc = rx->dcc;
        dmo_frag(rx)->started = true;
        dmo_frag(rx)->hdr.nfrag = 0;
        return flags;
    }
    dmo_l3(rx, &h, blk, msg_start, end, true);
    return flags;
}

/* DMAC-FRAG / DMAC-END, tables 24 and 25. */
static void mac_frag_end(struct tetra_dmo_rx *rx, const uint8_t *blk,
                         unsigned nbits)
{
    struct tetra_dmo_frag *f = dmo_frag(rx);
    unsigned end_pdu = bit_at(blk, 2);
    unsigned fill = bit_at(blk, 3);
    unsigned end = fill ? bits_strip_fill(blk, 4, nbits) : nbits;

    if (!f->active)
        return;
    if (!frag_append(rx, blk, 4, end))
        return;
    if (end_pdu) {
        if (f->hdr.nfrag && f->count != f->hdr.nfrag) {
            dmo_frag_abort(rx); /* some were not even noticed */
            return;
        }
        f->active = false;
        dmo_l3(rx, &f->hdr, f->buf, 0, f->nbits, true);
    }
}

int dmo_mac_dnb(struct tetra_dmo_rx *rx, enum dmo_lchan ch, const uint8_t *blk,
                unsigned nbits, bool crc_ok)
{
    unsigned type;

    if (!crc_ok) {
        /* EN 300 396-3 8.5.4.2 case 2 and 8.6.5.3 */
        if ((ch == DMO_SCH_F || ch == DMO_STCH2) && dmo_frag(rx)->active)
            dmo_frag_abort(rx);
        return 0;
    }

    type = (bit_at(blk, 0) << 1) | bit_at(blk, 1);
    switch (type) {
    case 0:
        return mac_data(rx, ch, blk, nbits);
    case 1:
        if (ch != DMO_STCH1)
            mac_frag_end(rx, blk, nbits);
        return 0;
    case 3:
        /* DMAC-U-SIGNAL: U-plane signalling for the application */
        if (ch == DMO_STCH1 && bit_at(blk, 2))
            return DMO_MAC_HALF2_STOLEN;
        return 0;
    default:
        return 0;
    }
}
