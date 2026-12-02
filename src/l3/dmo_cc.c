/* SPDX-License-Identifier: GPL-3.0-or-later */

/*
 * DMO layer 3 receive side: DMCC messages, short data and the channel /
 * call state seen by a listening DM-MS. EN 300 396-3 clauses 6, 8.4, 8.6,
 * 9.4 - 9.7.
 */

#include <string.h>
#include <tetra/tetra_coding.h>
#include "dmo_int.h"

/* DT207 / DT221 default: 90 frames. */
#define DT_INACTIVITY 90

/* Cause reported when a call ends without a release message. */
#define CAUSE_LOST 0xff
#define CAUSE_RESERVATION_END 0xfe

static void set_chan(struct tetra_dmo_rx *rx, enum tetra_dmo_chan_state st,
                     uint32_t master, uint32_t mni)
{
    struct tetra_event ev;

    if (rx->chan == st && rx->master_ssi == master &&
        rx->chan_comm == rx->comm && rx->chan_relay == rx->relay)
        return;
    rx->chan = st;
    rx->chan_comm = rx->comm;
    rx->chan_relay = rx->relay;
    rx->master_ssi = master;
    rx->master_mni = mni;
    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_CHANNEL;
    ev.u.channel.state = st;
    ev.u.channel.master_ssi = master;
    ev.u.channel.mni = mni;
    ev.u.channel.priority = rx->priority;
    ev.u.channel.comm = (enum tetra_dmo_comm)rx->comm;
    ev.u.channel.relay_addr = rx->relay;
    dmo_emit(rx, &ev);
}

static void emit_call(struct tetra_dmo_rx *rx, enum tetra_call_what what,
                      uint8_t cause)
{
    struct tetra_event ev;
    struct tetra_call *k = &ev.u.call;

    if (!rx->call_addressed && !rx->cfg.promiscuous)
        return;
    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_CALL;
    k->what = what;
    k->carrier = 0xffff;
    k->dst_ssi = rx->call_dst;
    k->src_ssi = rx->talker;
    k->mni = rx->master_mni;
    k->group = rx->call_group;
    k->encrypted = rx->call_encrypted;
    k->addressed = rx->call_addressed;
    k->priority = rx->priority;
    k->circuit_type = rx->circuit_type;
    k->cause = cause;
    k->status = TETRA_CALL_ST_NONE;
    k->comm = (enum tetra_dmo_comm)rx->comm;
    k->relay_addr = rx->relay;
    k->from_gateway = rx->from_gateway;
    dmo_emit(rx, &ev);
}

static void end_call(struct tetra_dmo_rx *rx, uint8_t cause)
{
    if (rx->in_call)
        emit_call(rx, TETRA_CALL_RELEASE, cause);
    rx->in_call = false;
    rx->traffic = false;
    rx->talker = 0;
}

void dmo_lost(struct tetra_dmo_rx *rx)
{
    dmo_frag_abort(rx);
    rx->pend.valid = false;
    end_call(rx, CAUSE_LOST);
    rx->have_dcc = false;
    rx->comm = TETRA_DMO_DIRECT;
    rx->relay = 0;
    rx->from_gateway = false;
    set_chan(rx, TETRA_DMO_FREE, 0, 0);
}

static void emit_pdu(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                     const uint8_t *buf, unsigned s, unsigned e)
{
    struct tetra_event ev;
    uint8_t tmp[64];
    unsigned n = e - s;

    if (n > sizeof(tmp) * 8)
        n = sizeof(tmp) * 8;
    memset(tmp, 0, sizeof(tmp));
    bits_copy(tmp, 0, buf, s, n);
    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_PDU;
    ev.u.pdu.proto = TETRA_PROTO_DMCC;
    ev.u.pdu.type = h->msg_type;
    ev.u.pdu.addr = h->dst;
    ev.u.pdu.encrypted = h->aie != 0;
    ev.u.pdu.data = tmp;
    ev.u.pdu.nbits = (uint16_t)n;
    dmo_emit(rx, &ev);
}

/*
 * Duplicate suppression with the frame countdown, 8.5.6.2 a). Through a
 * repeater, the copy of a slot 3 message comes in the next frame, so the
 * window is one frame longer.
 */
static bool is_duplicate(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                         uint8_t key)
{
    uint8_t frames = (uint8_t)(h->frame_countdown + 1 + dmo_repeated(rx));

    if (rx->last.valid && rx->last.msg_type == key && rx->last.src == h->src &&
        rx->last.dst == h->dst) {
        /* a repeater's copies may extend the repetitions */
        if (rx->last.frames_left < frames)
            rx->last.frames_left = frames;
        return true;
    }
    rx->last.valid = true;
    rx->last.msg_type = key;
    rx->last.src = h->src;
    rx->last.dst = h->dst;
    rx->last.frames_left = frames;
    return false;
}

/*
 * Through a repeater, a message of the slave link repeats what the master
 * link carried three slots before. If that was received, the copy brings
 * nothing, and a late one (a slot 3 message comes in the next frame) would
 * undo what the master said since.
 */
static bool is_copy(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                    uint8_t key)
{
    uint8_t slot = (uint8_t)((rx->t.fn - 1) * 4 + (rx->t.tn - 1));

    if (!dmo_repeated(rx))
        return false;
    if (rx->link == 0) {
        rx->orig[slot % 4].valid = true;
        rx->orig[slot % 4].slot = slot;
        rx->orig[slot % 4].msg_type = key;
        rx->orig[slot % 4].src = h->src;
        rx->orig[slot % 4].dst = h->dst;
        return false;
    }

    uint8_t s0 = (uint8_t)((slot + 72 - 3) % 72);

    return rx->orig[s0 % 4].valid && rx->orig[s0 % 4].slot == s0 &&
           rx->orig[s0 % 4].msg_type == key && rx->orig[s0 % 4].src == h->src &&
           rx->orig[s0 % 4].dst == h->dst;
}

/* Elements of DM-SETUP, DM-CONNECT ACK and DM-OCCUPIED (tables 31-36). */
static void circuit_msg(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                        struct bitrd *b)
{
    bool addressed = dmo_addressed(rx, h->dst);
    bool new_call = !rx->in_call || rx->call_dst != h->dst;
    unsigned circuit, prio, e2e = 0, group = 0;

    br_skip(b, 11);
    circuit = br_get(b, 4);
    br_skip(b, 4);
    prio = br_get(b, 2);
    if (h->aie == 0) {
        e2e = br_get(b, 1);
        group = br_get(b, 1);
    }
    if (b->err)
        return;

    /* A new transaction starts with DM-SETUP from another master or
     * after a pause; DM-OCCUPIED only refreshes the ongoing one. */
    bool new_tx = (h->msg_type == DM_SETUP &&
                   (h->src != rx->master_ssi || !rx->traffic)) ||
                  (h->msg_type == DM_CONNECT_ACK && !rx->traffic);

    rx->priority = (uint8_t)prio;
    rx->frames_no_occupied = 0;
    rx->dcc = tetra_dmo_colour_code(h->ckey, h->src);
    rx->have_dcc = true;
    set_chan(rx, TETRA_DMO_OCCUPIED, h->src, h->mni);

    if (new_call) {
        rx->in_call = true;
        rx->call_dst = h->dst;
        rx->call_addressed = addressed;
        rx->call_group = group;
        rx->circuit_type = (uint8_t)circuit;
        rx->call_encrypted = e2e || h->aie != 0;
        rx->talker = h->src;
        emit_call(rx,
                  h->msg_type == DM_OCCUPIED ? TETRA_CALL_LATE_ENTRY
                                             : TETRA_CALL_SETUP,
                  0);
    } else if (new_tx) {
        /* call continuation after changeover */
        rx->talker = h->src;
        rx->call_encrypted = e2e || h->aie != 0;
        emit_call(rx,
                  h->msg_type == DM_CONNECT_ACK ? TETRA_CALL_CONNECT
                                                : TETRA_CALL_TX_GRANTED,
                  0);
    }
    if (addressed || rx->cfg.promiscuous)
        rx->traffic = true;
}

static void tx_ceased(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                      struct bitrd *b)
{
    unsigned cause = 0;

    br_skip(b, 6 + 1);
    if (br_get(b, 1))
        br_skip(b, 1 + 8);
    else
        br_skip(b, 1);
    br_skip(b, 1);
    if (br_get(b, 1))
        br_skip(b, 12);
    rx->priority = (uint8_t)br_get(b, 2);
    if (h->aie == 0)
        cause = br_get(b, 4);
    set_chan(rx, TETRA_DMO_RESERVED, h->src, h->mni);
    if (rx->in_call && rx->traffic) {
        emit_call(rx, TETRA_CALL_TX_CEASED, (uint8_t)cause);
        rx->talker = 0;
    }
    rx->traffic = false;
}

static void reserved(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                     struct bitrd *b)
{
    unsigned remaining;

    br_skip(b, 1);
    remaining = br_get(b, 6);
    if (b->err)
        return;
    rx->traffic = false;
    rx->frames_no_occupied = 0;
    /* frame numbering of the link the message came on */
    if (remaining == 0 &&
        (rx->link_fn == 6 || rx->link_fn == 12 || rx->link_fn == 18)) {
        /* also a repeater's copy of the last one: no new reservation */
        end_call(rx, CAUSE_RESERVATION_END);
        set_chan(rx, TETRA_DMO_FREE, 0, 0);
        return;
    }
    if (!rx->in_call) {
        /* late entry into a call in reservation */
        rx->in_call = true;
        rx->call_dst = h->dst;
        rx->call_addressed = dmo_addressed(rx, h->dst);
        rx->talker = 0;
    }
    set_chan(rx, TETRA_DMO_RESERVED, h->src, h->mni);
}

static void dm_info(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                    struct bitrd *b)
{
    if (h->aie != 0 || br_get(b, 3) != 0)
        return;
    br_skip(b, 24); /* MNI part of the TSI */
    uint32_t ssi = br_get(b, 24);

    if (b->err || !rx->in_call || ssi == rx->talker)
        return;
    rx->talker = ssi;
    emit_call(rx, TETRA_CALL_INFO, 0);
}

/*
 * Gateway-specific messages (EN 300 396-5 clause 14.5) that tell about a
 * call. Calls are then set up with DM-SETUP, as without a gateway.
 * Returns false for the others.
 */
static bool gateway(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                    struct bitrd *b)
{
    struct tetra_event ev;
    struct tetra_call *k = &ev.u.call;
    unsigned subtype = br_get(b, 5);

    if (h->aie != 0 || b->err)
        return false;
    if (subtype == DM_GRELEASE) {
        unsigned cause = br_get(b, 4);

        end_call(rx, (uint8_t)cause);
        set_chan(rx, TETRA_DMO_FREE, 0, 0);
        return true;
    }
    if (subtype != DM_GSETUP && subtype != DM_GTX_REQUEST)
        return false;

    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_CALL;
    k->carrier = 0xffff;
    k->status = TETRA_CALL_ST_NONE;
    k->src_ssi = h->src;
    k->mni = h->mni;
    k->comm = (enum tetra_dmo_comm)rx->comm;
    k->relay_addr = rx->relay;
    if (subtype == DM_GTX_REQUEST)
        br_skip(b, 1 + 3);
    k->circuit_type = (uint8_t)br_get(b, 4);
    br_skip(b, 4);
    k->priority = (uint8_t)br_get(b, 2);
    k->encrypted = br_get(b, 1);
    k->group = br_get(b, 1);
    if (subtype == DM_GSETUP) {
        k->what = TETRA_CALL_PROCEEDING;
        br_skip(b, 2 + 4 + 1); /* request label, address type flag */
        k->dst_ssi = br_get(b, 24);
    } else {
        k->what = TETRA_CALL_TX_DEMAND;
        k->dst_ssi = rx->call_dst;
    }
    if (b->err)
        return false;
    k->addressed = dmo_addressed(rx, k->dst_ssi);
    if (k->addressed || rx->cfg.promiscuous)
        dmo_emit(rx, &ev);
    return true;
}

static void sds(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
                struct bitrd *b, bool complete)
{
    static const uint8_t udd_len[5] = { 16, 32, 64, 0, 16 };
    struct tetra_event ev;
    struct tetra_sds *s = &ev.u.sds;
    uint8_t data[(2047 + 7) / 8];
    unsigned fcs_flag, sdu_start, sdti, n;

    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_SDS;
    s->src_ssi = h->src;
    s->dst_ssi = h->dst;
    s->addressed = dmo_addressed(rx, h->dst);
    s->complete = complete;

    br_skip(b, 4); /* SDS time remaining */
    if (br_get(b, 1) == 0 && rx->chan != TETRA_DMO_OCCUPIED)
        set_chan(rx, TETRA_DMO_SDS_OCCUPIED, h->src, h->mni);
    br_skip(b, 2);
    fcs_flag = br_get(b, 1);
    s->has_fcs = fcs_flag;

    if (!s->addressed && !rx->cfg.promiscuous)
        return;
    if (h->aie != 0) {
        emit_pdu(rx, h, b->buf, b->pos, b->end);
        return;
    }
    if (!complete) {
        dmo_emit(rx, &ev);
        return;
    }

    sdu_start = b->pos;
    if (br_get(b, 1)) {
        if (br_get(b, 4) == 1) {
            s->src_ext = br_get(b, 24);
            s->src_ssi = br_get(b, 24);
        }
    }
    sdti = br_get(b, 4);
    if (sdti > 4 || b->err)
        return;
    s->type = (enum tetra_sds_type)sdti;
    n = sdti == 3 ? br_get(b, 11) : udd_len[sdti];
    if (b->err || n > br_left(b))
        return;
    memset(data, 0, sizeof(data));
    bits_copy(data, 0, b->buf, b->pos, n);
    br_skip(b, n);
    if (sdti == 4) {
        s->status = (uint16_t)(data[0] << 8 | data[1]);
    } else {
        s->data = data;
        s->nbits = (uint16_t)n;
    }
    if (fcs_flag) {
        uint32_t fcs;
        unsigned fcs_pos = b->pos;

        fcs = br_get(b, 32);
        s->fcs_ok = !b->err && tetra_fcs32_packed(b->buf, sdu_start,
                                                  fcs_pos - sdu_start) == fcs;
    }
    dmo_emit(rx, &ev);
}

void dmo_l3(struct tetra_dmo_rx *rx, const struct tetra_dmo_hdr *h,
            const uint8_t *buf, unsigned start, unsigned end, bool complete)
{
    struct bitrd b;

    br_init(&b, buf, start + 5, end);

    /* Message as compared with others: gateway messages share a type */
    uint8_t key = h->msg_type;

    if (key == DM_GATEWAY) {
        struct bitrd g = b;

        key = (uint8_t)(32 + br_get(&g, 5));
    }
    rx->frames_idle = 0;

    if (is_copy(rx, h, key))
        return;

    /* the rest of a message the other link already delivered whole */
    if (!complete && rx->last.valid && rx->last.msg_type == key &&
        rx->last.src == h->src && rx->last.dst == h->dst)
        return;

    switch (h->msg_type) {
    case DM_OCCUPIED:
    case DM_RESERVED:
    case DM_SDS_OCCUPIED:
        break; /* periodic, handled idempotently */
    default:
        if (complete && is_duplicate(rx, h, key))
            return;
        break;
    }

    switch (h->msg_type) {
    case DM_SETUP:
    case DM_CONNECT_ACK:
    case DM_OCCUPIED:
        circuit_msg(rx, h, &b);
        break;
    case DM_SETUP_PRES:
        rx->in_call = true;
        rx->call_dst = h->dst;
        rx->call_addressed = dmo_addressed(rx, h->dst);
        rx->call_group = false;
        rx->talker = h->src;
        rx->dcc = tetra_dmo_colour_code(h->ckey, h->src);
        rx->have_dcc = true;
        set_chan(rx, TETRA_DMO_OCCUPIED, h->src, h->mni);
        emit_call(rx, TETRA_CALL_SETUP, 0);
        break;
    case DM_RELEASE: {
        unsigned cause = h->aie == 0 ? br_get(&b, 4) : 0;

        end_call(rx, (uint8_t)cause);
        set_chan(rx, TETRA_DMO_FREE, 0, 0);
        break;
    }
    case DM_TX_CEASED:
        tx_ceased(rx, h, &b);
        break;
    case DM_RESERVED:
        reserved(rx, h, &b);
        break;
    case DM_SDS_OCCUPIED:
        if (rx->chan != TETRA_DMO_OCCUPIED)
            set_chan(rx, TETRA_DMO_SDS_OCCUPIED, h->src, h->mni);
        break;
    case DM_GATEWAY:
        if (complete && !gateway(rx, h, &b))
            emit_pdu(rx, h, buf, start, end);
        break;
    case DM_INFO:
        dm_info(rx, h, &b);
        break;
    case DM_SDS_UDATA:
    case DM_SDS_DATA:
        sds(rx, h, &b, complete);
        break;
    default:
        emit_pdu(rx, h, buf, start, end);
        break;
    }
}

static void emit_traffic(struct tetra_dmo_rx *rx, const int8_t *bits,
                         enum tetra_half h1, enum tetra_half h2, uint8_t fn,
                         uint8_t tn)
{
    struct tetra_event ev;
    struct tetra_traffic *t = &ev.u.traffic;

    memset(&ev, 0, sizeof(ev));
    ev.type = TETRA_EV_TRAFFIC;
    t->time.tn = tn;
    t->time.fn = fn;
    t->talker_ssi = rx->talker;
    t->circuit_type = rx->circuit_type;
    t->encrypted = rx->call_encrypted;
    t->half[0] = h1;
    t->half[1] = h2;
    t->bits = bits;
    dmo_emit(rx, &ev);
    /* dmo_emit() reports the current slot; the traffic keeps its own */
}

/* True while a repeater link is heard: traffic comes in two copies. */
bool dmo_repeated(const struct tetra_dmo_rx *rx)
{
    return rx->rep_frames < DMO_REP_HOLD_FRAMES &&
           (rx->comm == TETRA_DMO_REP || rx->comm == TETRA_DMO_REP_GATE);
}

/*
 * How good a copy of a traffic slot is: speech frames passing their CRC
 * first, then the training sequence correlation of the burst.
 */
static int traffic_score(struct tetra_dmo_rx *rx, const int8_t *bits,
                         enum tetra_half h1, enum tetra_half h2)
{
    int score = rx->burst_corr;

    if (rx->circuit_type == 0 && !rx->call_encrypted) {
        struct tetra_traffic t;
        struct tetra_speech sp;

        memset(&t, 0, sizeof(t));
        t.half[0] = h1;
        t.half[1] = h2;
        t.bits = bits;
        score += 2000 * tetra_speech_decode(&rx->sws, &t, &sp);
    }
    return score;
}

void dmo_traffic(struct tetra_dmo_rx *rx, enum tetra_half h1,
                 enum tetra_half h2)
{
    rx->frames_no_occupied = 0;
    if (!rx->call_addressed && !rx->cfg.promiscuous)
        return;
    if (!dmo_repeated(rx)) {
        emit_traffic(rx, rx->tch, h1, h2, rx->t.fn, rx->t.tn);
        return;
    }

    int score = traffic_score(rx, rx->tch, h1, h2);

    if (rx->t.tn == 1) {
        /* master link: wait for the repeater's copy */
        dmo_traffic_flush(rx);
        memcpy(rx->pend_tch, rx->tch, sizeof(rx->pend_tch));
        rx->pend.valid = true;
        rx->pend.fn = rx->t.fn;
        rx->pend.half[0] = h1;
        rx->pend.half[1] = h2;
        rx->pend.score = score;
        return;
    }
    /* slave link: the copy of the master's slot 1 of this frame, if any */
    if (rx->pend.valid && rx->pend.fn == rx->t.fn && rx->pend.score > score) {
        dmo_traffic_flush(rx);
        return;
    }
    rx->pend.valid = false;
    emit_traffic(rx, rx->tch, h1, h2, rx->t.fn, 1);
}

void dmo_traffic_flush(struct tetra_dmo_rx *rx)
{
    if (!rx->pend.valid)
        return;
    rx->pend.valid = false;
    emit_traffic(rx, rx->pend_tch, rx->pend.half[0], rx->pend.half[1],
                 rx->pend.fn, 1);
}

void dmo_frame_tick(struct tetra_dmo_rx *rx)
{
    if (rx->last.valid && --rx->last.frames_left == 0)
        rx->last.valid = false;

    if (rx->frames_idle < 0xffff)
        rx->frames_idle++;
    if (rx->rep_frames < 0xffff)
        rx->rep_frames++;
    if (rx->frames_no_occupied < 0xffff)
        rx->frames_no_occupied++;

    /* DT221: no occupation message during traffic */
    if (rx->traffic && rx->frames_no_occupied > DT_INACTIVITY) {
        end_call(rx, CAUSE_LOST);
        set_chan(rx, TETRA_DMO_FREE, 0, 0);
    }
    /* DT207: no activity at all */
    if (rx->chan != TETRA_DMO_FREE && rx->frames_idle > DT_INACTIVITY) {
        end_call(rx, CAUSE_LOST);
        set_chan(rx, TETRA_DMO_FREE, 0, 0);
    }
}
