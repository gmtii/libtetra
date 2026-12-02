/* SPDX-License-Identifier: GPL-3.0-or-later */

/*
 * Synthetic DMO channel with speech calls, for receiver tests: a group call
 * from one DM-MS, a changeover to a second DM-MS, the reservation running
 * out, a fragmented text message, and the channel free again. Direct MS-MS, or
 * relayed:
 *
 *   direct   the two DM-MSs only
 *   rep1a    type 1A DM-REP: the master link, and the repeater's slave link
 *            three slots behind it on the same carrier (EN 300 396-4 clause
 *            9.5.1.1: set-ups and text messages are sent again in all slots
 *            of 2 frames after the master's, anything else once); the
 *            repeater's presence signal on the free channel
 *   rep1b    type 1B DM-REP, downlink carrier: the slave link only
 *   gate     DM-GATE: the first talker is the gateway (a TMO caller), with
 *            pseudo SSIs, so there is no MNI; its presence signal
 *   repgate  DM-REP/GATE, single carrier: as rep1a, gateway addressing
 *
 * Every transmitter has its own carrier offset, timing offset and level,
 * as real ones do, and bursts ramp up and down with silence in between.
 * The speech frames come from a file in ETSI serial format (tetra_rx -s),
 * looped, or are pseudo-random without one.
 *
 * The output is a whole number of multiframes that starts and ends with a
 * free channel, so it can be replayed in a loop.
 *
 *   tetra_dmo_gen [-m mode] [-n multiframes] [-r rate] [-s speech.ser]
 *                 [-a address] [-t tx=hz,symbols,level] [-b bits.out]
 *                 out.cs16
 *
 * Output: interleaved int16 I/Q (UHD sc16), peak at half of full scale.
 */

#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <tetra/tetra.h>
#include <tetra/tetra_tx.h>
#include "dmo_scenario.h"

#define SYMRATE 18000L
#define SLOT_SYMBOLS 255
#define SPAN 8        /* RRC taps on each side, in symbols */
#define BURST_SYM 17  /* first burst symbol in the slot */
#define BURST_LEN 235 /* 470 bits */
#define RAMP 4.0      /* power ramp, symbols */
#define DN_REP 2      /* DN232, DN233, DN253, DN263: frames */

/* Transmitters */
enum tx { TX_NONE = 0, TX_A, TX_B, TX_REP, TX_GATE, TX_COUNT };
static const char *const tx_name[TX_COUNT] = { "", "a", "b", "rep", "gate" };

struct txp {
    double hz;  /* carrier offset */
    double tau; /* timing offset, symbols */
    double amp; /* level */
};

static struct txp txp[TX_COUNT] = {
    [TX_A] = { 0, 0, 1.0 },
    [TX_B] = { 240, 0.31, 0.7 },
    [TX_REP] = { -170, 0.17, 0.85 },
    [TX_GATE] = { 90, -0.22, 0.9 },
};

enum mode { M_DIRECT, M_REP1A, M_REP1B, M_GATE, M_REPGATE };

/* One slot as sent by one transmitter */
struct slot {
    uint8_t bits[510];
    uint8_t tx; /* enum tx, TX_NONE when idle */
};

struct rec {
    struct slot *v;
    size_t n, cap;
    uint8_t tx; /* transmitter of the slots emitted now */
};

static void on_slot(void *user, const uint8_t bits[510], bool active)
{
    struct rec *r = user;

    if (r->n == r->cap) {
        r->cap = r->cap ? 2 * r->cap : 4096;
        r->v = realloc(r->v, r->cap * sizeof(*r->v));
        if (!r->v)
            exit(1);
    }
    memcpy(r->v[r->n].bits, bits, 510);
    r->v[r->n].tx = active ? r->tx : TX_NONE;
    r->n++;
}

/* Speech frames, 137 bits each, one per byte */
static uint8_t (*frames)[TETRA_SPEECH_BITS];
static size_t n_frames;
static uint32_t rng = 0x2545f491;

static uint32_t xorshift(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

static void speech_frame(size_t k, uint8_t out[TETRA_SPEECH_BITS])
{
    if (n_frames == 0) {
        uint32_t r = 0x9e3779b9u ^ (uint32_t)(k * 2654435761u);

        for (unsigned i = 0; i < TETRA_SPEECH_BITS; i++) {
            r ^= r << 13;
            r ^= r >> 17;
            r ^= r << 5;
            out[i] = r & 1;
        }
        return;
    }
    memcpy(out, frames[k % n_frames], TETRA_SPEECH_BITS);
}

static void load_speech(const char *path)
{
    FILE *f = fopen(path, "rb");
    int16_t w[1 + TETRA_SPEECH_BITS];
    size_t cap = 0, skipped = 0;

    if (!f) {
        perror(path);
        exit(1);
    }
    while (fread(w, sizeof(w[0]), 1 + TETRA_SPEECH_BITS, f) ==
           1 + TETRA_SPEECH_BITS) {
        if (w[0] != 0) {
            skipped++;
            continue;
        }
        if (n_frames == cap) {
            cap = cap ? 2 * cap : 256;
            frames = realloc(frames, cap * sizeof(*frames));
            if (!frames)
                exit(1);
        }
        for (unsigned i = 0; i < TETRA_SPEECH_BITS; i++)
            frames[n_frames][i] = w[1 + i] != 0;
        n_frames++;
    }
    fclose(f);
    if (n_frames == 0) {
        fprintf(stderr, "%s: no good speech frames\n", path);
        exit(1);
    }
    fprintf(stderr, "%zu speech frames (%zu bad ones skipped)\n", n_frames,
            skipped);
}

/* Call flow, frame numbers counted from the start of the file */
struct flow {
    unsigned frames;  /* total */
    unsigned start1;  /* first talker's set-up */
    unsigned talk1;   /* traffic frames */
    unsigned talk2;   /* second talker's traffic frames */
    size_t speech;    /* next speech frame */
    unsigned traffic; /* traffic slots sent */
    uint8_t tx1, tx2; /* transmitters of the two talkers */
    uint32_t src1, src2;
    bool from_gw1; /* first talker is the gateway */
};

/* Advance with idle slots to slot tn of the next frame where it comes. */
static void to_slot(struct dmo_scn *s, uint8_t tn)
{
    while (s->tn != tn)
        scn_idle(s);
}

static unsigned frames_sent(const struct rec *r)
{
    return (unsigned)(r->n / 4);
}

/* One DSB of a set-up; nfrag > 0: heading a fragmented message. */
static unsigned setup_dsb(struct dmo_scn *s, struct scn_msg *m, unsigned nfrag)
{
    if (nfrag)
        return scn_dsb_frag(s, m, (uint8_t)nfrag);
    scn_dsb(s, m);
    return 0;
}

/*
 * Set-up of a call or text message through a repeater, as sent on this link.
 * Master: all slots of the frames, not slot 4 of the last; then it waits for
 * the repeater (EN 300 396-4 clauses 8.4.5.1 and 8.6.3.1.1). Slave: all slots
 * of DN_REP frames, the first with the number of the master's last.
 */
static unsigned setup_repeated(struct dmo_scn *s, struct scn_msg *m,
                               unsigned nfrag, unsigned frames)
{
    unsigned used = 0;

    to_slot(s, 1);
    /* the master's last frame is not frame 2 or 3 */
    while ((s->fn + frames - 2) % 18 + 1 == 2 ||
           (s->fn + frames - 2) % 18 + 1 == 3)
        for (unsigned i = 0; i < 4; i++)
            scn_idle(s);
    for (unsigned f = 0; f < frames + DN_REP; f++) {
        bool master = !s->slave_link && f < frames;
        bool slave =
            s->slave_link && f + 1 >= frames && f + 1 < frames + DN_REP;

        m->frame_countdown =
            (uint8_t)(master ? frames - 1 - f : frames + DN_REP - 2 - f);
        for (unsigned tn = 1; tn <= 4; tn++) {
            if (slave || (master && (tn < 4 || f + 1 < frames)))
                used = setup_dsb(s, m, nfrag);
            else
                scn_idle(s);
        }
    }
    return used;
}

/* Set-up message in DSBs: direct, slots 1 and 3 of a number of frames. */
static unsigned set_up(struct dmo_scn *s, struct scn_msg *m, unsigned nfrag,
                       unsigned frames)
{
    unsigned used = 0;

    if (s->comm & 1)
        return setup_repeated(s, m, nfrag, frames);
    for (unsigned f = 0; f < frames; f++) {
        m->frame_countdown = (uint8_t)(frames - 1 - f);
        to_slot(s, 1);
        used = setup_dsb(s, m, nfrag);
        scn_idle(s);
        setup_dsb(s, m, nfrag);
        scn_idle(s);
    }
    return used;
}

/* Text message, fragmented: DSBs, then SCH/F slots. */
static void text(struct dmo_scn *s)
{
    static uint8_t l3[256];
    struct scn_msg m = { 22, 0, false, l3, 0 }; /* DM-SDS UDATA */
    unsigned nfrag, off;

    memset(l3, 0, sizeof(l3));
    m.l3_bits = scn_l3_sds_text(l3,
                                "DMO text through tetra_dmo_gen, long enough "
                                "to need more than one fragment.",
                                true);
    /* what fits in the DMAC-SYNC */
    off = 184 - (60 + 10 + 1 + 1 + 4 + 2 + 2 + 24 + 2 + 24 +
                 (s->comm < 2 || !s->pseudo ? 24 : 0) + 5);
    nfrag = (m.l3_bits - off + 263) / 264;
    off = set_up(s, &m, nfrag, 2);
    for (unsigned f = 0; f < nfrag; f++) {
        to_slot(s, 1);
        while (s->fn == 18)
            scn_idle(s);
        off += scn_schf_frag(s, &m, off, f == nfrag - 1);
    }
}

/* Traffic with DM-OCCUPIED (EN 300 396-3 clause 8.4.5.1.7). */
static void talk(struct dmo_scn *s, struct flow *fl, unsigned frames)
{
    uint8_t l3[64], t4[432], a[TETRA_SPEECH_BITS], b[TETRA_SPEECH_BITS];
    struct scn_msg occ = { 13, 0, false, l3, 0 };

    occ.l3_bits = scn_l3_setup(l3, true, 1);
    for (unsigned k = 0; k < frames; k++) {
        to_slot(s, 1);
        if (s->fn == 18) {
            scn_dsb(s, &occ);
            scn_idle(s);
            scn_dsb(s, &occ);
            scn_idle(s);
            continue;
        }
        speech_frame(fl->speech++, a);
        speech_frame(fl->speech++, b);
        tetra_speech_encode_slot(a, b, t4);
        scn_tch(s, t4);
        fl->traffic++;
        scn_idle(s);
        if (s->fn == 6 || s->fn == 12)
            scn_dsb(s, &occ);
        else
            scn_idle(s);
        scn_idle(s);
    }
}

/* DM-TX CEASED in STCH, two frames. */
static void ceased(struct dmo_scn *s)
{
    uint8_t l3[64];

    for (unsigned f = 0; f < 2; f++) {
        struct scn_msg c = { 15, (uint8_t)(1 - f), false, l3, 0 };

        c.l3_bits = scn_l3_tx_ceased(l3, 1);
        to_slot(s, 1);
        scn_stch(s, &c, &c, NULL);
        scn_idle(s);
    }
}

/* DM-RESERVED in slot 1 of frames 6, 12 and 18, counting down. */
static void reserve(struct dmo_scn *s, uint8_t from, uint8_t to)
{
    uint8_t l3[64];
    struct scn_msg m = { 0, 0, false, l3, 0 };

    for (int rem = from; rem >= to; rem--) {
        uint8_t target = s->fn < 6 ? 6 : (s->fn < 12 ? 12 : 18);

        if (s->fn == target && s->tn != 1)
            target = target == 18 ? 6 : (uint8_t)(target + 6);
        scn_goto(s, target, 1);
        m.l3_bits = scn_l3_reserved(l3, (uint8_t)rem);
        scn_dsb(s, &m);
        scn_idle(s);
    }
}

/* The whole call, as sent on one link by the masters. */
static void run_flow(struct dmo_scn *s, struct rec *r, struct flow *fl)
{
    uint8_t l3[64];
    struct scn_msg setup = { 8, 0, false, l3, 0 };

    setup.l3_bits = scn_l3_setup(l3, true, 1);
    fl->speech = 0;
    fl->traffic = 0;
    while (frames_sent(r) < fl->start1)
        scn_idle(s);

    /* first talker */
    r->tx = fl->tx1;
    s->src = fl->src1;
    s->from_gateway = fl->from_gw1;
    set_up(s, &setup, 0, 2);
    talk(s, fl, fl->talk1);
    ceased(s);
    reserve(s, 9, 8); /* the reservation goes on: changeover */

    /* changeover: the second talker sets up in the reservation */
    r->tx = fl->tx2;
    s->src = fl->src2;
    s->from_gateway = false;
    set_up(s, &setup, 0, 2);
    talk(s, fl, fl->talk2);
    ceased(s);
    reserve(s, 2, 0);

    /* on the free channel: the second DM-MS writes to the first */
    for (unsigned i = 0; i < 16; i++)
        scn_idle(s);
    s->dst = 2002;
    text(s);

    r->tx = TX_NONE;
    while (frames_sent(r) < fl->frames)
        scn_idle(s);
    if (frames_sent(r) > fl->frames) {
        fprintf(stderr, "too few multiframes for the call\n");
        exit(1);
    }
}

/* A presence signal in slot index k, with slave link numbering if asked. */
static void presence(struct slot *out, size_t k, const struct dmo_scn *proto,
                     uint8_t tx, bool slave, uint8_t countdown)
{
    struct rec r = { 0 };
    struct dmo_scn s = *proto;
    size_t idx = slave ? (k + 72 - 3) % 72 : k % 72;

    s.cb = on_slot;
    s.user = &r;
    s.tn = (uint8_t)(idx % 4 + 1);
    s.fn = (uint8_t)(idx / 4 + 1);
    s.slave_link = slave;
    r.tx = tx;
    scn_dpres(&s, 0, false, countdown);
    out[k] = r.v[0];
    free(r.v);
}

static double rrc(double t)
{
    const double a = 0.35;
    double x;

    if (fabs(t) < 1e-9)
        return 1.0 - a + 4.0 * a / M_PI;
    if (fabs(fabs(t) - 1.0 / (4.0 * a)) < 1e-9) {
        x = (1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * a)) +
            (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * a));
        return a / sqrt(2.0) * x;
    }
    x = sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * cos(M_PI * t * (1.0 + a));
    return x / (M_PI * t * (1.0 - 16.0 * a * a * t * t));
}

/* Raised cosine power ramp: 0 before t0, 1 after t0 + RAMP */
static double ramp(double t, double t0)
{
    if (t <= t0)
        return 0;
    if (t >= t0 + RAMP)
        return 1;
    return 0.5 - 0.5 * cos(M_PI * (t - t0) / RAMP);
}

/* Add one burst to the circular output. */
static void modulate(float complex *out, long n_out, double rate, size_t k,
                     const uint8_t bits[510], const struct txp *p)
{
    static const int dphi[4] = { 1, 3, -1, -3 }; /* units of pi/4 */
    double complex sym[BURST_LEN];
    double phase = 2 * M_PI * (xorshift() / 4294967296.0);
    double t_first = (double)k * SLOT_SYMBOLS + BURST_SYM + p->tau;
    double t_last = t_first + BURST_LEN - 1;
    double sps = rate / SYMRATE;

    for (unsigned j = 0; j < BURST_LEN; j++) {
        const uint8_t *b = bits + 34 + 2 * j;

        phase += M_PI / 4 * dphi[b[0] << 1 | b[1]];
        sym[j] = cexp(I * phase);
    }
    long n0 = (long)floor((t_first - SPAN - 1) * sps);
    long n1 = (long)ceil((t_last + SPAN + 1) * sps);

    for (long n = n0; n <= n1; n++) {
        double t = n / sps; /* symbols */
        double env =
            ramp(t, t_first - RAMP - 1) * ramp(-t, -(t_last + RAMP + 1));
        long j0 = (long)floor(t - t_first) - SPAN;
        double complex acc = 0;

        if (env <= 0)
            continue;
        for (long j = j0; j <= j0 + 2 * SPAN + 1; j++) {
            if (j < 0 || j >= BURST_LEN)
                continue;
            acc += sym[j] * rrc(t - (t_first + (double)j));
        }
        acc *= env * p->amp * cexp(I * 2 * M_PI * p->hz * (n / rate));
        out[((n % n_out) + n_out) % n_out] += (float complex)acc;
    }
}

static void usage(const char *name)
{
    fprintf(stderr,
            "usage: %s [-m mode] [-n multiframes] [-r rate] [-s speech.ser]\n"
            "          [-a address] [-t tx=hz,symbols,level] [-b bits.out] "
            "out.cs16\n"
            "  -m  direct (default), rep1a, rep1b, gate, repgate\n"
            "  -n  multiframes (default 20, at least 16)\n"
            "  -r  output sample rate (default 250000)\n"
            "  -s  speech frames, ETSI serial format (tetra_rx -s)\n"
            "  -a  repeater / gateway address, 10 bits (default 677)\n"
            "  -t  transmitter a, b, rep or gate: carrier offset (Hz),\n"
            "      timing offset (symbols), level; e.g. -t b=300,0.5,0.6\n"
            "  -b  also write the slots' bits, one per byte\n",
            name);
    exit(2);
}

int main(int argc, char **argv)
{
    enum mode mode = M_DIRECT;
    long mf = 20, rate = 250000;
    unsigned relay = 677;
    const char *bits_path = NULL;
    int opt;

    while ((opt = getopt(argc, argv, "m:n:r:s:a:t:b:")) != -1) {
        switch (opt) {
        case 'm':
            if (!strcmp(optarg, "direct"))
                mode = M_DIRECT;
            else if (!strcmp(optarg, "rep1a"))
                mode = M_REP1A;
            else if (!strcmp(optarg, "rep1b"))
                mode = M_REP1B;
            else if (!strcmp(optarg, "gate"))
                mode = M_GATE;
            else if (!strcmp(optarg, "repgate"))
                mode = M_REPGATE;
            else
                usage(argv[0]);
            break;
        case 'n':
            mf = atol(optarg);
            break;
        case 'r':
            rate = atol(optarg);
            break;
        case 's':
            load_speech(optarg);
            break;
        case 'a':
            relay = (unsigned)strtoul(optarg, NULL, 0);
            break;
        case 't': {
            char name[8];
            double hz, tau, amp;
            int t;

            if (sscanf(optarg, "%7[a-z]=%lf,%lf,%lf", name, &hz, &tau, &amp) !=
                4)
                usage(argv[0]);
            for (t = 1; t < TX_COUNT; t++)
                if (!strcmp(name, tx_name[t]))
                    break;
            if (t == TX_COUNT)
                usage(argv[0]);
            txp[t] = (struct txp){ hz, tau, amp };
            break;
        }
        case 'b':
            bits_path = optarg;
            break;
        default:
            usage(argv[0]);
        }
    }
    if (optind + 1 != argc || mf < 16 || relay > 1023)
        usage(argv[0]);

    const long mf_sym = 18L * 4 * SLOT_SYMBOLS;
    if ((mf_sym * rate) % SYMRATE) {
        fprintf(stderr,
                "-r: %ld S/s gives no whole number of samples per "
                "multiframe\n",
                rate);
        return 2;
    }

    /* Call flow: free, first talker, second talker, free */
    struct flow fl = { 0 };
    unsigned frames = (unsigned)(18 * mf);

    fl.frames = frames;
    fl.start1 = 18;
    fl.talk1 = (frames - 2 * 18) * 11 / 20;
    fl.talk2 = (frames - 2 * 18) * 6 / 20;
    fl.tx1 = TX_A;
    fl.tx2 = TX_B;
    fl.src1 = 2002;
    fl.src2 = 3003;

    struct dmo_scn proto;
    struct rec master = { 0 }, slave = { 0 };

    scn_init(&proto, on_slot, NULL, 0x1234567);
    proto.relay = (uint16_t)relay;
    switch (mode) {
    case M_DIRECT:
        break;
    case M_REP1A:
    case M_REP1B:
        proto.comm = 1;
        break;
    case M_GATE:
        proto.comm = 2;
        proto.pseudo = true;
        fl.tx1 = TX_GATE;
        fl.src1 = 1234567; /* the TMO caller's SSI */
        fl.from_gw1 = true;
        break;
    case M_REPGATE:
        proto.comm = 3;
        break;
    }

    struct dmo_scn s = proto;

    s.user = &master;
    run_flow(&s, &master, &fl);
    unsigned traffic = fl.traffic;
    bool links = mode == M_REP1A || mode == M_REP1B || mode == M_REPGATE;

    if (links) {
        s = proto;
        s.user = &slave;
        s.slave_link = true;
        run_flow(&s, &slave, &fl);
    }

    /* The channel: the masters, the repeater's copies, presence signals */
    size_t n_slots = (size_t)frames * 4;
    struct slot *ch = calloc(n_slots, sizeof(*ch));

    if (!ch || master.n < n_slots)
        return 1;
    for (size_t k = 0; k < n_slots; k++) {
        ch[k] = master.v[k];
        if (mode == M_REP1B)
            ch[k].tx = TX_NONE;
        if (links && k >= 3 && slave.v[k - 3].tx != TX_NONE) {
            if (ch[k].tx != TX_NONE) {
                fprintf(stderr, "slot %zu: master and repeater collide\n", k);
                return 1;
            }
            ch[k] = slave.v[k - 3];
            ch[k].tx = TX_REP;
        }
    }
    if (mode != M_DIRECT) {
        /*
         * Presence on the free channel from frames 4 and 13: repeaters in
         * all slots of the frames, gateways in slots 1 and 3
         */
        uint8_t ptx = mode == M_GATE ? TX_GATE : TX_REP;
        bool slave_numbering = links;

        for (size_t k = 0; k < n_slots; k++) {
            size_t idx = slave_numbering ? (k + 72 - 3) % 72 : k % 72;
            bool free = true;

            if ((idx != 3 * 4 && idx != 12 * 4) || k + 4 * DN_REP > n_slots)
                continue;
            /* only with a free channel around it */
            for (size_t j = k >= 8 ? k - 8 : 0;
                 j < k + 8 + 4 * DN_REP && j < n_slots; j++)
                if (ch[j].tx != TX_NONE)
                    free = false;
            for (size_t j = 0; free && j < 4 * DN_REP; j++)
                if (slave_numbering || j % 2 == 0)
                    presence(ch, k + j, &proto, ptx, slave_numbering,
                             (uint8_t)(DN_REP - 1 - j / 4));
        }
    }

    if (bits_path) {
        FILE *f = fopen(bits_path, "wb");

        if (!f) {
            perror(bits_path);
            return 1;
        }
        for (size_t k = 0; k < n_slots; k++)
            fwrite(ch[k].bits, 1, 510, f);
        fclose(f);
    }

    /* Modulate every burst with its transmitter's parameters */
    const long n_out = (long)(frames * 4 * SLOT_SYMBOLS * rate / SYMRATE);
    float complex *out = calloc((size_t)n_out, sizeof(*out));
    unsigned bursts[TX_COUNT] = { 0 };

    if (!out)
        return 1;
    for (size_t k = 0; k < n_slots; k++) {
        if (ch[k].tx == TX_NONE)
            continue;
        modulate(out, n_out, (double)rate, k, ch[k].bits, &txp[ch[k].tx]);
        bursts[ch[k].tx]++;
    }

    double peak = 0;
    for (long n = 0; n < n_out; n++)
        if (cabsf(out[n]) > peak)
            peak = cabsf(out[n]);
    FILE *f = fopen(argv[optind], "wb");
    if (!f) {
        perror(argv[optind]);
        return 1;
    }
    const double scale = 16384.0 / peak;
    for (long n = 0; n < n_out; n++) {
        int16_t v[2] = { (int16_t)lrint(crealf(out[n]) * scale),
                         (int16_t)lrint(cimagf(out[n]) * scale) };

        fwrite(v, sizeof(v), 1, f);
    }
    fclose(f);
    fprintf(stderr,
            "%ld multiframes, %.1f s at %ld S/s: %u traffic slots; bursts "
            "a %u, b %u, rep %u, gate %u\n",
            mf, (double)n_out / rate, rate, traffic, bursts[TX_A], bursts[TX_B],
            bursts[TX_REP], bursts[TX_GATE]);
    free(out);
    free(ch);
    free(master.v);
    free(slave.v);
    return 0;
}
