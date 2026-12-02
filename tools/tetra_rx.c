/* SPDX-License-Identifier: GPL-3.0-or-later */

/*
 * Host-side receiver: reads a demodulated bit stream and prints the events
 * produced by libtetra. Optionally writes traffic frames in the 690-word
 * format of the ETSI reference channel decoder.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <tetra/tetra.h>

enum in_fmt { IN_DIBIT, IN_BIT, IN_SOFT };

static FILE *tch_out;
static FILE *speech_out;
static int quiet_traffic;
static unsigned n_traffic;
static unsigned n_frames, n_frames_ok;
static struct tetra_speech_ws speech_ws;

/* ETSI serial format: per 30 ms frame a BFI word and 137 bit words. */
static void write_speech(const struct tetra_traffic *t)
{
    struct tetra_speech sp;

    n_frames_ok += (unsigned)tetra_speech_decode(&speech_ws, t, &sp);
    for (unsigned f = 0; f < 2; f++) {
        int16_t w[1 + TETRA_SPEECH_BITS];

        w[0] = sp.bfi[f];
        for (unsigned i = 0; i < TETRA_SPEECH_BITS; i++)
            w[1 + i] = sp.bits[f][i];
        fwrite(w, sizeof(w[0]), 1 + TETRA_SPEECH_BITS, speech_out);
        n_frames++;
    }
}

static const char *call_what[] = {
    "SETUP",        "CONNECT",     "TX-GRANTED", "TX-CEASED",  "LATE-ENTRY",
    "INFO",         "RELEASE",     "ALERT",      "PROCEEDING", "TX-WAIT",
    "TX-INTERRUPT", "TX-CONTINUE", "RESTORE",    "TX-DEMAND",
};

static const char *mm_what[] = {
    "LOC-UPDATE-ACCEPT",   "LOC-UPDATE-REJECT",
    "LOC-UPDATE-COMMAND",  "LOC-UPDATE-PROCEEDING",
    "GROUP-ATTACH-DETACH", "GROUP-ATTACH-DETACH-ACK",
    "MM-STATUS",
};

static const char *const dmo_comm[] = { "direct", "DM-REP", "DM-GATE",
                                        "DM-REP/GATE" };
static const char *chan_state[] = { "FREE", "OCCUPIED", "RESERVED",
                                    "SDS-OCCUPIED" };

static void print_time(const struct tetra_event *ev)
{
    if (ev->uplink)
        printf("[UL] ");
    else if (ev->mode == TETRA_MODE_TMO)
        printf("[%02u/%02u/%u] ", ev->time.mn, ev->time.fn, ev->time.tn);
    else
        printf("[%02u/%u] ", ev->time.fn, ev->time.tn);
}

/* Degrees in 1e-7 units as text. */
static void print_e7(const char *name, int32_t v)
{
    unsigned a = (unsigned)(v < 0 ? -(int64_t)v : v);

    printf(" %s %s%u.%07u", name, v < 0 ? "-" : "", a / 10000000u,
           a % 10000000u);
}

static void print_lip(const struct tetra_lip *l)
{
    static const char *kind[] = { "short report", "long report", "PDU" };

    printf("LIP %s", kind[l->kind]);
    if (l->kind == TETRA_LIP_OTHER) {
        printf(" type %u\n", l->pdu_ext);
        return;
    }
    if (l->has_position) {
        print_e7("lat", l->lat_e7);
        print_e7("lon", l->lon_e7);
    } else {
        printf(" no position");
    }
    if (l->h_uncertainty != TETRA_LIP_NONE)
        printf(" +-%u m", tetra_lip_uncertainty_m(l->h_uncertainty));
    if (l->position_error != TETRA_LIP_NONE)
        printf(" error %u", l->position_error);
    if (l->has_altitude)
        printf(" alt %d m", l->altitude_m);
    if (l->speed_dkmh < 0xfffe)
        printf(" speed %u.%u km/h", l->speed_dkmh / 10, l->speed_dkmh % 10);
    if (l->direction_ddeg != 0xffff)
        printf(" heading %u.%u", l->direction_ddeg / 10,
               l->direction_ddeg % 10);
    if (l->reason != 0xffff)
        printf(" reason %u", l->reason);
    if (l->id_ssi)
        printf(" ssi %u", l->id_ssi);
    printf("\n");
}

static void print_sds(const struct tetra_sds *s)
{
    struct tetra_sds_text t;
    char txt[512];

    printf("SDS from %u to %u%s: ", s->src_ssi, s->dst_ssi,
           s->complete ? "" : " (incomplete)");
    if (s->type == TETRA_SDS_STATUS) {
        printf("status %u\n", s->status);
        return;
    }
    if (s->type != TETRA_SDS_UDD4) {
        printf("UDD%d %u bits\n", s->type + 1, s->nbits);
        return;
    }
    if (tetra_sds_parse_text(s, &t) == 0 &&
        tetra_sds_text_utf8(&t, txt, sizeof(txt)) >= 0) {
        printf("text (pid 0x%02x, tcs %u): \"%s\"\n", t.protocol_id, t.coding,
               txt);
        return;
    }
    struct tetra_sds_location l;
    struct tetra_lip lip;

    if (tetra_sds_parse_lip(s, &lip) == 0) {
        print_lip(&lip);
        return;
    }
    if (tetra_sds_parse_location(s, &l) == 0) {
        if (l.coding == TETRA_LCS_NMEA &&
            tetra_sds_location_ascii(&l, txt, sizeof(txt)) >= 0)
            printf("location (NMEA): \"%s\"\n", txt);
        else
            printf("location (coding %u), %u bits\n", l.coding, l.nbits);
        return;
    }
    printf("UDD4 pid 0x%02x, %u bits\n", s->nbits >= 8 ? s->data[0] : 0,
           s->nbits);
}

static void on_event(void *user, const struct tetra_event *ev)
{
    (void)user;

    if (ev->type == TETRA_EV_TRAFFIC) {
        n_traffic++;
        if (tch_out) {
            int16_t frame[690];

            tetra_traffic_to_etsi(&ev->u.traffic, frame);
            fwrite(frame, sizeof(frame[0]), 690, tch_out);
        }
        if (speech_out)
            write_speech(&ev->u.traffic);
        if (quiet_traffic)
            return;
    }

    print_time(ev);
    switch (ev->type) {
    case TETRA_EV_SYNC:
        printf("SYNC %s\n", ev->u.sync.locked ? "acquired" : "lost");
        break;
    case TETRA_EV_CELL: {
        const struct tetra_cell *c = ev->u.cell;

        printf("CELL MCC %u MNC %u CC %u", c->mcc, c->mnc, c->colour_code);
        if (c->have_sysinfo)
            printf(" LA %u DL %u Hz UL %u Hz carrier %u HF %u services "
                   "0x%03x%s",
                   c->location_area, c->dl_freq_hz, c->ul_freq_hz,
                   c->main_carrier, c->hyperframe, c->service_details,
                   c->air_encryption ? " (air enc)" : "");
        printf("\n");
        break;
    }
    case TETRA_EV_CHANNEL:
        printf("CHANNEL %s master %u prio %u", chan_state[ev->u.channel.state],
               ev->u.channel.master_ssi, ev->u.channel.priority);
        if (ev->u.channel.comm != TETRA_DMO_DIRECT)
            printf(" via %s %u", dmo_comm[ev->u.channel.comm],
                   ev->u.channel.relay_addr);
        printf("\n");
        break;
    case TETRA_EV_PRESENCE: {
        const struct tetra_presence *p = &ev->u.presence;

        printf("PRESENCE %s %u MNI %u %s, %s link", dmo_comm[p->comm],
               p->relay_addr, p->mni, chan_state[p->state],
               p->master_link ? "master" : "slave");
        if (p->two_frequency)
            printf(", two frequencies (spacing %u)", p->uplink_spacing);
        if (p->comm >= TETRA_DMO_GATE)
            printf(", SwMI %s", p->swmi_available ? "available" : "lost");
        printf("\n");
        break;
    }
    case TETRA_EV_CALL: {
        const struct tetra_call *k = &ev->u.call;

        printf("CALL %s id %u um %u ts 0x%x dst %u%s src %u%s cause %u",
               call_what[k->what], k->call_id, k->usage_marker, k->timeslots,
               k->dst_ssi, k->group ? " (group)" : "", k->src_ssi,
               k->encrypted ? " ENCRYPTED" : "", k->cause);
        if (k->status != TETRA_CALL_ST_NONE)
            printf(" status %u", k->status);
        if (ev->mode == TETRA_MODE_DMO && k->comm != TETRA_DMO_DIRECT)
            printf(" via %s %u%s", dmo_comm[k->comm], k->relay_addr,
                   k->from_gateway ? " (from gateway)" : "");
        printf("\n");
        break;
    }
    case TETRA_EV_NETWORK: {
        const struct tetra_network *n = ev->u.network;

        printf("NETWORK load %u reselect 0x%04x", n->load, n->reselect);
        if (n->has_time && n->time_valid)
            printf(" time %u+%us offset %d min", n->year, n->utc_s,
                   n->offset_valid ? n->offset_min : 0);
        printf(" neighbours %u\n", n->nneighbours);
        for (unsigned i = 0; i < n->nneighbours; i++) {
            const struct tetra_neighbour *c = &n->neighbour[i];

            printf("    cell %u carrier %u %u Hz load %u", c->cell_id,
                   c->main_carrier, c->dl_freq_hz, c->load);
            if (c->la != 0xffff)
                printf(" LA %u", c->la);
            printf("\n");
        }
        break;
    }
    case TETRA_EV_MM: {
        const struct tetra_mm *m = ev->u.mm;

        printf("MM %s ssi %u", mm_what[m->type], m->ssi);
        if (m->new_ssi)
            printf(" new ssi %u", m->new_ssi);
        if (m->type == TETRA_MM_LOC_UPDATE_REJECT)
            printf(" cause %u", m->cause);
        if (m->la != 0xffff)
            printf(" LA %u", m->la);
        for (unsigned i = 0; i < m->ngroups; i++)
            printf(" %s %u", m->groups[i].detach ? "-" : "+",
                   m->groups[i].gssi ? m->groups[i].gssi : m->groups[i].vgssi);
        printf("\n");
        break;
    }
    case TETRA_EV_SDS:
        print_sds(&ev->u.sds);
        break;
    case TETRA_EV_TRAFFIC: {
        const struct tetra_traffic *t = &ev->u.traffic;

        printf("TRAFFIC um %u call %u talker %u halves %d/%d\n",
               t->usage_marker, t->call_id, t->talker_ssi, t->half[0],
               t->half[1]);
        break;
    }
    case TETRA_EV_SIGNAL:
        printf("SIGNAL TMO uplink%s\n",
               TETRA_UPLINK_DECODE ? "" : ", not decoded");
        break;
    case TETRA_EV_PDU:
        printf("PDU proto %d type %u addr %u %u bits%s\n", ev->u.pdu.proto,
               ev->u.pdu.type, ev->u.pdu.addr, ev->u.pdu.nbits,
               ev->u.pdu.encrypted ? " encrypted" : "");
        break;
    }
}

/* A recording cannot be retuned: print the request and decline. */
static bool on_retune(void *user, const struct tetra_retune *r)
{
    (void)user;
    printf("RETUNE %s carrier %u DL %u Hz UL %u Hz",
           r->reason == TETRA_RETUNE_CALL ? "call" : "main", r->carrier,
           r->freq_hz, r->ul_freq_hz);
    if (r->reason == TETRA_RETUNE_CALL)
        printf(" call %u dst %u ts 0x%x", r->call_id, r->dst_ssi, r->timeslots);
    printf(" (not followed)\n");
    return false;
}

static void usage(const char *p)
{
    fprintf(stderr,
            "usage: %s [-m tmo|dmo] [-t dibit|bit|soft] [-w tch.out]\n"
            "          [-s speech.ser] [-u mcc:mnc:cc] [-q] input\n"
            "  -w  write traffic frames in ETSI 690-word format\n"
            "  -s  write decoded speech frames in ETSI serial format\n"
            "      (BFI + 137 bits per frame, 16-bit words)\n"
            "  -u  decode the TMO uplink of this cell\n"
            "  -q  do not print traffic events\n",
            p);
    exit(2);
}

static struct tetra_tmo_rx tmo;
static struct tetra_dmo_rx dmo;

int main(int argc, char **argv)
{
    struct tetra_rx_config cfg;
    enum in_fmt fmt = IN_DIBIT;
    int is_dmo = 0, opt;
    unsigned ul_mcc = 0, ul_mnc = 0, ul_cc = 0, have_ul = 0;
    uint8_t buf[4096];
    size_t n;
    FILE *f;

    while ((opt = getopt(argc, argv, "m:t:w:s:u:q")) != -1) {
        switch (opt) {
        case 'm':
            is_dmo = !strcmp(optarg, "dmo");
            break;
        case 't':
            if (!strcmp(optarg, "dibit"))
                fmt = IN_DIBIT;
            else if (!strcmp(optarg, "bit"))
                fmt = IN_BIT;
            else if (!strcmp(optarg, "soft"))
                fmt = IN_SOFT;
            else
                usage(argv[0]);
            break;
        case 'w':
            tch_out = fopen(optarg, "wb");
            if (!tch_out) {
                perror(optarg);
                return 1;
            }
            break;
        case 's':
            speech_out = fopen(optarg, "wb");
            if (!speech_out) {
                perror(optarg);
                return 1;
            }
            break;
        case 'u':
            if (sscanf(optarg, "%u:%u:%u", &ul_mcc, &ul_mnc, &ul_cc) != 3 ||
                ul_mcc > 1023 || ul_mnc > 16383 || ul_cc > 63)
                usage(argv[0]);
            have_ul = 1;
            break;
        case 'q':
            quiet_traffic = 1;
            break;
        default:
            usage(argv[0]);
        }
    }
    if (argc - optind != 1)
        usage(argv[0]);

    f = fopen(argv[optind], "rb");
    if (!f) {
        perror(argv[optind]);
        return 1;
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.cb = on_event;
    cfg.promiscuous = true;
    cfg.retune = on_retune;
    if (is_dmo) {
        tetra_dmo_init(&dmo, &cfg);
    } else {
        tetra_tmo_init(&tmo, &cfg);
#if TETRA_UPLINK_DECODE
        if (have_ul)
            tetra_tmo_set_uplink_cell(&tmo, (uint16_t)ul_mcc, (uint16_t)ul_mnc,
                                      (uint8_t)ul_cc);
#else
        if (have_ul)
            fprintf(stderr, "built without TETRA_UPLINK_DECODE\n");
#endif
    }

    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        if (is_dmo) {
            if (fmt == IN_DIBIT)
                tetra_dmo_push_dibits(&dmo, buf, n);
            else if (fmt == IN_BIT)
                tetra_dmo_push_bits(&dmo, buf, n);
            else
                tetra_dmo_push_soft(&dmo, (const int8_t *)buf, n);
        } else {
            if (fmt == IN_DIBIT)
                tetra_tmo_push_dibits(&tmo, buf, n);
            else if (fmt == IN_BIT)
                tetra_tmo_push_bits(&tmo, buf, n);
            else
                tetra_tmo_push_soft(&tmo, (const int8_t *)buf, n);
        }
    }
    fclose(f);
    if (tch_out)
        fclose(tch_out);
    fprintf(stderr, "%u traffic slots\n", n_traffic);
    if (!is_dmo) {
        int32_t shift = 0;
        uint32_t realigned = tetra_tmo_realigned(&tmo, &shift);
        fprintf(stderr, "%u blocks passed the CRC, %u realignments\n",
                tetra_tmo_crc_ok(&tmo), realigned);
    }
    if (speech_out) {
        fclose(speech_out);
        fprintf(stderr, "%u speech frames, %u passed the CRC\n", n_frames,
                n_frames_ok);
    }
    return 0;
}
