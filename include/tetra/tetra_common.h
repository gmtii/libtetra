/* SPDX-License-Identifier: GPL-3.0-or-later */

#ifndef TETRA_COMMON_H
#define TETRA_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tetra/tetra_config.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Air interface mode an event originates from. */
enum tetra_mode {
    TETRA_MODE_TMO = 0, /**< Trunked mode, V+D downlink. */
    TETRA_MODE_DMO = 1, /**< Direct mode. */
};

/** Event types delivered to the application callback. */
enum tetra_event_type {
    TETRA_EV_SYNC = 0, /**< Burst synchronisation acquired or lost. */
    TETRA_EV_CELL,     /**< TMO cell information (SYNC / SYSINFO). */
    TETRA_EV_CHANNEL,  /**< DMO channel state change. */
    TETRA_EV_CALL,     /**< Call control. */
    TETRA_EV_SDS,      /**< Short data or status message. */
    TETRA_EV_TRAFFIC,  /**< One traffic slot for the speech codec. */
    TETRA_EV_PDU,      /**< Other layer 2/3 PDU, for monitoring. */
    TETRA_EV_SIGNAL,   /**< Recognised signal that cannot be decoded. */
    TETRA_EV_NETWORK,  /**< TMO network broadcast (neighbours, time). */
    TETRA_EV_MM,       /**< TMO mobility management (registration). */
    TETRA_EV_PRESENCE, /**< DMO repeater / gateway presence signal. */
};

/** Timeslot bitmaps, as in tetra_call.timeslots. */
#define TETRA_TS1 0x01
#define TETRA_TS2 0x02
#define TETRA_TS3 0x04
#define TETRA_TS4 0x08
#define TETRA_TS_ALL 0x0f

/** Position in the TDMA structure. */
struct tetra_time {
    uint8_t tn; /**< Timeslot number 1..4. */
    uint8_t fn; /**< Frame number 1..18. */
    uint8_t mn; /**< Multiframe number 1..60 (TMO only, 0 for DMO). */
};

/** Synchronisation event. */
struct tetra_sync {
    bool locked;
};

/** Signal types reported by TETRA_EV_SIGNAL. */
enum tetra_signal_type {
    TETRA_SIG_TMO_UPLINK = 0, /**< TMO uplink (MS to BS) transmissions. */
};

/** Signal recognition event. */
struct tetra_signal {
    enum tetra_signal_type type;
};

/** TMO cell information, refreshed by SYNC and SYSINFO. */
struct tetra_cell {
    uint16_t mcc;
    uint16_t mnc;
    uint8_t colour_code;
    uint8_t system_code;
    uint8_t sharing_mode;
    bool have_sysinfo; /**< Fields below are valid. */
    uint16_t location_area;
    uint16_t main_carrier;
    uint8_t band;
    uint8_t offset;         /**< 0: 0 Hz, 1: +6.25k, 2: -6.25k, 3: +12.5k. */
    uint8_t duplex_spacing; /**< Raw code, see TS 100 392-15. */
    bool reverse_operation;
    uint32_t dl_freq_hz;      /**< Downlink frequency of the main carrier. */
    uint32_t ul_freq_hz;      /**< Its uplink frequency, 0 if unknown. */
    uint16_t hyperframe;      /**< Last broadcast hyperframe number. */
    uint16_t cck_id;          /**< Last broadcast CCK identifier. */
    bool have_hyperframe;     /**< A hyperframe value has been received. */
    bool have_cck_id;         /**< A CCK identifier has been received. */
    uint16_t service_details; /**< BS service details, 12 bits. */
    bool air_encryption;      /**< Cell uses air interface encryption. */
};

/** Largest number of neighbour cells in one D-NWRK-BROADCAST. */
#define TETRA_MAX_NEIGHBOURS 7

/** Neighbour cell (EN 300 392-2 clause 18.5.17). */
struct tetra_neighbour {
    uint8_t cell_id;
    uint8_t reselection; /**< Cell reselection types supported, 2 bits. */
    bool synchronised;   /**< Synchronised to the serving cell. */
    uint8_t load;        /**< Cell load: 0 unknown, 1 low .. 3 high. */
    uint16_t main_carrier;
    bool has_ext; /**< Band, offset and duplex fields are valid. */
    uint8_t band;
    uint8_t offset;
    uint8_t duplex_spacing;
    bool reverse_operation;
    uint32_t dl_freq_hz; /**< 0 if the band is not known yet. */
    uint16_t mcc;        /**< 0xffff: same as the serving cell. */
    uint16_t mnc;        /**< 0xffff: same as the serving cell. */
    uint16_t la;         /**< 0xffff: same as the serving cell. */
    uint8_t tdma_offset; /**< Frame offset, 0xff if not given. */
};

/** TMO network broadcast, D-NWRK-BROADCAST (clause 18.4.1.4.1). */
struct tetra_network {
    uint16_t reselect; /**< Cell re-select parameters, raw 16 bits. */
    uint8_t load;      /**< Serving cell load: 0 unknown, 1 low .. 3. */
    bool has_time;     /**< Fields below up to offset_valid are valid. */
    bool time_valid;   /**< UTC time and year are valid values. */
    uint16_t year;     /**< For example 2026. */
    uint32_t utc_s;    /**< UTC seconds since the start of the year. */
    bool offset_valid;
    int16_t offset_min; /**< Local time minus UTC, in minutes. */
    uint8_t nneighbours;
    struct tetra_neighbour neighbour[TETRA_MAX_NEIGHBOURS];
};

/** TMO mobility management PDUs reported by TETRA_EV_MM. */
enum tetra_mm_type {
    TETRA_MM_LOC_UPDATE_ACCEPT = 0,
    TETRA_MM_LOC_UPDATE_REJECT,
    TETRA_MM_LOC_UPDATE_COMMAND,
    TETRA_MM_LOC_UPDATE_PROCEEDING,
    TETRA_MM_GROUP_ATTACH_DETACH,     /**< D-ATTACH/DETACH GROUP IDENTITY. */
    TETRA_MM_GROUP_ATTACH_DETACH_ACK, /**< ... ACKNOWLEDGEMENT. */
    TETRA_MM_STATUS,                  /**< D-MM STATUS. */
};

/** Largest number of group identities reported in one MM event. */
#define TETRA_MM_MAX_GROUPS 16

/** Group identity attached or detached (clause 16.10.22). */
struct tetra_mm_group {
    bool detach;
    uint8_t lifetime; /**< Attach: attachment lifetime, 2 bits. */
    uint8_t usage;    /**< Attach: class of usage; detach: reason. */
    uint32_t gssi;    /**< 0 if only a (V)GSSI was given. */
    uint32_t ext;     /**< Address extension (MNI), 0 if none. */
    uint32_t vgssi;   /**< Visitor GSSI, 0 if none. */
};

/** Mobility management event. Valid only during the callback. */
struct tetra_mm {
    enum tetra_mm_type type;
    uint32_t ssi;      /**< Addressed MS (MAC layer address). */
    bool addressed;    /**< Addressed to our ISSI. */
    uint8_t lu_type;   /**< Location update (accept) type, 3 bits. */
    uint8_t cause;     /**< LOC_UPDATE_REJECT: reject cause. */
    uint8_t status;    /**< MM_STATUS: status downlink, 6 bits. */
    uint32_t new_ssi;  /**< Assigned (V)ASSI, 0 if none. */
    uint32_t mni;      /**< Address extension, 0 if none. */
    uint16_t la;       /**< First new registered LA, 0xffff if none. */
    bool group_reject; /**< Some group attachment was rejected. */
    bool detach_all;   /**< Replace all current group attachments. */
    bool report_req;   /**< A group identity report is requested. */
    uint8_t ngroups;
    bool groups_truncated; /**< More than TETRA_MM_MAX_GROUPS given. */
    struct tetra_mm_group groups[TETRA_MM_MAX_GROUPS];
};

/** DMO channel states, EN 300 396-3 clause 8.4.2. */
enum tetra_dmo_chan_state {
    TETRA_DMO_FREE = 0,
    TETRA_DMO_OCCUPIED,
    TETRA_DMO_RESERVED,
    TETRA_DMO_SDS_OCCUPIED,
};

/** DMO communication type, EN 300 396-3 clause 9.3.3. */
enum tetra_dmo_comm {
    TETRA_DMO_DIRECT = 0,   /**< Direct MS-MS. */
    TETRA_DMO_REP = 1,      /**< Through a DM-REP. */
    TETRA_DMO_GATE = 2,     /**< Through a DM-GATE. */
    TETRA_DMO_REP_GATE = 3, /**< Through a DM-REP/GATE. */
};

/** DMO channel event. */
struct tetra_channel {
    enum tetra_dmo_chan_state state;
    uint32_t master_ssi; /**< Source address of the current master. */
    uint32_t mni;
    uint8_t priority;
    enum tetra_dmo_comm comm; /**< How the channel's traffic is relayed. */
    uint16_t relay_addr;      /**< Repeater or gateway address (10 bits). */
};

/**
 * DMO presence signal (DPRES-SYNC) of a repeater or gateway, EN 300 396-4
 * clause 10.1.2 and EN 300 396-5 clause 14.1.2.
 */
struct tetra_presence {
    enum tetra_dmo_comm comm; /**< TETRA_DMO_REP, _GATE or _REP_GATE. */
    uint16_t relay_addr;      /**< Repeater or gateway address. */
    uint32_t mni;             /**< MNI of the repeater, or of the SwMI. */
    enum tetra_dmo_chan_state state; /**< Channel state it reports. */
    bool master_link;       /**< Sent on the master link (else slave link). */
    bool two_frequency;     /**< Repeater on a pair of RF carriers. */
    uint8_t uplink_spacing; /**< Spacing of uplink element (two_frequency). */
    bool swmi_available;    /**< Gateway: the SwMI can be reached. */
    bool rep_function;      /**< Gateway: also repeats (DM-REP function). */
};

/** Call control events, common to TMO and DMO. */
enum tetra_call_what {
    TETRA_CALL_SETUP = 0,    /**< New call / call set-up. */
    TETRA_CALL_CONNECT,      /**< Call connected (presence check calls). */
    TETRA_CALL_TX_GRANTED,   /**< A party started transmitting. */
    TETRA_CALL_TX_CEASED,    /**< Current transmission ended. */
    TETRA_CALL_LATE_ENTRY,   /**< Ongoing call joined (DMO DM-OCCUPIED). */
    TETRA_CALL_INFO,         /**< Talking party identification update. */
    TETRA_CALL_RELEASE,      /**< Call released or lost. */
    TETRA_CALL_ALERT,        /**< TMO: called party is being alerted. */
    TETRA_CALL_PROCEEDING,   /**< Call set-up is proceeding (DMO: asked of a
                                gateway). */
    TETRA_CALL_TX_WAIT,      /**< TMO: transmission halted, wait. */
    TETRA_CALL_TX_INTERRUPT, /**< TMO: transmission given to another. */
    TETRA_CALL_TX_CONTINUE,  /**< TMO: halted transmission may resume. */
    TETRA_CALL_RESTORE,      /**< TMO: call restored after a cell change. */
    TETRA_CALL_TX_DEMAND,    /**< A party asks to transmit (TMO uplink,
                                DMO through a gateway). */
};

/** TMO call status (EN 300 392-2 table 14.47), tetra_call.status. */
enum tetra_call_status {
    TETRA_CALL_ST_PROCEEDING = 0,
    TETRA_CALL_ST_QUEUED = 1,
    TETRA_CALL_ST_PAGED = 2,
    TETRA_CALL_ST_CONTINUE = 3,
    TETRA_CALL_ST_HANG_TIME_EXPIRED = 4,
    TETRA_CALL_ST_NONE = 0xff, /**< Not given in this PDU. */
};

/** Call control event. Address fields are 0 when unknown. */
struct tetra_call {
    enum tetra_call_what what;
    uint16_t call_id;     /**< TMO call identifier, 0 for DMO. */
    uint8_t usage_marker; /**< TMO traffic usage marker, 0 if none. */
    uint8_t timeslots;    /**< TMO assigned timeslots, bit 0 = TN1. */
    uint16_t carrier;     /**< TMO allocated carrier, 0xffff = none. */
    uint32_t dst_ssi;     /**< Called party (group or individual). */
    uint32_t src_ssi;     /**< Calling or talking party. */
    uint32_t mni;         /**< DMO MNI from the MAC header. */
    bool group;           /**< Group call (when known). */
    bool encrypted;       /**< End-to-end or air encryption flagged. */
    bool addressed;       /**< Addressed to one of our identities. */
    uint8_t priority;     /**< Call priority (TMO 0..15, DMO 0..3). */
    uint8_t circuit_type; /**< 0 = speech, other values = data. */
    uint8_t cause;        /**< Release / disconnect / cease cause. */
    uint8_t status;       /**< enum tetra_call_status. */
    enum tetra_dmo_comm comm; /**< DMO: direct, or the relay used. */
    uint16_t relay_addr;      /**< DMO: repeater or gateway address. */
    bool from_gateway;        /**< DMO: generated by the gateway. */
};

/** Short data payload type. */
enum tetra_sds_type {
    TETRA_SDS_UDD1 = 0, /**< 16-bit user defined data. */
    TETRA_SDS_UDD2,     /**< 32-bit user defined data. */
    TETRA_SDS_UDD3,     /**< 64-bit user defined data. */
    TETRA_SDS_UDD4,     /**< Variable length, starts with protocol id. */
    TETRA_SDS_STATUS,   /**< 16-bit pre-coded status. */
};

/** Short data event. */
struct tetra_sds {
    enum tetra_sds_type type;
    uint32_t src_ssi;
    uint32_t src_ext; /**< Source MNI if a TSI was given, else 0. */
    uint32_t dst_ssi;
    bool addressed; /**< Addressed to one of our identities. */
    bool complete;  /**< false if part of the data was lost. */
    bool fcs_ok;    /**< DMO: FCS present and correct. */
    bool has_fcs;
    uint16_t status;     /**< Pre-coded status value. */
    const uint8_t *data; /**< Packed payload (UDD1..4), MSB first. */
    uint16_t nbits;      /**< Payload length in bits. */
};

/** Content of one half of a traffic slot. */
enum tetra_half {
    TETRA_HALF_TCH = 0,  /**< Traffic. */
    TETRA_HALF_STOLEN_C, /**< Stolen for C-plane signalling. */
    TETRA_HALF_STOLEN_U, /**< Stolen for U-plane signalling. */
};

/** Number of type-4 bits in a full traffic slot. */
#define TETRA_TCH_BITS 432

/**
 * Traffic slot for the speech codec.
 *
 * bits holds the 432 descrambled type-4 soft bits of the slot as defined in
 * EN 300 395-2 (> 0 means '1'). If the first half was stolen, only
 * bits[216..431] are traffic: they carry a half slot (216,101)-interleaved
 * speech frame.
 */
struct tetra_traffic {
    struct tetra_time time;
    uint8_t usage_marker; /**< TMO usage marker. */
    uint16_t call_id;     /**< TMO call identifier if known. */
    uint32_t talker_ssi;  /**< Current talking party if known. */
    uint8_t circuit_type; /**< 0 = speech. */
    bool encrypted;       /**< Air-interface encryption was signalled. */
    enum tetra_half half[2];
    const int8_t *bits;
    /**
     * Optional TETRA_TCH_KSS_BITS-bit traffic keystream, one 0/1 byte per bit.
     * When non-NULL, tetra_speech_decode() removes air-interface encryption
     * before checking speech-frame parity. NULL means no usable key was found.
     * Valid only during the event callback.
     */
    const uint8_t *cipher_keystream;
};

/** Protocol of a monitored PDU. */
enum tetra_proto {
    TETRA_PROTO_MM = 1,
    TETRA_PROTO_CMCE = 2,
    TETRA_PROTO_SNDCP = 4,
    TETRA_PROTO_MLE = 5,
    TETRA_PROTO_MGMT = 6,
    TETRA_PROTO_DMCC = 16, /**< DMO layer 3 / layer 2 message. */
    TETRA_PROTO_LLC = 17,  /**< LLC PDU not handled further. */
};

/** Monitored PDU (anything not reported by a more specific event). */
struct tetra_pdu {
    enum tetra_proto proto;
    uint8_t type;        /**< Protocol specific PDU type. */
    uint32_t addr;       /**< MAC layer address (destination). */
    bool encrypted;      /**< Content is encrypted, not parsed. */
    const uint8_t *data; /**< Packed PDU, starting at the PDU type. */
    uint16_t nbits;
};

/** Event delivered to the application. Valid only during the callback. */
struct tetra_event {
    enum tetra_event_type type;
    enum tetra_mode mode;
    /**
     * TMO uplink (MS to base station). time is not known on the uplink and
     * is zero. Call, SDS, PDU and traffic events can come from the uplink:
     * src_ssi is then the sending MS, and call_id / usage_marker are 0 when
     * the PDU does not carry them. PDU types use the uplink numbering.
     */
    bool uplink;
    struct tetra_time time;
    union {
        struct tetra_sync sync;
        const struct tetra_cell *cell;
        struct tetra_channel channel;
        struct tetra_call call;
        struct tetra_sds sds;
        struct tetra_traffic traffic;
        struct tetra_pdu pdu;
        struct tetra_signal signal;
        const struct tetra_network *network;
        const struct tetra_mm *mm;
        struct tetra_presence presence;
    } u;
};

/**
 * \brief Application event callback.
 *
 * Called from the context that pushes bits into the receiver. It should
 * return quickly; any data referenced by the event must be copied.
 *
 * @param user: opaque pointer from the configuration.
 * @param ev: event.
 */
typedef void (*tetra_event_cb)(void *user, const struct tetra_event *ev);

/** Why a TMO receiver asks for another frequency. */
enum tetra_retune_reason {
    TETRA_RETUNE_CALL = 0, /**< Follow a call to its allocated carrier. */
    TETRA_RETUNE_MAIN,     /**< Back to the main carrier of the cell. */
};

/** Retune request, see tetra_retune_cb. */
struct tetra_retune {
    enum tetra_retune_reason reason;
    uint32_t freq_hz;    /**< Downlink frequency to tune to. */
    uint32_t ul_freq_hz; /**< Matching uplink frequency, 0 if unknown. */
    uint16_t carrier;    /**< Carrier number. */
    uint16_t call_id;    /**< TETRA_RETUNE_CALL: call to follow, else 0. */
    uint32_t dst_ssi;    /**< TETRA_RETUNE_CALL: called party, 0 if unknown. */
    uint8_t timeslots;   /**< TETRA_RETUNE_CALL: timeslots of the call. */
    bool addressed;      /**< TETRA_RETUNE_CALL: call is for our identities. */
};

/**
 * \brief Retune callback (TMO).
 *
 * Called from the receiving context when a call moves to another carrier
 * of the cell (TETRA_RETUNE_CALL) and when the followed call ends or the
 * receiver loses synchronisation away from the main carrier
 * (TETRA_RETUNE_MAIN). The application decides: return true after tuning
 * the radio to freq_hz, false to stay. Keep feeding samples across the
 * retune: the carriers of a cell share the TDMA timing, so the receiver
 * stays synchronised.
 *
 * @param user: opaque pointer from the configuration.
 * @param r: request.
 * @return true if the radio now receives freq_hz.
 */
typedef bool (*tetra_retune_cb)(void *user, const struct tetra_retune *r);

/** Receiver configuration, common to TMO and DMO. */
struct tetra_rx_config {
    tetra_event_cb cb;
    void *user;
    uint32_t issi;          /**< Own individual SSI, 0 if none. */
    uint32_t mni;           /**< Own MNI (MCC << 14 | MNC), DMO only. */
    const uint32_t *groups; /**< Own group SSIs. */
    uint8_t ngroups;
    bool promiscuous; /**< Report everything, not only own calls. */
    tetra_retune_cb retune; /**< Optional, TMO: tetra_retune_cb. */
};

/* ---- Internal state shared by the receivers. Treat as opaque. ---- */

/**
 * Soft bit history. Must be a power of two and hold a slot (510 bits) plus
 * the timing search window, so 1024 is the smallest valid size.
 */
#define TETRA_RING_BITS 1024

#ifdef __cplusplus
static_assert((TETRA_RING_BITS & (TETRA_RING_BITS - 1)) == 0,
              "TETRA_RING_BITS must be a power of two");
static_assert(TETRA_RING_BITS >= 1024, "TETRA_RING_BITS too small");
#else
_Static_assert((TETRA_RING_BITS & (TETRA_RING_BITS - 1)) == 0,
               "TETRA_RING_BITS must be a power of two");
_Static_assert(TETRA_RING_BITS >= 1024, "TETRA_RING_BITS too small");
#endif

struct tetra_rxcore {
    int8_t ring[TETRA_RING_BITS];
    uint32_t wr;      /* total number of bits received */
    uint64_t hard_sr; /* last 64 hard bits, newest in bit 0 */
};

/* Scrambling sequences of the last two scrambler states, MSB first. */
#define TETRA_SCR_WORDS 14

struct tetra_lmac_ws {
    uint32_t scr_init[2];
    uint32_t scr_seq[2][TETRA_SCR_WORDS];
    uint8_t scr_next;
    int8_t in[432];
    int8_t t5[432];
    int8_t t3[432];
    int8_t mother[4 * 292];
    uint8_t t2[292];
    uint16_t dec[292];
};

/**
 * \brief Downlink carrier frequency.
 *
 * @param band: frequency band (base = band x 100 MHz).
 * @param carrier: carrier number (25 kHz steps).
 * @param offset: offset code (0..3).
 * @return frequency in Hz.
 */
uint32_t tetra_carrier_hz(uint8_t band, uint16_t carrier, uint8_t offset);

/**
 * \brief Uplink frequency matching a downlink frequency
 * (TS 100 392-15 table 2).
 *
 * @param dl_hz: downlink frequency in Hz.
 * @param band: frequency band (as in tetra_cell.band).
 * @param duplex_spacing: duplex spacing code (3 bits).
 * @param reverse: reverse operation (uplink above downlink).
 * @return uplink frequency in Hz, 0 if the spacing is reserved.
 */
uint32_t tetra_uplink_hz(uint32_t dl_hz, uint8_t band, uint8_t duplex_spacing,
                         bool reverse);

/**
 * \brief Map a traffic event onto the 690-word frame used by the ETSI
 * reference channel decoder (as written by osmo-tetra).
 *
 * The block holds six headers 0x6b21 + i every 115 words and the 432 soft
 * bits with '1' mapped to negative values. When the first half was stolen,
 * only the 216 bits of block 2 are copied, starting at the first position.
 *
 * @param t: traffic event.
 * @param out: 690 output words.
 */
void tetra_traffic_to_etsi(const struct tetra_traffic *t, int16_t out[690]);

#ifdef __cplusplus
}
#endif

#endif /* TETRA_COMMON_H */
