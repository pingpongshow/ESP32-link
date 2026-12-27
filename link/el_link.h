/* ESP32-link link layer: messages, resends, rate control, recovery.
 * Plain C99, no allocation, no ESP32 calls. Half duplex, one packet at a time.
 *
 * Both ends share one "current rate", because a chirp receiver only hears the
 * spreading factor it is set to. A change is proposed in a data packet and
 * agreed in its reply. After `recover_ms` without a completed exchange both
 * ends fall back to the home rate on their own, so they always meet again.
 *
 * Home is the slowest rate that both ends can receive. Every packet carries its
 * sender's slowest, because some boards lack the memory for SF11. Until the other
 * end is known, a board that can go below EL_MEET takes turns between its own
 * slowest and EL_MEET, which every board can receive. */
#ifndef EL_LINK_H
#define EL_LINK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define EL_MSG_MAX 1024
#define EL_QUEUE 4
#define EL_RATES 7 /* 0 = SF11 (slowest) to 6 = SF5 */
#define EL_NO_DRIVE 255
#define EL_MEET 1  /* SF10: the slowest that every board can receive */

/* What the link needs from a radio driver and modem. */
typedef struct {
    void *ctx;
    /* Start sending; the driver calls el_link_tx_done() when it is receiving again. */
    int (*send)(void *ctx, int sf, const uint8_t *data, int len);
    /* Receive at this spreading factor. trim_hz shifts the receiver only. */
    void (*listen)(void *ctx, int sf, float freq_hz, float trim_hz);
    int (*busy)(void *ctx); /* a packet is arriving */
    float (*airtime_ms)(void *ctx, int sf, int len);
    /* Optional. Send harder: steps above the weakest drive. */
    void (*drive)(void *ctx, int steps);
} el_radio;

typedef struct {
    void *user;
    void (*on_message)(void *user, const char *from, const uint8_t *data, int len);
    void (*on_sent)(void *user, int handle, int ok);
    /* Optional. 0: no room for a message now, so the other end is asked to wait. */
    int (*ready)(void *user);
} el_link_events;

typedef struct {
    char call[7];            /* own call sign or name: A-Z 0-9 - / up to 6 */
    char peer[7];            /* empty: talk to anyone in range */
    float freq_hz;
    int slow, fast;          /* rate limits; equal = locked */
    int home;                /* the slowest this board can receive: 0 or EL_MEET */
    uint32_t recover_ms;
    uint32_t give_up_ms;     /* drop a message after this long */
    uint32_t turnaround_ms;  /* transmit to receive, with some to spare */
    int retune;              /* follow the other end's frequency */
    /* For a licensed station: a call sign to send in plain text, "DE <station>", at the
     * first packet, every 9 minutes while in use, and once it goes quiet. */
    char station[13];
    int drive_max;           /* steps above the weakest drive that may be set */
} el_link_cfg;

typedef struct {
    int rate, sf, slow, fast;
    float snr_db, level_db, cfo_hz; /* last packet heard */
    float peer_snr_db;              /* how well the other end hears us */
    char peer[7];
    int connected, queued;
    uint32_t tx_packets, rx_packets, resends, failed, recoveries;
    int drive, peer_drive;          /* steps above the weakest; EL_NO_DRIVE = not known */
} el_link_status;

typedef struct { int used, len, want_ack, handle; uint16_t id; uint8_t data[EL_MSG_MAX]; } el_msg;

typedef struct {
    el_link_cfg cfg;
    el_radio radio;
    el_link_events ev;
    uint32_t now, rng;
    uint32_t call, peer_id;
    /* shared rate */
    int rate, old_rate, proposed;
    int peer_floor;          /* the slowest the other end can receive, -1 = not known */
    uint32_t floor_of;       /* who said so */
    uint32_t last_heard, t_turn; /* t_turn: when to listen at the other meeting rate */
    int twice;               /* sending without replies to someone unknown: second copy */
    int tx_rate;
    int cut;                 /* longest part to send now: shorter after a loss, longer after success */
    int bad_rate;            /* a rate that failed; step_hold applies to it and faster ones */
    uint32_t prove_by;       /* go back to old_rate if nothing heard by then */
    uint32_t last_ok, last_try;
    int fresh;               /* an exchange has completed since recovery */
    /* sending */
    el_msg q[EL_QUEUE];
    int qh, state, tries, since_ok, next_handle;
    int off, frag, good_run, step_hold, hold_len, losses;
    int held;                /* the other end has no room; ask again now and then */
    uint16_t next_id;
    uint32_t t_next, t_start;
    int replying, reply_rate;
    /* receiving */
    uint32_t rx_src;
    uint16_t rx_id;
    int rx_have, rx_done, rx_off;
    uint8_t rx[EL_MSG_MAX];
    float trim, target_trim;
    float hint;              /* the other end's offset, from a damaged packet */
    uint32_t t_hint, t_trim; /* when that came, and when trim was last confirmed */
    int hinted, trimmed;     /* trimmed: 1 = by damaged packets only, 2 = by a good one */
    uint8_t rx_errs;
    /* station identification and drive */
    int id_owed, id_now;     /* sent something since the last one; the other end wants one */
    uint32_t t_id, t_tx;
    int ask, asks;           /* drive wanted of the other end, and tries so far */
    uint32_t t_ask;
    el_link_status st;
    uint8_t pkt[256];
} el_link;

void el_link_defaults(el_link_cfg *c);
void el_link_init(el_link *l, const el_link_cfg *c, const el_radio *r, const el_link_events *e,
                  uint32_t seed, uint32_t now_ms);
int el_link_send(el_link *l, const uint8_t *data, int len, int want_ack); /* handle, or <0 */
#define EL_ERR_FULL -1
#define EL_ERR_SIZE -2
int el_link_space(const el_link *l); /* free queue places */
int el_link_set_limits(el_link *l, int slow, int fast);
void el_link_set_channel(el_link *l, float freq_hz); /* set both ends alike */
/* Steps above the weakest drive, for this end and the other; EL_NO_DRIVE leaves it alone.
 * Only stations with a call sign can set the other end. It obeys only the same call sign, and limits it to its own maximum.
 * What it then uses shows in peer_drive. 0, or -1 if not allowed. */
int el_link_set_drive(el_link *l, int own, int peer);
void el_link_get_status(const el_link *l, el_link_status *s);

void el_link_poll(el_link *l, uint32_t now_ms); /* call every few ms */
void el_link_rx(el_link *l, const uint8_t *d, int len, float snr_db, float level_db, float cfo_hz);
void el_link_tx_done(el_link *l);
/* A packet arrived with a good header but damaged. Its frequency is still right, and
 * following it gains the 2 to 3 dB that may be all that is missing. */
void el_link_damaged(el_link *l, float cfo_hz);

int el_rate_sf(int rate);
uint32_t el_call_pack(const char *s); /* 0 if not valid */
void el_call_unpack(uint32_t v, char out[7]);
#ifdef __cplusplus
}
#endif
#endif
