/* ESP32-link chirp modem. Plain C99, no allocation, no ESP32 calls.
 *
 * Frame:  8 upchirps | 2 sync symbols | 3 downchirps | header | payload
 * Header: 8 symbols, rate 4/8.  Payload: blocks of 5 symbols, rate 4/5, soft
 * decoded, so one badly damaged symbol per block can be repaired. The symbols of
 * up to EL_SPREAD blocks are sent in turn, so that a burst of interference, such as
 * a 2 ms Wi-Fi beacon, damages many blocks once and not a few beyond repair. */
#ifndef EL_MODEM_H
#define EL_MODEM_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define EL_SF_MIN 5
#ifndef EL_SF_MAX
#define EL_SF_MAX 11 /* 10 halves the memory needed */
#endif
#define EL_TX_SF_MAX 11 /* sending needs no memory for this */
#define EL_N_MAX (1 << EL_SF_MAX)
#define EL_MAX_PAYLOAD 255
#define EL_CRC_LEN 4
#define EL_PREAMBLE 8
#define EL_HDR_SYMS 8
#define EL_SPREAD 16
#define EL_MAX_SYMS (EL_HDR_SYMS + 5 * 104) /* SF5, 255 bytes */

typedef struct { float re, im; } el_cf;

typedef struct {
    float bw_hz;      /* chirp width, 200e3 */
    float fs_rx_hz;   /* receive rate; must be 1.25 x bw_hz */
    float fc_hz;      /* carrier: links frequency error to clock error */
    float max_cfo_hz; /* frequency error searched, up to bw/2 */
} el_modem_cfg;

void el_modem_default(el_modem_cfg *c); /* 200 kHz at 2.44 GHz */

/* ---- transmit ---- */
typedef struct {
    el_modem_cfg cfg;
    int sf, nsym, total;           /* data symbols, all symbols */
    uint16_t sym[EL_MAX_SYMS];
    int idx;                       /* current symbol */
    double pos;                    /* chips into it */
} el_tx;

int el_tx_start(el_tx *t, const el_modem_cfg *c, int sf, const uint8_t *data, int len);
int el_tx_done(const el_tx *t);
/* Advance by `chips`; returns the exact phase change in cycles. */
double el_tx_advance(el_tx *t, double chips);

/* Drives an FM synthesiser that holds each frequency for one record and only
 * has steps of step_hz. Carries the phase error forward, so it never builds up. */
typedef struct { double rec_hz, step_hz, err; } el_fm;
double el_fm_next(el_fm *f, el_tx *t); /* frequency offset in Hz */

float el_airtime_ms(const el_modem_cfg *c, int sf, int len);

/* ---- receive ---- */
typedef struct { int8_t i, q; } el_iq8;

typedef struct {
    float snr_db;   /* in bw_hz */
    float cfo_hz;   /* sender minus receiver */
    float level_db; /* received power, dB relative to full scale */
    int sf;
} el_rx_info;

typedef void (*el_rx_cb)(void *user, const uint8_t *data, int len, const el_rx_info *info);

#define EL_RING (16 << EL_SF_MAX) /* samples; at least 12 symbols */
#define EL_TAPS 16
#define EL_PHASES 64

typedef struct {
    el_modem_cfg cfg;
    el_rx_cb cb;
    void *user;
    int sf, n, state;
    float trim_hz;
    /* sample store */
    el_iq8 ring[EL_RING];
    int64_t wr;
    /* tables */
    float taps[EL_PHASES][EL_TAPS];
    el_cf tw[EL_N_MAX / 2];
    el_cf ref[EL_N_MAX];
    /* work */
    el_cf mix[EL_N_MAX * 5 / 4 + EL_TAPS + 8];
    el_cf x[EL_N_MAX];
    float acc[2 * EL_N_MAX];
    /* sync */
    double pos;
    int steps, seen, quiet, fresh;
    float best;
    double best_pos;
    int best_bin;
    /* tracking and decoding */
    float cfo, drift;
    float slide; /* Hz per symbol, measured on the opening chirps */
    float slip; /* the sender's symbols come this many chips later each time than expected */
    int nsym, need, len;
    float llr[8][EL_SF_MAX];             /* header */
    float pay[EL_SPREAD * 5][EL_SF_MAX]; /* payload, five rows per block */
    uint8_t buf[EL_MAX_PAYLOAD + EL_CRC_LEN + 8];
    int nibbles;
    uint16_t hdr_pk[EL_HDR_SYMS];
    float hdr_hz[EL_HDR_SYMS];
    float sig, noise, power;
    float crc_cfo; /* frequency offset of the last packet with a good header but a bad CRC */
    /* counters */
    uint32_t n_detect, n_lock, n_header, n_ok, n_crc;
    uint16_t *dbg_sym; /* tests: receives raw symbol decisions */
} el_rx;

void el_rx_init(el_rx *r, const el_modem_cfg *c, int sf, el_rx_cb cb, void *user);
void el_rx_set_sf(el_rx *r, int sf); /* also abandons any packet in progress */
/* Tell the modem how far the receiver was retuned to follow the sender. */
void el_rx_set_trim(el_rx *r, float hz);
void el_rx_push(el_rx *r, const el_iq8 *s, int n);
int el_rx_busy(const el_rx *r); /* a packet is being received */

/* ---- shared pieces, exposed for tests ---- */
uint32_t el_crc32(const uint8_t *d, size_t n);
void el_soft_bits(const float *mag, int sf, float *llr);
int el_decode_header(float llr[8][EL_SF_MAX], int sf); /* length or -1 */
void el_decode_block(float llr[8][EL_SF_MAX], int sf, uint8_t *buf, int *nibbles);
int el_check_payload(uint8_t *buf, int len); /* unwhitens; 1 if intact */
void el_header_syms(int sf, int len, uint16_t *out);
int el_payload_syms(int sf, int len);
/* Where payload symbol s of nsym belongs: *row = 5 * block + place in the block, counted
 * from the first block of its group. Returns the blocks completed by it, or 0. */
int el_spread(int nsym, int s, int *row);
#ifdef __cplusplus
}
#endif
#endif
