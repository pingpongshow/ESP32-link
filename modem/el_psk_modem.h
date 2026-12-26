/* EXPERIMENT: BPSK and QPSK packets, 50,000 symbols a second. Plain C99, no
 * allocation, no ESP32 calls. Constant amplitude: each symbol turns the carrier's
 * phase during its first 10 us and holds it for the next 10 us.
 *
 * Frame: 32 symbols of plain carrier | 32 sync | 24 header | payload, CRC-32, check bytes
 * Sync and header are BPSK. The data is in the turns, so the receiver never needs
 * to know the carrier's true phase. Reed-Solomon check bytes repair the short bursts of
 * interference; the header has none. */
#ifndef EL_PSK_MODEM_H
#define EL_PSK_MODEM_H
#include "el_modem.h"
#include "el_rs.h"
#ifdef __cplusplus
extern "C" {
#endif
#define EL_PSK_BAUD 50000
#define EL_PSK_SPS 5 /* samples a symbol at 250 kS/s */
#define EL_PSK_TONE 32
#define EL_PSK_SYNC 32
#define EL_PSK_HDR 24
#define EL_PSK_BODY EL_RS_LEN(EL_MAX_PAYLOAD + EL_CRC_LEN)

typedef struct {
    int bits, len, total, idx;  /* bits a symbol: 1 or 2 */
    uint8_t hdr[3], body[EL_PSK_BODY];
} el_psk_tx;
int el_psk_tx_start(el_psk_tx *t, int bits, const uint8_t *data, int len);
int el_psk_tx_turn(el_psk_tx *t); /* next symbol in quarter turns, -1 to 2; -9 at the end */
float el_psk_airtime_ms(int bits, int len);

#define EL_PSK_RING 2048
#define EL_PSK_WIN 100 /* samples of plain carrier needed to notice a packet */
typedef struct {
    el_rx_cb cb; void *user;
    el_iq8 ring[EL_PSK_RING];
    uint32_t wr, at, stop;      /* samples written, next to look at, end of the sync search */
    int state;
    int32_t cr, ci, en, mi, mq; /* running sums over the window */
    float hz;                   /* carrier offset */
    el_cf dc;                   /* the receiver's own steady output, in a held value */
    el_cf y[8], d[256]; float e[256], sum; /* sync search: held values, turns, energy */
    float m1, m2, best, frac; uint32_t best_at; int peak;
    el_cf rot, step, per;       /* removes the carrier: phase now, a sample, a symbol */
    el_cf ref; float slope;     /* carrier phase now, and its change a symbol */
    int last, nsym, nbits, bits, len, need;
    uint32_t word;
    uint8_t buf[EL_PSK_BODY];
    float err, amp;
    uint32_t n_detect, n_lock, n_header, n_ok, n_crc, n_fixed;
} el_psk_rx;
void el_psk_rx_init(el_psk_rx *r, el_rx_cb cb, void *user);
void el_psk_rx_reset(el_psk_rx *r);
void el_psk_rx_push(el_psk_rx *r, const el_iq8 *s, int n);
int el_psk_rx_busy(const el_psk_rx *r);
#ifdef __cplusplus
}
#endif
#endif
