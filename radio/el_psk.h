/* EXPERIMENT: phase-shift keying by steering the synthesiser's frequency.
 * A frequency offset f held for one 10 us setting turns the phase by f * 10 us:
 * 50 kHz is half a turn (BPSK), 25 kHz a quarter turn (QPSK). Each symbol is one
 * such turn followed by `slots - 1` settings of plain carrier. Amplitude is constant. */
#ifndef EL_PSK_H
#define EL_PSK_H
#include "el_chirp.h"
#include "../modem/el_psk_modem.h"

typedef struct {
    el_psk_tx *pkt;       /* a packet, or NULL for the test pattern */
    int slots, bits;      /* settings per symbol; 0 plain tone, 1 BPSK, 2 QPSK */
    int slot, left, sign;
    uint32_t lfsr, base, was;
    int32_t frac, err, quarter;
} el_psk;

/* Test pattern: x^9 + x^5 + 1, repeats every 511 bits. */
static inline int el_psk_bit(uint32_t *s) { int b = (int)((*s >> 8 ^ *s >> 4) & 1); *s = (*s << 1 | (uint32_t)b) & 511; return b; }

static inline void el_psk_start(el_psk *p, double centre_hz, int bits, int slots, int symbols)
{
    double w = (centre_hz * 4 / 3 / 40e6 - 32) * 65536;
    p->pkt = NULL; p->bits = bits; p->slots = slots; p->left = symbols; p->slot = 0; p->sign = 1; p->lfsr = 1; p->err = 0;
    p->base = (uint32_t)w; p->frac = (int32_t)((w - p->base) * (1 << EL_CHIRP_Q)); p->was = p->base;
    p->quarter = (int32_t)(0.25 * EL_CHIRP_RATE / EL_SDM_HZ * (1 << EL_CHIRP_Q) + 0.5);
}
static inline int el_psk_done(const el_psk *p) { return p->left <= 0; }
static inline uint32_t el_psk_next(el_psk *p)
{
    int turn = 0; /* quarter turns */
    if (p->slot == 0) {
        if (p->pkt) { turn = el_psk_tx_turn(p->pkt); if (turn < -2) turn = 0; }
        else if (p->bits == 1) turn = 2 * el_psk_bit(&p->lfsr);
        /* Gray code: 00 none, 01 +1/4, 11 half, 10 -1/4 */
        else if (p->bits == 2) { int a = el_psk_bit(&p->lfsr), b = el_psk_bit(&p->lfsr); turn = a ? (b ? 2 : -1) : b; }
        if (turn == 2) { turn *= p->sign; p->sign = -p->sign; } /* so that the average stays put */
    }
    int32_t want = turn * p->quarter + p->frac + p->err;
    int32_t d = (want + (1 << (EL_CHIRP_Q - 1))) >> EL_CHIRP_Q;
    p->err = want - d * (1 << EL_CHIRP_Q);
    if (++p->slot == p->slots) { p->slot = 0; p->left--; }
    return p->base + (uint32_t)d;
}
#endif
