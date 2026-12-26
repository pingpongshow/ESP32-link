/* Turns a packet into synthesiser settings, live, in whole-number arithmetic.
 * 200 kHz chirps, 100,000 settings a second (two chips each), 40 MHz crystal.
 * Same signal as el_fm_next(), but fast enough for an ESP32 and with no storage. */
#ifndef EL_CHIRP_H
#define EL_CHIRP_H
#include "../modem/el_modem.h"

#define EL_CHIRP_RATE 100000
#define EL_SDM_HZ (40e6 * 0.75 / 65536) /* one step, 457.76 Hz */
#define EL_CHIRP_Q 20

typedef struct {
    const el_tx *t;
    int idx, c, s, down, n;
    int32_t k, frac, err;
    int32_t glitch;   /* phase cost of one step of error during one byte write */
    uint32_t base, was;
} el_chirp;

/* The two low bytes are written one after the other. Going through this middle low
 * byte makes the errors before and after the high byte cancel. */
static inline int el_chirp_mid(uint32_t from, uint32_t to)
{
    int m = (int)to - 128 * (int)((from >> 8) + (to >> 8));
    return m < 0 ? 0 : m > 255 ? 255 : m;
}

static inline void el_chirp_symbol(el_chirp *g)
{
    int k = g->idx - EL_PREAMBLE;
    g->c = 0;
    g->down = k >= 2 && k < 5;
    g->s = k == 0 ? g->n * 3 / 8 : k == 1 ? g->n * 5 / 8 : k >= 5 && g->idx < g->t->total ? g->t->sym[k - 5] : 0;
}

/* write_us: time for one byte write, 0 to ignore the byte-crossing error */
static inline void el_chirp_start(el_chirp *g, const el_tx *t, double centre_hz, double write_us)
{
    double w = (centre_hz * 4 / 3 / 40e6 - 32) * 65536;
    g->t = t; g->idx = 0; g->n = 1 << t->sf; g->err = 0;
    g->k = (int32_t)(200e3 / EL_SDM_HZ / (2 * g->n) * (1 << EL_CHIRP_Q) + 0.5);
    g->base = (uint32_t)w; g->frac = (int32_t)((w - g->base) * (1 << EL_CHIRP_Q));
    g->glitch = (int32_t)(write_us * 1e-6 * EL_CHIRP_RATE * (1 << EL_CHIRP_Q) + 0.5);
    g->was = g->base;
    el_chirp_symbol(g);
}

static inline int el_chirp_done(const el_chirp *g) { return g->idx >= g->t->total; }

static inline uint32_t el_chirp_next(el_chirp *g)
{
    int n = g->n, a, b;
    if (g->down) { a = n - 1 - g->c; b = a - 1; }
    else { a = (g->c + g->s) & (n - 1); b = (a + 1) & (n - 1); }
    int32_t want = (a + b + 1 - n) * g->k + g->frac + g->err;
    int32_t d = (want + (1 << (EL_CHIRP_Q - 1))) >> EL_CHIRP_Q;
    uint32_t w = g->base + (uint32_t)d;
    g->err = want - d * (1 << EL_CHIRP_Q);
    if (w >> 8 != g->was >> 8) {
        int m = el_chirp_mid(g->was, w);
        g->err -= ((int)((g->was & ~255u) + (w & ~255u)) + 2 * m - 2 * (int)w) * g->glitch;
    }
    g->was = w;
    g->c += 2;
    if (g->c >= n) { g->idx++; el_chirp_symbol(g); }
    return w;
}
#endif
