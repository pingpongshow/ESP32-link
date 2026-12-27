/* Error correction, interleaving, whitening and the transmit side. */
#include "el_modem.h"
#include <string.h>
#include <math.h>

#define FORMAT 2 /* 1 sent each block on its own */

void el_modem_default(el_modem_cfg *c)
{
    c->bw_hz = 200e3f; c->fs_rx_hz = 250e3f; c->fc_hz = 2440e6f; c->max_cfo_hz = 75e3f;
}

uint32_t el_crc32(const uint8_t *d, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *d++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

static uint8_t crc8(const uint8_t *d, int n)
{
    uint8_t c = 0x5A;
    while (n--) {
        c ^= *d++;
        for (int k = 0; k < 8; k++) c = (uint8_t)((c << 1) ^ ((c & 0x80) ? 0x07 : 0));
    }
    return c;
}

static void whiten(uint8_t *d, int n)
{
    uint16_t s = 0x1FF;
    for (int i = 0; i < n; i++) {
        uint8_t w = 0;
        for (int k = 0; k < 8; k++) {
            w = (uint8_t)((w << 1) | (s & 1));
            s = (uint16_t)((s >> 1) | ((((s >> 5) ^ s) & 1) << 8));
        }
        d[i] ^= w;
    }
}

static int parity(unsigned v) { v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return v & 1; }

/* Extended Hamming (8,4), minimum distance 4. */
static uint8_t ham8(int d)
{
    return (uint8_t)(d | parity(d & 0x7) << 4 | parity(d & 0xB) << 5 |
                     parity(d & 0xD) << 6 | parity(d & 0xE) << 7);
}

static unsigned ungray(unsigned g) { for (unsigned s = g >> 1; s; s >>= 1) g ^= s; return g; }

/* Codeword i puts its bit j in symbol j, so each symbol holds one bit of each. */
static void interleave(const uint8_t *cw, int sf, int cr, uint16_t *out)
{
    for (int j = 0; j < cr; j++) {
        unsigned w = 0;
        for (int i = 0; i < sf; i++) w |= (unsigned)((cw[i] >> j) & 1) << ((i + j) % sf);
        out[j] = (uint16_t)ungray(w);
    }
}

int el_payload_syms(int sf, int len)
{
    int nib = 2 * (len + EL_CRC_LEN);
    return (nib + sf - 1) / sf * 5;
}

int el_spread(int nsym, int s, int *row)
{
    /* groups of nearly equal size, so that no small one is left at the end */
    int blocks = nsym / 5, groups = (blocks + EL_SPREAD - 1) / EL_SPREAD, b = s / 5;
    int g = (b * groups + groups - 1) / blocks;
    while (g > 0 && g * blocks / groups > b) g--;
    while ((g + 1) * blocks / groups <= b) g++;
    int first = g * blocks / groups, size = (g + 1) * blocks / groups - first;
    s -= 5 * first;
    *row = s % size * 5 + s / size;
    return s == 5 * size - 1 ? size : 0;
}

void el_header_syms(int sf, int len, uint16_t *out)
{
    uint8_t cw[EL_TX_SF_MAX], h[2] = { (uint8_t)len, FORMAT };
    uint8_t hc = crc8(h, 2);
    int hn[5] = { h[0] & 15, h[0] >> 4, h[1] & 15, hc & 15, hc >> 4 };
    for (int i = 0; i < sf; i++) cw[i] = ham8(i < 5 ? hn[i] : 0x5);
    interleave(cw, sf, 8, out);
}

int el_tx_start(el_tx *t, const el_modem_cfg *c, int sf, const uint8_t *data, int len)
{
    uint8_t cw[EL_TX_SF_MAX], b[EL_MAX_PAYLOAD + EL_CRC_LEN];
    if (sf < EL_SF_MIN || sf > EL_TX_SF_MAX || len < 0 || len > EL_MAX_PAYLOAD) return -1;
    memset(t, 0, sizeof *t);
    t->cfg = *c; t->sf = sf;

    el_header_syms(sf, len, t->sym);
    t->nsym = EL_HDR_SYMS;

    memcpy(b, data, (size_t)len);
    uint32_t crc = el_crc32(data, (size_t)len);
    for (int i = 0; i < 4; i++) b[len + i] = (uint8_t)(crc >> (8 * i));
    int n = len + EL_CRC_LEN;
    whiten(b, n);
    uint16_t block[EL_SPREAD * 5];
    int all = el_payload_syms(sf, len), s = 0, made = 0, row;
    for (int k = 0; k < 2 * n; k += sf) {
        for (int i = 0; i < sf; i++) {
            int q = k + i, v = q < 2 * n ? (b[q / 2] >> (4 * (q & 1))) & 15 : 0x5;
            cw[i] = (uint8_t)(v | parity((unsigned)v) << 4);
        }
        interleave(cw, sf, 5, block + made); made += 5;
        int size, e = s; /* send the group once it is complete */
        while (!(size = el_spread(all, e, &row))) e++;
        if (made < 5 * size) continue;
        for (; s <= e; s++) { el_spread(all, s, &row); t->sym[t->nsym++] = block[row]; }
        made = 0;
    }
    t->total = EL_PREAMBLE + 5 + t->nsym;
    return 0;
}

int el_tx_done(const el_tx *t) { return t->idx >= t->total; }

double el_tx_advance(el_tx *t, double chips)
{
    double ph = 0, n = 1 << t->sf;
    while (chips > 1e-9 && t->idx < t->total) {
        int k = t->idx - EL_PREAMBLE, down = k >= 2 && k < 5;
        double left = n - t->pos, s = 0, d;
        if (k == 0) s = n * 3 / 8;
        else if (k == 1) s = n * 5 / 8;
        else if (k >= 5) s = t->sym[k - 5];
        double p = t->pos + s;
        if (p >= n) p -= n;
        d = chips < left ? chips : left;
        if (!down && n - p < d) d = n - p; /* frequency wraps here */
        ph += down ? d * (0.5 - (t->pos + d / 2) / n) : d * ((p + d / 2) / n - 0.5);
        t->pos += d; chips -= d;
        if (t->pos >= n - 1e-9) { t->pos = 0; t->idx++; }
    }
    return ph;
}

double el_fm_next(el_fm *f, el_tx *t)
{
    double want = el_tx_advance(t, t->cfg.bw_hz / f->rec_hz) + f->err;
    double hz = want * f->rec_hz;
    if (f->step_hz > 0) hz = floor(hz / f->step_hz + 0.5) * f->step_hz;
    f->err = want - hz / f->rec_hz;
    return hz;
}

float el_airtime_ms(const el_modem_cfg *c, int sf, int len)
{
    int n = EL_PREAMBLE + 5 + EL_HDR_SYMS + el_payload_syms(sf, len);
    return 1e3f * (float)n * (float)(1 << sf) / c->bw_hz;
}

/* ---- decoding ---- */

void el_soft_bits(const float *mag, int sf, float *llr)
{
    float m1[EL_SF_MAX] = {0}, m0[EL_SF_MAX] = {0};
    int n = 1 << sf;
    for (int k = 0; k < n; k++) {
        unsigned g = (unsigned)(k ^ (k >> 1));
        float m = mag[k];
        for (int b = 0; b < sf; b++, g >>= 1) {
            float *p = (g & 1) ? &m1[b] : &m0[b];
            if (m > *p) *p = m;
        }
    }
    for (int b = 0; b < sf; b++) llr[b] = m1[b] - m0[b];
}

int el_decode_header(float llr[8][EL_SF_MAX], int sf)
{
    int nib[5];
    for (int i = 0; i < 5; i++) {
        float best = -1e30f;
        for (int d = 0; d < 16; d++) {
            uint8_t w = ham8(d);
            float s = 0;
            for (int j = 0; j < 8; j++) { float l = llr[j][(i + j) % sf]; s += (w >> j & 1) ? l : -l; }
            if (s > best) { best = s; nib[i] = d; }
        }
    }
    uint8_t h[2] = { (uint8_t)(nib[0] | nib[1] << 4), (uint8_t)nib[2] };
    if (h[1] != FORMAT || crc8(h, 2) != (nib[3] | nib[4] << 4)) return -1;
    return h[0];
}

void el_decode_block(float llr[8][EL_SF_MAX], int sf, uint8_t *buf, int *nibbles)
{
    for (int i = 0; i < sf; i++) {
        int w = 0, weak = 0;
        float lo = 1e30f;
        for (int j = 0; j < 5; j++) {
            float l = llr[j][(i + j) % sf];
            if (l > 0) w |= 1 << j;
            if (fabsf(l) < lo) { lo = fabsf(l); weak = j; }
        }
        if (parity((unsigned)w)) w ^= 1 << weak; /* flip the least certain bit */
        int q = (*nibbles)++;
        if (q / 2 >= EL_MAX_PAYLOAD + EL_CRC_LEN) continue;
        if (q & 1) buf[q / 2] |= (uint8_t)((w & 15) << 4); else buf[q / 2] = (uint8_t)(w & 15);
    }
}

int el_check_payload(uint8_t *b, int len)
{
    whiten(b, len + EL_CRC_LEN);
    uint32_t c = 0;
    for (int i = 0; i < 4; i++) c |= (uint32_t)b[len + i] << (8 * i);
    return c == el_crc32(b, (size_t)len);
}
