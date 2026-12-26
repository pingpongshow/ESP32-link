#include "el_psk_modem.h"
#include <math.h>
#include <string.h>
#define PI2 6.2831853f
#define FS 250e3f
#define SYNC_WORD 0x1ACFFC1Du /* CCSDS marker: low correlation with shifts of itself */
enum { SEARCH, SYNC, DATA };

static uint8_t crc8(const uint8_t *d, int n)
{ uint8_t c = 0x5a; while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = (uint8_t)(c & 128 ? c << 1 ^ 7 : c << 1); } return c; }
static void whiten(uint8_t *d, int n)
{ uint32_t s = 0x1ff; for (int i = 0; i < n * 8; i++) { d[i / 8] ^= (uint8_t)((s & 1) << (7 - i % 8)); s = s >> 1 | ((s ^ s >> 4) & 1) << 8; } }
/* Gray code: 00 none, 01 a quarter, 11 half, 10 minus a quarter. */
static const int8_t TURN[4] = { 0, 1, -1, 2 };
static const uint8_t PAIR[4] = { 0, 1, 3, 2 };

/* ---- transmit ---- */
int el_psk_tx_start(el_psk_tx *t, int bits, const uint8_t *data, int len)
{
    if (len < 1 || len > EL_MAX_PAYLOAD || (bits != 1 && bits != 2)) return -1;
    t->bits = bits; t->len = len; t->idx = 0;
    t->hdr[0] = (uint8_t)len; t->hdr[1] = (uint8_t)(bits == 2 ? 0x5A : 0xA5); t->hdr[2] = crc8(t->hdr, 2);
    memcpy(t->body, data, (size_t)len);
    uint32_t c = el_crc32(data, (size_t)len);
    for (int i = 0; i < 4; i++) t->body[len + i] = (uint8_t)(c >> 8 * i);
    el_rs_encode(t->body, len + 4);
    whiten(t->body, EL_RS_LEN(len + 4));
    t->total = EL_PSK_TONE + EL_PSK_SYNC + EL_PSK_HDR + EL_RS_LEN(len + 4) * 8 / bits;
    return 0;
}
int el_psk_tx_turn(el_psk_tx *t)
{
    int i = t->idx++;
    if (i >= t->total) return -9;
    if ((i -= EL_PSK_TONE) < 0) return 0;
    if (i < EL_PSK_SYNC) return (int)(SYNC_WORD >> (31 - i) & 1) * 2;
    if ((i -= EL_PSK_SYNC) < EL_PSK_HDR) return (t->hdr[i / 8] >> (7 - i % 8) & 1) * 2;
    i = (i - EL_PSK_HDR) * t->bits;
    int b = t->body[i / 8] >> (8 - t->bits - i % 8);
    return t->bits == 1 ? (b & 1) * 2 : TURN[b & 3];
}
float el_psk_airtime_ms(int bits, int len)
{ return (float)(EL_PSK_TONE + EL_PSK_SYNC + EL_PSK_HDR + EL_RS_LEN(len + 4) * 8 / bits) * 1000.f / EL_PSK_BAUD; }

/* ---- receive ---- */
static inline el_cf mul(el_cf a, el_cf b) { el_cf c = { a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; return c; }
static inline el_cf mulc(el_cf a, el_cf b) { el_cf c = { a.re * b.re + a.im * b.im, a.im * b.re - a.re * b.im }; return c; }
static inline el_cf turn(float a) { el_cf c = { cosf(a), sinf(a) }; return c; }
#define S(k) (&r->ring[(k) & (EL_PSK_RING - 1)])

static void search_from(el_psk_rx *r, uint32_t at)
{ r->state = SEARCH; r->at = at; r->cr = r->ci = r->en = r->mi = r->mq = 0; r->nsym = 0; }
void el_psk_rx_reset(el_psk_rx *r) { search_from(r, r->wr); }
void el_psk_rx_init(el_psk_rx *r, el_rx_cb cb, void *user)
{ el_rs_init(); memset(r, 0, sizeof *r); r->cb = cb; r->user = user; }
int el_psk_rx_busy(const el_psk_rx *r) { return r->state != SEARCH; }

/* Plain carrier turns by the same angle every sample. The receiver's own output has a
 * steady part that does too, by nothing, so the average is taken out first: a carrier
 * within about 2 kHz of the centre is missed. nsym counts samples summed. */
static void search(el_psk_rx *r)
{
    uint32_t k = r->at++;
    el_iq8 a = *S(k), b = *S(k - 1);
    r->cr += a.i * b.i + a.q * b.q; r->ci += a.q * b.i - a.i * b.q; r->en += a.i * a.i + a.q * a.q; r->mi += a.i; r->mq += a.q;
    if (r->nsym < EL_PSK_WIN) { r->nsym++; return; }
    a = *S(k - EL_PSK_WIN); b = *S(k - EL_PSK_WIN - 1);
    r->cr -= a.i * b.i + a.q * b.q; r->ci -= a.q * b.i - a.i * b.q; r->en -= a.i * a.i + a.q * a.q; r->mi -= a.i; r->mq -= a.q;
    float mi = (float)r->mi, mq = (float)r->mq, dc = (mi * mi + mq * mq) * (1.f / EL_PSK_WIN);
    float c = (float)r->cr - dc, d = (float)r->ci, e = (float)r->en - dc;
    if (e < EL_PSK_WIN * 16 || c * c + d * d < 0.36f * e * e) return;
    r->n_detect++;
    r->hz = atan2f(d, c) / PI2 * FS;
    r->step = turn(PI2 * r->hz / FS); r->per = turn(PI2 * r->hz / FS * EL_PSK_SPS);
    r->state = SYNC; r->best = r->m1 = r->m2 = r->sum = 0; r->peak = 0;
    memset(r->y, 0, sizeof r->y); memset(r->e, 0, sizeof r->e);
    /* The sync word starts within 40 symbols, and must then be seen whole. */
    r->at = k; r->stop = k + (EL_PSK_TONE + 8 + EL_PSK_SYNC) * EL_PSK_SPS;
}

/* The held part of the symbol starting at sample k + f, carrier removed. */
static el_cf held(const el_psk_rx *r, uint32_t k, float f)
{
    el_cf y = { 0, 0 }, w = { 1, 0 };
    for (int j = 0; j < 3; j++) {
        const el_iq8 *a = S(k + (uint32_t)j), *b = S(k + (uint32_t)j + 1);
        el_cf v = { a->i + f * (float)(b->i - a->i), a->q + f * (float)(b->q - a->q) };
        v = mulc(v, w); y.re += v.re; y.im += v.im; w = mul(w, r->step);
    }
    return y;
}

static void sync(el_psk_rx *r)
{
    enum { SPAN = (EL_PSK_SYNC - 1) * EL_PSK_SPS };
    uint32_t k = r->at++;
    el_cf y = held(r, k, 0), c = { 0, 0 };
    r->d[k & 255] = mulc(mulc(y, r->y[(k - EL_PSK_SPS) & 7]), r->per);
    r->y[k & 7] = y;
    float e = y.re * y.re + y.im * y.im;
    r->e[k & 255] = e;
    r->sum += e - r->e[(k - SPAN - EL_PSK_SPS) & 255];
    if ((int32_t)(k - (r->stop - (EL_PSK_TONE + 8 + EL_PSK_SYNC) * EL_PSK_SPS)) >= SPAN + EL_PSK_SPS) {
        uint32_t q = k - SPAN;
        for (int j = 0; j < EL_PSK_SYNC; j++, q += EL_PSK_SPS) {
            const el_cf *v = &r->d[q & 255];
            if (SYNC_WORD >> (31 - j) & 1) { c.re -= v->re; c.im -= v->im; } else { c.re += v->re; c.im += v->im; }
        }
        /* Its size only: the angle is the error of the first carrier estimate, which can
         * be 10 kHz while the sender's tone settles. */
        float m = sqrtf(c.re * c.re + c.im * c.im) * EL_PSK_SPS / (r->sum + 1e-9f);
        if (r->peak) { /* the value after the best one: place the peak between samples */
            float t = 0.5f * (m - r->m2) / (2 * r->best - m - r->m2 + 1e-6f);
            r->frac = t > 0.5f ? 0.5f : t < -0.5f ? -0.5f : t; r->peak = 0;
        }
        if (m > r->best) { r->best = m; r->best_at = k - SPAN; r->slope = atan2f(c.im, c.re); r->m2 = r->m1; r->peak = 1; }
        r->m1 = m;
    }
    /* Once found, nothing better comes later than a symbol after it. */
    if (r->at != r->stop && !(r->best > 0.55f && k - SPAN - r->best_at >= EL_PSK_SPS)) return;
    if (r->best < 0.55f) { search_from(r, r->at); return; }
    if (r->frac < 0) { r->frac += 1; r->best_at--; }
    r->n_lock++;
    /* Better carrier estimate, then its phase at the end of the sync word. */
    r->hz += r->slope / PI2 * EL_PSK_BAUD; r->slope = 0;
    r->step = turn(PI2 * r->hz / FS); r->per = turn(PI2 * r->hz / FS * EL_PSK_SPS);
    el_cf w = { 1, 0 }, sy = { 0, 0 }, st = { 0, 0 }, sg = { 0, 0 }, half[2] = { { 0, 0 }, { 0, 0 } };
    int s = 0;
    for (int j = 0; j < EL_PSK_SYNC; j++) {
        s ^= (int)(SYNC_WORD >> (31 - j) & 1);
        el_cf y = held(r, r->best_at + (uint32_t)(j * EL_PSK_SPS), r->frac), p = w;
        if (s) { p.re = -p.re; p.im = -p.im; }
        sy.re += y.re; sy.im += y.im; sg.re += p.re; sg.im += p.im;
        y = mulc(y, w);
        el_cf *g = &half[j / (EL_PSK_SYNC / 2)];
        if (s) { y.re = -y.re; y.im = -y.im; }
        g->re += y.re; g->im += y.im; st.re += y.re; st.im += y.im;
        w = mul(w, r->per);
    }
    /* Each held value is carrier plus a constant; least squares for the constant. Not
     * done earlier, because the driver's level control settles as a packet starts. */
    const float N = EL_PSK_SYNC;
    st = mul(st, sg);
    float q = N * (1 - (sg.re * sg.re + sg.im * sg.im) / (N * N)) + 1e-3f;
    r->dc.re = (sy.re - st.re / N) / q; r->dc.im = (sy.im - st.im / N) / q;
    el_cf d = mulc(half[1], half[0]);
    r->slope = atan2f(d.im, d.re) / (EL_PSK_SYNC / 2);
    r->ref = turn(atan2f(half[1].im, half[1].re) + r->slope * (EL_PSK_SYNC / 4 + 0.5f));
    r->amp = sqrtf(half[1].re * half[1].re + half[1].im * half[1].im) / (EL_PSK_SYNC / 2);
    r->rot = w;
    r->last = s * 2; r->nsym = 0; r->nbits = 0; r->bits = 1; r->need = EL_PSK_HDR; r->len = 0; r->err = 0;
    r->at = r->best_at + EL_PSK_SYNC * EL_PSK_SPS;
    r->state = DATA;
}

static void data(el_psk_rx *r)
{
    static const el_cf Q[4] = { { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 } };
    el_cf y = held(r, r->at, r->frac);
    y.re -= r->dc.re; y.im -= r->dc.im;
    y = mulc(mulc(y, r->rot), r->ref);
    r->at += EL_PSK_SPS; r->rot = mul(r->rot, r->per);
    int a;
    if (r->bits == 1) a = y.re < 0 ? 2 : 0;
    else a = fabsf(y.re) > fabsf(y.im) ? (y.re < 0 ? 2 : 0) : (y.im < 0 ? 3 : 1);
    y = mulc(y, Q[a]); /* now near the positive real axis */
    float g = 1.f / (r->amp + 1e-9f), e = y.im * g;
    e = e > 0.5f ? 0.5f : e < -0.5f ? -0.5f : e;
    float dr = y.re * g - 1, di = y.im * g;
    r->err += dr * dr + di * di;
    r->amp += 0.03f * (y.re - r->amp);
    /* Follow the carrier. */
    r->slope += 0.006f * e;
    float v = r->slope + 0.12f * e; /* small, so a short series will do */
    el_cf tn = { 1 - 0.5f * v * v, v };
    r->ref = mul(r->ref, tn);
    if (!(r->nsym & 15)) {
        float n1 = 1.5f - 0.5f * (r->ref.re * r->ref.re + r->ref.im * r->ref.im), n2 = 1.5f - 0.5f * (r->rot.re * r->rot.re + r->rot.im * r->rot.im);
        r->ref.re *= n1; r->ref.im *= n1; r->rot.re *= n2; r->rot.im *= n2;
    }
    int t = (a - r->last) & 3;
    r->last = a; r->nsym++;
    if (r->bits == 1) r->word = r->word << 1 | (uint32_t)(t >> 1); else r->word = r->word << 2 | PAIR[t];
    r->nbits += r->bits;
    if (r->len) {
        if (!(r->nbits & 7)) r->buf[r->nbits / 8 - 1] = (uint8_t)r->word;
        if (r->nbits < r->need) return;
        whiten(r->buf, EL_RS_LEN(r->len + 4));
        int fixed = el_rs_decode(r->buf, r->len + 4);
        if (fixed > 0) r->n_fixed += (uint32_t)fixed;
        const uint8_t *b = r->buf + r->len;
        int ok = fixed >= 0 && el_crc32(r->buf, (size_t)r->len) == (b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24);
        el_rx_info in;
        in.snr_db = -10 * log10f(r->err / (float)r->nsym + 1e-9f) - 3.8f; /* three samples of 250 kHz, to 200 kHz */
        in.cfo_hz = r->hz + r->slope / PI2 * EL_PSK_BAUD; in.sf = r->bits;
        in.level_db = 20 * log10f(r->amp / 381.f + 1e-9f);
        search_from(r, r->at);
        if (ok) { r->n_ok++; if (r->cb) r->cb(r->user, r->buf, r->len, &in); } else r->n_crc++;
    } else if (r->nbits == EL_PSK_HDR) {
        uint8_t h[3] = { (uint8_t)(r->word >> 16), (uint8_t)(r->word >> 8), (uint8_t)r->word };
        if (crc8(h, 2) != h[2] || !h[0] || (h[1] != 0x5A && h[1] != 0xA5)) { search_from(r, r->at); return; }
        r->n_header++;
        r->len = h[0]; r->bits = h[1] == 0x5A ? 2 : 1; r->nbits = 0; r->need = EL_RS_LEN(r->len + 4) * 8;
    }
}

void el_psk_rx_push(el_psk_rx *r, const el_iq8 *s, int n)
{
    while (n > 0) {
        int c = n > 256 ? 256 : n;
        for (int i = 0; i < c; i++) *S(r->wr + (uint32_t)i) = s[i];
        r->wr += (uint32_t)c; s += c; n -= c;
        for (;;) {
            uint32_t need = r->state == SEARCH ? 1 : r->state == SYNC ? 4 : EL_PSK_SPS;
            if ((int32_t)(r->wr - r->at - need) < 0) break;
            if (r->state == SEARCH) search(r); else if (r->state == SYNC) sync(r); else data(r);
        }
    }
}
