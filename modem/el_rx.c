/* Chirp receiver.
 *
 * SEARCH  look for repeated upchirps at any frequency error or timing
 * SYNC    line up on them and look for the downchirps
 * LOCK    test the possible alignments, then refine frequency and timing
 * DATA    decode symbols, following slow frequency drift
 *
 * With frequency error c and delay t (in bins/chips), an upchirp peaks at bin
 * c-t and a downchirp at c+t. Having both separates the two. */
#include "el_modem.h"
#include <math.h>
#include <string.h>

enum { SEARCH, SYNC, LOCK, DATA };
#define TWO_PI 6.28318530717958648f
/* tracking loop: symbols at fast gain, fast gain, slow gain */
#define TRK_N 12
#define TRK_A 0.5f
#define TRK_B 0.2f
/* timing loop: how much of each symbol's timing error to correct, and to learn from */
#define TIME_A 0.3f
#define TIME_B 0.04f
#define MAX_PPM 100.f /* clock error beyond what the frequency error tells; crystals are within 40 */
#define DOWN_MIN 20.f
#define LOCK_MIN 32.f

static float e2(el_cf a) { return a.re * a.re + a.im * a.im; }
static el_cf mul(el_cf a, el_cf b)
{ el_cf r = { a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; return r; }
static el_cf mulc(el_cf a, el_cf b) /* a * conj(b) */
{ el_cf r = { a.re * b.re + a.im * b.im, a.im * b.re - a.re * b.im }; return r; }

static void fft(el_rx *r, el_cf *x)
{
    int n = r->n;
    for (int i = 1, j = 0; i < n; i++) {
        int b = n >> 1;
        for (; j & b; b >>= 1) j ^= b;
        j ^= b;
        if (i < j) { el_cf t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int i = 0; i < n; i += 2) {
        el_cf a = x[i], b = x[i + 1];
        x[i].re = a.re + b.re; x[i].im = a.im + b.im;
        x[i + 1].re = a.re - b.re; x[i + 1].im = a.im - b.im;
    }
    for (int h = 2; h < n; h <<= 1) {
        int st = n / (2 * h);
        for (int k = 0; k < h; k++) {
            el_cf w = r->tw[k * st];
            for (int i = k; i < n; i += 2 * h) {
                el_cf b = mul(x[i + h], w), a = x[i];
                x[i].re = a.re + b.re; x[i].im = a.im + b.im;
                x[i + h].re = a.re - b.re; x[i + h].im = a.im - b.im;
            }
        }
    }
}

static double i0(double x)
{
    double s = 1, t = 1;
    for (int k = 1; k < 20; k++) { t *= (x / 2 / k) * (x / 2 / k); s += t; }
    return s;
}

/* samples per chip, allowing for the sender's clock error */
static double step_of(const el_rx *r, float cfo)
{ return r->cfg.fs_rx_hz / r->cfg.bw_hz * (1.0 - (cfo + r->trim_hz) / r->cfg.fc_hz); }

/* Remove frequency error, then resample one symbol to one sample per chip. */
static float take(el_rx *r, double pos, float cfo)
{
    int n = r->n;
    float step = (float)step_of(r, cfo);
    int64_t i0 = (int64_t)floor(pos);
    float fr = (float)(pos - (double)i0);
    int64_t base = i0 - (EL_TAPS / 2 - 1);
    int m = (int)((float)n * step) + EL_TAPS + 2;
    float a = -TWO_PI * cfo / r->cfg.fs_rx_hz, etot = 0;
    el_cf w = { 1, 0 }, dw = { cosf(a), sinf(a) };
    for (int i = 0; i < m; i++) {
        el_iq8 s = r->ring[(base + i) & (EL_RING - 1)];
        el_cf v = { s.i, s.q };
        r->mix[i] = mul(v, w);
        w = mul(w, dw);
        if ((i & 255) == 255) { float g = 1.5f - 0.5f * e2(w); w.re *= g; w.im *= g; }
    }
    for (int k = 0; k < n; k++) {
        float t = fr + (float)k * step;
        int it = (int)t, ph = (int)((t - (float)it) * EL_PHASES + 0.5f);
        if (ph == EL_PHASES) { ph = 0; it++; }
        const float *h = r->taps[ph];
        const el_cf *s = r->mix + it;
        float re = 0, im = 0;
        for (int j = 0; j < EL_TAPS; j++) { re += h[j] * s[j].re; im += h[j] * s[j].im; }
        r->x[k].re = re; r->x[k].im = im;
        etot += re * re + im * im;
    }
    return etot;
}

/* Energy at whole and half bins; returns the mean over whole bins. */
static float half_bins(const el_rx *r, float *out, float keep)
{
    int n = r->n;
    float sum = 0;
    for (int k = 0; k < n; k++) sum += e2(r->x[k]);
    float g = (float)n / (sum + 1e-9f);
    for (int k = 0; k < n; k++) {
        el_cf a = r->x[k], b = r->x[(k + 1) & (n - 1)], d = { a.re - b.re, a.im - b.im };
        out[2 * k] = keep * out[2 * k] + g * e2(a);
        out[2 * k + 1] = keep * out[2 * k + 1] + g * 0.5f * e2(d);
    }
    return sum / (float)n;
}

/* One DFT bin of the dechirped symbol, without a full FFT. */
static el_cf one_bin(const el_rx *r, int down, int bin)
{
    int n = r->n, h = n / 2, p = 0;
    el_cf s = { 0, 0 };
    bin &= n - 1;
    for (int k = 0; k < n; k++) {
        el_cf v = down ? mul(r->x[k], r->ref[k]) : mulc(r->x[k], r->ref[k]);
        el_cf w = r->tw[p & (h - 1)];
        v = mul(v, w);
        if (p & h) { s.re -= v.re; s.im -= v.im; } else { s.re += v.re; s.im += v.im; }
        p = (p + bin) & (n - 1);
    }
    return s;
}

/* Strongest energy within a bin either side, in half-bin steps. */
static float near_bin(const el_rx *r, int down, int bin)
{
    el_cf a = one_bin(r, down, bin - 1), b = one_bin(r, down, bin), c = one_bin(r, down, bin + 1);
    el_cf ab = { a.re - b.re, a.im - b.im }, bc = { b.re - c.re, b.im - c.im };
    float m = e2(b), v[4] = { e2(a), e2(c), 0.5f * e2(ab), 0.5f * e2(bc) };
    for (int i = 0; i < 4; i++) if (v[i] > m) m = v[i];
    return m;
}

static void restart(el_rx *r)
{
    r->state = SEARCH; r->steps = r->fresh = 0;
    memset(r->acc, 0, sizeof(float) * 2 * (size_t)r->n);
}

void el_rx_set_sf(el_rx *r, int sf)
{
    int n = 1 << sf;
    r->sf = sf; r->n = n;
    for (int k = 0; k < n / 2; k++) {
        double a = -2 * M_PI * k / n;
        r->tw[k].re = (float)cos(a); r->tw[k].im = (float)sin(a);
    }
    for (int k = 0; k < n; k++) {
        double c = -0.5 * k + 0.5 * (double)k * k / n;
        double a = 2 * M_PI * (c - floor(c));
        r->ref[k].re = (float)cos(a); r->ref[k].im = (float)sin(a);
    }
    r->pos = (double)r->wr + EL_TAPS;
    restart(r);
}

void el_rx_init(el_rx *r, const el_modem_cfg *c, int sf, el_rx_cb cb, void *user)
{
    memset(r, 0, sizeof *r);
    r->cfg = *c; r->cb = cb; r->user = user;
    double fc = 0.5 * c->bw_hz / c->fs_rx_hz, beta = 3.5;
    for (int p = 0; p < EL_PHASES; p++)
        for (int k = 0; k < EL_TAPS; k++) {
            double x = k - (EL_TAPS / 2 - 1) - (double)p / EL_PHASES, u = x / (EL_TAPS / 2);
            double s = fabs(x) < 1e-9 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x);
            r->taps[p][k] = (float)(fabs(u) >= 1 ? 0 : s * i0(beta * sqrt(1 - u * u)) / i0(beta));
        }
    el_rx_set_sf(r, sf);
}

void el_rx_set_trim(el_rx *r, float hz) { r->trim_hz = hz; }
int el_rx_busy(const el_rx *r) { return r->state != SEARCH; }

static void search(el_rx *r)
{
    int n = r->n, b = 0;
    float top = 0, mean = 0;
    take(r, r->pos, 0);
    for (int k = 0; k < n; k++) r->x[k] = mulc(r->x[k], r->ref[k]);
    fft(r, r->x);
    float all = half_bins(r, r->acc, 0.75f) * (float)n;
    for (int k = 0; k < 2 * n; k++) if (r->acc[k] > top) { top = r->acc[k]; b = k; }
    if (r->steps < 40) r->steps++;
    for (int k = 0; k < n; k++) mean += r->acc[2 * k];
    mean /= (float)n;
    double sp = step_of(r, 0);
    r->pos += n * sp;
    /* A short average is noisy, so ask for more of it: about one false alarm
     * per 100,000 symbols at any length. */
    if (r->steps < 3 || top < (5.2f + 10.f * powf(0.75f, (float)r->steps)) * mean) return;
    /* A strong packet shows up even when it fills only a sliver of this window, but
     * its place cannot be measured from that. If the peak is new, look once more. */
    if (!r->fresh) {
        el_cf u = r->x[b / 2], w = r->x[(b / 2 + 1) & (n - 1)], d = { u.re - w.re, u.im - w.im };
        float now = b & 1 ? 0.5f * e2(d) : e2(u);
        if (now * (float)n / (all + 1e-9f) > 0.7f * top) { r->fresh = 1; return; }
    }
    r->fresh = 0;
    r->n_detect++;
    r->pos += (n - 0.5 * b) * sp; /* put the upchirp peak at bin 0 */
    r->state = SYNC; r->steps = 0; r->best = 0; r->seen = 0; r->quiet = 0;
    memset(r->acc, 0, sizeof(float) * 2 * (size_t)n);
}

static void sync(el_rx *r)
{
    int n = r->n, b = 0;
    float top = 0;
    float e = take(r, r->pos, 0);
    /* Upchirps should still be at bin 0, or one to the side. The sync symbols are
     * not, hence the 5. */
    r->quiet = e2(one_bin(r, 0, 0)) < 3 * e && near_bin(r, 0, 0) < 4 * e ? r->quiet + 1 : 0;
    for (int k = 0; k < n; k++) r->x[k] = mul(r->x[k], r->ref[k]);
    fft(r, r->x);
    half_bins(r, r->acc, 1.f); /* previous window plus this one */
    for (int k = 0; k < 2 * n; k++) if (r->acc[k] > top) { top = r->acc[k]; b = k; }
    double sp = step_of(r, 0);
    /* At SF5 a perfect peak is only 64, and much less from a sender far off frequency. */
    float down_min = 0.4f * (float)n < DOWN_MIN ? 0.4f * (float)n : DOWN_MIN;
    if (r->steps && top > down_min && top > r->best) {
        r->best = top; r->best_bin = b; r->best_pos = r->pos - n * sp; r->seen = 1;
    } else if (r->seen) { r->state = LOCK; return; }
    memset(r->acc, 0, sizeof(float) * 2 * (size_t)n);
    half_bins(r, r->acc, 0.f);
    r->pos += n * sp;
    if (++r->steps > EL_PREAMBLE + 6 || (r->quiet > 5 && !r->seen)) restart(r);
}

static void lock(el_rx *r)
{
    int n = r->n, s1 = n * 3 / 8, s2 = n * 5 / 8;
    float hz = r->cfg.bw_hz / (float)n, best = 0, bc = 0;
    double bpos = 0;
    int d = r->best_bin > n ? r->best_bin - 2 * n : r->best_bin; /* half bins */
    r->n_lock++;
    for (int a = -1; a <= 1; a++) {
        float c = 0.25f * (float)d + 0.5f * (float)(a * n);
        if (fabsf(c * hz) > r->cfg.max_cfo_hz) continue;
        double sp = step_of(r, c * hz), p0 = r->best_pos + c * sp;
        float up[10], u1[10], u2[10], dn[10];
        for (int j = 0; j < 10; j++) {
            float e = take(r, p0 + (j - 6) * n * sp, c * hz) + 1e-9f;
            /* Only what the sum below uses: this is the longest step of all, and
             * the driver's sample buffer has to outlast it. */
            if (j <= 4) up[j] = near_bin(r, 0, 0) / e;
            if (j >= 2 && j <= 5) u1[j] = near_bin(r, 0, s1) / e;
            if (j >= 3 && j <= 6) u2[j] = near_bin(r, 0, s2) / e;
            if (j >= 4) dn[j] = near_bin(r, 1, 0) / e;
        }
        for (int m = 4; m <= 7; m++) {
            float s = up[m - 4] + up[m - 3] + u1[m - 2] + u2[m - 1] + dn[m] + dn[m + 1] + dn[m + 2];
            if (s > best) { best = s; bc = c; bpos = p0 + (m - 6) * n * sp; }
        }
    }
    if (best < LOCK_MIN) { r->pos = r->best_pos + 3 * n * step_of(r, 0); restart(r); return; }

    /* Refine frequency and timing, and measure how fast the frequency slides: a sender
     * that is warming up can move a whole bin in five symbols. Each opening symbol gives
     * one reading, frequency less timing (upchirps) or plus timing (downchirps), and a
     * least-squares fit gives all three. Later rounds reach further back.
     * The two sync symbols are left out: when the timing is half a chip off, the two
     * sides of the jump inside them cancel, and they read wrong. The slide is
     * held towards zero, more so with short symbols, where it is far too small to see. */
    float slide = 0, hold = 1024.f / (float)n;
    hold = 0.5f * hold * hold * hold * hold;
    for (int it = 0; it < 3; it++) {
        double sp = step_of(r, bc * hz);
        float A[3][4] = { { 0 } }, ws = 1e-9f;
        for (int j = -6 - 2 * it; j < 3; j++) {
            if (j == -2) j = 0;
            int down = j >= 0, b = 0;
            double at = bpos + j * n * sp;
            if (at - EL_TAPS < (double)(r->wr - EL_RING)) continue; /* no longer there */
            take(r, at, (bc + slide * (float)j) * hz);
            el_cf l = one_bin(r, down, b - 1), m = one_bin(r, down, b), h = one_bin(r, down, b + 1);
            el_cf nu = { l.re - h.re, l.im - h.im };
            el_cf de = { 2 * m.re - l.re - h.re, 2 * m.im - l.im - h.im };
            float w = e2(de), y = (nu.re * de.re + nu.im * de.im) / (w + 1e-9f);
            if (y > 1) y = 1; else if (y < -1) y = -1;
            float v[4] = { 1, down ? 1.f : -1.f, (float)j, y };
            for (int i = 0; i < 3; i++) for (int k = 0; k < 4; k++) A[i][k] += w * v[i] * v[k];
            ws += w;
        }
        ws /= 7 + 2 * (float)it;
        A[0][0] += 1e-3f * ws; A[1][1] += 1e-3f * ws;
        A[2][2] += hold * ws; A[2][3] -= hold * ws * slide;
        for (int i = 0; i < 3; i++) for (int k = i + 1; k < 3; k++) {
            float f = A[k][i] / A[i][i];
            for (int q = i; q < 4; q++) A[k][q] -= f * A[i][q];
        }
        float ds = A[2][3] / A[2][2], dt = (A[1][3] - A[1][2] * ds) / A[1][1];
        bc += (A[0][3] - A[0][1] * dt - A[0][2] * ds) / A[0][0];
        bpos += dt * sp; slide += ds;
    }
    r->cfo = (bc + 3 * slide) * hz; r->drift = r->slide = slide * hz; r->slip = 0;
    r->pos = bpos + 3 * n * step_of(r, r->cfo);
    r->nsym = 0; r->need = EL_HDR_SYMS; r->len = -1; r->nibbles = 0;
    r->sig = r->noise = r->power = 0;
    r->state = DATA;
}

/* How late the symbol came, in chips. An upchirp jumps from its top back to the bottom
 * part of the way through. If it is off in time, the phase jumps there too, by one turn
 * per chip. */
static float off_time(const el_rx *r, int pk)
{
    int n = r->n, w = n - pk;
    if (w < n / 8 || w > n - n / 8) return 0;
    el_cf a = { 0, 0 }, b = a, t = { 1, 0 }, s = { cosf(TWO_PI * (float)pk / (float)n), -sinf(TWO_PI * (float)pk / (float)n) };
    for (int k = 0; k < n; k++) {
        el_cf v = mul(r->mix[k], t);
        if (k < w) { a.re += v.re; a.im += v.im; } else { b.re += v.re; b.im += v.im; }
        t = mul(t, s);
        if ((k & 255) == 255) { float g = 1.5f - 0.5f * e2(t); t.re *= g; t.im *= g; }
    }
    el_cf c = mulc(b, a);
    return atan2f(c.im, c.re) / TWO_PI;
}

static void data(el_rx *r)
{
    int n = r->n, pk = 0;
    float top = 0, sum = 0, *mag = r->acc;
    float pw = take(r, r->pos, r->cfo);
    for (int k = 0; k < n; k++) r->mix[k] = r->x[k] = mulc(r->x[k], r->ref[k]); /* mix is free until the next take() */
    fft(r, r->x);
    for (int k = 0; k < n; k++) {
        float e = e2(r->x[k]);
        sum += e; mag[k] = sqrtf(e);
        if (e > top) { top = e; pk = k; }
    }
    el_cf l = r->x[(pk - 1) & (n - 1)], m = r->x[pk], h = r->x[(pk + 1) & (n - 1)];
    el_cf nu = { l.re - h.re, l.im - h.im };
    el_cf de = { 2 * m.re - l.re - h.re, 2 * m.im - l.im - h.im };
    float dl = (nu.re * de.re + nu.im * de.im) / (e2(de) + 1e-9f);
    if (dl > 0.5f) dl = 0.5f; else if (dl < -0.5f) dl = -0.5f;
    /* total signal energy, including what a fractional bin spreads around */
    float nb = (sum - top - e2(l) - e2(h)) / (float)(n - 3);
    float sg = top + e2(l) + e2(h) - 3 * nb;
    r->sig += sg > 0 ? sg : 0; r->noise += nb; r->power += pw / (float)n;

    int row = 0, blocks = 0, head = r->nsym < EL_HDR_SYMS;
    if (!head) blocks = el_spread(r->need - EL_HDR_SYMS, r->nsym - EL_HDR_SYMS, &row);
    float *soft = head ? r->llr[r->nsym] : r->pay[row];
    el_soft_bits(mag, r->sf, soft);
#ifndef NO_WEIGHT
    /* Trust a symbol less if it came with a lot of noise. */
    float w = 1.f / (nb + 1e-9f);
    for (int k = 0; k < r->sf; k++) soft[k] *= w;
#endif
    if (r->nsym < EL_HDR_SYMS) {
        r->hdr_pk[r->nsym] = (uint16_t)pk;
        r->hdr_hz[r->nsym] = r->cfo + dl * r->cfg.bw_hz / (float)n;
    }
    if (r->dbg_sym) r->dbg_sym[r->nsym] = (uint16_t)pk;
    r->nsym++;
    float hz = r->cfg.bw_hz / (float)n, late = off_time(r, pk);
    /* A symbol under a Wi-Fi burst says nothing about timing. */
    float usual = r->noise / (float)r->nsym;
    if (nb > usual) late *= usual / nb;
    /* The peak shows frequency less timing. What was timing has so far been taken for
     * frequency, so give it back. */
    r->pos += (n + r->slip + TIME_A * late) * step_of(r, r->cfo);
    r->cfo += TIME_A * late * hz;
    /* The header's readings are compared later, so keep them all on the same footing. */
    if (r->nsym <= EL_HDR_SYMS) for (int k = 0; k < r->nsym; k++) r->hdr_hz[k] += TIME_A * late * hz;
    r->slip += TIME_B * late;
    float most = MAX_PPM * 1e-6f * (float)n;
    if (r->slip > most) r->slip = most; else if (r->slip < -most) r->slip = -most;
    /* Follow quickly at first to learn the drift rate, then smooth more. */
    float q = r->nsym <= TRK_N ? 1.f : (float)TRK_N / (float)r->nsym, g = TRK_A * q;
    if (g < TRK_B) g = TRK_B;
    r->drift += 0.5f * g * g * dl * hz;
    r->cfo += g * dl * hz + r->drift;

    if (r->nsym == EL_HDR_SYMS) {
        r->len = el_decode_header(r->llr, r->sf);
        if (r->len < 0) { restart(r); return; }
        r->n_header++;
        /* The header is now known exactly, so use it as a pilot: fit a line to
         * the true frequency at each symbol. This also undoes tracking that
         * settled one bin away from the truth. The slope is held towards
         * the one from the opening because eight symbols measure it poorly. */
        uint16_t hs[EL_HDR_SYMS];
        float c = 0, sx = 0, sy = 0, xx = 0, xy = 0;
        el_header_syms(r->sf, r->len, hs);
        for (int k = 0; k < EL_HDR_SYMS; k++) {
            int e = ((r->hdr_pk[k] - hs[k] + n / 2) & (n - 1)) - n / 2;
            if (e < -2 || e > 2) continue; /* a wrong decision, not an offset */
            float y = r->hdr_hz[k] + (float)e * hz - r->slide * (float)k;
            c += 1; sx += (float)k; sy += y; xx += (float)(k * k); xy += (float)k * y;
        }
        if (c >= 5) {
            float mx = sx / c, my = sy / c;
            float sl = (xy - c * mx * my) / (xx - c * mx * mx + 15.f);
            r->cfo = my + sl * ((float)EL_HDR_SYMS - mx) + r->slide * (float)EL_HDR_SYMS;
            r->drift = r->slide + sl;
        }
        r->need = EL_HDR_SYMS + el_payload_syms(r->sf, r->len);
    } else if (blocks) {
        for (int k = 0; k < blocks; k++) el_decode_block(r->pay + 5 * k, r->sf, r->buf, &r->nibbles);
        if (r->nsym >= r->need) {
            int ok = el_check_payload(r->buf, r->len);
            el_rx_info in;
            in.snr_db = 10 * log10f((r->sig + 1e-9f) / (r->noise * (float)n + 1e-9f));
            in.cfo_hz = r->cfo; in.sf = r->sf;
            in.level_db = 10 * log10f(r->power / (float)r->nsym / (127.f * 127.f) + 1e-12f);
            restart(r);
            if (ok) { r->n_ok++; if (r->cb) r->cb(r->user, r->buf, r->len, &in); }
            else { r->n_crc++; r->crc_cfo = r->cfo; }
        }
    }
}

void el_rx_push(el_rx *r, const el_iq8 *s, int n)
{
    while (n > 0) {
        int c = n > 1024 ? 1024 : n;
        for (int i = 0; i < c; i++) r->ring[(r->wr + i) & (EL_RING - 1)] = s[i];
        r->wr += c; s += c; n -= c;
        for (;;) {
            double sym = r->n * step_of(r, 0), end = r->pos + sym;
            if (r->state == LOCK) end = r->best_pos + 5.0 * sym;
            if (end + EL_TAPS + 4 > (double)r->wr) break;
            if (r->state == SEARCH) search(r);
            else if (r->state == SYNC) sync(r);
            else if (r->state == LOCK) lock(r);
            else data(r);
        }
    }
}
