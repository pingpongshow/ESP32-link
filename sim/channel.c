#include "channel.h"
#include <math.h>
#include <string.h>

void rng_seed(rng_t *r, uint64_t s) { r->s = s * 0x9E3779B97F4A7C15ull + 0x1234567; r->have = 0; }
static uint64_t next(rng_t *r)
{
    uint64_t z = (r->s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}
double rng_u(rng_t *r) { return ((double)(next(r) >> 11) + 0.5) / 9007199254740992.0; }
double rng_gauss(rng_t *r)
{
    if (r->have) { r->have = 0; return r->spare; }
    double a = sqrt(-2 * log(rng_u(r))), b = 2 * M_PI * rng_u(r);
    r->spare = a * sin(b); r->have = 1;
    return a * cos(b);
}

void txsim_start(txsim *s, double ppm)
{
    s->ppm = ppm; s->ph = s->t = s->frac = 0; s->fm_left = 0; s->burst_n = -1; s->burst_ph = 0;
    s->fm.err = 0; s->fm.rec_hz = s->fm_rec_hz; s->fm.step_hz = s->fm_step_hz;
}

int txsim_next(txsim *s, el_tx *t, rng_t *r, double *i, double *q)
{
    *i = *q = 0;
    if (el_tx_done(t) && s->fm_left <= 0) return 0;
    double k = 1 + (s->ppm + s->drift_ppm_s * s->t) * 1e-6; /* sender's clock */
    double dt = k / CH_FS;
    if (s->fm_rec_hz > 0) {
        double left = dt;
        while (left > 1e-15) {
            if (s->fm_left <= 1e-15) {
                if (el_tx_done(t)) { s->fm_left = 0; break; }
                s->fm_hz = el_fm_next(&s->fm, t); s->fm_left = 1 / s->fm_rec_hz;
            }
            double d = left < s->fm_left ? left : s->fm_left;
            s->ph += d * s->fm_hz; s->fm_left -= d; left -= d;
        }
    } else s->ph += el_tx_advance(t, t->cfg.bw_hz * dt);
    s->ph += (t->cfg.fc_hz * (k - 1) - s->retune_hz) / CH_FS;
    s->ph -= floor(s->ph);
    s->t += 1 / CH_FS;
    if (s->burst_us > 0) {
        double per = s->burst_us + s->gap_us, us = s->t * 1e6;
        long n = (long)(us / per);
        if (n != s->burst_n) { s->burst_n = n; s->burst_ph = s->gap_new_phase ? rng_u(r) : 0; }
        if (us - (double)n * per > s->burst_us) return 1;
    }
    double a = 2 * M_PI * (s->ph + s->burst_ph);
    *i = cos(a); *q = sin(a);
    return 1;
}

static float fir[CH_TAPS];
void rxsim_init(rxsim *s)
{
    memset(s, 0, sizeof *s);
    s->lsb = 12;
    double sum = 0;
    for (int k = 0; k < CH_TAPS; k++) { /* flat to about +/-100 kHz, gone by +/-140 */
        double x = k - (CH_TAPS - 1) / 2.0, fc = 0.115;
        double w = 0.5 - 0.5 * cos(2 * M_PI * (k + 0.5) / CH_TAPS);
        fir[k] = (float)(sin(2 * M_PI * fc * x) / (M_PI * x) * w); sum += fir[k];
    }
    for (int k = 0; k < CH_TAPS; k++) fir[k] /= (float)sum;
}

double rxsim_noise_sigma(double bw) { return sqrt(CH_FS / bw / 2); }

static int8_t adc(double v) { v = floor(v + 0.5); return (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v); }

el_iq8 rxsim_next(rxsim *s, const double *i, const double *q)
{
    for (int k = 0; k < CH_DEC; k++) {
        s->hi[s->p] = s->hi[s->p + CH_TAPS] = (float)i[k];
        s->hq[s->p] = s->hq[s->p + CH_TAPS] = (float)q[k];
        s->p = (s->p + 1) % CH_TAPS;
    }
    float a = 0, b = 0;
    for (int k = 0; k < CH_TAPS; k++) { a += fir[k] * s->hi[s->p + k]; b += fir[k] * s->hq[s->p + k]; }
    el_iq8 o = { adc(a * s->lsb), adc(b * s->lsb) };
    return o;
}
