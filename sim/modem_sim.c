/* Stage 1 measurements.  modem_sim [quick|full]
 * "Ideal" is the same coding with perfect timing and frequency and no filter,
 * so the gap to it is what this receiver loses. */
#include "channel.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/wait.h>

typedef struct { double ppm, drift, rec, step, burst, gap; int newph; double drop_every_ms; int drop_n, fill; double trim; } imp;
typedef struct { int ok, bad; double snr, cfo; const uint8_t *want; int len; } got;

static void on_rx(void *u, const uint8_t *d, int len, const el_rx_info *in)
{
    got *g = u;
    if (len == g->len && !memcmp(d, g->want, (size_t)len)) { g->ok++; g->snr += in->snr_db; g->cfo = in->cfo_hz; }
    else g->bad++;
}

/* Packet error rate over n packets with random timing. */
static double per(int sf, double snr_db, int len, int n, const imp *m, uint64_t seed, double *snr_seen)
{
    static el_rx rx; static el_tx tx; static rxsim fe;
    el_modem_cfg c; el_modem_default(&c);
    rng_t r; rng_seed(&r, seed);
    uint8_t d[256];
    got g = { 0, 0, 0, 0, d, len };
    double amp = pow(10, snr_db / 20), sg = rxsim_noise_sigma(c.bw_hz);
    rxsim_init(&fe);
    if (snr_db > 12) fe.lsb = 12 * pow(10, (12 - snr_db) / 20); /* gain control */
    el_rx_init(&rx, &c, sf, on_rx, &g);
    el_rx_set_trim(&rx, (float)m->trim);
    long ns = 0;
    for (int k = 0; k < n; k++) {
        for (int i = 0; i < len; i++) d[i] = (uint8_t)(rng_u(&r) * 256);
        txsim s = {0};
        s.drift_ppm_s = m->drift; s.fm_rec_hz = m->rec; s.fm_step_hz = m->step;
        s.burst_us = m->burst; s.gap_us = m->gap; s.gap_new_phase = m->newph;
        txsim_start(&s, m->ppm);
        s.ph = rng_u(&r);
        s.retune_hz = m->trim;
        el_tx_start(&tx, &c, sf, d, len);
        double symt = (1 << sf) / c.bw_hz;
        long lead = (long)((3 + rng_u(&r)) * symt * CH_FS), tail = (long)(3 * symt * CH_FS);
        int on = 1;
        for (long t = 0; tail > 0;) {
            double i[CH_DEC], q[CH_DEC];
            for (int j = 0; j < CH_DEC; j++, t++) {
                i[j] = q[j] = 0;
                if (t >= lead && on) on = txsim_next(&s, &tx, &r, &i[j], &q[j]);
                if (!on) tail--;
                i[j] = amp * i[j] + sg * rng_gauss(&r); q[j] = amp * q[j] + sg * rng_gauss(&r);
            }
            el_iq8 o = rxsim_next(&fe, i, q);
            ns++;
            if (m->drop_n && ns % (long)(m->drop_every_ms * 250) < m->drop_n) { /* lost samples */
                if (!m->fill) continue;
                o.i = o.q = 0;
            }
            el_rx_push(&rx, &o, 1);
        }
    }
    if (getenv("EL_TRACE")) printf("  sf%d %.1f dB: sent %d detect %u lock %u header %u ok %u crc %u\n", sf, snr_db, n, rx.n_detect, rx.n_lock, rx.n_header, rx.n_ok, rx.n_crc);
    if (g.bad) printf("  !! %d corrupted packets accepted\n", g.bad);
    if (snr_seen) *snr_seen = g.ok ? g.snr / g.ok : 99;
    return 1 - (double)g.ok / n;
}

static double per_ideal(int sf, double snr_db, int len, int n, uint64_t seed)
{
    rng_t r; rng_seed(&r, seed);
    el_modem_cfg c; el_modem_default(&c);
    static el_tx t; static float mag[EL_N_MAX];
    uint8_t d[256], b[300]; float llr[8][EL_SF_MAX], pay[EL_SPREAD * 5][EL_SF_MAX];
    int N = 1 << sf, ok = 0;
    double a = sqrt(pow(10, snr_db / 10) * N);
    for (int k = 0; k < n; k++) {
        for (int i = 0; i < len; i++) d[i] = (uint8_t)(rng_u(&r) * 256);
        el_tx_start(&t, &c, sf, d, len);
        int nb = 0, good = 1;
        for (int s = 0; s < t.nsym && good; s++) {
            for (int i = 0; i < N; i++) {
                double x = rng_gauss(&r) * M_SQRT1_2 + (i == t.sym[s] ? a : 0), y = rng_gauss(&r) * M_SQRT1_2;
                mag[i] = (float)sqrt(x * x + y * y);
            }
            int row = 0, blocks = s < 8 ? 0 : el_spread(t.nsym - 8, s - 8, &row);
            el_soft_bits(mag, sf, s < 8 ? llr[s] : pay[row]);
            if (s == 7) good = el_decode_header(llr, sf) == len;
            for (int i = 0; i < blocks; i++) el_decode_block(pay + 5 * i, sf, b, &nb);
        }
        if (good && el_check_payload(b, len) && !memcmp(b, d, (size_t)len)) ok++;
    }
    return 1 - (double)ok / n;
}

/* SNR giving 10% packet loss: a level that needs few packets to pin down. */
static double threshold(int sf, int len, int n, const imp *m, double start)
{
    double prev = 1, s;
    for (s = start; s < start + 14; s += 0.5) {
        double p = m ? per(sf, s, len, n, m, 77 + (uint64_t)(s * 10 + 1000), 0) : per_ideal(sf, s, len, n, 99);
        if (p <= 0.1) return s - 0.5 * (0.1 - p) / (prev - p + 1e-9);
        prev = p;
    }
    return 99;
}


#define WORKERS 8 /* leaves cores free */
typedef struct { const char *name; imp m; int gate; } row;
/* 2440 MHz: 20.5 ppm = 50 kHz */
static const row T[] = {
    { "no frequency error", { 0 }, 1 },
    { "+50 kHz, retuned", { .ppm = 20.5, .trim = 50020 }, 1 },
    { "-50 kHz, retuned", { .ppm = -20.5, .trim = -50020 }, 1 },
    { "+50 kHz, retuned, drift 0.2 ppm/s", { .ppm = 20.5, .trim = 50020, .drift = 0.2 }, 1 },
    { "+50 kHz, not retuned", { .ppm = 20.5 }, 0 },
    { "-50 kHz, not retuned", { .ppm = -20.5 }, 0 },
    { "+50 kHz, not retuned, drift 0.2", { .ppm = 20.5, .drift = 0.2 }, 0 },
    { "+70 kHz, not retuned", { .ppm = 28.7 }, 0 },
    { "S3 synth: 40k rec/s, 458 Hz step", { .ppm = 9, .rec = 40000, .step = 458 }, 0 },
    { "C3 FM stream, 1 MS/s", { .ppm = 9, .rec = 1e6 }, 0 },
    { "205 us bursts, 10 us gap, same phase", { .ppm = 9, .burst = 205, .gap = 10 }, 0 },
    { "205 us bursts, 50 us gap, same phase", { .ppm = 9, .burst = 205, .gap = 50 }, 0 },
    { "205 us bursts, 10 us gap, new phase", { .ppm = 9, .burst = 205, .gap = 10, .newph = 1 }, 0 },
    { "25 samples lost/50 ms, zero-filled", { .ppm = 9, .drop_every_ms = 50, .drop_n = 25, .fill = 1 }, 0 },
    { "25 samples lost/50 ms, not filled", { .ppm = 9, .drop_every_ms = 50, .drop_n = 25 }, 0 },
};
#define NT ((int)(sizeof T / sizeof T[0]))
static const int sfs[3] = { 7, 9, 11 }, lens[3] = { 60, 40, 30 };
static const double plan[3] = { -7.5, -12.5, -17.5 }, st[3] = { -11, -16.5, -22 };
static int n = 60, full;

static double noise_only(int sf)
{
    static el_rx rx; static rxsim fe; el_modem_cfg c; el_modem_default(&c);
    got g = {0}; rng_t r; rng_seed(&r, 3); rxsim_init(&fe);
    el_rx_init(&rx, &c, sf, on_rx, &g);
    double sg = rxsim_noise_sigma(c.bw_hz);
    for (long t = 0; t < (full ? 300 : 60) * 250000L; t++) {
        double i[4], q[4];
        for (int j = 0; j < 4; j++) { i[j] = sg * rng_gauss(&r); q[j] = sg * rng_gauss(&r); }
        el_iq8 o = rxsim_next(&fe, i, q); el_rx_push(&rx, &o, 1);
    }
    return rx.n_detect * 1000.0 + rx.n_ok;
}

/* Jobs: 0..2 ideal, then table cells, then SNR checks, then noise only. */
#define J_SNR (3 + 3 * NT)
#define J_NOISE (J_SNR + 9)
#define NJ (J_NOISE + 3)
static double job(int j)
{
    if (j < 3) return threshold(sfs[j], lens[j], n * 5, 0, st[j]);
    if (j < J_SNR) { int k = (j - 3) % 3; return threshold(sfs[k], lens[k], n, &T[(j - 3) / 3].m, plan[k] - 3.5); }
    if (j < J_NOISE) {
        int k = (j - J_SNR) / 3; double e; imp m = { .ppm = 9 };
        per(sfs[k], plan[k] + 10 * ((j - J_SNR) % 3), 20, 20, &m, 5, &e); return e;
    }
    return noise_only(sfs[j - J_NOISE]);
}

int main(int ac, char **av)
{
    full = ac > 1 && !strcmp(av[1], "full");
    if (full) n = 300;
    if (ac > 2 && !strcmp(av[1], "level")) { /* one spreading factor, 5 to 11: modem_sim level 6 */
        int sf = atoi(av[2]); double at = -7.5 - 2.6 * (sf - 7), e;
        if (sf < EL_SF_MIN || sf > EL_SF_MAX) return 2;
        double ideal = threshold(sf, 40, 300, 0, at - 2), real = threshold(sf, 40, sf > 9 ? 60 : 150, &T[1].m, at - 3);
        double loss = per(sf, at + 15, 255, 60, &T[1].m, 9, &e), q = noise_only(sf);
        printf("SF%d: 10%% loss at %.1f dB, ideal %.1f; 255 bytes at %+.1f dB: %.0f%% lost; 60 s of noise: %d false starts, %d false packets\n",
               sf, real, ideal, at + 15, 100 * loss, (int)(q / 1000), (int)fmod(q, 1000));
        return real - ideal > 2.05 || loss > 0.05;
    }
    if (ac > 3) { /* one cell: modem_sim row sf-index [packets] */
        if (ac > 4) n = atoi(av[4]);
        printf("%s: %.1f dB\n", T[atoi(av[2])].name, job(3 + 3 * atoi(av[2]) + atoi(av[3])));
        return 0;
    }
    int next[2], res[2], bad = 0;
    double v[NJ];
    if (pipe(next) || pipe(res)) return 2;
    /* longest jobs first: SF11, SF9, SF7 */
    for (int k = 2; k >= 0; k--) for (int j = 0; j < NJ; j++) if (j % 3 == k) if (write(next[1], &j, sizeof j) < 0) return 2;
    close(next[1]);
    for (int w = 0; w < WORKERS; w++) if (!fork()) {
        struct { int j; double v; } o; int j;
        while (read(next[0], &j, sizeof j) == sizeof j) { o.j = j; o.v = job(j); if (write(res[1], &o, sizeof o) < 0) _exit(1); }
        _exit(0);
    }
    close(res[1]);
    struct { int j; double v; } o; int seen = 0;
    while (read(res[0], &o, sizeof o) == sizeof o) { v[o.j] = o.v; seen++; }
    while (wait(0) > 0) {}
    if (seen != NJ) { printf("only %d of %d jobs finished\n", seen, NJ); return 2; }

    printf("SNR for 10%% packet loss, dB in 200 kHz, %d packets per point\n%-38s %8s %8s %8s\n", n, "", "SF7", "SF9", "SF11");
    printf("%-38s %8.1f %8.1f %8.1f\n", "ideal receiver", v[0], v[1], v[2]);
    for (int i = 0; i < NT; i++) {
        printf("%-38s", T[i].name);
        for (int k = 0; k < 3; k++) {
            double x = v[3 + 3 * i + k];
            int f = T[i].gate && (x - v[k] > 2.0 || x > plan[k]);
            bad += f;
            if (x > 50) printf("    never "); else printf(" %7.1f%c", x, f ? '!' : ' ');
        }
        printf("\n");
    }
    printf("\nReported SNR against true SNR\n");
    for (int k = 0; k < 3; k++) {
        printf("SF%-2d", sfs[k]);
        for (int s = 0; s < 3; s++) {
            double t = plan[k] + 10 * s, e = v[J_SNR + 3 * k + s];
            printf("  %5.1f -> %5.1f", t, e);
            if (s < 2 && fabs(t - e) > 1.0) { printf("!"); bad++; }
        }
        printf("\n");
    }
    printf("\nNoise only, %d s each:", full ? 300 : 60);
    for (int k = 0; k < 3; k++) {
        int d = (int)(v[J_NOISE + k] / 1000), p = (int)fmod(v[J_NOISE + k], 1000);
        printf("  SF%d %d false starts, %d false packets", sfs[k], d, p); bad += p;
    }
    printf("\n\nStage 1 gate (retuned rows within 2 dB of ideal and meeting the plan's SNR): %s\n", bad ? "FAIL" : "PASS");
    return bad != 0;
}
