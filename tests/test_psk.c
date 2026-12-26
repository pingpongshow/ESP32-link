/* BPSK and QPSK packets through the synthesiser steps, a frequency error, noise and an
 * 8-bit receiver. test_psk full: error rate at many signal levels. */
#include "../radio/el_psk.h"
#include "../sim/channel.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static int got_n, good; static uint8_t sent_d[255]; static int sent_n; static float snr_sum;
static void got(void *u, const uint8_t *d, int n, const el_rx_info *i) { (void)u; got_n++; snr_sum += i->snr_db; if (n == sent_n && !memcmp(d, sent_d, (size_t)n)) good++; }
static int fails; static uint32_t headers;
static double burst_hz; /* interference: 40 us bursts, five times the signal, this many a second */
#define CHECK(c) do { if (!(c)) { fails++; printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)

/* n packets; returns how many arrived. snr in 200 kHz, noise white at 250 kS/s. */
static int run(rng_t *g, int bits, int len, int n, double snr, double cfo)
{
    static el_psk_rx r; el_psk_rx_init(&r, got, 0);
    const double dc = 10; /* the receiver's steady part */
    got_n = good = 0; snr_sum = 0;
    int left = 0;
    double A = 40, sg = A * sqrt(pow(10, -snr / 10) * 1.25 / 2), t_next = rng_u(g) * 4, ph = rng_u(g), now = 0;
    for (int p = 0; p < n; p++) {
        sent_n = len; for (int i = 0; i < len; i++) sent_d[i] = (uint8_t)(rng_u(g) * 256);
        static el_psk_tx t; el_psk k;
        el_psk_tx_start(&t, bits, sent_d, len);
        el_psk_start(&k, 2440.02e6, bits, 2, t.total); k.pkt = &t;
        double re = 0, im = 0; int m = 0;
        for (int s = -150; s < t.total * 2 + 60; s++) { /* 10 us settings, quiet before and after */
            int on = s >= 0 && !el_psk_done(&k);
            double f = on ? ((double)el_psk_next(&k) - k.base - k.frac / (double)(1 << EL_CHIRP_Q)) * EL_SDM_HZ : 0;
            for (int u = 0; u < 50; u++) { /* 0.2 us */
                ph += (f + cfo) * 0.2e-6; now += 0.2;
                if (now < t_next) continue;
                if (on) { re += cos(2 * M_PI * ph); im += sin(2 * M_PI * ph); }
                if (++m == 12) { /* 2.4 us average every 4 us */
                    double i = dc + A * re / 12 + sg * rng_gauss(g), q = A * im / 12 + sg * rng_gauss(g);
                    if (rng_u(g) < burst_hz * 4e-6) left = 10;
                    if (left > 0) { left--; double a = rng_u(g) * 6.283; i += 5 * A * cos(a); q += 5 * A * sin(a); }
                    el_iq8 v = { (int8_t)fmax(-127, fmin(127, rint(i))), (int8_t)fmax(-127, fmin(127, rint(q))) };
                    el_psk_rx_push(&r, &v, 1);
                    t_next += 4; m = 0; re = im = 0;
                }
            }
        }
    }
    headers = r.n_header;
    return good;
}
int main(int ac, char **av)
{
    (void)av;
    rng_t g; rng_seed(&g, 5);
    if (ac > 1) {
        for (int b = 1; b <= 2; b++) for (double s = 0; s <= 16; s += 1) { int k = run(&g, b, 100, 300, s, (rng_u(&g) - 0.5) * 150e3); printf("%s %4.0f dB: %3d of 300\n", b == 1 ? "BPSK" : "QPSK", s, k); if (k == 300 && s > 9) break; }
        return 0;
    }
    for (int b = 1; b <= 2; b++) {
        int k = run(&g, b, 255, 40, 20, 20e3); printf("%s clean: %d of 40, SNR read %.1f\n", b == 1 ? "BPSK" : "QPSK", k, snr_sum / (got_n + 1e-9)); CHECK(k == 40);
        for (double f = -75e3; f <= 75e3; f += 12500) { if (fabs(f) < 6e3) continue; /* see search() */ k = run(&g, b, 60, 20, b == 1 ? 9 : 13, f); if (k < 19) printf("  %.0f Hz: %d of 20\n", f, k); CHECK(k >= 19); }
    }
    CHECK(run(&g, 1, 1, 20, 20, 21e3) == 20); CHECK(run(&g, 1, 100, 20, -10, 20e3) == 0 && got_n == 0);
    for (int b = 1; b <= 2; b++) {
        burst_hz = 100; int k = run(&g, b, 255, 100, 20, 20e3); burst_hz = 0;
        printf("%s, 255 bytes, 100 bursts a second: %d of 100, %u with a header\n", b == 1 ? "BPSK" : "QPSK", k, (unsigned)headers);
        /* The first 1.8 ms has no protection: about 1 packet in 6 is hit there. */
        CHECK(k >= 75 && (int)headers - k <= 3);
    }
    /* The code alone: up to 8 wrong bytes a block come back right, more never pass as clean. */
    int bad = 0, slipped = 0;
    for (int n = 1; n <= 259; n++) for (int e = 0; e <= 9; e++) {
        uint8_t a[EL_PSK_BODY], c[EL_PSK_BODY]; int nb = EL_RS_BLOCKS(n);
        for (int i = 0; i < n; i++) a[i] = (uint8_t)(rng_u(&g) * 256);
        el_rs_encode(a, n); memcpy(c, a, sizeof c);
        for (int j = 0; j < nb; j++) { /* e different places in each block */
            int len = 0, at[EL_RS_DATA + EL_RS_PAR];
            for (int i = j; i < EL_RS_LEN(n); i++) if (i < n ? i % nb == j : (i - n) % nb == j) at[len++] = i;
            for (int i = 0; i < e; i++) { int k = i + (int)(rng_u(&g) * (len - i)), t = at[i]; at[i] = at[k]; at[k] = t; c[at[i]] ^= (uint8_t)(1 + rng_u(&g) * 255); }
        }
        int r = el_rs_decode(c, n);
        if (e <= 8) bad += r != e * nb || memcmp(a, c, (size_t)n) != 0; else slipped += r == 0;
    }
    printf("Reed-Solomon: %d wrong, %d slipped\n", bad, slipped); CHECK(!bad && !slipped);
    printf("psk: %d failed\n", fails);
    return fails != 0;
}
