/* Strong packets that start at every point of a listening window, at every level.
 * The receiver once lost 1 in 100 of these. Then long packets with a strong Wi-Fi
 * beacon, 2.2 ms every 102.4 ms, three times the signal, which once ruined most of them. test_timing [sf [snr packets]] */
#include "../sim/channel.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static uint8_t pay[256]; static int ok; static void cb(void *u, const uint8_t *d, int n, const el_rx_info *i) { (void)u;(void)d;(void)n;(void)i; ok++; }
static int lost(int sf, double snr, int n, int len, double beacon)
{
    double sg = rxsim_noise_sigma(200e3), amp = pow(10, snr / 20);
    ok = 0;
    static el_rx rx; static rxsim fe; static txsim ts; static el_tx tx; rng_t r; rng_seed(&r, 77 + sf);
    el_modem_cfg m; el_modem_default(&m); el_rx_init(&rx, &m, 11, cb, 0); rxsim_init(&fe); fe.lsb = snr > 12 ? 12 * pow(10, (12 - snr) / 20) : 12;
    double cfo = 0; double sym = (1 << sf) * 5.0; /* 1 MS/s */
    for (int k = 0; k < n; k++) {
        el_rx_set_sf(&rx, sf); el_tx_start(&tx, &m, sf, pay, len);
        ts = (txsim){0}; ts.fm_rec_hz = 40000; ts.fm_step_hz = 458; cfo = (rng_u(&r) - .5) * 40; txsim_start(&ts, cfo);
        long quiet = (long)(sym * (12 + (k + rng_u(&r)) / n)), left = (long)(sym * 4); int on = 1, at = (int)(rng_u(&r) * 102400); long t = 0;
        while (on || left > 0) {
            double i[4], q[4];
            for (int j = 0; j < 4; j++, t++) { i[j] = q[j] = 0; if (t >= quiet && on && !txsim_next(&ts, &tx, &r, i + j, q + j)) on = 0; if (!on) left--;
                if (++at > 102400) at = 0;
                double x = sg + (at < 2200 ? amp * beacon : 0);
                i[j] = amp * i[j] + x * rng_gauss(&r); q[j] = amp * q[j] + x * rng_gauss(&r); }
            el_iq8 b = rxsim_next(&fe, i, q); el_rx_push(&rx, &b, 1);
        }
    }
    printf("SF%-2d %5.1f dB %3d bytes%s  lost %d of %d (%.1f%%)\n", sf, snr, len, beacon > 0 ? ", beacon" : "", n - ok, n, 100. * (n - ok) / n);
    return n - ok;
}
int main(int c, char **v)
{
    if (c > 3) return lost(atoi(v[1]), atof(v[2]), atoi(v[3]), 16, 0) < 0;
    int bad = 0, one = c > 1 ? atoi(v[1]) : 0; /* one level, or all */
    for (int sf = EL_SF_MIN; sf <= 11; sf++) {
        if (one && sf != one) continue;
        int n = sf < 8 ? 1500 : 6000 >> (sf - 7);
        bad += lost(sf, 8, n, 16, 0) * (sf == 5 ? 100 : 300) > n; /* SF5 loses a few with the crystals far apart */
        if (sf < 8) bad += lost(sf, 9, 200, 255, 3) * (sf == 5 ? 3 : 7) > 200;
    }
    printf("timing: %d levels failed\n", bad);
    return bad != 0;
}
