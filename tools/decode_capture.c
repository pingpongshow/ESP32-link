/* Decodes a raw recording from firmware/s3_tone_meter with the real modem.
 *   decode_capture <sf> <file>     file: 16-bit I, Q pairs at 250 kS/s */
#include "el_modem.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static el_rx rx;
static void got(void *u, const uint8_t *d, int len, const el_rx_info *i) {
    (void)u;
    printf("  packet, checksum good: \"%.*s\"  SNR %.1f dB, frequency error %.1f kHz\n",
           len, (const char *)d, i->snr_db, i->cfo_hz / 1000);
}
int main(int argc, char **argv) {
    if (argc != 3) { fprintf(stderr, "usage: decode_capture <sf> <file>\n"); return 2; }
    FILE *f = fopen(argv[2], "rb");
    if (!f) { perror(argv[2]); return 1; }
    static int16_t s[2 * 65536];
    int n = (int)(fread(s, 4, 65536, f));
    fclose(f);
    if (!n) return 1;
    double mi = 0, mq = 0, e = 0;
    for (int k = 0; k < n; k++) { mi += s[2 * k]; mq += s[2 * k + 1]; }
    mi /= n; mq /= n;
    for (int k = 0; k < n; k++) e += pow(s[2 * k] - mi, 2) + pow(s[2 * k + 1] - mq, 2);
    double g = 40 / (sqrt(e / n / 2) + 1e-9);
    el_modem_cfg c;
    el_modem_default(&c);
    el_rx_init(&rx, &c, atoi(argv[1]), got, NULL);
    for (int k = 0; k < n; k++) {
        double i = (s[2 * k] - mi) * g, q = (s[2 * k + 1] - mq) * g;
        el_iq8 v = { (int8_t)fmax(-127, fmin(127, i)), (int8_t)fmax(-127, fmin(127, q)) };
        el_rx_push(&rx, &v, 1);
    }
    el_iq8 z[256] = {{0, 0}};
    for (int k = 0; k < 64; k++) el_rx_push(&rx, z, 256);
    printf("  %d samples: detected %u, locked %u, headers %u, good %u, bad checksum %u\n",
           n, rx.n_detect, rx.n_lock, rx.n_header, rx.n_ok, rx.n_crc);
    return 0;
}
