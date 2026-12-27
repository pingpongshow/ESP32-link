/* Fast checks of the coding, framing and call-sign code, and clean loopback. */
#include "../sim/channel.h"
#include "../radio/el_chirp.h"
#include "../link/el_link.h"
#include "../host/src/esp32link_proto.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

/* Decode a packet from ideal symbols, with some of them ruined. */
static int decode(const el_tx *t, int sf, int ruin, uint8_t *b, rng_t *r)
{
    static float mag[EL_N_MAX]; float llr[8][EL_SF_MAX], pay[EL_SPREAD * 5][EL_SF_MAX]; int nb = 0, len = -1;
    for (int s = 0; s < t->nsym; s++) {
        int q = s, row = 0, blocks = 0;
        if (s >= 8) { blocks = el_spread(t->nsym - 8, s - 8, &row); q = row % 5; }
        for (int i = 0; i < 1 << sf; i++) mag[i] = (float)(rng_u(r) * 0.5);
        if (!(ruin && s >= 8 && q == row / 5 * 3 % 5)) mag[t->sym[s]] = 4; /* else: noise only */
        el_soft_bits(mag, sf, s < 8 ? llr[q] : pay[row]);
        if (s == 7) { len = el_decode_header(llr, sf); if (len < 0) return -1; }
        for (int k = 0; k < blocks; k++) el_decode_block(pay + 5 * k, sf, b, &nb);
    }
    return el_check_payload(b, len) ? len : -1;
}

static uint8_t last[256]; static int last_n;
#define CHECK_QUIET(c) do { if (!(c)) { fails++; printf("FAIL line %d %s\n", __LINE__, #c); } } while (0)
static void keep(void *u, const uint8_t *d, int n, const el_rx_info *i) { (void)u; (void)i; memcpy(last, d, (size_t)n); last_n = n; }

int main(void)
{
    rng_t r; rng_seed(&r, 1);
    el_modem_cfg c; el_modem_default(&c);
    static el_tx t; uint8_t d[256], b[300];
    CHECK(el_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);

    int all = 1, repaired = 0, tried = 0;
    for (int sf = EL_SF_MIN; sf <= 11; sf++) for (int len = 0; len <= 255; len++) {
        for (int i = 0; i < len; i++) d[i] = (uint8_t)(rng_u(&r) * 256);
        el_tx_start(&t, &c, sf, d, len);
        if (t.nsym != 8 + el_payload_syms(sf, len) || t.nsym > EL_MAX_SYMS) all = 0;
        if (decode(&t, sf, 0, b, &r) != len || memcmp(b, d, (size_t)len)) all = 0;
        if (len == 20 && sf == 9) for (int k = 0; k < 200; k++, tried++) repaired += decode(&t, sf, 1, b, &r) == len;
    }
    CHECK(all);
    printf("one lost symbol per block repaired in %d of %d packets\n", repaired, tried);
    CHECK(repaired > tried * 95 / 100);
    CHECK(el_tx_start(&t, &c, EL_SF_MIN - 1, d, 5) < 0 && el_tx_start(&t, &c, 7, d, 256) < 0);

    /* Quantised FM must follow the exact phase. */
    el_tx a; el_fm f = { 40000, 458, 0 }; double worst = 0, pa = 0, pf = 0;
    el_tx_start(&t, &c, 9, d, 50); a = t;
    while (!el_tx_done(&a)) {
        pf += el_fm_next(&f, &t) / f.rec_hz; pa += el_tx_advance(&a, 5);
        if (fabs(pf - pa) > worst) worst = fabs(pf - pa);
    }
    printf("synthesiser phase error at most %.4f cycles\n", worst);
    CHECK(worst < 0.01);
    CHECK(fabs(el_airtime_ms(&c, 7, 0) - (13 + 8 + 10) * 0.64) < 0.01);

    /* Longest packet at every spreading factor, clean, through the full receiver. */
    for (int sf = EL_SF_MIN; sf <= 11; sf++) {
        static el_rx rx; static rxsim fe; txsim s = {0};
        for (int i = 0; i < 255; i++) d[i] = (uint8_t)(rng_u(&r) * 256);
        rxsim_init(&fe); fe.lsb = 60; el_rx_init(&rx, &c, sf, keep, 0); last_n = -1;
        txsim_start(&s, 12); el_tx_start(&t, &c, sf, d, 255);
        for (int tail = 0; tail < 3 << (sf + 1);) {
            double i[4], q[4];
            for (int j = 0; j < 4; j++) if (!txsim_next(&s, &t, &r, &i[j], &q[j])) tail++;
            el_iq8 o = rxsim_next(&fe, i, q); el_rx_push(&rx, &o, 1);
        }
        CHECK(last_n == 255 && !memcmp(last, d, 255));
    }

    char o[7];
    const char *ok[] = { "W1AW", "KK7ABC", "A", "AB-1/2" };
    for (int i = 0; i < 4; i++) { el_call_unpack(el_call_pack(ok[i]), o); CHECK(!strcmp(o, ok[i])); }
    CHECK(!el_call_pack("") && !el_call_pack("TOOLONG") && !el_call_pack("A B") && !el_call_pack("A_B"));

    /* Framing: every length, then corrupted and joined mid-stream. */
    static uint8_t body[LP_BODY_MAX], w[LP_WIRE_MAX]; static lp_decoder dc; int good = 1;
    for (int n = 0; n <= LP_BODY_MAX; n++) {
        for (int i = 0; i < n; i++) body[i] = (uint8_t)(n % 3 == 0 ? 0 : n % 3 == 1 ? 1 + i % 255 : rng_u(&r) * 256);
        int k = lp_encode(w, 7, (uint8_t)n, 0, 0, body, n), got = 0;
        if (k <= 0 || k > LP_WIRE_MAX) good = 0;
        for (int i = 0; i < k; i++) { if (i < k - 1 && !w[i]) good = 0; int g = lp_decode(&dc, w[i]); if (g) got = g; }
        if (got != n + 2 || dc.raw[0] != 7 || memcmp(dc.raw + 2, body, (size_t)n)) good = 0;
    }
    CHECK(good);
    CHECK(lp_encode(w, 1, 1, 0, 0, body, LP_BODY_MAX + 1) == 0);
    int wrong = 0, after = 0;
    for (int k = 0; k < 20000; k++) {
        int n = lp_encode(w, 7, 1, 0, 0, body, 40), at = (int)(rng_u(&r) * n);
        w[at] ^= (uint8_t)(1 << (int)(rng_u(&r) * 8));
        for (int i = 0; i < n; i++) if (lp_decode(&dc, w[i])) wrong++;
        lp_decode(&dc, 0);
        n = lp_encode(w, 7, 1, 0, 0, body, 40);
        for (int i = 0; i < n; i++) if (lp_decode(&dc, w[i])) after++;
    }
    CHECK(wrong == 0); CHECK(after == 20000);
    for (long k = 0; k < 2000000; k++) lp_decode(&dc, (uint8_t)(rng_u(&r) * 256)); /* junk must not crash */
    /* Live chirps: phase stays with the ideal signal, byte writes included. */
    for (int sf = EL_SF_MIN; sf <= 11; sf++) {
        double sum = 0; long steps = 0;
        for (int m = 0; m < (sf < 9 ? 40 : 4); m++) {
        static el_tx a, b; el_chirp g; const double W = 2e-6; double ph = 0, want = 0; int n = 0;
        uint8_t msg[60]; for (int i = 0; i < 60; i++) msg[i] = (uint8_t)(rng_u(&r) * 256);
        el_tx_start(&a, &c, sf, msg, 60); el_tx_start(&b, &c, sf, msg, 60);
        el_chirp_start(&g, &a, 2440e6, W * 1e6);
        double w0 = (2440e6 * 4 / 3 / 40e6 - 32) * 65536; uint32_t was = g.base;
        while (!el_chirp_done(&g)) {
            uint32_t w = el_chirp_next(&g); double t = 10e-6;
            if (w >> 8 != was >> 8) {
                int m = el_chirp_mid(was, w);
                ph += ((was & ~255u) + m - w0) * EL_SDM_HZ * W + ((w & ~255u) + m - w0) * EL_SDM_HZ * W; t -= 2 * W;
            }
            ph += (w - w0) * EL_SDM_HZ * t; was = w;
            want += el_tx_advance(&b, 2); n++;
            /* A big jump at the wrap may miss for a step or two, but the settings that
             * follow must repair it, so the error stays small on average. */
            double e = fabs(ph - want);
            CHECK_QUIET(e < 0.3);
            sum += e * e; steps++;
        }
        CHECK(el_tx_done(&b)); CHECK(n == a.total << (sf - 1));
        }
        double rms = sqrt(sum / (double)steps);
        printf("  SF%d live phase error %.3f cycles rms\n", sf, rms); CHECK(rms < 0.05);
    }
    printf("units: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
