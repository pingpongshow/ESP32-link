#include "el_rs.h"
#include <string.h>
#define P EL_RS_PAR
static uint8_t ex[512], lg[256], gen[P + 1]; /* gen[0] is the highest power, 1 */
static inline uint8_t mul(uint8_t a, uint8_t b) { return a && b ? ex[lg[a] + lg[b]] : 0; }

void el_rs_init(void)
{
    int x = 1;
    for (int i = 0; i < 255; i++) { ex[i] = ex[i + 255] = (uint8_t)x; lg[x] = (uint8_t)i; x <<= 1; if (x & 256) x ^= 0x11d; }
    memset(gen, 0, sizeof gen); gen[0] = 1;
    for (int i = 0; i < P; i++) for (int j = i + 1; j > 0; j--) gen[j] ^= mul(gen[j - 1], ex[i]);
}
void el_rs_encode(uint8_t *d, int n)
{
    int nb = EL_RS_BLOCKS(n);
    for (int b = 0; b < nb; b++) {
        uint8_t r[P] = { 0 };
        for (int i = b; i < n; i += nb) {
            uint8_t f = d[i] ^ r[0];
            for (int j = 0; j < P; j++) r[j] = (uint8_t)((j < P - 1 ? r[j + 1] : 0) ^ mul(f, gen[j + 1]));
        }
        for (int j = 0; j < P; j++) d[n + j * nb + b] = r[j];
    }
}
static int block(uint8_t *c, int n)
{
    uint8_t s[P], L[P + 1] = { 1 }, B[P + 1] = { 1 }, T[P + 1], W[P] = { 0 }, bd = 1;
    int bad = 0, deg = 0, m = 1, found = 0, at[P / 2]; uint8_t fix[P / 2];
    for (int i = 0; i < P; i++) {
        uint8_t v = 0;
        for (int k = 0; k < n; k++) v = (uint8_t)((v ? ex[lg[v] + i] : 0) ^ c[k]);
        s[i] = v; bad |= v;
    }
    if (!bad) return 0;
    for (int i = 0; i < P; i++) { /* Berlekamp-Massey */
        uint8_t d = s[i];
        for (int j = 1; j <= deg; j++) d ^= mul(L[j], s[i - j]);
        if (!d) { m++; continue; }
        uint8_t q = ex[lg[d] + 255 - lg[bd]];
        memcpy(T, L, sizeof T);
        for (int j = 0; j + m <= P; j++) L[j + m] ^= mul(q, B[j]);
        if (2 * deg <= i) { deg = i + 1 - deg; memcpy(B, T, sizeof B); bd = d; m = 1; } else m++;
    }
    if (deg > P / 2) return -1;
    for (int i = 0; i < P; i++) for (int j = 0; j <= i && j <= deg; j++) W[i] ^= mul(L[j], s[i - j]);
    for (int k = 0; k < n; k++) { /* try every byte, then Forney for its error */
        int x = n - 1 - k, inv = (255 - x) % 255; /* the byte's place is a^x */
        uint8_t v = 0, dv = 0, w = 0;
        for (int j = 0; j <= deg; j++) if (L[j]) { uint8_t t = ex[(lg[L[j]] + inv * j) % 255]; v ^= t; if (j & 1) dv ^= t; }
        if (v) continue;
        if (!dv || found == deg) return -1;
        for (int j = 0; j < P; j++) if (W[j]) w ^= ex[(lg[W[j]] + inv * j) % 255];
        at[found] = k; fix[found++] = w ? ex[lg[w] + 255 - lg[dv]] : 0;
    }
    if (found != deg) return -1;
    for (int i = 0; i < found; i++) c[at[i]] ^= fix[i];
    return found;
}
int el_rs_decode(uint8_t *d, int n)
{
    int nb = EL_RS_BLOCKS(n), all = 0;
    for (int b = 0; b < nb; b++) {
        uint8_t c[EL_RS_DATA + P]; int k = 0, r;
        for (int i = b; i < n; i += nb) c[k++] = d[i];
        for (int j = 0; j < P; j++) c[k + j] = d[n + j * nb + b];
        if ((r = block(c, k + P)) < 0) return -1;
        all += r; k = 0;
        for (int i = b; i < n; i += nb) d[i] = c[k++];
    }
    return all;
}
