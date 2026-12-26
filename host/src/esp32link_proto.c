#include "esp32link_proto.h"
#include <string.h>

static uint16_t crc_add(uint16_t c, uint8_t b)
{
    c ^= (uint16_t)(b << 8);
    for (int k = 0; k < 8; k++) c = (uint16_t)((c << 1) ^ ((c & 0x8000) ? 0x1021 : 0));
    return c;
}

typedef struct { uint8_t *o; int n, mark; uint8_t code; } cobs;
static void put(cobs *c, uint8_t b)
{
    if (b) { c->o[c->n++] = b; c->code++; }
    if (!b || c->code == 0xFF) { c->o[c->mark] = c->code; c->mark = c->n++; c->code = 1; }
}

int lp_encode(uint8_t *out, uint8_t cmd, uint8_t seq, const void *h, int hn, const void *body, int bn)
{
    if (hn < 0 || bn < 0 || hn + bn > LP_BODY_MAX) return 0;
    cobs c = { out, 1, 0, 1 };
    uint16_t crc = 0xFFFF;
    const uint8_t two[2] = { cmd, seq }, *part[3] = { two, h, body };
    int len[3] = { 2, hn, bn };
    for (int p = 0; p < 3; p++)
        for (int i = 0; i < len[p]; i++) { crc = crc_add(crc, part[p][i]); put(&c, part[p][i]); }
    put(&c, (uint8_t)(crc >> 8)); put(&c, (uint8_t)crc);
    c.o[c.mark] = c.code;
    c.o[c.n++] = 0;
    return c.n;
}

int lp_decode(lp_decoder *d, uint8_t b)
{
    if (b == 0) {
        int n = d->n, ok = !d->bad && d->left == 0 && n >= 4;
        d->n = d->left = d->code = d->bad = 0;
        if (!ok) return 0;
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < n; i++) crc = crc_add(crc, d->raw[i]);
        return crc ? 0 : n - 2;
    }
    if (d->left == 0) {
        if (d->code && d->code != 0xFF) { if (d->n < (int)sizeof d->raw) d->raw[d->n++] = 0; else d->bad = 1; }
        d->code = b; d->left = b - 1;
    } else {
        if (d->n < (int)sizeof d->raw) d->raw[d->n++] = b; else d->bad = 1;
        d->left--;
    }
    return 0;
}

void lp_put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
uint32_t lp_get32(const uint8_t *p)
{ return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
void lp_putf(uint8_t *p, float v) { uint32_t u; memcpy(&u, &v, 4); lp_put32(p, u); }
float lp_getf(const uint8_t *p) { uint32_t u = lp_get32(p); float v; memcpy(&v, &u, 4); return v; }
