#include "esp32link.h"
#include <string.h>

void link_init(link_t *l, const link_io_t *io)
{
    memset(l, 0, sizeof *l);
    l->io = *io;
    uint8_t z = 0; /* end any half-sent frame on the wire */
    if (l->io.write(l->io.ctx, &z, 1) < 0) l->dead = 1;
}
void link_on_receive(link_t *l, link_receive_cb cb, void *u) { l->on_rx = cb; l->rx_user = u; }
void link_on_sent(link_t *l, link_sent_cb cb, void *u) { l->on_sent = cb; l->sent_user = u; }

static void message(link_t *l, uint8_t *f, int n)
{
    char from[7];
    memcpy(from, f + 2, 7); from[6] = 0;
    if (l->on_rx) l->on_rx(l->rx_user, from, f + 9, n - 9);
}

static void frame(link_t *l, int n)
{
    uint8_t *f = l->dec.raw, *b = f + 2;
    switch (f[0]) {
    case LP_REPLY:
        if (n >= 4 && l->wait_cmd && l->wait_cmd != LP_STATUS && f[1] == l->seq) { l->reply = (int16_t)(b[0] | b[1] << 8); l->got = 1; }
        break;
    case LP_STATUS_IS:
        if (n - 2 >= LP_STATUS_LEN && l->wait_cmd == LP_STATUS && f[1] == l->seq) {
            link_status_t *s = &l->st;
            s->rate = b[0]; s->slowest = b[1]; s->fastest = b[2]; s->connected = b[3] >> 7; s->queued = b[3] & 15;
            s->snr_db = lp_getf(b + 4); s->level_db = lp_getf(b + 8); s->offset_hz = lp_getf(b + 12);
            s->peer_snr_db = lp_getf(b + 16);
            memcpy(s->peer, b + 20, 6); s->peer[6] = 0;
            s->sent = lp_get32(b + 26); s->received = lp_get32(b + 30);
            s->resends = lp_get32(b + 34); s->failed = b[38] | (uint32_t)b[39] << 8;
            s->recoveries = lp_get32(b + 40);
            s->drive = n - 2 >= LP_STATUS_LEN2 ? b[45] : 255; s->peer_drive = n - 2 >= LP_STATUS_LEN2 ? b[46] : 255;
            l->reply = 0; l->got = 1;
        }
        break;
    case LP_RECEIVED:
        if (n < 9) break;
        if (l->wait_cmd) { memcpy(l->held, f, (size_t)n); l->held_n = n; } else message(l, f, n);
        break;
    case LP_SENT:
        if (n < 5) break;
        if (l->ndone < 8) { l->done[l->ndone].handle = (int16_t)(b[0] | b[1] << 8); l->done[l->ndone++].ok = b[2]; }
        break;
    }
}

/* While a call is waiting, stop as soon as something needs a callback slot. */
static void pump(link_t *l)
{
    uint8_t c;
    while (!l->held_n && l->ndone < 8) {
        int k = l->io.read(l->io.ctx, &c, 1);
        if (k < 0) l->dead = 1;
        if (k <= 0) return;
        int n = lp_decode(&l->dec, c);
        if (n) { frame(l, n); if (l->got) return; }
    }
}

static void deliver(link_t *l)
{
    while (l->ndone) {
        int h = l->done[0].handle, ok = l->done[0].ok;
        memmove(l->done, l->done + 1, sizeof l->done[0] * (size_t)--l->ndone);
        if (l->on_sent) l->on_sent(l->sent_user, h, ok);
    }
    if (l->held_n) { int n = l->held_n; message(l, l->held, n); l->held_n = 0; }
}

void link_poll(link_t *l)
{
    deliver(l);
    pump(l);
    deliver(l);
}

static int call(link_t *l, uint8_t cmd, const void *h, int hn, const void *body, int bn)
{
    if (l->dead) return LINK_ERR_IO;
    deliver(l); /* make room */
    l->seq++;
    int n = lp_encode(l->wire, cmd, l->seq, h, hn, body, bn);
    if (!n) return LINK_ERR_SIZE;
    if (l->io.write(l->io.ctx, l->wire, n) < 0) { l->dead = 1; return LINK_ERR_IO; }
    uint32_t t0 = l->io.millis(l->io.ctx);
    l->wait_cmd = cmd; l->got = 0;
    while (!l->got && !l->dead && l->io.millis(l->io.ctx) - t0 < 500) {
        pump(l);
        if (!l->got && (l->held_n || l->ndone == 8)) {
            uint8_t w = l->wait_cmd; l->wait_cmd = 0; deliver(l); l->wait_cmd = w;
        }
    }
    l->wait_cmd = 0;
    int r = l->got ? l->reply : l->dead ? LINK_ERR_IO : LINK_ERR_TIMEOUT;
    l->got = 0;
    return r;
}

int link_send(link_t *l, const void *data, int len, int want_ack)
{
    if (len < 1 || len > LINK_MSG_MAX) return LINK_ERR_SIZE;
    uint8_t a = want_ack != 0;
    return call(l, LP_SEND, &a, 1, data, len);
}
int link_set_auto(link_t *l, int slow, int fast)
{ uint8_t b[2] = { (uint8_t)slow, (uint8_t)fast }; return call(l, LP_LIMITS, b, 2, 0, 0); }
int link_set_rate(link_t *l, int rate) { return link_set_auto(l, rate, rate); }
int link_set_drive(link_t *l, int own, int peer)
{ if (own < 0 || own > 255 || peer < 0 || peer > 255) return LINK_ERR_VALUE; uint8_t b[2] = { (uint8_t)own, (uint8_t)peer }; return call(l, LP_DRIVE, b, 2, 0, 0); }
int link_set_channel(link_t *l, uint32_t hz) { uint8_t b[4]; lp_put32(b, hz); return call(l, LP_CHANNEL, b, 4, 0, 0); }
int link_get_status(link_t *l, link_status_t *o)
{ int r = call(l, LP_STATUS, 0, 0, 0, 0); if (!r && o) *o = l->st; return r; }
