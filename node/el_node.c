#include "el_node.h"
#include <string.h>
#define SERIAL_IDLE_MS 20

static void out(el_node *n, uint8_t cmd, uint8_t seq, const void *h, int hn, const void *b, int bn)
{ int k = lp_encode(n->wire, cmd, seq, h, hn, b, bn); if (k) n->write(n->ctx, n->wire, k); }

static void on_message(void *u, const char *from, const uint8_t *d, int len)
{
    el_node *n = u;
    if (n->serial) n->write(n->ctx, d, len); else out(n, LP_RECEIVED, 0, from, 7, d, len);
}
static void on_sent(void *u, int handle, int ok)
{
    el_node *n = u;
    uint8_t b[3] = { (uint8_t)handle, (uint8_t)(handle >> 8), (uint8_t)ok };
    if (!n->serial) out(n, LP_SENT, 0, b, 3, 0, 0);
}

static int ready(void *u) { el_node *n = u; return !n->serial || !n->room || n->room(n->ctx) >= EL_MSG_MAX; }

void el_node_init(el_node *n, int serial, const el_link_cfg *c, const el_radio *r,
                  void (*write)(void *, const uint8_t *, int), void *ctx, uint32_t seed, uint32_t now)
{
    memset(n, 0, sizeof *n);
    n->serial = serial; n->write = write; n->ctx = ctx; n->now = now;
    el_link_events e = { n, on_message, on_sent, ready };
    el_link_init(&n->link, c, r, &e, seed, now);
}

static void command(el_node *n, int len)
{
    uint8_t *f = n->dec.raw, *b = f + 2;
    int bn = len - 2, r = -5;
    switch (f[0]) {
    case LP_SEND: r = bn >= 2 ? el_link_send(&n->link, b + 1, bn - 1, b[0]) : -2; break;
    case LP_LIMITS: if (bn == 2 && !el_link_set_limits(&n->link, b[0], b[1])) r = 0; break;
    case LP_CHANNEL: {
        uint32_t hz = bn == 4 ? lp_get32(b) : 0;
        /* A licensed station keeps the whole signal inside the amateur band, 2390 to 2450 MHz. */
        if (hz >= 2400000000u && hz <= (n->link.cfg.station[0] ? 2449800000u : 2483500000u)) { el_link_set_channel(&n->link, (float)hz); r = 0; }
        break;
    }
    case LP_DRIVE: if (bn == 2 && !el_link_set_drive(&n->link, b[0], b[1])) r = 0; break;
    case LP_STATUS: {
        el_link_status s; uint8_t o[LP_STATUS_LEN2] = {0};
        el_link_get_status(&n->link, &s);
        o[0] = (uint8_t)s.rate; o[1] = (uint8_t)s.slow; o[2] = (uint8_t)s.fast;
        o[3] = (uint8_t)(s.connected << 7 | s.queued);
        lp_putf(o + 4, s.snr_db); lp_putf(o + 8, s.level_db); lp_putf(o + 12, s.cfo_hz); lp_putf(o + 16, s.peer_snr_db);
        memcpy(o + 20, s.peer, 6);
        lp_put32(o + 26, s.tx_packets); lp_put32(o + 30, s.rx_packets); lp_put32(o + 34, s.resends);
        o[38] = (uint8_t)s.failed; o[39] = (uint8_t)(s.failed >> 8); lp_put32(o + 40, s.recoveries);
        o[45] = (uint8_t)s.drive; o[46] = (uint8_t)s.peer_drive;
        out(n, LP_STATUS_IS, f[1], o, sizeof o, 0, 0);
        return;
    }
    }
    uint8_t a[2] = { (uint8_t)r, (uint8_t)(r >> 8) };
    out(n, LP_REPLY, f[1], a, 2, 0, 0);
}

int el_node_space(const el_node *n) { return n->serial ? EL_MSG_MAX - n->n : LP_WIRE_MAX; }

static void flush(el_node *n)
{ if (n->n && el_link_send(&n->link, n->in, n->n, 1) > 0) n->n = 0; }

void el_node_from_host(el_node *n, const uint8_t *d, int len)
{
    for (int i = 0; i < len; i++) {
        if (n->serial) {
            if (n->n == EL_MSG_MAX) flush(n);
            if (n->n < EL_MSG_MAX) n->in[n->n++] = d[i]; /* see el_node_space() */
        } else { int k = lp_decode(&n->dec, d[i]); if (k) command(n, k); }
    }
    if (len) n->t_in = n->now;
}

void el_node_poll(el_node *n, uint32_t now)
{
    n->now = now;
    if (n->serial && n->n && (n->n == EL_MSG_MAX || now - n->t_in >= SERIAL_IDLE_MS)) flush(n);
    el_link_poll(&n->link, now);
}
