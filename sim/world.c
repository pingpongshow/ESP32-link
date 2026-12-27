#include "world.h"
#include <math.h>
#include <string.h>

static int r_send(void *c, int sf, const uint8_t *d, int n)
{
    station *s = c, *o = &s->w->s[!s->id];
    if (s->sending || s->turn) return -1;
    el_modem_cfg m; el_modem_default(&m); m.fc_hz = s->freq;
    if (el_tx_start(&s->tx, &m, sf, d, n)) return -1;
    memset(&s->ts, 0, sizeof s->ts);
    s->ts.fm_rec_hz = 40000; s->ts.fm_step_hz = 458; /* like the S3 synthesiser */
    s->ts.drift_ppm_s = s->w->drift;
    txsim_start(&s->ts, s->ppm - o->ppm);
    s->sending = 1; s->ids += (d[0] & 7) == 3;
    return 0;
}
static void r_listen(void *c, int sf, float f, float trim)
{
    station *s = c;
    s->freq = f; s->trim = trim;
    if (sf > s->sf_max) s->too_slow++;
    el_rx_set_trim(&s->rx, trim); el_rx_set_sf(&s->rx, sf); s->sf = sf;
}
static void r_drive(void *c, int steps) { ((station *)c)->drive = steps; }
static int r_busy(void *c) { station *s = c; return s->turn > 0 || el_rx_busy(&s->rx); }
static float r_air(void *c, int sf, int n) { (void)c; el_modem_cfg m; el_modem_default(&m); return el_airtime_ms(&m, sf, n); }
static void r_got(void *u, const uint8_t *d, int n, const el_rx_info *i)
{ station *s = u; el_link_rx(&s->node.link, d, n, i->snr_db, i->level_db, i->cfo_hz); }

void world_init(world *w, uint64_t seed) { memset(w, 0, sizeof *w); rng_seed(&w->r, seed); w->turnaround_ms = 5; }

void world_station(world *w, int id, const el_link_cfg *c, int serial, double ppm,
                   void (*wr)(void *, const uint8_t *, int), void *ctx)
{
    station *s = &w->s[id];
    s->w = w; s->id = id; s->ppm = ppm;
    rxsim_init(&s->fe);
    el_modem_cfg m; el_modem_default(&m); m.fc_hz = c->freq_hz;
    s->sf_max = el_rate_sf(c->home); s->too_slow = 0;
    el_rx_init(&s->rx, &m, 11, r_got, s);
    el_radio r = { s, r_send, r_listen, r_busy, r_air, r_drive };
    el_node_init(&s->node, serial, c, &r, wr, ctx, (uint32_t)(rng_u(&w->r) * 4e9), w->ms);
}

void world_step(world *w)
{
    double sg = rxsim_noise_sigma(200e3);
    for (int k = 0; k < 2; k++) {       /* k receives */
        station *s = &w->s[k], *o = &w->s[!k];
        double amp = pow(10, s->snr_db / 20);
        s->fe.lsb = s->snr_db > 12 ? 12 * pow(10, (12 - s->snr_db) / 20) : 12;
        int hear = !s->sending && !s->turn, same = fabsf(s->freq - o->freq) < 1;
        int was = o->sending;
        o->ts.retune_hz = s->trim;
        el_iq8 b[250];
        if (!hear && !was) continue;
        for (int n = 0; n < 250; n++) {
            double i[4], q[4];
            for (int j = 0; j < 4; j++) {
                i[j] = q[j] = 0;
                if (was && o->sending == 1 && !txsim_next(&o->ts, &o->tx, &w->r, &i[j], &q[j])) o->sending = 2;
                if (!hear) continue;
                if (!same) i[j] = q[j] = 0;
                if (s->bursts_hz > 0) {
                    if (!s->burst && rng_u(&w->r) < s->bursts_hz / CH_FS) s->burst = (int)s->burst_us;
                    if (s->burst) { s->burst--; i[j] += 4 * rng_gauss(&w->r); q[j] += 4 * rng_gauss(&w->r); }
                }
                i[j] = amp * i[j] + sg * rng_gauss(&w->r); q[j] = amp * q[j] + sg * rng_gauss(&w->r);
            }
            if (hear) b[n] = rxsim_next(&s->fe, i, q);
        }
        uint32_t bad = s->rx.n_crc;
        if (hear) el_rx_push(&s->rx, b, 250);
        if (s->rx.n_crc != bad) el_link_damaged(&s->node.link, s->rx.crc_cfo);
    }
    w->ms++;
    for (int k = 0; k < 2; k++) {
        station *s = &w->s[k];
        if (s->sending) w->air_ms++;
        if (s->sending == 2) { s->sending = 0; s->turn = w->turnaround_ms; }
        else if (s->turn && !--s->turn) { el_rx_set_sf(&s->rx, s->sf); el_link_tx_done(&s->node.link); }
        el_node_poll(&s->node, w->ms);
    }
}
