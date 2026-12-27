#include "el_link.h"
#include <string.h>

/* Packet: type/flags(1) sender(4) dest(1) message id(2) offset(2) rates(1) ...
 *   data:  payload
 *   rates: the slowest this end can receive, and the rate asked for or agreed
 *   reply: snr in 0.5 dB(1) resend count(1) frequency offset in 10 Hz(2)
 *   identification: own drive(1) drive wanted of the other end(1) "DE CALLSIGN" */
#define HDR 11
#define ACK_LEN (HDR + 4)
enum { T_DATA = 1, T_ACK = 2, T_ID = 3 };
#define F_LAST 0x08     /* data: end of the message */
#define F_WAIT 0x08     /* reply: no room, nothing was kept */
#define F_WANT_ACK 0x10
#define VERSION 0x40 /* 0x20 had three rates */
enum { IDLE, SENDING, WAIT_ACK, REPLY_DUE, REPLYING, IDENTIFYING };

static const int SF[EL_RATES] = { 11, 10, 9, 8, 7, 6, 5 };
static const int FRAG[EL_RATES] = { 48, 80, 120, 180, 240, 240, 240 }; /* keeps SF11 packets near 1 s */
static const float NEED[EL_RATES] = { -18.5f, -15.7f, -12.8f, -10.3f, -7.5f, -4.3f, -0.5f };
#define UP_RUN 4        /* good packets before stepping up; half with 8 dB to spare */
#define UP_MARGIN 4.f   /* dB to spare before stepping up */
#define DOWN_MARGIN 1.f
#define HELD_FRAG 8     /* while the other end has no room, ask with little data */
#define HELD_MS 400
#define MEET_FRAG 16    /* short calls while looking for the other end */
#define MEET_MS 2500    /* listen this long at each meeting rate: longer than a call at both */
#define FORGET_MS 60000 /* silence after which the other end may be another board */
#define TRIM_MS 60000   /* keep following a frequency for this long after it was last heard */
#define HINT_MS 10000   /* two damaged packets this close together must agree ... */
#define HINT_HZ 1500    /* ... to within this */
#define ID_MS 540000    /* identify this often; the rules say every 10 minutes */
#define ID_QUIET_MS 15000 /* and this long after the last packet */
#define ASKS 10         /* times to ask for another drive */
#define CUT_MIN 24
#define HOLD_MIN 3
#define HOLD_MAX 48

int el_rate_sf(int r) { return r < 0 ? SF[0] : r >= EL_RATES ? SF[EL_RATES - 1] : SF[r]; }

static const char AB[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/."; /* 40 symbols */
uint32_t el_call_pack(const char *s)
{
    uint64_t v = 0;
    int n = (int)strlen(s);
    if (n < 1 || n > 6) return 0;
    for (int i = 0; i < 6; i++) {
        char c = i < n ? s[i] : ' ';
        if (c >= 'a' && c <= 'z') c = (char)(c - 32);
        const char *p = strchr(AB, c);
        if (!p || !c || (i < n && c == ' ')) return 0;
        v = v * 40 + (uint64_t)(p - AB);
    }
    return (uint32_t)v;
}
void el_call_unpack(uint32_t v, char o[7])
{
    for (int i = 5; i >= 0; i--) { o[i] = AB[v % 40]; v /= 40; }
    o[6] = 0;
    for (int i = 5; i >= 0 && o[i] == ' '; i--) o[i] = 0;
}
static uint8_t hash8(uint32_t v) /* never 0, which means everyone */
{ v ^= v >> 16; v *= 0x45d9f3bu; v ^= v >> 13; return (uint8_t)(v % 255 + 1); }

static uint32_t rnd(el_link *l, uint32_t n)
{ l->rng ^= l->rng << 13; l->rng ^= l->rng >> 17; l->rng ^= l->rng << 5; return n ? l->rng % n : 0; }
static int after(uint32_t a, uint32_t b) { return (int32_t)(a - b) >= 0; }
static uint32_t air(el_link *l, int rate, int len)
{ return (uint32_t)l->radio.airtime_ms(l->radio.ctx, SF[rate], len) + 1; }
/* Time for the other end to notice that we are sending. */
static uint32_t slot(el_link *l) { return air(l, l->rate, 0) / 3 + 2 * l->cfg.turnaround_ms + 2; }
static uint32_t ack_wait(el_link *l)
{ return air(l, l->rate, ACK_LEN) + 5 * l->cfg.turnaround_ms + slot(l) / 2 + 20; }

/* Looking for an unknown other end, at two rates in turn. */
static int meeting(const el_link *l) { return l->peer_floor < 0 && l->cfg.home < EL_MEET; }
static int home(const el_link *l) { return l->peer_floor > l->cfg.home ? l->peer_floor : l->cfg.home; }

static void listen(el_link *l) { l->radio.listen(l->radio.ctx, SF[l->rate], l->cfg.freq_hz, l->trim); }
static void set_rate(el_link *l, int r)
{
    if (r == l->rate) return;
    l->rate = r; listen(l);
}
static void turn(el_link *l) /* to the other meeting rate */
{
    set_rate(l, l->rate == EL_MEET ? l->cfg.home : EL_MEET);
    l->t_turn = l->now + MEET_MS + rnd(l, MEET_MS / 4); /* two boards must not stay in step */
}

void el_link_defaults(el_link_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->freq_hz = 2450e6f; /* between Wi-Fi channels 6 and 11 */ c->slow = 0; c->fast = EL_RATES - 1; c->home = 0;
    c->recover_ms = 4000; c->give_up_ms = 60000; c->turnaround_ms = 5; c->retune = 1;
}

void el_link_init(el_link *l, const el_link_cfg *c, const el_radio *r, const el_link_events *e,
                  uint32_t seed, uint32_t now)
{
    memset(l, 0, sizeof *l);
    l->cfg = *c; l->radio = *r; l->ev = *e;
    l->rng = seed * 2654435761u + 1; if (!l->rng) l->rng = 1;
    l->call = el_call_pack(c->call); l->peer_id = c->peer[0] ? el_call_pack(c->peer) : 0;
    l->now = l->last_ok = l->last_try = now;
    l->rate = l->old_rate = c->home; l->proposed = l->peer_floor = -1;
    l->cut = FRAG[EL_RATES - 1]; l->bad_rate = EL_RATES; l->hold_len = HOLD_MIN; l->last_heard = now; l->t_turn = now + MEET_MS;
    if (l->cfg.slow < c->home) l->cfg.slow = c->home;
    l->next_handle = 1; l->next_id = (uint16_t)rnd(l, 65536);
    l->t_next = now; l->t_id = now - ID_MS; l->ask = EL_NO_DRIVE; l->st.peer_drive = EL_NO_DRIVE;
    listen(l);
}

int el_link_space(const el_link *l)
{ int n = 0; for (int i = 0; i < EL_QUEUE; i++) n += !l->q[i].used; return n; }

int el_link_send(el_link *l, const uint8_t *d, int len, int want_ack)
{
    if (len < 1 || len > EL_MSG_MAX) return EL_ERR_SIZE;
    for (int i = 0; i < EL_QUEUE; i++) {
        el_msg *m = &l->q[(l->qh + i) % EL_QUEUE];
        if (m->used) continue;
        m->used = 1; m->len = len; m->want_ack = want_ack; m->id = l->next_id++;
        m->handle = l->next_handle; l->next_handle = l->next_handle % 30000 + 1;
        memcpy(m->data, d, (size_t)len);
        if (i == 0) { l->off = l->tries = l->since_ok = 0; l->t_start = l->now; }
        return m->handle;
    }
    return EL_ERR_FULL;
}

int el_link_set_limits(el_link *l, int slow, int fast)
{
    if (slow < 0 || fast >= EL_RATES || slow > fast || fast < l->cfg.home) return -1;
    if (slow < l->cfg.home) slow = l->cfg.home;
    l->cfg.slow = slow; l->cfg.fast = fast; l->step_hold = 0;
    return 0;
}

void el_link_set_channel(el_link *l, float hz) { l->cfg.freq_hz = hz; l->trim = l->target_trim = 0; l->trimmed = l->hinted = 0; listen(l); }

static int clamp(const el_link *l, int r) /* what both ends can hear comes first */
{ r = r < l->cfg.slow ? l->cfg.slow : r > l->cfg.fast ? l->cfg.fast : r; return r < home(l) ? home(l) : r; }

void el_link_get_status(const el_link *l, el_link_status *s)
{
    *s = l->st;
    s->rate = l->rate; s->sf = SF[l->rate]; s->slow = clamp(l, 0); s->fast = clamp(l, EL_RATES - 1);
    s->connected = l->fresh; s->queued = EL_QUEUE - el_link_space(l);
}

static void own_drive(el_link *l, int d)
{
    l->st.drive = d < 0 ? 0 : d > l->cfg.drive_max ? l->cfg.drive_max : d;
    if (l->radio.drive) l->radio.drive(l->radio.ctx, l->st.drive);
}
int el_link_set_drive(el_link *l, int own, int peer)
{
    if (own != EL_NO_DRIVE && (own < 0 || own > l->cfg.drive_max)) return -1;
    if (peer != EL_NO_DRIVE && (!l->cfg.station[0] || peer < 0 || peer > l->cfg.drive_max)) return -1;
    if (own != EL_NO_DRIVE) own_drive(l, own);
    if (peer != EL_NO_DRIVE) { l->ask = peer; l->asks = 0; l->t_ask = l->now; l->st.peer_drive = EL_NO_DRIVE; }
    return 0;
}

static int header(el_link *l, int type, uint16_t id, int off, int want)
{
    uint8_t *p = l->pkt;
    p[0] = (uint8_t)(VERSION | type);
    for (int i = 0; i < 4; i++) p[1 + i] = (uint8_t)(l->call >> (8 * i));
    p[5] = l->peer_id ? hash8(l->peer_id) : 0;
    p[6] = (uint8_t)id; p[7] = (uint8_t)(id >> 8);
    p[8] = (uint8_t)off; p[9] = (uint8_t)(off >> 8);
    p[10] = (uint8_t)(l->cfg.home | want << 4);
    return HDR;
}

/* The rate we would like next, from what the other end reports. */
static int wanted(el_link *l)
{
    int r = l->rate;
    if (r != clamp(l, r)) return clamp(l, r);
    if (l->losses >= 2 || (l->fresh && l->st.peer_snr_db < NEED[r] + DOWN_MARGIN)) return clamp(l, r - 1);
    for (int k = l->cfg.fast; k > r; k--) {
        if (l->step_hold && k >= l->bad_rate) continue;
        float spare = l->st.peer_snr_db - NEED[k];
        if (spare >= UP_MARGIN && l->good_run >= (spare >= 8 ? UP_RUN / 2 : UP_RUN)) return k;
    }
    return r;
}

static void finish(el_link *l, int ok)
{
    el_msg *m = &l->q[l->qh];
    int h = m->handle;
    m->used = 0;
    l->qh = (l->qh + 1) % EL_QUEUE;
    l->off = l->tries = l->since_ok = l->held = 0; l->t_start = l->now;
    if (!ok) l->st.failed++;
    if (l->ev.on_sent) l->ev.on_sent(l->ev.user, h, ok);
}

/* This rate failed. If it is the same one again, wait longer before the next try. A
 * short outage fails one rate after another, and must not count as a repeat. */
static void failed(el_link *l, int rate)
{
    if (rate != l->bad_rate) l->hold_len = HOLD_MIN;
    l->bad_rate = rate;
    l->step_hold = l->st.peer_snr_db < NEED[rate] + UP_MARGIN ? 12 : l->hold_len;
    l->hold_len = l->hold_len * 2 > HOLD_MAX ? HOLD_MAX : l->hold_len * 2;
}

static void go_home(el_link *l)
{
    if (l->fresh && l->losses >= 2 && l->rate > home(l)) failed(l, l->old_rate > l->rate ? l->old_rate : l->rate);
    float keep = l->trimmed && !after(l->now, l->t_trim + TRIM_MS) ? l->target_trim : 0;
    int r = home(l), moved = l->rate != r || l->trim != keep;
    if (l->fresh) l->st.recoveries++;
    l->fresh = 0; l->proposed = -1; l->prove_by = 0; l->old_rate = r;
    l->good_run = l->losses = 0;
    l->trim = l->target_trim = keep; if (!keep) l->trimmed = 0;
    l->rate = r; l->t_turn = l->now + MEET_MS;
    l->last_ok = l->last_try = l->now;
    if (moved) listen(l);
}

static void transmit(el_link *l)
{
    el_msg *m = &l->q[l->qh];
    int left = m->len - l->off, most, n, blind = !m->want_ack && l->peer_floor < 0;
    /* Nobody will answer and nobody is known, so each part goes out at both meeting rates.
     * Every board can send SF11, even one that cannot receive it. */
    l->tx_rate = blind ? (l->twice ? 0 : EL_MEET) : l->rate;
    most = l->held ? HELD_FRAG : blind ? FRAG[0] : meeting(l) ? MEET_FRAG : FRAG[l->rate];
    if (m->want_ack && most > l->cut) most = l->cut;
    n = left < most ? left : most;
    int want = l->proposed >= 0 ? l->proposed : m->want_ack && !meeting(l) ? wanted(l) : l->rate;
    if (want != l->rate && l->proposed < 0) { l->proposed = want; l->old_rate = l->rate; }
    int h = header(l, T_DATA, m->id, l->off, want);
    if (n == left) l->pkt[0] |= F_LAST;
    if (m->want_ack) l->pkt[0] |= F_WANT_ACK;
    memcpy(l->pkt + h, m->data + l->off, (size_t)n);
    l->frag = n;
    if (l->radio.send(l->radio.ctx, SF[l->tx_rate], l->pkt, h + n)) { l->t_next = l->now + 5; return; }
    l->state = SENDING; l->id_owed = 1; l->st.tx_packets++;
    if (l->tries++) l->st.resends++;
}

static int id_text(const el_link *l, char *o)
{ memcpy(o, "DE ", 3); strcpy(o + 3, l->cfg.station); return 3 + (int)strlen(l->cfg.station); }
/* Send the call sign if one is due. */
static int identify(el_link *l)
{
    if (!l->cfg.station[0]) return 0;
    uint32_t quiet = ID_QUIET_MS + 250u * (hash8(l->call) & 15); /* not both ends at once */
    int asking = l->ask != EL_NO_DRIVE && after(l->now, l->t_ask);
    if (asking && l->asks >= ASKS) { l->ask = EL_NO_DRIVE; asking = 0; }
    if (!l->id_now && !asking && !(l->id_owed && (l->now - l->t_id >= ID_MS || l->now - l->t_tx >= quiet))) return 0;
    if (!after(l->now, l->t_next)) return 0;
    char text[16];
    int h = header(l, T_ID, 0, 0, l->rate), n = id_text(l, text);
    l->pkt[h] = (uint8_t)l->st.drive; l->pkt[h + 1] = (uint8_t)(asking ? l->ask : EL_NO_DRIVE);
    memcpy(l->pkt + h + 2, text, (size_t)n);
    if (l->radio.send(l->radio.ctx, SF[l->rate], l->pkt, h + 2 + n)) { l->t_next = l->now + 5; return 1; }
    if (asking) { l->asks++; l->t_ask = l->now + 3 * air(l, l->rate, h + 2 + n) + 200 + rnd(l, 200); }
    l->state = IDENTIFYING; l->id_owed = l->id_now = 0; l->t_id = l->now;
    return 1;
}

void el_link_tx_done(el_link *l)
{
    l->t_tx = l->now;
    if (l->state == IDENTIFYING) {
        l->state = IDLE; l->t_next = l->now + 2 * l->cfg.turnaround_ms;
        if (l->ask != EL_NO_DRIVE) l->t_next += 2 * air(l, l->rate, HDR + 18); /* room for the answer */
        return;
    }
    if (l->state == REPLYING) {
        l->state = IDLE;
        if (l->reply_rate != l->rate) {
            l->old_rate = l->rate;
            set_rate(l, l->reply_rate);
            /* long enough for several tries by the other end at both rates */
            int s = l->old_rate < l->rate ? l->old_rate : l->rate;
            l->prove_by = l->now + 2 * (air(l, s, HDR + FRAG[s]) + air(l, s, ACK_LEN)) + 200;
            if (!l->prove_by) l->prove_by = 1;
        }
        if (l->trim != l->target_trim) { l->trim = l->target_trim; listen(l); }
        /* let the other end carry on before we start anything */
        l->t_next = l->now + slot(l) * (2 + rnd(l, 4));
    } else if (l->state == SENDING) {
        el_msg *m = &l->q[l->qh];
        if (m->want_ack) { l->state = WAIT_ACK; l->last_try = l->now; l->t_next = l->now + ack_wait(l); return; }
        l->state = IDLE;
        if (l->peer_floor < 0) { /* see transmit() */
            l->twice = !l->twice;
            if (l->twice) { l->t_next = l->now + 2; return; }
        } else l->twice = 0;
        l->off += l->frag; l->tries = 0;
        l->t_next = l->now + 2;
        if (l->off >= m->len) { finish(l, 1); l->t_next = l->now + slot(l) * (1 + rnd(l, 3)); }
    }
}

static void no_reply(el_link *l)
{
    l->state = IDLE;
    l->since_ok++; l->losses++; l->good_run = 0;
    if (l->losses > 4) l->losses = 4;
    /* Shorter packets get through more often, and so does the request to slow down. */
    l->cut = l->frag / 2 < CUT_MIN ? CUT_MIN : l->frag / 2;
    /* The reply agreeing a new rate may be what was lost, so try both. Not strictly in
     * turn: two ends doing this at once could miss each other every time. */
    if (meeting(l)) turn(l);
    else if (l->proposed >= 0 && (l->since_ok < 2 || rnd(l, 3))) set_rate(l, l->rate == l->old_rate ? l->proposed : l->old_rate);
    /* Spread the retries over the time left before recovery. */
    l->t_next = l->now + rnd(l, 3) * slot(l) + (l->since_ok > 2 ? l->cfg.recover_ms / 16 : 0);
}

void el_link_poll(el_link *l, uint32_t now)
{
    l->now = now;
    if (l->state == SENDING || l->state == REPLYING || l->state == IDENTIFYING) return;
    if (l->state == REPLY_DUE) {
        if (!after(now, l->t_next)) return;
        l->state = l->radio.send(l->radio.ctx, SF[l->rate], l->pkt, ACK_LEN) ? IDLE : REPLYING;
        if (l->state == REPLYING) l->id_owed = 1;
        return;
    }
    int busy = l->radio.busy(l->radio.ctx);

    if (l->state == WAIT_ACK) {
        if (!after(now, l->t_next) || (busy && !after(now, l->t_next + ack_wait(l)))) return;
        no_reply(l);
    }
    if (busy) {
        if (after(now, l->t_next)) l->t_next = now + rnd(l, 3) * slot(l) / 2 + 2;
        return;
    }
    if (l->prove_by && after(now, l->prove_by)) { l->prove_by = 0; set_rate(l, l->old_rate); }

    /* Recovery. Both ends time this from the last exchange. The sender stops
     * trying a little early so that it never restarts the other end's timer. */
    uint32_t base = after(l->last_try, l->last_ok) ? l->last_try : l->last_ok, idle = now - base;
    int away = (!meeting(l) && l->rate != home(l)) || l->fresh || l->trim != 0;
    if (away && idle >= l->cfg.recover_ms) go_home(l);
    if (l->peer_floor >= 0 && !l->fresh && now - l->last_heard > FORGET_MS) { l->peer_floor = -1; l->t_turn = now; }
    el_msg *m = &l->q[l->qh];
    /* Calls change rate themselves, after each try. */
    if (meeting(l) && after(now, l->t_turn) && !m->used) turn(l);

    if (identify(l)) return;
    if (!m->used || !after(now, l->t_next)) return;
    if (now - l->t_start > l->cfg.give_up_ms) { finish(l, 0); return; }
    if (!meeting(l) && l->rate != home(l)) {
        if (now - l->last_ok > l->cfg.recover_ms * 3 / 4 || l->since_ok >= 10) {
            /* contact lost: stay silent until both ends are home */
            return;
        }
    }
    transmit(l);
}

static void heard_peer(el_link *l, float snr, float level, float cfo, uint32_t src, int floor)
{
    /* With several boards about, the least able counts. */
    if (floor >= l->peer_floor || src == l->floor_of) { l->peer_floor = floor; l->floor_of = src; }
    l->last_heard = l->now; l->twice = 0;
    l->st.rx_packets++;
    l->st.snr_db = snr; l->st.level_db = level; l->st.cfo_hz = cfo + l->trim;
    el_call_unpack(src, l->st.peer);
    l->prove_by = 0;
    /* The offset left after retuning; correct it once it is worth the retune. */
    if (l->cfg.retune && (cfo > 2000 || cfo < -2000)) l->target_trim = l->trim + cfo;
    l->t_trim = l->now; l->trimmed = 2; l->hinted = 0;
}

void el_link_damaged(el_link *l, float cfo)
{
    float at = l->trim + cfo, d = at - l->hint;
    int same = l->hinted && !after(l->now, l->t_hint + HINT_MS) && d < HINT_HZ && d > -HINT_HZ;
    l->hint = at; l->t_hint = l->now; l->hinted = 1;
    if (!l->cfg.retune || l->trimmed == 2 || !same || (cfo < 2000 && cfo > -2000)) return;
    if (l->state != IDLE && l->state != WAIT_ACK) return;
    l->trim = l->target_trim = at; l->t_trim = l->now; l->trimmed = 1; l->hinted = 0;
    listen(l);
}

void el_link_rx(el_link *l, const uint8_t *d, int len, float snr, float level, float cfo)
{
    if (len < HDR || (d[0] & 0xE0) != VERSION) return;
    uint32_t src = d[1] | (uint32_t)d[2] << 8 | (uint32_t)d[3] << 16 | (uint32_t)d[4] << 24;
    if (src == l->call || (d[5] && d[5] != hash8(l->call)) || (l->peer_id && src != l->peer_id)) return;
    uint16_t id = (uint16_t)(d[6] | d[7] << 8);
    int off = d[8] | d[9] << 8, want = d[10] >> 4, floor = d[10] & 15, type = d[0] & 7;
    if (want >= EL_RATES || floor > EL_MEET || l->state == SENDING || l->state >= REPLY_DUE) return;

    if (type == T_ID) {
        char text[16];
        int n = l->cfg.station[0] ? id_text(l, text) : 0;
        if (len < HDR + 2 || l->state == WAIT_ACK) return;
        l->st.peer_drive = d[HDR];
        /* An order counts only from the same station. */
        if (d[HDR + 1] != EL_NO_DRIVE && n && len == HDR + 2 + n && !memcmp(d + HDR + 2, text, (size_t)n)) {
            own_drive(l, d[HDR + 1]);
            l->id_now = 1; l->t_next = l->now + 2 * l->cfg.turnaround_ms;
        } else if (d[HDR + 1] == EL_NO_DRIVE && l->ask != EL_NO_DRIVE && l->asks) l->ask = EL_NO_DRIVE;
        return;
    }
    if (type == T_ACK) {
        el_msg *m = &l->q[l->qh];
        if (len < ACK_LEN || !m->used || !m->want_ack || id != m->id || off > m->len || off < l->off) return;
        if (l->state != WAIT_ACK) return;
        heard_peer(l, snr, level, cfo, src, floor);
        l->state = IDLE;
        l->st.peer_snr_db = (float)(int8_t)d[11] * 0.5f;
        l->last_ok = l->now; l->fresh = 1;
        if (l->tries <= 1) { l->good_run++; if (l->losses) l->losses--; if (l->good_run >= 24 && l->rate >= l->bad_rate) l->hold_len = HOLD_MIN; } else l->good_run = 0;
        if (l->step_hold) l->step_hold--;
        if (l->frag >= l->cut) l->cut = l->cut * 2 > FRAG[EL_RATES - 1] ? FRAG[EL_RATES - 1] : l->cut * 2;
        l->tries = l->since_ok = 0;
        if (want != l->rate) {
            /* Do not bounce straight back up, above all if the signal is weak. */
            if (want < l->rate) failed(l, l->rate);
            l->old_rate = l->rate; set_rate(l, want);
            l->good_run = l->losses = 0;
        }
        l->proposed = -1;
        if (l->trim != l->target_trim) { l->trim = l->target_trim; listen(l); }
        l->off = off;
        l->held = (d[0] & F_WAIT) != 0;
        l->t_next = l->now + (l->held ? HELD_MS : 2 * l->cfg.turnaround_ms);
        l->t_start = l->now; /* progress: restart the give-up timer */
        if (off >= m->len) { finish(l, 1); l->t_next = l->now + 2 * l->cfg.turnaround_ms + rnd(l, 8) * slot(l); }
        return;
    }
    if (type != T_DATA) return;
    heard_peer(l, snr, level, cfo, src, floor);
    int n = len - HDR, last = d[0] & F_LAST, known = l->rx_have && src == l->rx_src && id == l->rx_id;
    if (!known) { l->rx_have = 1; l->rx_src = src; l->rx_id = id; l->rx_off = 0; l->rx_done = 0; }
    int deliver = 0, wait = 0;
    /* Offsets, not counts: a resend may be cut differently at another rate. */
    if (!l->rx_done && off <= l->rx_off && off + n > l->rx_off && off + n <= EL_MSG_MAX) {
        if (l->ev.ready && !l->ev.ready(l->ev.user)) wait = 1;
        else {
            memcpy(l->rx + off, d + HDR, (size_t)n);
            l->rx_off = off + n;
            if (last) { l->rx_done = 1; deliver = 1; }
        }
    } else if (known) l->rx_errs++;
    if (d[0] & F_WANT_ACK) {
        l->last_ok = l->now; l->fresh = 1;
        l->since_ok = 0; /* the other end is there, so keep trying to reach it */
        if (l->state == WAIT_ACK) l->state = IDLE; /* both sent at once; answer first, resend later */
        l->proposed = -1;
        l->reply_rate = clamp(l, want);
        int h = header(l, T_ACK, id, l->rx_off, l->reply_rate);
        l->pkt[5] = hash8(src);
        if (wait) l->pkt[0] |= F_WAIT;
        float s2 = snr * 2;
        l->pkt[h] = (uint8_t)(int8_t)(s2 > 127 ? 127 : s2 < -128 ? -128 : s2);
        l->pkt[h + 1] = l->rx_errs;
        int c = (int)(l->st.cfo_hz / 10);
        l->pkt[h + 2] = (uint8_t)c; l->pkt[h + 3] = (uint8_t)(c >> 8);
        /* The sender is still switching to receive. Answering at once would
         * lose the start of the reply, which at SF7 is the whole preamble. */
        l->state = REPLY_DUE; l->t_next = l->now + 2 * l->cfg.turnaround_ms;
    } else {
        l->last_try = l->now; /* more may follow: stay at the rate it was heard at */
        if (l->trim != l->target_trim) { l->trim = l->target_trim; listen(l); }
    }
    if (deliver && l->ev.on_message) {
        char from[7];
        el_call_unpack(src, from);
        l->ev.on_message(l->ev.user, from, l->rx, l->rx_off);
    }
}
