/* Whole system: host library - node - link - modem - simulated radio, twice.
 * Each scenario runs in its own process.  test_link [scenario] */
#include "../sim/world.h"
#include "../host/src/esp32link.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#define BUF 65536
typedef struct { uint8_t d[BUF]; unsigned r, w; } fifo;
typedef struct { station *s; fifo f; link_t l; int got, bad, dup, oks, fails, next; long bytes; char text[64]; } end;
static world W; static end E[2];
static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("    FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static void to_host(void *c, const uint8_t *d, int n)
{ end *e = c; for (int i = 0; i < n; i++) e->f.d[e->f.w++ % BUF] = d[i]; if (e->f.w - e->f.r > BUF) { printf("overflow\n"); exit(3); } }
static int rd(void *c, uint8_t *b, int m) { end *e = c; int k = 0; while (k < m && e->f.r != e->f.w) b[k++] = e->f.d[e->f.r++ % BUF]; return k; }
static int wr(void *c, const uint8_t *b, int n) { end *e = c; el_node_from_host(&e->s->node, b, n); return n; }
static uint32_t ms(void *c) { static uint32_t t; (void)c; return t++; } /* the node answers at once */

/* Test messages: number, then bytes derived from it. */
static int make(uint8_t *d, int k, int len) { for (int i = 0; i < len; i++) d[i] = (uint8_t)(k * 31 + i * 7 + (i >> 3)); d[0] = (uint8_t)k; d[1] = (uint8_t)(k >> 8); return len; }
static void got(void *u, const char *from, const uint8_t *d, int n)
{
    end *e = u; uint8_t x[1024]; int k = d[0] | d[1] << 8; (void)from;
    e->got++; e->bytes += n;
    make(x, k, n);
    if (memcmp(x, d, (size_t)n)) e->bad++;
    if (k < e->next) e->dup++;
    e->next = k + 1;
}
static void sent(void *u, int h, int ok) { end *e = u; (void)h; if (ok) e->oks++; else e->fails++; }

static int floor_[2]; /* 1: this station cannot receive SF11 */
static void station_(int k, double ppm, int serial, const char *peer0)
{
    el_link_cfg c; el_link_defaults(&c); c.home = floor_[k];
    strcpy(c.call, k ? "BRAVO" : "ALPHA");
    if (peer0) strcpy(c.peer, k ? "ALPHA" : peer0);
    world_station(&W, k, &c, serial, ppm, to_host, &E[k]);
}
static void setup(uint64_t seed, double snr, double ppm0, double ppm1, int serial, const char *peer0)
{
    world_init(&W, seed + (getenv("SEED") ? 1000 * (uint64_t)atoi(getenv("SEED")) : 0)); /* other random runs */
    for (int k = 0; k < 2; k++) {
        E[k].s = &W.s[k]; W.s[k].snr_db = snr;
        station_(k, k ? ppm1 : ppm0, serial, peer0);
        if (serial) continue;
        link_io_t io = { &E[k], rd, wr, ms };
        link_init(&E[k].l, &io);
        link_on_receive(&E[k].l, got, &E[k]); link_on_sent(&E[k].l, sent, &E[k]);
    }
}
static void run(int t) { while (t--) { world_step(&W); if (!W.s[0].node.serial) { link_poll(&E[0].l); link_poll(&E[1].l); } } }
static void show(const char *s)
{
    link_status_t a; link_get_status(&E[0].l, &a);
    printf("    %6.1f s  %-22s A->B %d of %d ok, rate %d, SNR %.1f, resends %u, recoveries %u\n",
           W.ms / 1e3, s, E[1].got, E[0].oks + E[0].fails, a.rate, a.peer_snr_db, a.resends, a.recoveries);
}
/* Keep station k's queue topped up with numbered messages until n are sent. */
static int feed(int k, int *i, int n, int len)
{ uint8_t d[1024]; while (*i < n) { make(d, *i, len); int h = link_send(&E[k].l, d, len, 1); if (h == LINK_ERR_FULL) break; if (h < 0) { CHECK(h > 0); return 0; } (*i)++; } return 1; }
static int until_sent(int k, int n, int len, int limit)
{ int i = 0, t0 = E[k].oks + E[k].fails, t = 0; for (; E[k].oks + E[k].fails - t0 < n && t < limit; t++) { feed(k, &i, n, len); run(1); } return t; }
static void clean(int k) { CHECK(!E[k].bad); CHECK(!E[k].dup); }

static void s_hello(void)
{
    setup(1, 0, 9, -5, 0, 0);
    CHECK(link_send(&E[0].l, "", 0, 1) == LINK_ERR_SIZE);
    until_sent(0, 1, 12, 8000); until_sent(1, 1, 12, 8000);
    CHECK(E[0].got == 1 && E[1].got == 1 && E[0].oks == 1 && E[1].oks == 1); clean(0); clean(1);
    link_status_t s; CHECK(!link_get_status(&E[1].l, &s));
    printf("    B hears %s at %.1f dB, offset %.0f Hz\n", s.peer, s.snr_db, s.offset_hz);
    CHECK(!strcmp(s.peer, "ALPHA") && fabs(s.snr_db) < 2 && fabs(s.offset_hz - 14 * 2440) < 1500);
}
static void s_file(void)
{
    setup(2, 5, 9, -5, 0, "BRAVO");
    int n = 40, t = until_sent(0, n, 500, 120000);
    show("20 kB file");
    printf("    %.1f kbps including the slow start\n", n * 500 * 8.0 / t);
    CHECK(E[1].got == n && E[0].oks == n && E[1].bytes == n * 500); clean(1);
    CHECK(W.s[0].node.link.rate >= LINK_SF7);
}
static void s_weak(void)
{
    setup(3, -16.5, 9, -5, 0, "BRAVO");
    until_sent(0, 8, 40, 90000); show("-16.5 dB");
    CHECK(E[0].oks == 8 && E[1].got == 8); clean(1); CHECK(W.s[0].node.link.rate == 0);
}
static void s_offset(void)
{
    setup(4, -15, 10.2, -10.3, 0, "BRAVO"); /* 50 kHz apart */
    until_sent(0, 8, 40, 90000); show("50 kHz apart, -15 dB");
    CHECK(E[0].oks == 8 && E[1].got == 8); clean(1);
    printf("    receivers retuned by %.0f and %.0f Hz\n", W.s[0].trim, W.s[1].trim);
    CHECK(fabs(W.s[1].trim - 50000) < 3000 && fabs(W.s[0].trim + 50000) < 3000);
}
static void s_fade(void)
{
    setup(5, 5, 3, 0, 0, "BRAVO");
    int i = 0, n = 60;
    for (int t = 0; t < 150000 && E[0].oks + E[0].fails < n; t++) {
        double s = t < 12000 ? 5 : t < 24000 ? -40 : t < 40000 ? 5 : t < 60000 ? -8 : 5;
        if (t == 12000) show("before fade");
        if (t == 24000) { show("after 12 s of silence"); CHECK(W.s[0].node.link.rate == 0 && W.s[1].node.link.rate == 0); }
        if (t == 40000) { show("signal back"); CHECK(W.s[0].node.link.rate >= LINK_SF7); }
        if (t == 60000) { show("after 20 s at -8 dB"); CHECK(W.s[0].node.link.rate == LINK_SF9 || W.s[0].node.link.rate == LINK_SF8); }
        W.s[0].snr_db = W.s[1].snr_db = s;
        feed(0, &i, n, 400); run(1);
    }
    show("end");
    CHECK(E[0].oks == n && E[1].got == n); clean(1);
}
static void s_oneway_fade(void)
{   /* only replies are lost: the hardest case for keeping both ends together */
    setup(6, 5, 3, 0, 0, "BRAVO");
    int i = 0, n = 30;
    for (int t = 0; t < 240000 && E[0].oks + E[0].fails < n; t++) {
        W.s[1].snr_db = 5; W.s[0].snr_db = (t / 3000) % 3 == 1 ? -40 : 5;
        feed(0, &i, n, 300); run(1);
    }
    show("replies cut 1/3 of time");
    CHECK(E[0].oks == n && E[1].got == n); clean(1);
}
static void s_both(void)
{
    setup(7, 5, 3, 0, 0, "BRAVO");
    int a = 0, b = 0, n = 25;
    for (int t = 0; t < 150000 && (E[0].oks < n || E[1].oks < n); t++) { feed(0, &a, n, 200); feed(1, &b, n, 200); run(1); }
    show("both ends sending"); printf("    B->A %d ok, %d received\n", E[1].oks, E[0].got);
    CHECK(E[0].oks == n && E[1].oks == n && E[0].got == n && E[1].got == n); clean(0); clean(1);
}
static void s_lock(void)
{
    setup(8, 5, 3, 0, 0, "BRAVO");
    CHECK(link_set_rate(&E[0].l, 7) == LINK_ERR_VALUE && link_set_auto(&E[0].l, 2, 1) == LINK_ERR_VALUE);
    CHECK(!link_set_rate(&E[0].l, LINK_MEDIUM)); /* one end only */
    until_sent(0, 15, 300, 60000); show("locked to medium");
    CHECK(E[0].oks == 15 && W.s[0].node.link.rate == LINK_MEDIUM && W.s[1].node.link.rate == LINK_MEDIUM); clean(1);
    CHECK(!link_set_auto(&E[0].l, LINK_SF11, LINK_FASTEST));
    until_sent(0, 10, 300, 60000); show("automatic again");
    CHECK(W.s[0].node.link.rate >= LINK_SF7);
}
static void s_edge(void)
{   /* around the SF7 limit: many losses, nothing corrupted, repeated or missing */
    setup(9, -8.5, 3, 0, 0, "BRAVO");
    CHECK(!link_set_rate(&E[0].l, LINK_FAST));
    until_sent(0, 25, 300, 170000); show("locked fast, -8.5 dB");
    CHECK(E[0].oks == 25 && E[1].got == 25); clean(1);
}
static void s_giveup(void)
{
    setup(10, -60, 0, 0, 0, "BRAVO");
    int t = until_sent(0, 1, 40, 90000);
    printf("    gave up after %.0f s\n", t / 1e3);
    CHECK(E[0].fails == 1 && E[1].got == 0 && t > 55000 && t < 70000);
    W.s[0].snr_db = W.s[1].snr_db = 5;
    until_sent(0, 1, 40, 20000); CHECK(E[0].oks == 1 && E[1].got == 1);
}
static void s_noack(void)
{
    setup(11, 5, 0, 5, 0, 0);
    uint8_t d[200]; int n = 0;
    for (int t = 0; t < 90000 && E[0].oks < 10; t++) { if (n < 10) { make(d, n, 100); if (link_send(&E[0].l, d, 100, 0) > 0) n++; } run(1); }
    run(3000); printf("    without replies: %d of 10 arrived\n", E[1].got);
    CHECK(E[0].oks == 10 && E[1].got >= 9); clean(1); /* nothing is sent again, so one may go missing */
}
static void s_channel(void)
{
    setup(12, 5, 0, 0, 0, "BRAVO");
    CHECK(link_set_channel(&E[0].l, 5000) == LINK_ERR_VALUE);
    CHECK(!link_set_channel(&E[0].l, 2445000000u)); uint8_t d[20]; make(d, 0, 20);
    CHECK(link_send(&E[0].l, d, 20, 1) > 0); run(8000); CHECK(E[1].got == 0);
    CHECK(!link_set_channel(&E[1].l, 2445000000u)); run(12000); CHECK(E[1].got == 1 && E[0].oks == 1);
}
static void s_serial(void)
{   /* plain bytes in, plain bytes out, both directions */
    setup(13, 5, 3, 0, 1, "BRAVO");
    int n[2] = { 6000, 900 }, in[2] = { 0, 0 }, t;
    for (t = 0; t < 120000 && ((int)E[1].f.w < n[0] || (int)E[0].f.w < n[1]); t++) {
        for (int k = 0; k < 2; k++) for (int j = 0; j < 12 && in[k] < n[k] && el_node_space(&W.s[k].node) > 0; j++) {
            uint8_t b = (uint8_t)(in[k] * 13 + (in[k] >> 8) + k); el_node_from_host(&W.s[k].node, &b, 1); in[k]++;
        }
        world_step(&W);
    }
    int bad = 0;
    for (int k = 0; k < 2; k++) for (int j = 0; j < n[k]; j++) bad += E[!k].f.d[j] != (uint8_t)(j * 13 + (j >> 8) + k);
    printf("    %u and %u bytes in %.1f s, %d wrong\n", E[1].f.w, E[0].f.w, t / 1e3, bad);
    CHECK((int)E[1].f.w == n[0] && (int)E[0].f.w == n[1] && !bad);
}
static int host_open;
static int host_room(void *c) { end *e = c; int k = 2048 - (int)(e->f.w - e->f.r); return host_open || e != &E[1] ? 2048 : k; }
static void s_serial_hold(void)
{   /* B's host stops reading for 90 s, longer than the 60 s a message is kept trying */
    setup(14, 5, 3, 0, 1, "BRAVO");
    for (int k = 0; k < 2; k++) W.s[k].node.room = host_room;
    int n[2] = { 14000, 3000 }, in[2] = { 0, 0 }, t, stuck = 0, most = 0;
    uint32_t sent = 0;
    for (t = 0; t < 180000 && ((int)E[1].f.w < n[0] || (int)E[0].f.w < n[1]); t++) {
        host_open = t > 95000;
        for (int k = 0; k < 2; k++) for (int j = 0; j < 12 && in[k] < n[k] && el_node_space(&W.s[k].node) > 0; j++) {
            uint8_t b = (uint8_t)(in[k] * 13 + (in[k] >> 8) + k); el_node_from_host(&W.s[k].node, &b, 1); in[k]++;
        }
        world_step(&W);
        if (!host_open && (int)E[1].f.w > most) most = (int)E[1].f.w;
        if (t == 30000) { stuck = in[0]; sent = W.s[0].node.link.st.tx_packets; }
        if (t == 90000) {
            sent = W.s[0].node.link.st.tx_packets - sent;
            printf("    held: B's host was given %d bytes, A's host stopped after %d; A asked %u times in 60 s; B->A %u of %d\n", most, in[0], sent, E[0].f.w, n[1]);
            CHECK(in[0] == stuck && in[0] < n[0] && most <= 2048 && sent < 160 && (int)E[0].f.w == n[1]);
        }
    }
    int bad = 0;
    for (int k = 0; k < 2; k++) for (int j = 0; j < n[k]; j++) bad += E[!k].f.d[j] != (uint8_t)(j * 13 + (j >> 8) + k);
    printf("    %u and %u bytes in %.1f s, %d wrong\n", E[1].f.w, E[0].f.w, t / 1e3, bad);
    CHECK((int)E[1].f.w == n[0] && (int)E[0].f.w == n[1] && !bad && !W.s[0].node.link.st.failed);
}
static void s_mixed(void)
{   /* A receives SF11, B does not. Neither is told about the other. */
    for (int first = 0; first < 2; first++) for (int seed = 0; seed < 4; seed++) {
        memset(E, 0, sizeof E); floor_[0] = 0; floor_[1] = 1;
        setup((uint64_t)(20 + seed), -14.5, 9, -5, 0, 0);
        run(1700 * seed); /* A is at a different point of its search each time */
        int t = until_sent(first, 1, 12, 40000), u = until_sent(!first, 3, 60, 60000);
        printf("    %s calls: first message %.1f s, three back %.1f s, rate %d\n", first ? "B" : "A", t / 1e3, u / 1e3, W.s[0].node.link.rate);
        CHECK(E[first].oks == 1 && E[!first].oks == 3 && E[!first].got == 1 && E[first].got == 3);
        CHECK(W.s[0].node.link.rate == LINK_SF10 && !W.s[1].too_slow && !W.s[0].too_slow); clean(0); clean(1);
    }
    CHECK(link_set_rate(&E[0].l, LINK_SF11) == 0); /* more than B can do: SF10 it is */
    int ok = E[0].oks; until_sent(0, 2, 20, 30000); CHECK(E[0].oks == ok + 2 && !W.s[1].too_slow);
    CHECK(link_set_rate(&E[1].l, LINK_SF11) == LINK_ERR_VALUE);
    link_status_t s; CHECK(!link_get_status(&E[0].l, &s) && s.slowest == LINK_SF10);
    W.s[0].snr_db = W.s[1].snr_db = 8; CHECK(!link_set_auto(&E[0].l, LINK_SF11, LINK_SF5));
    until_sent(0, 30, 400, 60000); show("mixed, 8 dB"); CHECK(W.s[0].node.link.rate == LINK_SF5 && !W.s[1].too_slow);
}
static void s_mixed_noack(void)
{
    for (int from = 0; from < 2; from++) {
        memset(E, 0, sizeof E); floor_[0] = 0; floor_[1] = 1;
        setup(30, 5, 0, 5, 0, 0);
        uint8_t d[200]; int n = 0;
        for (int t = 0; t < 60000 && E[from].oks < 10; t++) { if (n < 10) { make(d, n, 60); if (link_send(&E[from].l, d, 60, 0) > 0) n++; } run(1); }
        run(3000); printf("    without replies, %s to %s: %d of 10 arrived\n", from ? "B" : "A", from ? "A" : "B", E[!from].got);
        CHECK(E[from].oks == 10 && E[!from].got >= 9 && !W.s[1].too_slow); clean(0); clean(1);
    }
}
static void s_restart(void)
{   /* both receive SF11 and need it */
    setup(31, -18, 9, -5, 0, 0);
    until_sent(0, 2, 30, 40000); CHECK(E[0].oks == 2 && W.s[0].node.link.rate == LINK_SF11);
    station_(1, -5, 0, 0); link_io_t io = { &E[1], rd, wr, ms }; link_init(&E[1].l, &io); link_on_receive(&E[1].l, got, &E[1]);
    int t = until_sent(0, 2, 30, 40000); printf("    after B restarted: %.1f s for two messages\n", t / 1e3);
    CHECK(E[0].oks == 4);
}
static void s_swap(void)
{   /* a board without SF11 is replaced by one with it, on a link too weak for SF10 */
    floor_[1] = 1; setup(32, 0, 9, -5, 0, 0);
    until_sent(0, 1, 30, 20000); CHECK(E[0].oks == 1);
    floor_[1] = 0; station_(1, -5, 0, 0); link_io_t io = { &E[1], rd, wr, ms }; link_init(&E[1].l, &io); link_on_receive(&E[1].l, got, &E[1]);
    W.s[0].snr_db = W.s[1].snr_db = -18;
    int t = until_sent(0, 2, 30, 150000); show("other board swapped, -18 dB");
    printf("    %.0f s\n", t / 1e3); link_status_t s;
    CHECK(E[0].oks == 3 && !link_get_status(&E[0].l, &s) && s.slowest == LINK_SF11);
}
static void s_bursts(void)
{   /* strong signal, but long SF5 packets mostly fail one way, as between the two boards */
    setup(33, 9, 9, -5, 0, 0);
    double h = getenv("BURSTS") ? atof(getenv("BURSTS")) : 12;
    W.s[1].bursts_hz = h; W.s[1].burst_us = 500;
    int fit = until_sent(0, 60, 500, 60000); show("bursts at B, A sends 30 kB");
    int t = until_sent(1, 60, 500, 60000); show("then B sends 30 kB");
    printf("    %.1f and %.1f kbit/s\n", 240e3 / fit, 240e3 / t);
    CHECK(E[0].oks == 60 && E[1].oks == 60 && W.s[0].node.link.st.recoveries < 3); clean(0); clean(1);
}
static void station_id(int k, const char *call, int most)
{ el_link_cfg *c = &W.s[k].node.link.cfg; strcpy(c->station, call); c->drive_max = most; }
static void s_station(void)
{   /* call signs in plain text, and setting the drive at both ends */
    link_status_t s;
    setup(34, -10, 9, -5, 0, 0);
    CHECK(link_set_drive(&E[0].l, 0, 255) == 0 && link_set_drive(&E[0].l, 1, 255) == LINK_ERR_VALUE);
    until_sent(0, 2, 30, 20000); run(40000); CHECK(!W.s[0].ids && !W.s[1].ids); /* no call sign, nothing sent */
    station_id(0, "", 60); CHECK(!link_set_drive(&E[0].l, 20, 255) && W.s[0].drive == 20); /* own drive needs none */
    CHECK(link_set_drive(&E[0].l, 255, 8) == LINK_ERR_VALUE);

    station_id(0, "N0CALL", 60); station_id(1, "N0CALL", 40);
    until_sent(0, 2, 30, 20000); CHECK(W.s[0].ids == 1);
    run(25000); printf("    after a short talk: %d and %d identifications\n", W.s[0].ids, W.s[1].ids);
    CHECK(W.s[0].ids == 2 && W.s[1].ids >= 1 && W.s[1].ids <= 2);
    int a = W.s[0].ids, b = W.s[1].ids; run(60000); CHECK(W.s[0].ids == a && W.s[1].ids == b); /* then silence */

    CHECK(!link_set_drive(&E[0].l, 12, 24)); run(8000);
    CHECK(W.s[0].drive == 12 && W.s[1].drive == 24 && !link_get_status(&E[0].l, &s) && s.drive == 12 && s.peer_drive == 24);
    CHECK(!link_set_drive(&E[0].l, 255, 60)); run(8000);
    CHECK(W.s[0].drive == 12 && W.s[1].drive == 40 && !link_get_status(&E[0].l, &s) && s.peer_drive == 40); /* its own limit */
    CHECK(link_set_drive(&E[0].l, 61, 255) == LINK_ERR_VALUE && W.s[0].drive == 12);
    station_id(0, "N0CALX", 60); CHECK(!link_set_drive(&E[0].l, 255, 0)); run(15000); CHECK(W.s[1].drive == 40); /* a stranger */
    CHECK(link_set_channel(&E[0].l, 2450000000u) == LINK_ERR_VALUE && !link_set_channel(&E[0].l, 2449700000u));

    station_id(0, "N0CALL", 60); link_set_channel(&E[1].l, 2449700000u);
    until_sent(0, 1, 30, 20000); E[1].next = E[1].dup = 0;
    /* as if 8 of the 9 minutes had passed */
    for (int i = 0; i < 2; i++) W.s[i].node.link.t_id = W.ms - 480000;
    a = W.s[0].ids; b = W.s[1].ids; int k = 0, t0 = (int)W.ms;
    while (W.ms - (uint32_t)t0 < 75000) { feed(0, &k, 1000000, 30); run(5); }
    printf("    still busy after 9 minutes: %d and %d more, %d messages\n", W.s[0].ids - a, W.s[1].ids - b, E[1].got);
    CHECK(W.s[0].ids == a + 1 && W.s[1].ids == b + 1 && !E[0].fails); clean(1);
}
static const struct { const char *n; void (*f)(void); } S[] = {
    { "hello", s_hello }, { "file", s_file }, { "weak", s_weak }, { "offset", s_offset }, { "fade", s_fade },
    { "oneway-fade", s_oneway_fade }, { "both", s_both }, { "lock", s_lock }, { "edge", s_edge },
    { "giveup", s_giveup }, { "noack", s_noack }, { "channel", s_channel }, { "serial", s_serial },
    { "serial-hold", s_serial_hold }, { "mixed", s_mixed }, { "mixed-noack", s_mixed_noack },
    { "restart", s_restart }, { "swap", s_swap },
    { "bursts", s_bursts }, { "station", s_station } };
#define NS ((int)(sizeof S / sizeof S[0]))

int main(int ac, char **av)
{
    if (ac > 1) { for (int i = 0; i < NS; i++) if (!strcmp(av[1], S[i].n)) { printf("%s\n", S[i].n); S[i].f(); return fails != 0; } return 2; }
    int run_n = 0, bad = 0, next = 0, st;
    setvbuf(stdout, 0, _IOFBF, 1 << 16);
    while (next < NS || run_n) {
        while (next < NS && run_n < 8) { fflush(stdout); if (!fork()) { printf("%s\n", S[next].n); S[next].f(); fflush(stdout); _exit(fails != 0); } next++; run_n++; }
        if (wait(&st) > 0) { run_n--; if (st) bad++; }
    }
    printf("link: %d scenarios, %d failed\n", NS, bad);
    return bad != 0;
}
