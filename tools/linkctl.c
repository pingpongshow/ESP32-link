/* Command line for a modem in library mode. */
#include "../host/src/esp32link.h"
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>

/* File transfer: 'F' size crc name, then 'D' offset data. */
#define CHUNK 960
static uint32_t crc(uint32_t c, const uint8_t *d, size_t n)
{ while (n--) { c ^= *d++; for (int k = 0; k < 8; k++) c = c >> 1 ^ (0xEDB88320u & (0u - (c & 1))); } return c; }

static int sent_ok, sent_bad, texts, done, failed;
static const char *dir = ".";
static struct { FILE *f; char path[1100], part[1110]; uint32_t size, want, have, crc; } in;

static void on_sent(void *u, int h, int ok) { (void)u; (void)h; if (ok) sent_ok++; else sent_bad++; }
static void on_text(void *u, const char *from, const uint8_t *d, int n)
{   /* control characters from the air must not reach the terminal */
    (void)u; printf("%s: ", from);
    for (int i = 0; i < n; i++) putchar((d[i] >= 32 && d[i] != 127) ? d[i] : d[i] == '\n' ? '\n' : '.');
    putchar('\n'); fflush(stdout); texts++;
}
static void stop(const char *why) { fprintf(stderr, "receive failed: %s\n", why); if (in.f) { fclose(in.f); in.f = 0; unlink(in.part); } failed = done = 1; }
static void on_file(void *u, const char *from, const uint8_t *d, int n)
{
    (void)u;
    if (d[0] == 'F' && n > 9 && n < 9 + 200) {
        char name[201]; int k = n - 9;
        memcpy(name, d + 9, (size_t)k); name[k] = 0;
        for (int i = 0; i < k; i++) if (name[i] == '/' || (unsigned char)name[i] < 32) { stop("unsafe file name"); return; }
        if (name[0] == '.' || (int)strlen(name) != k) { stop("unsafe file name"); return; }
        if (in.f) { fclose(in.f); in.f = 0; unlink(in.part); }
        in.size = lp_get32(d + 1); in.want = lp_get32(d + 5); in.have = 0; in.crc = ~0u;
        snprintf(in.path, sizeof in.path, "%s/%s", dir, name); snprintf(in.part, sizeof in.part, "%s.part", in.path);
        if (!access(in.path, F_OK)) { stop("a file of that name exists"); return; }
        int fd = open(in.part, O_WRONLY | O_CREAT | O_EXCL, 0644);
        in.f = fd < 0 ? 0 : fdopen(fd, "wb");
        if (!in.f) { fprintf(stderr, "%s: %s\n", in.part, strerror(errno)); failed = done = 1; return; }
        printf("receiving %s (%u bytes) from %s\n", name, in.size, from); fflush(stdout);
    } else if (d[0] == 'D' && n > 5 && in.f) {
        if (lp_get32(d + 1) != in.have || in.have + (uint32_t)(n - 5) > in.size) { stop("a part is missing"); return; }
        if (fwrite(d + 5, 1, (size_t)(n - 5), in.f) != (size_t)(n - 5)) { stop("disk write"); return; }
        in.crc = crc(in.crc, d + 5, (size_t)(n - 5)); in.have += (uint32_t)(n - 5);
    } else return;
    if (in.f && in.have == in.size) {
        int bad = fclose(in.f); in.f = 0;
        if (bad || ~in.crc != in.want || link(in.part, in.path)) { unlink(in.part); stop(bad ? "disk write" : ~in.crc != in.want ? "checksum" : "could not name the file"); return; }
        unlink(in.part); printf("saved %s, checksum good\n", in.path); done = 1;
    }
}
static void idle(link_t *l) { struct pollfd p = { link_fd(l), POLLIN, 0 }; poll(&p, 1, 20); link_poll(l); }
static const char *why(int e)
{ return e == LINK_ERR_TIMEOUT ? "no answer from the modem" : e == LINK_ERR_IO ? "port closed" : e == LINK_ERR_SIZE ? "wrong size" : e == LINK_ERR_FULL ? "queue full" : "value not accepted"; }
static int queue(link_t *l, const uint8_t *d, int n)
{ int r; while ((r = link_send(l, d, n, 1)) == LINK_ERR_FULL) { idle(l); if (sent_bad || l->dead) return -1; } if (r < 0) fprintf(stderr, "%s\n", why(r)); return r; }

static int send_file(link_t *l, const char *path)
{
    FILE *f = fopen(path, "rb"); struct stat st; static uint8_t b[LINK_MSG_MAX];
    if (!f || fstat(fileno(f), &st) || !S_ISREG(st.st_mode)) { fprintf(stderr, "cannot read %s\n", path); return 1; }
    const char *name = strrchr(path, '/'); name = name ? name + 1 : path;
    size_t n, nl = strlen(name); uint32_t c = ~0u, off = 0;
    if (nl > 199 || st.st_size < 1 || st.st_size > 0x7fffffff) { fprintf(stderr, "file name or size not supported\n"); return 1; }
    while ((n = fread(b, 1, sizeof b, f)) > 0) c = crc(c, b, n);
    rewind(f);
    b[0] = 'F'; lp_put32(b + 1, (uint32_t)st.st_size); lp_put32(b + 5, ~c); memcpy(b + 9, name, nl);
    int msgs = 1; time_t t0 = time(0);
    if (queue(l, b, 9 + (int)nl) < 0) return 1;
    while ((n = fread(b + 5, 1, CHUNK, f)) > 0) {
        b[0] = 'D'; lp_put32(b + 1, off); off += (uint32_t)n;
        if (queue(l, b, 5 + (int)n) < 0) { fprintf(stderr, "\nlink failed\n"); return 1; }
        msgs++; fprintf(stderr, "\r%u of %lld bytes queued", off, (long long)st.st_size);
    }
    while (sent_ok + sent_bad < msgs && !l->dead) idle(l);
    fprintf(stderr, "\n"); fclose(f);
    if (sent_bad || l->dead) { fprintf(stderr, "link failed\n"); return 1; }
    printf("sent %s in %ld s\n", name, (long)(time(0) - t0));
    return 0;
}

static int level(const char *s) /* sf11 to sf5, or slow, medium, fast */
{
    int n = !strncmp(s, "sf", 2) || !strncmp(s, "SF", 2) ? atoi(s + 2) : 0;
    if (n >= 5 && n <= 11) return 11 - n;
    return !strcmp(s, "slow") ? LINK_SLOW : !strcmp(s, "medium") ? LINK_MEDIUM : !strcmp(s, "fast") ? LINK_FAST : 99;
}

/* Range test. The other board needs no computer: every board answers by itself, and says
 * how well it heard us. Each level is held in turn, and packets are counted from the
 * modem's own counters, because the link hides losses by sending again. */
#define PROBES 20
#define LEVEL_MS 20000
#define CONTACT_MS 20000
static uint32_t ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000); }
static int asked;
static int watch(link_t *l, link_status_t *s) /* keep one message waiting; read the counters */
{
    for (uint32_t t = ms(); ms() - t < 40 && !l->dead;) idle(l);
    if (sent_ok + sent_bad >= asked) { int r = link_send(l, "range test", 10, 1); if (r > 0) asked++; else if (r != LINK_ERR_FULL) return r; }
    return link_get_status(l, s);
}
static int spot(link_t *l, const char *name, FILE *csv)
{
    link_status_t a, b; int r = link_set_auto(l, LINK_SF11, LINK_SF5);
    char when[32]; time_t now = time(0); strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S", localtime(&now));
    if (r || (r = watch(l, &a))) return r;
    uint32_t t = ms(), heard = a.received;
    do if ((r = watch(l, &b))) return r; while (b.received == heard && ms() - t < CONTACT_MS);
    if (b.received == heard) {
        printf("  no contact in %d s\n", CONTACT_MS / 1000);
        if (csv) { fprintf(csv, "%s,\"%s\",none,0,0,,,\n", when, name); fflush(csv); }
        return 0;
    }
    printf("  level  answered   heard here  heard there\n");
    for (int k = b.slowest; k <= LINK_SF5; k++) {
        if ((r = link_set_rate(l, k)) || (r = link_get_status(l, &a))) return r;
        int sent = 0, got = 0; double here = 0, there = 0, level = 0;
        for (t = ms(); sent < PROBES && ms() - t < LEVEL_MS; a = b) {
            if ((r = watch(l, &b))) return r;
            if (a.rate != k) continue; /* on its way to this level, or lost it */
            int n = sent || b.sent != a.sent ? (int)(b.received - a.received) : 0; /* not an answer from before */
            sent += (int)(b.sent - a.sent); got += n;
            here += n * b.snr_db; there += n * b.peer_snr_db; level += n * b.level_db;
        }
        /* the last packet's answer may still be on its way */
        for (t = ms(); got < sent && a.rate == k && ms() - t < 2000; a = b) {
            if ((r = watch(l, &b))) return r;
            int n = b.received != a.received;
            got += n; here += n * b.snr_db; there += n * b.peer_snr_db; level += n * b.level_db;
            if (n || b.sent != a.sent) break;
        }
        if (got > sent) got = sent;
        if (got) printf("  SF%-4d %3d of %-3d %8.1f dB  %8.1f dB\n", 11 - k, got, sent, here / got, there / got);
        else printf("  SF%-4d %3d of %-3d         -            -\n", 11 - k, got, sent);
        fflush(stdout);
        if (csv) {
            fprintf(csv, "%s,\"%s\",SF%d,%d,%d,", when, name, 11 - k, sent, got);
            if (got) fprintf(csv, "%.1f,%.1f,%.1f\n", here / got, there / got, level / got); else fprintf(csv, ",,\n");
            fflush(csv);
        }
        if (!got) { if (k < LINK_SF5) printf("  faster levels skipped\n"); break; }
    }
    return link_set_auto(l, LINK_SF11, LINK_SF5);
}
static int range_test(link_t *l, const char *path)
{
    FILE *csv = 0; char name[100]; int r = 0;
    link_on_receive(l, 0, 0);
    if (path) {
        if (!(csv = fopen(path, "a"))) { fprintf(stderr, "%s: %s\n", path, strerror(errno)); return 1; }
        fseek(csv, 0, SEEK_END);
        if (!ftell(csv)) fprintf(csv, "time,spot,level,sent,answered,snr_here_db,snr_there_db,level_db\n");
    }
    printf("Stand still at each spot. A test takes about half a minute.\n");
    while (!r && !l->dead) {
        printf("name of this spot, such as \"50 m\" (q to stop): "); fflush(stdout);
        if (!fgets(name, sizeof name, stdin)) break;
        name[strcspn(name, "\r\n")] = 0;
        if (!strcmp(name, "q")) break;
        for (char *p = name; *p; p++) if (*p == '"') *p = '\'';
        r = spot(l, name, csv);
    }
    if (csv) fclose(csv);
    return l->dead ? LINK_ERR_IO : r;
}

int main(int ac, char **av)
{
    if (ac < 3) {
        fprintf(stderr, "usage: linkctl PORT command\n"
            "  status | send TEXT | listen | chat\n  sendfile FILE | recvfile [FOLDER]\n"
            "  rangetest [RESULTS.csv]\n  rate LEVEL | auto [SLOWEST FASTEST] | channel MHZ\n  power STEPS [OTHER_END] (the other end needs the same call sign)\n  levels: sf11 (slowest, longest reach) sf10 sf9 sf8 sf7 sf6 sf5\n");
        return 2;
    }
    link_t *l = link_open(av[1]); const char *c = av[2]; int r = 0;
    if (!l) { fprintf(stderr, "%s: %s\n", av[1], strerror(errno)); return 1; }
    link_on_sent(l, on_sent, 0); link_on_receive(l, on_text, 0);
    if (!strcmp(c, "status")) {
        link_status_t s; r = link_get_status(l, &s);
        if (!r) printf("%s, rate SF%d (limits SF%d to SF%d), %d queued\nother end %s: heard at %.1f dB, hears us at %.1f dB, offset %.1f kHz\n"
                       "packets sent %u, received %u, resent %u; messages failed %u; recoveries %u\n",
                       s.connected ? "connected" : "no contact", 11 - s.rate, 11 - s.slowest, 11 - s.fastest, s.queued,
                       s.peer[0] ? s.peer : "-", s.snr_db, s.peer_snr_db, s.offset_hz / 1e3, s.sent, s.received, s.resends, s.failed, s.recoveries);
    } else if (!strcmp(c, "send") && ac > 3) {
        r = link_send(l, av[3], (int)strlen(av[3]), 1);
        if (r > 0) { r = 0; while (!sent_ok && !sent_bad && !l->dead) idle(l); printf(sent_ok ? "delivered\n" : "not delivered\n"); if (!sent_ok) return 1; }
    } else if (!strcmp(c, "listen")) { while (!l->dead) idle(l); r = LINK_ERR_IO; }
    else if (!strcmp(c, "chat")) {
        char b[LINK_MSG_MAX]; int open_in = 1, asked = 0, told = 0;
        while (!l->dead && (open_in || sent_ok + sent_bad < asked)) {
            struct pollfd p[2] = { { link_fd(l), POLLIN, 0 }, { open_in ? 0 : -1, POLLIN, 0 } };
            poll(p, 2, 50); link_poll(l);
            for (; told < sent_ok + sent_bad; told++) printf("  [%s]\n", sent_bad ? "a message was not delivered" : "delivered");
            fflush(stdout);
            if (p[1].revents) { if (!fgets(b, sizeof b, stdin)) { open_in = 0; continue; } b[strcspn(b, "\n")] = 0; if (*b && queue(l, (uint8_t *)b, (int)strlen(b)) > 0) asked++; }
        }
        r = l->dead ? LINK_ERR_IO : 0;
    } else if (!strcmp(c, "sendfile") && ac > 3) return send_file(l, av[3]);
    else if (!strcmp(c, "recvfile")) { if (ac > 3) dir = av[3]; link_on_receive(l, on_file, 0); while (!done && !l->dead) idle(l); return failed || !done; }
    else if (!strcmp(c, "rangetest")) r = range_test(l, ac > 3 ? av[3] : 0);
    else if (!strcmp(c, "rate") && ac > 3) r = link_set_rate(l, level(av[3]));
    else if (!strcmp(c, "auto")) r = ac > 4 ? link_set_auto(l, level(av[3]), level(av[4])) : link_set_auto(l, LINK_SF11, LINK_SF5);
    else if (!strcmp(c, "channel") && ac > 3) r = link_set_channel(l, (uint32_t)(atof(av[3]) * 1e6 + 0.5));
    else if (!strcmp(c, "power") && ac > 3) {
        link_status_t s; int own = atoi(av[3]), peer = ac > 4 ? atoi(av[4]) : 255;
        r = link_set_drive(l, own, peer);
        if (!r) r = link_get_status(l, &s);
        for (int k = 0; !r && peer != 255 && s.peer_drive == 255 && k < 400; k++) { for (int i = 0; i < 2; i++) idle(l); r = link_get_status(l, &s); }
        if (!r) printf("this board %d steps, ", s.drive);
        if (!r) printf(s.peer_drive == 255 ? "other end not known\n" : "other end %d steps\n", s.peer_drive);
        if (!r && peer != 255 && s.peer_drive != peer) return 1;
    }
    else { fprintf(stderr, "unknown command\n"); return 2; }
    if (r < 0) { fprintf(stderr, "%s\n", why(r)); return 1; }
    link_close(l);
    return 0;
}
