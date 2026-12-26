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

int main(int ac, char **av)
{
    if (ac < 3) {
        fprintf(stderr, "usage: linkctl PORT command\n"
            "  status | send TEXT | listen | chat\n  sendfile FILE | recvfile [FOLDER]\n"
            "  rate LEVEL | auto [SLOWEST FASTEST] | channel MHZ\n  levels: sf11 (slowest, longest reach) sf10 sf9 sf8 sf7 sf6 sf5\n");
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
    else if (!strcmp(c, "rate") && ac > 3) r = link_set_rate(l, level(av[3]));
    else if (!strcmp(c, "auto")) r = ac > 4 ? link_set_auto(l, level(av[3]), level(av[4])) : link_set_auto(l, LINK_SF11, LINK_SF5);
    else if (!strcmp(c, "channel") && ac > 3) r = link_set_channel(l, (uint32_t)(atof(av[3]) * 1e6 + 0.5));
    else { fprintf(stderr, "unknown command\n"); return 2; }
    if (r < 0) { fprintf(stderr, "%s\n", why(r)); return 1; }
    link_close(l);
    return 0;
}
