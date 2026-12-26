#if defined(__unix__) || defined(__APPLE__)
#include "esp32link.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

typedef struct { link_t l; int fd, n, p; uint8_t buf[512]; } port_t;

static int rd(void *c, uint8_t *b, int max)
{
    port_t *p = c;
    if (p->p == p->n) {
        struct pollfd f = { p->fd, POLLIN, 0 };
        /* While a call waits for an answer, sleep instead of spinning. */
        if (poll(&f, 1, p->l.wait_cmd ? 5 : 0) <= 0) return 0;
        ssize_t k = read(p->fd, p->buf, sizeof p->buf);
        if (k < 0) return errno == EAGAIN || errno == EINTR ? 0 : -1;
        if (k == 0) return -1;
        p->n = (int)k; p->p = 0;
    }
    int k = 0;
    while (k < max && p->p < p->n) b[k++] = p->buf[p->p++];
    return k;
}
static int wr(void *c, const uint8_t *b, int n)
{
    port_t *p = c;
    for (int k = 0; k < n;) {
        ssize_t w = write(p->fd, b + k, (size_t)(n - k));
        if (w > 0) { k += (int)w; continue; }
        if (w < 0 && errno != EAGAIN && errno != EINTR) return -1;
        struct pollfd f = { p->fd, POLLOUT, 0 };
        if (poll(&f, 1, 1000) == 0) return -1;
    }
    return n;
}
static uint32_t ms(void *c)
{
    (void)c;
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)((uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u);
}

link_t *link_open(const char *name)
{
    port_t *p = calloc(1, sizeof *p);
    if (!p) return 0;
    p->fd = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (p->fd < 0) { free(p); return 0; }
    struct termios t;
    if (!tcgetattr(p->fd, &t)) {
        cfmakeraw(&t);
        t.c_cflag |= CLOCAL | CREAD;
        cfsetspeed(&t, B115200);
        tcsetattr(p->fd, TCSANOW, &t);
        /* Apple's CP2102 driver sometimes replays 128 KB of old data after a quick reopen. */
        tcflush(p->fd, TCIOFLUSH);
    }
    link_io_t io = { p, rd, wr, ms };
    link_init(&p->l, &io);
    return &p->l;
}
void link_close(link_t *l) { if (l) { port_t *p = l->io.ctx; close(p->fd); free(p); } }
int link_fd(link_t *l) { return ((port_t *)l->io.ctx)->fd; }
#endif
