/* Two simulated modems on two virtual serial ports, in real time.
 *   sim_ports [--serial] [--snr dB] [--ppm A B]
 * Type a number and Return to change the signal level while it runs. */
#include "../sim/world.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
static world W; static int fd[2];
static void out(void *c, const uint8_t *d, int n)
{   /* nobody listening: drop, like a real serial port */
    while (n > 0) { ssize_t k = write(*(int *)c, d, (size_t)n); if (k <= 0) return; d += k; n -= (int)k; }
}
/* Serial mode keeps what the port cannot take, and the other modem waits. */
static struct { uint8_t d[2048]; int n; } kept[2];
static void keep(void *c, const uint8_t *d, int n) { int k = (int *)c - fd; memcpy(kept[k].d + kept[k].n, d, (size_t)n); kept[k].n += n; }
static int room(void *c) { return (int)sizeof kept[0].d - kept[(int *)c - fd].n; }
static void unload(int k)
{
    ssize_t n = kept[k].n ? write(fd[k], kept[k].d, (size_t)kept[k].n) : 0;
    if (n > 0) { kept[k].n -= (int)n; memmove(kept[k].d, kept[k].d + n, (size_t)kept[k].n); }
}
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e3 + (double)t.tv_nsec / 1e6; }
int main(int ac, char **av)
{
    double snr = 5, ppm[2] = { 9, -5 }; int serial = 0;
    for (int i = 1; i < ac; i++) {
        if (!strcmp(av[i], "--serial")) serial = 1;
        else if (!strcmp(av[i], "--snr") && i + 1 < ac) snr = atof(av[++i]);
        else if (!strcmp(av[i], "--ppm") && i + 2 < ac) { ppm[0] = atof(av[++i]); ppm[1] = atof(av[++i]); }
        else { fprintf(stderr, "usage: sim_ports [--serial] [--snr dB] [--ppm A B]\n"); return 2; }
    }
    signal(SIGHUP, SIG_IGN);
    world_init(&W, (uint64_t)time(0));
    for (int k = 0; k < 2; k++) {
        fd[k] = posix_openpt(O_RDWR | O_NOCTTY);
        if (fd[k] < 0 || grantpt(fd[k]) || unlockpt(fd[k])) { perror("pty"); return 1; }
        char *name = ptsname(fd[k]);
        int s = open(name, O_RDWR | O_NOCTTY); /* held open so that programs can come and go */
        struct termios t; tcgetattr(s, &t); cfmakeraw(&t); tcsetattr(s, TCSANOW, &t);
        fcntl(fd[k], F_SETFL, O_NONBLOCK);
        printf("modem %c: %s\n", 'A' + k, name);
        el_link_cfg c; el_link_defaults(&c); strcpy(c.call, k ? "SIM-B" : "SIM-A");
        W.s[k].snr_db = snr;
        world_station(&W, k, &c, serial, ppm[k], serial ? keep : out, &fd[k]);
        W.s[k].node.room = room;
    }
    printf("signal %.1f dB, %s mode\n", snr, serial ? "serial" : "library"); fflush(stdout);
    int in = 1;
    for (double t = now();; t += 1) {
        for (int k = 0; k < 2; k++) {
            unload(k);
            uint8_t b[512]; int m = el_node_space(&W.s[k].node); if (m > 512) m = 512;
            ssize_t n = m > 0 ? read(fd[k], b, (size_t)m) : 0;
            if (n > 0) el_node_from_host(&W.s[k].node, b, (int)n);
        }
        struct pollfd p = { 0, POLLIN, 0 }; char line[64];
        if (in && W.ms % 50 == 0 && poll(&p, 1, 0) > 0) {
            if (!fgets(line, sizeof line, stdin)) in = 0;
            else { W.s[0].snr_db = W.s[1].snr_db = atof(line); printf("signal %.1f dB\n", W.s[0].snr_db); fflush(stdout); }
        }
        world_step(&W);
        double left = t + 1 - now();
        if (left > 0) usleep((useconds_t)(left * 1000)); else if (left < -200) t = now();
    }
}
