/* ESP32-link host library. C99, for Arduino, ESP-IDF, Raspberry Pi and Mac.
 *
 *   link_t *l = link_open("/dev/ttyUSB0");      Mac and Linux
 *   link_on_receive(l, got_data, NULL);
 *   link_send(l, "hello", 5, 1);
 *   for (;;) link_poll(l);                      callbacks run from here
 *
 * On a microcontroller fill in a link_io_t and call link_init(). */
#ifndef ESP32LINK_H
#define ESP32LINK_H
#include <stdint.h>
#include "esp32link_proto.h"
#ifdef __cplusplus
extern "C" {
#endif

#define LINK_MSG_MAX 1024
/* Slowest and longest reach first. An original ESP32 cannot receive SF11; a link to one
 * stops at SF10 by itself. */
enum { LINK_SF11, LINK_SF10, LINK_SF9, LINK_SF8, LINK_SF7, LINK_SF6, LINK_SF5,
       LINK_SLOW = LINK_SF11, LINK_MEDIUM = LINK_SF9, LINK_FAST = LINK_SF7, LINK_FASTEST = LINK_SF5 };
enum { LINK_ERR_FULL = -1, LINK_ERR_SIZE = -2, LINK_ERR_TIMEOUT = -3, LINK_ERR_IO = -4, LINK_ERR_VALUE = -5 };

typedef struct {
    void *ctx;
    int (*read)(void *ctx, uint8_t *buf, int max);        /* never waits; 0 if nothing, <0 on error */
    int (*write)(void *ctx, const uint8_t *buf, int len); /* all of it, or <0 */
    uint32_t (*millis)(void *ctx);
} link_io_t;

typedef struct {
    int rate, slowest, fastest;
    float snr_db, level_db, offset_hz; /* last packet heard */
    float peer_snr_db;                 /* how well the other end hears us */
    char peer[7];
    int connected, queued;
    uint32_t sent, received, resends, failed, recoveries;
    int drive, peer_drive;             /* steps above the weakest; 255 = not known */
} link_status_t;

typedef void (*link_receive_cb)(void *user, const char *from, const uint8_t *data, int len);
typedef void (*link_sent_cb)(void *user, int handle, int ok);

typedef struct {
    link_io_t io;
    link_receive_cb on_rx; void *rx_user;
    link_sent_cb on_sent; void *sent_user;
    lp_decoder dec;
    uint8_t seq, wait_cmd;
    int reply, got, dead;
    link_status_t st;
    uint8_t wire[LP_WIRE_MAX];
    struct { int16_t handle; uint8_t ok; } done[8]; /* results that arrive during a call */
    int ndone;
    uint8_t held[LP_RAW_MAX]; int held_n;           /* one message that does */
} link_t;

void link_init(link_t *l, const link_io_t *io);
void link_poll(link_t *l);
void link_on_receive(link_t *l, link_receive_cb cb, void *user);
void link_on_sent(link_t *l, link_sent_cb cb, void *user);

/* These wait up to half a second for the modem to answer. Call them from the
 * main loop, not from a callback. */
int link_send(link_t *l, const void *data, int len, int want_ack); /* handle >0, or LINK_ERR_ */
int link_set_rate(link_t *l, int rate);                 /* lock one rate */
int link_set_auto(link_t *l, int slowest, int fastest); /* automatic, within limits */
int link_set_channel(link_t *l, uint32_t hz);           /* set both ends alike */
/* Steps above the weakest drive, for this board and the other one; 255 leaves it alone. The
 * other one can be set only if both were built with the same call sign; what it then uses
 * shows in the status. */
int link_set_drive(link_t *l, int own, int peer);
int link_get_status(link_t *l, link_status_t *out);

#if defined(__unix__) || defined(__APPLE__)
link_t *link_open(const char *port); /* NULL on failure, see errno */
void link_close(link_t *l);
int link_fd(link_t *l);              /* for select() */
#endif
#ifdef __cplusplus
}
#endif
#endif
