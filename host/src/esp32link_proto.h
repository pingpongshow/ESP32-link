/* Framing shared by the modem board and the host library.
 * Frame: COBS( command, sequence, body..., crc16 ) 0x00 */
#ifndef ESP32LINK_PROTO_H
#define ESP32LINK_PROTO_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
#define LP_BODY_MAX 1040
#define LP_RAW_MAX (LP_BODY_MAX + 4)
#define LP_WIRE_MAX (LP_RAW_MAX + LP_RAW_MAX / 254 + 3)

enum { /* host to modem */
    LP_SEND = 1,      /* want_ack, data            -> LP_REPLY i16 handle or error */
    LP_LIMITS = 2,    /* slow, fast                -> LP_REPLY i16 */
    LP_CHANNEL = 3,   /* u32 Hz                    -> LP_REPLY i16 */
    LP_DRIVE = 5,     /* own, other end's: steps above the weakest, 255 = leave -> LP_REPLY i16 */
    LP_STATUS = 4,    /*                           -> LP_STATUS_IS */
    /* modem to host */
    LP_REPLY = 0x81, LP_STATUS_IS = 0x82,
    LP_RECEIVED = 0x83, /* from[7], data */
    LP_SENT = 0x84      /* i16 handle, ok */
};
#define LP_STATUS_LEN 45      /* version 0.1.0 */
#define LP_STATUS_LEN2 47     /* with both drives */

typedef struct { uint8_t raw[LP_RAW_MAX + 2]; int n, left, code, bad; } lp_decoder;
/* Feed one byte. Returns the length of command+sequence+body when a good frame
 * completes (in d->raw), otherwise 0. */
int lp_decode(lp_decoder *d, uint8_t b);
/* Returns bytes written to out (LP_WIRE_MAX), or 0 if the body is too long. */
int lp_encode(uint8_t *out, uint8_t cmd, uint8_t seq, const void *h, int hn, const void *body, int bn);

void lp_put32(uint8_t *p, uint32_t v);
uint32_t lp_get32(const uint8_t *p);
void lp_putf(uint8_t *p, float v);
float lp_getf(const uint8_t *p);
#ifdef __cplusplus
}
#endif
#endif
