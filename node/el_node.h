/* Modem board: joins the host port to the link layer.
 * Two ways to use the port:
 *   library mode   framed commands, for the host library
 *   serial mode    bytes in, bytes out, nothing else */
#ifndef EL_NODE_H
#define EL_NODE_H
#include "../link/el_link.h"
#include "../host/src/esp32link_proto.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    el_link link;
    int serial;
    void *ctx;
    void (*write)(void *ctx, const uint8_t *d, int n); /* to the host */
    /* Serial mode, optional; set it after el_node_init(). Bytes that write() can
     * take now. Below EL_MSG_MAX, the other modem holds its data back. */
    int (*room)(void *ctx);
    lp_decoder dec;
    uint8_t wire[LP_WIRE_MAX];
    uint8_t in[EL_MSG_MAX];
    int n;
    uint32_t now, t_in;
} el_node;

void el_node_init(el_node *n, int serial, const el_link_cfg *c, const el_radio *r,
                  void (*write)(void *, const uint8_t *, int), void *ctx, uint32_t seed, uint32_t now);
/* Bytes the node can take now. In serial mode the driver must stop reading (and
 * hold off the host: RTS/CTS, XON/XOFF or USB) when this is 0. */
int el_node_space(const el_node *n);
void el_node_from_host(el_node *n, const uint8_t *d, int len);
void el_node_poll(el_node *n, uint32_t now);
#ifdef __cplusplus
}
#endif
#endif
