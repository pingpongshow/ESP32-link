/* Two stations with real modems, sharing one simulated half-duplex channel. */
#ifndef WORLD_H
#define WORLD_H
#include "channel.h"
#include "../node/el_node.h"
typedef struct world world;
typedef struct {
    world *w;
    int id, sf, sending, turn;  /* turn: ms left switching */
    double ppm, snr_db;         /* snr_db: how well this station hears the other */
    float freq, trim;
    el_tx tx; txsim ts; rxsim fe; el_rx rx;
    el_node node;
} station;
struct world { station s[2]; rng_t r; uint32_t ms; int turnaround_ms; double drift; long air_ms; };
void world_init(world *w, uint64_t seed);
void world_station(world *w, int id, const el_link_cfg *c, int serial, double ppm,
                   void (*write)(void *, const uint8_t *, int), void *ctx);
void world_step(world *w); /* one millisecond */
#endif
