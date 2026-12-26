/* Simulated 2.4 GHz path: transmitter faults, noise, receiver filter, 8-bit ADC.
 * Runs at 1 MS/s and delivers 250 kS/s. */
#ifndef CHANNEL_H
#define CHANNEL_H
#include "../modem/el_modem.h"
#define CH_FS 1e6
#define CH_DEC 4
#define CH_TAPS 96

typedef struct { uint64_t s; double spare; int have; } rng_t;
void rng_seed(rng_t *r, uint64_t s);
double rng_u(rng_t *r);     /* 0..1 */
double rng_gauss(rng_t *r); /* unit variance */

/* The transmitter: turns an el_tx into 1 MS/s samples. */
typedef struct {
    double ppm;              /* crystal error: moves carrier and clock together */
    double drift_ppm_s;      /* crystal drift while sending */
    double fm_rec_hz;        /* >0: FM synthesiser with this record rate... */
    double fm_step_hz;       /* ...and frequency step */
    double burst_us, gap_us; /* >0: silent gaps between bursts */
    double retune_hz;        /* receiver retuned by this much */
    int gap_new_phase;       /* carrier phase is random after each gap */
    /* state */
    double ph, t, frac;
    el_fm fm; double fm_hz, fm_left;
    long burst_n;
    double burst_ph;
} txsim;
void txsim_start(txsim *s, double ppm);
/* One sample at unit power; returns 0 once the packet has ended. */
int txsim_next(txsim *s, el_tx *t, rng_t *r, double *i, double *q);

/* The receiver front end. */
typedef struct {
    float hi[2 * CH_TAPS], hq[2 * CH_TAPS];
    int p, d;
    double lsb;              /* noise level in ADC steps */
} rxsim;
void rxsim_init(rxsim *s);
/* Feed CH_DEC samples of (signal+noise); noise has unit power in 200 kHz. */
el_iq8 rxsim_next(rxsim *s, const double *i, const double *q);
double rxsim_noise_sigma(double bw_hz); /* per I or Q, per 1 MS/s sample */
#endif
