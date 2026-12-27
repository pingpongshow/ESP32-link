/* Radio driver for the ESP32 and ESP32-S3: sends and receives chirps with the
 * chip's own radio. EXPERIMENTAL: undocumented functions and registers, read from
 * the ROM and libphy.a. Arduino ESP32 core 2.0.x only.
 *
 * Core 1 belongs to the driver: it takes 250,000 samples a second or sends.
 * Core 0 runs the modem and the application, which only needs these functions and
 * four callbacks, all called from one task. */
#ifndef EL_RADIO_HW_H
#define EL_RADIO_HW_H
#include <WiFi.h>
#include <esp_wifi.h>
#include <math.h>
#include "el_chirp.h"
#include "el_psk.h"

void app_packet(const uint8_t *d, int len, const el_rx_info *info);
void app_sent(void);           /* the radio is receiving again */
void app_poll(uint32_t now);   /* about once a millisecond */
#define RADIO_MHZ 2440
#define RADIO_WEAKEST 120 /* do not go higher: 136 and up are far LOUDER, the setting wraps */

extern "C" {
void rom_chip_i2c_writeReg(int block, int host, int reg, int value);
void rom_rx_gain_force(int on, int gain);
#if CONFIG_IDF_TARGET_ESP32S3
void phy_set_freq(int mhz, int offset_khz);
void start_tx_tone(int on1, int f1, int att1, int on2, int f2, int att2);
void stop_tx_tone(int which);
void txcal_debuge_mode(void);
void txcal_work_mode(void);
void write_rfpll_sdm(const uint8_t b[3]);
#else
void ram_start_tx_tone(int on1, int f1, int att1, int on2, int f2, int att2);
void rom_stop_tx_tone(int which);
void txcal_debuge_mode(int pwdet);
void ram_txcal_work_mode(void);
void rom_write_rfpll_sdm(const uint8_t b[3]);
#endif
}
#define RREG(a) (*(volatile uint32_t *)(a))
#if CONFIG_IDF_TARGET_ESP32S3
#define SDM_HOST 1
#define SDM_BUS RREG(0x6000E004)
#define SDM_CMD 0x05000063u
#define IQ_SETUP RREG(0x60006140)
#define IQ_CTRL RREG(0x60006144)
#define IQ_READY (RREG(0x60006174) & 0x00010000)
#define SUM_I (*(volatile int32_t *)0x6000615C)
#define SUM_Q (*(volatile int32_t *)0x60006160)
#define IQ_SETUP_MASK 0xf3ffffffu
#define IQ_SETUP_BITS 0x04000000u
#else
#define SDM_HOST 0
#define SDM_BUS RREG(0x6000E000)
#define SDM_CMD 0x01000063u
#define IQ_SETUP RREG(0x60006060)
#define IQ_CTRL RREG(0x6000607C)
#define IQ_READY (IQ_CTRL & 0x80000000u)
#define SUM_I (*(volatile int32_t *)0x600060DC)
#define SUM_Q (*(volatile int32_t *)0x600060E0)
#define IQ_SETUP_MASK 0xfffffff3u
#define IQ_SETUP_BITS 0x00000004u
#endif

/* Samples are kept in 16 KB blocks. Decoding pauses for up to 116 ms at SF11 and
 * about half of that at SF10, so keep more than that. */
#define R_BLOCK 8192
#if EL_SF_MAX > 10
#define R_BLOCKS 5 /* 163 ms */
#else
#define R_BLOCKS 3 /* 98 ms */
#endif
static const uint32_t R_RING = R_BLOCK * R_BLOCKS, R_SETTLE = 60;
static struct {
    el_iq8 *ring[R_BLOCKS];
    el_rx *rx;
    el_tx tx;
    el_chirp chirp;
    el_psk psk;
    el_psk_tx ptx;
    el_psk_rx prx;
    volatile int use_psk;        /* experiment: send R.psk instead of R.chirp */
    volatile uint32_t wr, zeros, late, worst, failed, tx_late, to_tx_us, to_rx_us;
    volatile int cmd;            /* 0 receive, 1 send, 2 fine tune, 3 stand aside */
    volatile int aside;
    volatile int sent;
    volatile int keep;           /* a BPSK or QPSK packet is arriving: do not pause for interrupts */
    uint32_t rd, lost, busy, word, rx_word;
    int gain, gain_min, gain_max, gain_hold, att, sf;
    volatile int scale_hold;     /* measuring: a fixed scale from sample to 8 bits, 0 = automatic */
    const int8_t *noise;         /* measuring: 4096 values added to what the modem gets, or NULL */
    int low;                     /* 1: staying below the sensitive amplifier, see pick_stage() */
    volatile int32_t level;      /* smoothed |I| + |Q|, clipping starts near 16000 */
    float write_us;
    double tx_hz, tuned_hz;
    volatile int avg;            /* samples averaged, less 1; longer rejects other channels better */
    float avg_us[2];             /* measured: 128 and 256 samples */
} R;

/* Rates: SF7 to SF11 are chirps, 1 is BPSK and 2 is QPSK (experimental). */
static void rx_restart(int sf) { if (sf <= 2) el_psk_rx_reset(&R.prx); else el_rx_set_sf(R.rx, sf); }
static int rx_busy(void) { return R.sf <= 2 ? el_psk_rx_busy(&R.prx) : el_rx_busy(R.rx); }
/* A little above the channel, all phase turns fit in one register byte at 2440 MHz. */
#define PSK_OFFSET 20e3

static inline void IRAM_ATTR sdm_reg(int r, uint32_t v)
{
    SDM_BUS = SDM_CMD | (uint32_t)r << 8 | v << 16;
    while (SDM_BUS & 0x02000000u) {}
}
static inline void IRAM_ATTR sdm_move(uint32_t to)
{
    uint32_t from = R.word;
    if (from >> 8 != to >> 8) { sdm_reg(5, (uint32_t)el_chirp_mid(from, to)); sdm_reg(4, to >> 8 & 255); }
    sdm_reg(5, to & 255);
    R.word = to;
}
static uint32_t word_of(double hz) { return (uint32_t)((hz * 4 / 3 / 40e6 - 32) * 65536 + 0.5); }
static void sdm_full(uint32_t w)
{
    uint8_t b[3] = { (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w };
#if CONFIG_IDF_TARGET_ESP32S3
    write_rfpll_sdm(b);
#else
    rom_write_rfpll_sdm(b);
#endif
    R.word = w;
}
static void tone_on(void)
{
#if CONFIG_IDF_TARGET_ESP32S3
    txcal_debuge_mode();
    sdm_full(R.chirp.base);
    start_tx_tone(1, 0, R.att, 0, 0, 0);
#else
    txcal_debuge_mode(0);
    sdm_full(R.chirp.base);
    ram_start_tx_tone(1, 0, R.att, 0, 0, 0);
#endif
}
static void tone_off(void)
{
#if CONFIG_IDF_TARGET_ESP32S3
    stop_tx_tone(0);
    txcal_work_mode();
#else
    rom_stop_tx_tone(0);
    ram_txcal_work_mode();
#endif
    sdm_full(R.rx_word);
    rom_rx_gain_force(1, R.gain);
}

static void IRAM_ATTR radio_send_now(portMUX_TYPE *mux)
{
    uint32_t t0 = micros();
    tone_on();
    R.to_tx_us = micros() - t0;
    uint32_t step = getCpuFrequencyMhz() * 1000000u / EL_CHIRP_RATE, next = ESP.getCycleCount() + step;
    const int psk = R.use_psk;
    #define R_DONE() (psk ? el_psk_done(&R.psk) : el_chirp_done(&R.chirp))
    while (!R_DONE()) {
        /* Opened every 2 ms, but not inside a BPSK or QPSK packet (51 ms at most), where
         * a setting held too long turns the phase too far. */
        portENTER_CRITICAL(mux);
        for (int i = 0; i < (psk ? 10000 : 200) && !R_DONE(); i++) {
            uint32_t w = psk ? el_psk_next(&R.psk) : el_chirp_next(&R.chirp);
            if ((int32_t)(ESP.getCycleCount() - next) > 240) R.tx_late++;
            while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
            sdm_move(w);
            next += step;
        }
        portEXIT_CRITICAL(mux);
    }
    while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
    t0 = micros();
    tone_off();
    R.use_psk = 0;
    R.to_rx_us = micros() - t0;
}

static void IRAM_ATTR radio_core1(void *)
{
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    uint32_t step = getCpuFrequencyMhz() * 4, w = 0, at = 0;
    int32_t mi = 0, mq = 0, lv = 100 << 8, scale = 0;
    for (;;) {
        IQ_SETUP = (IQ_SETUP & IQ_SETUP_MASK) | IQ_SETUP_BITS;
        uint32_t idle = (IQ_CTRL & 0x7fe60000u) | 0x00100000u | (uint32_t)R.avg << 2;
        int32_t even = 128 * 256 / (R.avg + 1); /* same level whatever the average */
        uint32_t next = ESP.getCycleCount() + step;
        while (!R.cmd) {
            portENTER_CRITICAL(&mux); /* opened 10 times a second: the watchdog allows 300 ms */
            for (int k = 0; (k < 25000 || (R.keep && k < 60000)) && !R.cmd; k++) {
                int32_t behind = (int32_t)(ESP.getCycleCount() - next);
                if (behind > 48) { R.late++; if (behind > (int32_t)R.worst) R.worst = (uint32_t)behind; }
                /* Missed samples become zeros. Chasing them would put many in the
                 * wrong place; short gaps cost the modem almost nothing. */
                if (behind > (int32_t)step) {
                    do {
                        el_iq8 *z = R.ring[at / R_BLOCK] + at % R_BLOCK;
                        z->i = z->q = 0;
                        if (++at == R_RING) at = 0;
                        w++; R.zeros++; next += step; behind -= (int32_t)step;
                    } while (behind > 0);
                    R.wr = w;
                }
                while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
                IQ_CTRL = idle | 1;
                uint32_t t = ESP.getCycleCount();
                while (ESP.getCycleCount() - t < R_SETTLE) {}
                IQ_CTRL = idle | 3;
                t = ESP.getCycleCount();
                while (!IQ_READY) if (ESP.getCycleCount() - t > 12000) { R.failed++; break; }
                int32_t i = (SUM_I >> 8) * even >> 8, q = (SUM_Q >> 8) * even >> 8;
                IQ_CTRL = idle | 1;
                IQ_CTRL = idle;
                /* remove the centre offset, scale to 8 bits */
                i -= mi >> 9; q -= mq >> 9;
                mi += i; mq += q;
                int32_t a = ((i < 0 ? -i : i) + (q < 0 ? -q : q)) << 8;
                lv += a > lv ? (a - lv) >> 6 : (a - lv) >> 9;
                if (!(w & 15)) { R.level = lv >> 8; scale = R.scale_hold ? R.scale_hold : (45 << 12) / ((lv >> 8) + 1); }
                i = i * scale >> 12; q = q * scale >> 12;
                el_iq8 *p = R.ring[at / R_BLOCK] + at % R_BLOCK;
                p->i = (int8_t)(i > 127 ? 127 : i < -127 ? -127 : i);
                p->q = (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q);
                if (++at == R_RING) at = 0;
                R.wr = ++w;
                next += step;
            }
            portEXIT_CRITICAL(&mux);
        }
        if (R.cmd == 1) { radio_send_now(&mux); R.cmd = 0; R.sent = 1; }
        else if (R.cmd == 3) { R.aside = 1; while (R.cmd == 3) vTaskDelay(1); R.aside = 0; }
        else { sdm_move(R.rx_word); R.cmd = 0; }
    }
}

/* A move of more than a few MHz needs the chip's own tuning, which recalibrates. */
static void radio_tune(double hz)
{
    while (R.cmd) {}
    R.cmd = 3;
    while (!R.aside) vTaskDelay(1);
    int mhz = (int)(hz / 1e6 + 0.5);
#if CONFIG_IDF_TARGET_ESP32S3
    phy_set_freq(mhz, 0);
#else
    int ch = (mhz - 2407 + 2) / 5;
    ch = ch < 1 ? 1 : ch > 13 ? 13 : ch;
    esp_wifi_set_channel(ch == 6 ? 7 : 6, WIFI_SECOND_CHAN_NONE); /* the same channel again does nothing */
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
#endif
    R.tuned_hz = hz;
    rom_rx_gain_force(1, R.gain);
    sdm_full(R.rx_word);
    R.cmd = 0;
}
static int after_ms(uint32_t a, uint32_t b) { return (int32_t)(a - b) >= 0; }
static int radio_sending(void) { return R.cmd == 1 || R.sent; }
static void radio_listen(int sf, float offset_hz)
{
    uint32_t w = word_of(RADIO_MHZ * 1e6 + offset_hz);
    if (sf != R.sf || w != R.rx_word) { R.sf = sf; rx_restart(sf); }
    if (w == R.rx_word && w == R.word) return;
    R.rx_word = w;
    if (radio_sending()) return; /* used when it goes back to receiving */
    if (fabs(R.tx_hz - R.tuned_hz) > 1.5e6) radio_tune(R.tx_hz); else R.cmd = 2;
}
static int radio_send_psk(double offset_hz, int bits, int slots, int symbols, el_psk_tx *pkt)
{
    if (radio_sending()) return -1;
    while (R.cmd) {}
    el_psk_start(&R.psk, R.tx_hz + offset_hz, bits, slots, symbols);
    R.psk.pkt = pkt;
    R.chirp.base = R.psk.base; /* where the tone starts */
    R.use_psk = 1; R.cmd = 1;
    return 0;
}

static int radio_send(int sf, const uint8_t *d, int len)
{
    if (radio_sending()) return -1;
    if (fabs(R.tx_hz - R.tuned_hz) > 1.5e6) radio_tune(R.tx_hz);
    while (R.cmd) {}
    if (sf <= 2) {
        if (el_psk_tx_start(&R.ptx, sf, d, len)) return -2;
        return radio_send_psk(PSK_OFFSET, sf, 2, R.ptx.total + 1, &R.ptx);
    }
    if (el_tx_start(&R.tx, &R.rx->cfg, sf, d, len)) return -2;
    el_chirp_start(&R.chirp, &R.tx, R.tx_hz, R.write_us);
    R.cmd = 1;
    return 0;
}

static void radio_got(void *, const uint8_t *d, int len, const el_rx_info *i) { app_packet(d, len, i); }

/* Above gain 42 an ESP32-S3 uses a more sensitive first amplifier. Strong Wi-Fi nearby
 * overloads it, on every channel, and the bursts bury all but the shortest packets.
 * Below, the bursts nearly vanish but our signal is some 9 dB weaker. So when the noise
 * comes in bursts, listen for a while with each and keep the one where the noise is lower
 * compared with a signal. Returns the gain to use. Called once a millisecond. */
#define R_LOW 40      /* the highest gain used without that amplifier */
#define R_HIGH 48     /* the lowest used with it */
#define R_LOOK 310    /* ms: three Wi-Fi beacons */
#define R_AGAIN 20000 /* ms between comparisons ... */
#define R_SOON 3000   /* ... or this, while using the sensitive one among bursts */
static int pick_stage(uint32_t now, int32_t lv, int busy)
{
    static uint32_t n, sum, floor_ = ~0u, next = 2000;
    static int trying, was;
    static float before;
    if (R.gain_hold) { n = sum = 0; floor_ = ~0u; trying = 0; return R.gain; }
    n++; sum += (uint32_t)lv; if ((uint32_t)lv < floor_) floor_ = (uint32_t)lv;
    if (n < R_LOOK || busy) return R.gain;
    float mean = (float)sum / n;
    int bursts = mean > 4.f * (floor_ + 1), g = R.gain;
    n = sum = 0; floor_ = ~0u;
    if (trying) {
        int hi = was > g ? was : g; /* one of the two is R_LOW */
        float high = R.low ? before : mean, low = R.low ? mean : before; /* R.low is the one just tried */
        float signal = powf(10.f, (hi - R_LOW + 1) / 20.f); /* how much stronger a signal is at the high one */
        trying = 0;
        R.low = high > 1.5f * signal * low;
        next = now + (R.low ? R_AGAIN : R_SOON);
        return R.low ? R_LOW : hi;
    }
    if (!after_ms(now, next) || (!R.low && (!bursts || g < R_HIGH))) return g;
    before = mean; was = g; trying = 1; R.low = !R.low;
    return R.low ? R_LOW : R_HIGH;
}

static void radio_core0(void *)
{
    uint32_t polled = 0, loud = 0, moved = 0, looked = 0;
    for (;;) {
        uint32_t now = millis();
        if (now != polled) { polled = now; app_poll(now); }
        if (R.sent) { R.rd = R.wr / 64 * 64; rx_restart(R.sf); R.sent = 0; app_sent(); }
        /* The chip's own gain control jumps inside packets, so ours only moves
         * between them, or down during the opening chirps if they are too strong. */
        int32_t lv = R.level;
        int busy = rx_busy(), g = R.gain;
        if (lv > 3000) loud = now;
        if (now != looked && !radio_sending()) {
            looked = now;
            int s = pick_stage(now, lv, busy);
            if (s != g) { R.gain = g = s; moved = loud = now; rom_rx_gain_force(1, g); }
        }
        if (!R.gain_hold && !radio_sending() && now - moved > 1) {
            if (lv > 7000 && (R.sf <= 2 ? !busy : R.rx->state < 3) /* no packet data yet */ && g > R.gain_min) g -= lv > 11000 ? 16 : 8;
            else if (!busy && now - loud > 10000 && g < (R.low ? R_LOW : R.gain_max)) { g += 8; loud = now; }
            if (g < R.gain_min) g = R.gain_min;
            if (g != R.gain) { R.gain = g; moved = now; rom_rx_gain_force(1, g); }
        }
        if (R.wr - R.rd < 64) { vTaskDelay(1); continue; }
        if (R.wr - R.rd > R_RING - 600) { /* fell behind: start again from now */
            R.lost += R.wr - R.rd; R.rd = R.wr / 64 * 64; rx_restart(R.sf);
            vTaskDelay(1); continue;
        }
        uint32_t t0 = micros(), at = R.rd % R_RING;
        const el_iq8 *in = R.ring[at / R_BLOCK] + at % R_BLOCK;
        el_iq8 noisy[64];
        if (R.noise) {
            uint32_t a = esp_random(), b = a >> 12;
            for (int k = 0; k < 64; k++) {
                int i = in[k].i + R.noise[(a + k) & 4095], q = in[k].q + R.noise[(b + k * 3) & 4095];
                noisy[k].i = (int8_t)(i > 127 ? 127 : i < -127 ? -127 : i); noisy[k].q = (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q);
            }
            in = noisy;
        }
        if (R.sf <= 2) el_psk_rx_push(&R.prx, in, 64); else el_rx_push(R.rx, in, 64);
        R.keep = R.sf <= 2 && el_psk_rx_busy(&R.prx);
        R.rd += 64;
        R.busy += micros() - t0;
    }
}

static const char *radio_begin(int sf)
{
    R.rx = (el_rx *)malloc(sizeof *R.rx);
    if (!R.rx) return "not enough memory";
    for (int i = 0; i < R_BLOCKS; i++)
        if (!(R.ring[i] = (el_iq8 *)malloc(R_BLOCK * sizeof(el_iq8)))) return "not enough memory";
    WiFi.mode(WIFI_STA); /* starts and calibrates the radio; joins and scans nothing */
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(7, WIFI_SECOND_CHAN_NONE);
#if CONFIG_IDF_TARGET_ESP32S3
    phy_set_freq(RADIO_MHZ, 0);
#endif
    R.gain_min = 40; R.gain_max = R.gain = 72; R.att = RADIO_WEAKEST; R.level = 100; R.sf = sf; R.tx_hz = R.tuned_hz = RADIO_MHZ * 1e6; R.avg = 191; /* the most that fits in 4 us on both chips */
    rom_rx_gain_force(1, R.gain);
    R.rx_word = word_of(RADIO_MHZ * 1e6);
    rom_chip_i2c_writeReg(99, SDM_HOST, 5, R.rx_word & 255); /* opens the bus to this block */
    sdm_full(R.rx_word);
    uint32_t t = ESP.getCycleCount();
    for (int i = 0; i < 200; i++) sdm_reg(5, R.rx_word & 255);
    R.write_us = (ESP.getCycleCount() - t) / 200.0f / getCpuFrequencyMhz();
    for (int k = 0; k < 2; k++) {
        IQ_SETUP = (IQ_SETUP & IQ_SETUP_MASK) | IQ_SETUP_BITS;
        uint32_t idle = (IQ_CTRL & 0x7fe60000u) | 0x00100000u | (uint32_t)(k ? 255 : 127) << 2;
        IQ_CTRL = idle | 1; delayMicroseconds(1); IQ_CTRL = idle | 3;
        t = ESP.getCycleCount();
        while (!IQ_READY && ESP.getCycleCount() - t < 24000) {}
        R.avg_us[k] = (float)(ESP.getCycleCount() - t) / getCpuFrequencyMhz();
        IQ_CTRL = idle | 1; IQ_CTRL = idle;
    }
    el_modem_cfg c;
    el_modem_default(&c);
    el_rx_init(R.rx, &c, sf, radio_got, NULL);
    el_psk_rx_init(&R.prx, radio_got, NULL);
    static TaskHandle_t t1;
    if (xTaskCreatePinnedToCore(radio_core1, "radio", 3072, NULL, 20, &t1, 1) != pdPASS) return "not enough memory";
    if (xTaskCreatePinnedToCore(radio_core0, "modem", 6144, NULL, 1, NULL, 0) != pdPASS) { vTaskDelete(t1); return "not enough memory"; }
    return NULL;
}
#endif
