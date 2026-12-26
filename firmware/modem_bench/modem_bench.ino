// Runs the chirp modem on a real chip with made-up signals: no radio is used.
// Shows whether the receiver keeps up with 250,000 samples a second, and that
// packets decode correctly on the chip. Build with tools/build_firmware.sh.
#include "src/el_modem.h"
#include <math.h>

static el_rx *rx;
static el_tx tx;
static uint8_t msg[40];
static int good;
static el_iq8 block[256];

static void got(void *, const uint8_t *d, int n, const el_rx_info *) { good += n == 40 && !memcmp(d, msg, 40); }

static void report(const char *what, int sf, uint32_t us, uint32_t samples) {
  float real_us = samples * 4.0f; // 250 kS/s
  Serial.printf("SF%-2d %-8s %5.1f%% of one core%s\n", sf, what, 100.0f * us / real_us, us > real_us ? "  TOO SLOW" : "");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  rx = (el_rx *)malloc(sizeof(el_rx));
  Serial.printf("\nmodem_bench: %s at %u MHz, receiver uses %u bytes\n", ESP.getChipModel(), getCpuFrequencyMhz(), (unsigned)sizeof(el_rx));
  if (!rx) Serial.println("not enough memory");
  for (int i = 0; i < 40; i++) msg[i] = i * 7;
}

void loop() {
  if (!rx) { delay(1000); return; }
  el_modem_cfg c;
  el_modem_default(&c);
  for (int sf = 7; sf <= EL_SF_MAX; sf += (sf == 9 && EL_SF_MAX == 10) ? 1 : 2) {
    el_rx_init(rx, &c, sf, got, NULL);
    uint32_t us = 0, n = 0, worst = 0;
    while (n < 100000) { // noise only: searching
      for (int i = 0; i < 256; i++) { uint32_t r = esp_random(); block[i].i = (int8_t)(r & 31) - 16; block[i].q = (int8_t)(r >> 8 & 31) - 16; }
      uint32_t t = micros(); el_rx_push(rx, block, 256); us += micros() - t; n += 256;
    }
    report("search", sf, us, n);
    good = 0; us = n = 0;
    double ph = 0;
    el_tx_start(&tx, &c, sf, msg, 40);
    for (int tail = 0; tail < (4 << sf);) {
      for (int i = 0; i < 256; i++) {
        if (el_tx_done(&tx)) tail++;
        else ph += el_tx_advance(&tx, 0.8) + 9000.0 / 250000; // 9 kHz off
        ph -= floor(ph);
        bool on = !el_tx_done(&tx);
        block[i].i = on ? (int8_t)(60 * cosf(6.2831853f * (float)ph)) : 0;
        block[i].q = on ? (int8_t)(60 * sinf(6.2831853f * (float)ph)) : 0;
      }
      uint32_t t = micros(); el_rx_push(rx, block, 256); t = micros() - t;
      us += t; n += 256; if (t > worst) worst = t;
      yield();
    }
    report("packet", sf, us, n);
    Serial.printf("SF%-2d longest pause %.1f ms (the driver must buffer this), decoded: %s\n", sf, worst / 1000.0, good == 1 ? "yes" : "NO");
  }
  Serial.println();
  delay(3000);
}
