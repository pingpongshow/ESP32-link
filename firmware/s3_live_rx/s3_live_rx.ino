// EXPERIMENT: live packet receiver on an ESP32-S3. Never transmits test signals.
// Core 1 only takes samples, 250,000 a second, using the chip's calibration
// averager (see s3_tone_meter). Core 0 runs the modem.
// Arduino ESP32 2.0.x core only. Built by tools/build_firmware.sh.
//
// Keys: 7, 9, b = listen for SF7, SF9, SF11   z = zero the counters
#include <WiFi.h>
#include <esp_wifi.h>
#include <math.h>
#include "src/el_modem.h"

extern "C" {
void phy_set_freq(int mhz, int offset_khz);
void phy_force_rx_gain(int on, int gain);
}
#define REG(a) (*(volatile uint32_t *)(a))
#define IQ_SETUP REG(0x60006140)
#define IQ_CTRL REG(0x60006144)
#define SUM_I (*(volatile int32_t *)0x6000615C)
#define SUM_Q (*(volatile int32_t *)0x60006160)
#define IQ_DONE REG(0x60006174)

static const uint32_t RING = 16384, AVG = 127, SETTLE = 60; // 65 ms
static const int GAIN_MAX = 72, GAIN_MIN = 40; // about 1 dB a step; 88 gives nothing
static int16_t *ring;
static volatile uint32_t wr, late, failed, worst, inside;
static int gain = GAIN_MAX;
static uint32_t rd, lost, good;
static el_rx *rx;

static void IRAM_ATTR sampler(void *) {
  static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  IQ_SETUP = (IQ_SETUP & 0xf3ffffff) | 0x04000000;
  uint32_t idle = (IQ_CTRL & 0xffe60000) | 0x00100000 | AVG << 2;
  uint32_t step = getCpuFrequencyMhz() * 4, next = ESP.getCycleCount() + step, w = 0;
  for (;;) {
    // Opened 10 times a second for the interrupts that wait on this core; each
    // opening costs a few samples. The watchdog needs one every 300 ms.
    portENTER_CRITICAL(&mux);
    for (int k = 0; k < 25000; k++) {
      int32_t behind = ESP.getCycleCount() - next;
      if (behind > 48) { late++; if (k > 40) inside++; if (behind > (int32_t)worst) worst = behind; }
      while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
      IQ_CTRL = idle | 1;
      uint32_t t = ESP.getCycleCount();
      while (ESP.getCycleCount() - t < SETTLE) {}
      IQ_CTRL = idle | 3;
      t = ESP.getCycleCount();
      while (!(IQ_DONE & 0x00010000)) if (ESP.getCycleCount() - t > 12000) { failed++; break; }
      int16_t *p = ring + (w & (RING - 1)) * 2;
      p[0] = SUM_I >> 8; p[1] = SUM_Q >> 8;
      IQ_CTRL = idle | 1;
      IQ_CTRL = idle;
      wr = ++w;
      next += step;
    }
    portEXIT_CRITICAL(&mux);
  }
}

static void got(void *, const uint8_t *d, int len, const el_rx_info *i) {
  good++;
  Serial.printf("packet %u SF%d snr %.1f error %.1f kHz: %.*s\n", good, i->sf, i->snr_db, i->cfo_hz / 1000, len, (const char *)d);
}

static void decoder(void *) {
  float mi = 0, mq = 0, lv = 100;
  el_iq8 out[64];
  uint32_t said = 0, busy = 0, loud = 0;
  for (;;) {
    int c = Serial.read();
    int sf = c == '7' ? 7 : c == '9' ? 9 : c == 'b' ? 11 : 0;
    if (sf) { el_rx_set_sf(rx, sf); Serial.printf("listening SF%d\n", sf); }
    if (sf || c == 'z') { good = lost = late = failed = worst = inside = 0; rx->n_detect = rx->n_lock = rx->n_header = rx->n_ok = rx->n_crc = 0; }
    if (millis() - said > 1000) {
      Serial.printf("status good %u badsum %u header %u lock %u detect %u lost %u late %u (%u not at an opening) failed %u worst %.1f us busy %u%% level %.0f gain %d\n", good, rx->n_crc,
                    rx->n_header, rx->n_lock, rx->n_detect, lost, late, inside, failed, worst / 240.0, busy / 10000, lv, gain);
      said = millis(); busy = 0;
    }
    if (wr - rd < 64) { vTaskDelay(1); continue; }
    if (wr - rd > RING - 600) { lost += wr - rd - 64; rd = wr - 64; } // fell behind
    uint32_t t0 = micros();
    for (int k = 0; k < 64; k++, rd++) { // remove the centre offset, scale to 8 bits
      const int16_t *p = ring + (rd & (RING - 1)) * 2;
      float i = p[0] - mi, q = p[1] - mq;
      mi += i * 0.002f; mq += q * 0.002f;
      float a = fabsf(i) + fabsf(q);
      lv += (a - lv) * (a > lv ? 0.02f : 0.002f);
      float g = 45.0f / (lv + 1);
      i *= g; q *= g;
      out[k].i = i > 127 ? 127 : i < -127 ? -127 : i;
      out[k].q = q > 127 ? 127 : q < -127 ? -127 : q;
    }
    el_rx_push(rx, out, 64);
    // The chip's own gain control jumps inside packets, so hold the gain and only
    // move it between them: down at once when loud, up after 3 quiet seconds.
    if (lv > 3000) loud = millis();
    if (!el_rx_busy(rx)) {
      int g = gain;
      if (lv > 9000 && g > GAIN_MIN) g -= 8;
      else if (millis() - loud > 3000 && g < GAIN_MAX) { g += 8; loud = millis(); }
      if (g != gain) { gain = g; phy_force_rx_gain(1, g); lv *= 0.4f; }
    }
    busy += micros() - t0;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  rx = (el_rx *)malloc(sizeof *rx);
  ring = (int16_t *)malloc(RING * 4);
  if (!rx || !ring) { Serial.println("not enough memory"); return; }
  WiFi.mode(WIFI_STA); // starts the receiver; joins and scans nothing
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(7, WIFI_SECOND_CHAN_NONE);
  phy_set_freq(2440, 0);
  phy_force_rx_gain(1, gain);
  el_modem_cfg c;
  el_modem_default(&c);
  el_rx_init(rx, &c, 7, got, NULL);
  Serial.printf("live receiver ready, free memory %u\n", ESP.getFreeHeap());
  xTaskCreatePinnedToCore(decoder, "decode", 8192, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(sampler, "sample", 4096, NULL, 20, NULL, 1);
}
void loop() { delay(1000); }
