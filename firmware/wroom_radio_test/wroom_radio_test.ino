// EXPERIMENT: can the original ESP32 (WROOM-32) transmit chirps? Yes, at SF7 and
// SF9 across a bench (2026-12-26, received by firmware/s3_tone_meter). It drives the chip's factory-calibration tone generator and steers
// the synthesiser under it. These are undocumented functions, found by reading
// libphy.a and the chip's ROM; both ROM revisions have identical code.
// Works only with the Arduino ESP32 2.0.x core it was read from.
//
// NOTHING IS SENT until you press a key, and every test ends by itself.
// Test through a cable and attenuators where the board allows it. This is not
// a Wi-Fi signal, so the module's approval does not cover it.
//
// To see it: firmware/s3_tone_meter on an ESP32-S3, a spectrum analyser, or an
// SDR that reaches 2.44 GHz.
#include <WiFi.h>
#include <esp_wifi.h>
#include "src/el_modem.h"

extern "C" {
// tone 1 on, frequency in 0.5 MHz steps, attenuation; then the same for tone 2
void ram_start_tx_tone(int on1, int f1, int att1, int on2, int f2, int att2);
void rom_stop_tx_tone(int which);          // 0 = both
void rom_write_rfpll_sdm(const uint8_t b[3]); // frequency word, then "take effect"
void txcal_debuge_mode(int pwdet);         // power up the transmit chain (sic)
void rom_chip_i2c_writeReg(int block, int host, int reg, int value);
void ram_txcal_work_mode(void);            // back to normal
}

#define SDM_STEP_HZ (40e6 * 0.75 / 65536)  // 457.76 Hz, 40 MHz crystal
static const double CENTRE = 2440e6;
static int att = 80;      // larger is weaker up to 120; above that it wraps and is far louder
static float write_us;    // time for one frequency change
static el_tx tx;
static uint32_t *words;
static const int MAX_WORDS = 12000;

static uint32_t word_for(double hz) { return (uint32_t)((hz * 4 / 3 / 40e6 - 32) * 65536 + 0.5); }

static inline void IRAM_ATTR set_word(uint32_t w) {
  const uint8_t b[3] = { (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w };
  rom_write_rfpll_sdm(b);
}

// Ways to update the frequency while a tone is on. Synthesiser registers: 3, 4, 5
// are the frequency word, high to low; 0 is what rom_write_rfpll_sdm sets to 7
// before and 23 after.
static inline void IRAM_ATTR reg(int r, int v) { rom_chip_i2c_writeReg(99, 0, r, v); }
static inline void IRAM_ATTR low1(uint32_t w) { reg(5, w & 255); }
static inline void IRAM_ATTR low2(uint32_t w) { reg(4, w >> 8 & 255); reg(5, w & 255); }

// Between the two byte writes the frequency is briefly wrong by 117 kHz, which
// turns the phase by 84 degrees. So go through a middle low byte: wrong by half as
// much one way, then the other way, and the phase comes out right.
static bool smooth = true;
static inline int IRAM_ATTR middle(uint32_t from, uint32_t to) {
  int m = (int)to - 128 * (int)((from >> 8) + (to >> 8));
  return m < 0 ? 0 : m > 255 ? 255 : m;
}
static inline void IRAM_ATTR move(uint32_t from, uint32_t to) {
  if (from >> 8 == to >> 8) { low1(to); return; }
  if (smooth) reg(5, middle(from, to));
  reg(4, to >> 8 & 255);
  reg(5, to & 255);
}
// Phase left over (cycles) when the middle byte had to be limited: big jumps.
static double left_over(uint32_t from, uint32_t to) {
  if (!smooth || from >> 8 == to >> 8) return 0;
  int m = middle(from, to);
  return ((double)((from & ~255u) + m) + (double)((to & ~255u) + m) - 2.0 * to) * SDM_STEP_HZ * 1.97e-6;
}

static void on() {
  txcal_debuge_mode(0);
  set_word(word_for(CENTRE));
  ram_start_tx_tone(1, 0, att, 0, 0, 0);
}
static void off() {
  rom_stop_tx_tone(0);
  ram_txcal_work_mode();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
  Serial.println("off");
}

// Which part of a frequency change is slow, and is it the same every time?
static void timing() {
  uint32_t lo = ~0u, hi = 0, sum = 0, w = word_for(CENTRE);
  for (int i = 0; i < 1000; i++) {
    uint32_t t = ESP.getCycleCount();
    set_word(w);
    t = ESP.getCycleCount() - t;
    sum += t; if (t < lo) lo = t; if (t > hi) hi = t;
  }
  float mhz = getCpuFrequencyMhz();
  write_us = sum / 1000.0f / mhz;
  Serial.printf("frequency change: %.1f us on average (%.1f to %.1f)\n", write_us, lo / mhz, hi / mhz);
}

static const int PACKETS = 15, GAP_MS = 20;
static void chirps(int sf) {
  static const char msg[] = "ESP32-LINK TEST";
  el_modem_cfg c;
  el_modem_default(&c);
  double rec = 100000; // changes per second; two byte writes take 4 us
  el_fm fm = { rec, SDM_STEP_HZ, 0 };
  el_tx_start(&tx, &c, sf, (const uint8_t *)msg, sizeof msg - 1);
  int n = 0;
  uint32_t was = word_for(CENTRE);
  while (!el_tx_done(&tx) && n < MAX_WORDS) {
    words[n] = word_for(CENTRE + el_fm_next(&fm, &tx));
    fm.err -= left_over(was, words[n]);
    was = words[n++];
  }
  if (!el_tx_done(&tx)) { Serial.println("packet too long"); return; }
  Serial.printf("= SF%d: %d frequency changes at %.0f per second, %d packets\n", sf, n, rec, PACKETS);
  Serial.flush();
  uint32_t step = (uint32_t)(getCpuFrequencyMhz() * 1e6 / rec), late = 0;
  static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  on();
  was = word_for(CENTRE);
  for (int p = 0; p < PACKETS; p++) {
    // Short blocks with interrupts off: a whole packet would trip the watchdog.
    uint32_t next = ESP.getCycleCount() + step;
    for (int i = 0; i < n;) {
      int end = min(n, i + 1000);
      portENTER_CRITICAL(&mux);
      for (; i < end; i++) {
        if ((int32_t)(ESP.getCycleCount() - next) > 0) late++;
        while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
        move(was, words[i]);
        was = words[i];
        next += step;
      }
      portEXIT_CRITICAL(&mux);
    }
    delay(GAP_MS); // the tone stays on, at the last frequency
  }
  off();
  Serial.printf("late changes: %u of %d (should be 0)\n", late, n * PACKETS);
}

// Small steps, for checking with s3_tone_meter. The frequency word is written a
// byte at a time; EDGE is where the low two bytes must change together.
static const uint32_t EDGE = 0x315500; // 39 kHz below 2440 MHz
static void flip(const char *name, uint32_t a, uint32_t b) {
  Serial.printf("= %s\n", name);
  for (uint32_t t = millis(); millis() - t < 1500;) { set_word(a); set_word(b); }
}
static void steps() {
  on();
  set_word(EDGE);
  for (int k = -28; k <= 28; k += 4) { set_word(EDGE + k); Serial.printf("= step %d\n", k); delay(250); }
  set_word(EDGE);
  Serial.println("= still"); delay(1500);
  flip("flip one byte", EDGE + 32, EDGE + 33);
  flip("flip two bytes", EDGE - 1, EDGE);
  Serial.println("= end");
  off();
}

static void repeat(const char *name, void (*f)()) {
  Serial.printf("= %s\n", name);
  Serial.flush();
  uint32_t n = 0, t0 = micros();
  while (micros() - t0 < 900000) { f(); f(); f(); f(); n += 4; }
  Serial.printf("= -\n* %s: %.1f us each\n", name, 900000.0 / n);
}
static void hold(const char *name) { Serial.printf("= %s\n", name); delay(700); }
static void compare() {
  static bool b;
  on();
  set_word(EDGE); hold("still");
  low1(EDGE + 60); hold("moved +60 by low byte");
  low2(EDGE - 20); hold("moved -20 by two bytes");
  set_word(EDGE + 32);
  repeat("ROM function, same value", [] { set_word(EDGE + 32); });
  repeat("control register only", [] { reg(0, 7); reg(0, 23); });
  repeat("low byte, same value", [] { low1(EDGE + 32); });
  repeat("low byte, 1 unit flips", [] { b = !b; low1(EDGE + 32 + b); });
  repeat("two bytes, same value", [] { low2(EDGE + 32); });
  repeat("two bytes, flips over edge", [] { b = !b; low2(EDGE - b); });
  set_word(EDGE); hold("still again");
  Serial.println("= end");
  off();
}

static void help() {
  Serial.printf("\nwroom_radio_test, centre 2440 MHz, attenuation %d\n"
    " t  steady tone, 5 s\n s  tone stepping 100 kHz up every second, 5 steps\n"
    " f  small steps and fast flips, 8 s\n u  compare ways to update the frequency, 9 s\n 7  chirp packets, SF7     9  chirp packets, SF9\n"
    " g  smooth byte crossings on or off\n m  measure frequency-change time (no tone)\n + stronger   - weaker\n", att);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  WiFi.mode(WIFI_STA); // starts and calibrates the radio; joins nothing
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
  words = (uint32_t *)malloc(MAX_WORDS * 4);
  if (!words) Serial.println("not enough memory");
  timing();
  help();
}

void loop() {
  int c = Serial.read();
  if (c < 0 || !words) { delay(10); return; }
  switch (c) {
    case 't': Serial.println("tone on"); on(); delay(5000); off(); break;
    case 's':
      on();
      for (int i = 0; i < 5; i++) { set_word(word_for(CENTRE + i * 100e3)); Serial.printf("+%d kHz\n", i * 100); delay(1000); }
      off(); break;
    case 'f': steps(); break;
    case 'u': compare(); break;
    case '7': chirps(7); break;
    case '9': chirps(9); break;
    case 'g': smooth = !smooth; Serial.printf("smooth byte crossings %s\n", smooth ? "on" : "off"); break;
    case 'm': timing(); break;
    case '+': att = max(0, att - 8); Serial.printf("attenuation %d\n", att); break;
    case '-': att = min(120, att + 8); Serial.printf("attenuation %d\n", att); break;
    case '\r': case '\n': break;
    default: help();
  }
}
