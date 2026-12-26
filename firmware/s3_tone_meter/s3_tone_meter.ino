// EXPERIMENT: an ESP32-S3 as a simple receiver, to see whether another board
// really transmits a tone near 2440 MHz. It does not transmit test signals.
//
// The chip's calibration hardware averages the raw I and Q signal over a short
// time. Repeating that gives a slow stream of real samples, and an FFT of them
// shows each signal's frequency. Undocumented functions, read from the ROM and
// libphy.a; use the Arduino ESP32 2.0.x core.
//
// Each line:  time(ms)  own tuning(kHz from 2440 MHz)  strongest signal(kHz from
// 2440 MHz)  its height over the noise(dB)  its level(dB)  noise level(dB)
// level at 2440.000 MHz(dB), which is mostly this chip's own crystal: 61 x 40 MHz.
// That one is left out of "strongest signal", though it too ignores the tuning.
// A real signal keeps its frequency while the tuning column changes. Signals
// made inside this chip move with the tuning.
#include <WiFi.h>
#include <esp_wifi.h>
#include <math.h>

extern "C" {
void phy_set_freq(int mhz, int offset_khz);
void phy_force_rx_gain(int on, int gain);
}
#define SUM_I (*(volatile int32_t *)0x6000615C)
#define SUM_Q (*(volatile int32_t *)0x60006160)
#define IQ_SETUP (*(volatile uint32_t *)0x60006140)
#define IQ_CTRL (*(volatile uint32_t *)0x60006144)
#define IQ_DONE (*(volatile uint32_t *)0x60006174)

// Same steps as the ROM's rom_iq_est_enable(), which waits for ever if the
// receiver is not running. This one gives up. Sums n+1 samples.
static bool IRAM_ATTR iq_sum(int n, int32_t *i, int32_t *q) {
  IQ_SETUP = (IQ_SETUP & 0xf3ffffff) | 0x04000000;
  IQ_CTRL = (IQ_CTRL & 0xffe7ffff) | 0x00100000;
  IQ_CTRL = (IQ_CTRL & 0xfffe0003) | (uint32_t)n << 2;
  IQ_CTRL |= 1;
  ets_delay_us(1);
  IQ_CTRL |= 2;
  uint32_t t = ESP.getCycleCount();
  bool ok = true;
  while (!(IQ_DONE & 0x00010000)) if (ESP.getCycleCount() - t > 12000) { ok = false; break; } // 50 us
  *i = SUM_I; *q = SUM_Q;
  IQ_CTRL &= ~2u;
  ets_delay_us(1);
  IQ_CTRL &= ~1u;
  return ok;
}

static const int N = 512, AVG = 127;
static const int TUNE[] = { -30, -15, 15, 30 }; // kHz; keeps the tone off our own centre
static float re[N], im[N];
static uint32_t period_us = 10;
static bool running = true, raw_once = true;
static int gain = -1; // -1: automatic
static int missed;
static int fixed_tune = 999; // kHz; 999: step through TUNE[]

static float capture() { // returns the longest single step, us
  static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  uint32_t step = period_us * getCpuFrequencyMhz(), worst = 0;
  portENTER_CRITICAL(&mux);
  uint32_t next = ESP.getCycleCount() + step;
  for (int k = 0; k < N; k++) {
    while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
    uint32_t t = ESP.getCycleCount();
    int32_t i, q;
    if (!iq_sum(AVG, &i, &q)) missed++;
    re[k] = i; im[k] = q;
    t = ESP.getCycleCount() - t;
    if (t > worst) worst = t;
    next += step;
  }
  portEXIT_CRITICAL(&mux);
  return (float)worst / getCpuFrequencyMhz();
}

// Records raw samples and sends them to the computer as 16-bit I, Q pairs.
// Command: C<samples>,<CPU cycles apart>,<average>,<settle cycles>
static void record(int n, uint32_t step, int avg, uint32_t settle) {
  static const int BLOCK = 4096;
  int16_t *b[16] = {};
  n = constrain(n, 1, 16 * BLOCK);
  int blocks = (n + BLOCK - 1) / BLOCK;
  for (int i = 0; i < blocks; i++)
    if (!(b[i] = (int16_t *)malloc(BLOCK * 4))) { blocks = i; n = i * BLOCK; }
  static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  int late = 0, failed = 0;
  IQ_SETUP = (IQ_SETUP & 0xf3ffffff) | 0x04000000;
  uint32_t idle = ((IQ_CTRL & 0xffe7ffff) | 0x00100000);
  idle = (idle & 0xfffe0000) | (uint32_t)avg << 2;
  portENTER_CRITICAL(&mux); // must stay under the 300 ms interrupt watchdog
  uint32_t next = ESP.getCycleCount() + step;
  for (int k = 0; k < n; k++) {
    if ((int32_t)(ESP.getCycleCount() - next) > 48) late++;
    while ((int32_t)(ESP.getCycleCount() - next) < 0) {}
    IQ_CTRL = idle | 1;
    uint32_t t = ESP.getCycleCount();
    while (ESP.getCycleCount() - t < settle) {}
    IQ_CTRL = idle | 3;
    t = ESP.getCycleCount();
    while (!(IQ_DONE & 0x00010000)) if (ESP.getCycleCount() - t > 12000) { failed++; break; }
    int16_t *p = b[k / BLOCK] + k % BLOCK * 2;
    p[0] = constrain(SUM_I / (avg + 1) >> 1, -32768, 32767);
    p[1] = constrain(SUM_Q / (avg + 1) >> 1, -32768, 32767);
    IQ_CTRL = idle | 1;
    IQ_CTRL = idle;
    next += step;
  }
  portEXIT_CRITICAL(&mux);
  Serial.printf("# capture %d late %d failed %d\n", n, late, failed);
  for (int i = 0; i < blocks; i++) {
    uint8_t *p = (uint8_t *)b[i];
    int left = min(BLOCK, n - i * BLOCK) * 4;
    for (uint32_t t = millis(); left > 0 && millis() - t < 3000;) {
      int w = Serial.write(p, min(left, 256));
      p += w; left -= w;
    }
    free(b[i]);
  }
}

static void fft() {
  for (int i = 1, j = 0; i < N; i++) {
    int b = N >> 1;
    for (; j & b; b >>= 1) j ^= b;
    j ^= b;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int h = 1; h < N; h <<= 1)
    for (int k = 0; k < h; k++) {
      float c = cosf(M_PI * k / h), s = -sinf(M_PI * k / h);
      for (int i = k; i < N; i += 2 * h) {
        float a = re[i + h] * c - im[i + h] * s, b = re[i + h] * s + im[i + h] * c;
        re[i + h] = re[i] - a; im[i + h] = im[i] - b; re[i] += a; im[i] += b;
      }
    }
}

static void measure(int tune) {
  static int tuned = 9999;
  if (tune != tuned) { phy_set_freq(2440, tune); delayMicroseconds(200); tuned = tune; }
  missed = 0;
  float worst = capture();
  if (missed) { Serial.printf("# receiver not running: %d of %d samples failed\n", missed, N); delay(500); return; }
  if (raw_once) {
    raw_once = false;
    Serial.printf("# slowest sample %.1f us (must be under %u)\n# first raw samples:", worst, period_us);
    for (int k = 0; k < 8; k++) Serial.printf(" %.0f,%.0f", re[k], im[k]);
    Serial.println();
  }
  float mi = 0, mq = 0;
  for (int k = 0; k < N; k++) { mi += re[k] / N; mq += im[k] / N; }
  for (int k = 0; k < N; k++) { // remove our own centre offset, then window
    float w = 0.5f - 0.5f * cosf(2 * M_PI * (k + 0.5f) / N);
    re[k] = (re[k] - mi) * w; im[k] = (im[k] - mq) * w;
  }
  fft();
  float bin = 1e3f / period_us / N, top = 0, sum = 0, own = 0, at = 0;
  int pk = 0;
  for (int k = 0; k < N; k++) {
    float e = re[k] * re[k] + im[k] * im[k], khz = tune + (k < N / 2 ? k : k - N) * bin;
    sum += e;
    if (k <= 3 || k >= N - 3) continue;                           // our own centre
    if (fabsf(khz) < 1.5f) { if (e > own) own = e; continue; }    // our crystal's 61st harmonic
    if (e > top) { top = e; at = khz; pk = k; }
  }
  if (pk) { // place the peak between bins, from its neighbours (Hann window)
    float a = hypotf(re[pk - 1], im[pk - 1]), b = hypotf(re[pk], im[pk]), c = hypotf(re[pk + 1], im[pk + 1]);
    at += bin * (c >= a ? (2 * c - b) / (b + c) : -(2 * a - b) / (b + a));
  }
  float noise = (sum - top - own) / N + 1e-3f;
  Serial.printf("%lu %d %.3f %.1f %.1f %.1f %.1f\n", millis(), tune, at, 10 * log10f(top / noise + 1e-9f),
                10 * log10f(top + 1e-9f), 10 * log10f(noise), 10 * log10f(own + 1e-9f));
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("# starting");
  WiFi.mode(WIFI_STA); // starts the receiver; joins and scans nothing
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(7, WIFI_SECOND_CHAN_NONE);
  Serial.println("# Wi-Fi receiver on");
  int32_t i, q;
  bool ok = iq_sum(AVG, &i, &q);
  Serial.printf("# first measurement: %s, I %d Q %d\n", ok ? "ok" : "timed out", (int)i, (int)q);
  phy_set_freq(2440, 0);
  Serial.println("# tuning works");
}

void loop() {
  static int i;
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'T') { fixed_tune = Serial.parseInt(); Serial.printf("# tuning %d\n", fixed_tune); }
    else if (c == 'C') {
      int n = Serial.parseInt(), step = Serial.parseInt(), avg = Serial.parseInt(), settle = Serial.parseInt();
      record(n, step, avg, settle);
    }
    else if (c == 'x') running = !running;
    else if (c == 'r') raw_once = true;
    else if (c == 'a') { gain = -1; phy_force_rx_gain(0, 0); Serial.println("# gain automatic"); }
    else if (c == '+' || c == '-') {
      gain = constrain((gain < 0 ? 40 : gain) + (c == '+' ? 8 : -8), 0, 88);
      phy_force_rx_gain(1, gain); Serial.printf("# gain %d\n", gain);
    }
  }
  if (running) measure(fixed_tune == 999 ? TUNE[i++ & 3] : fixed_tune);
  delay(fixed_tune == 999 ? 40 : 10);
}
