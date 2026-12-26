// EXPERIMENT: sends and receives packets on an ESP32 or ESP32-S3, for testing the
// radio driver between two boards. Built by tools/build_firmware.sh.
// Sends nothing until told to, and always at the weakest drive.
//   R<sf>          listen at this rate       Z  zero the counters
//   A<n>           average n+1 samples   F<kHz>  tune both ways
//   M<n>           which of the first n packets are missing
//   K<bits>,<slots>,<ms>  send phase-shift keying (radio/el_psk.h)
//   D              print the raw samples held, 8-bit I and Q at 250 kS/s
//   P<sf>,<n>,<len>  send n packets; sf 1 is BPSK and 2 is QPSK, for R too
//   G<gain>  hold this gain, 0 = automatic
//   N<tenths>      add noise of this size to what is received, 0 = none
//   H<scale>       hold the scale from samples to 8 bits, 0 = automatic
#include "src/radio/el_radio_hw.h"
static int todo, plen = 16, psf, count_; static uint32_t good, wrong, gap, said;
static uint32_t seen[4];
static float snr_sum, cfo;
void app_packet(const uint8_t *d, int len, const el_rx_info *i) {
  bool ok = len > 1;
  for (int k = 2; k < len; k++) if (d[k] != (uint8_t)(d[0] * 7 + k * 31)) ok = false;
  if (ok) { good++; if (d[0] < 128) seen[d[0] / 32] |= 1u << (d[0] % 32); }
  if (ok) ; else if (!wrong++) {
    Serial.printf("first wrong, %d bytes:", len);
    for (int k = 0; k < len; k++) Serial.printf(" %02x", d[k]);
    Serial.println();
  }
  snr_sum += i->snr_db; cfo = i->cfo_hz;
}
void app_sent(void) { gap = millis(); if (!todo) Serial.printf("sent all, late %u, to send %u us, to receive %u us\n", R.tx_late, R.to_tx_us, R.to_rx_us); }
void app_poll(uint32_t now) {
  int c = Serial.read();
  if (c == 'N') {
    static int8_t *tab; int n = Serial.parseInt();
    if (!tab) tab = (int8_t *)malloc(4096);
    R.noise = NULL; double sum = 0;
    for (int k = 0; tab && k < 4096; k++) {
      float u = (esp_random() >> 8) / 16777216.0f + 1e-7f, v = (esp_random() >> 8) / 16777216.0f;
      float x = roundf(n / 10.0f * sqrtf(-2 * logf(u)) * cosf(6.2831853f * v));
      tab[k] = (int8_t)(x > 127 ? 127 : x < -127 ? -127 : x); sum += (double)tab[k] * tab[k];
    }
    if (n && tab) R.noise = tab;
    Serial.printf("noise power %.2f\n", 2 * sum / 4096);
  }
  if (c == 'H') { R.scale_hold = Serial.parseInt(); Serial.printf("scale %d\n", R.scale_hold); }
  if (c == 'R') { int sf = Serial.parseInt(); radio_listen(sf, 0); Serial.printf("listening SF%d\n", R.sf); }
  if (c == 'P') { psf = Serial.parseInt(); todo = Serial.parseInt(); plen = Serial.parseInt(); plen = constrain(plen, 2, 255); count_ = 0; R.tx_late = 0; Serial.printf("sending %d of %d bytes at SF%d\n", todo, plen, psf); }
  if (c == 'K') {
    int bits = Serial.parseInt(), slots = Serial.parseInt(), ms = Serial.parseInt();
    slots = constrain(slots, 1, 100); ms = constrain(ms, 1, 2000); // a macro: reads its argument more than once
    R.tx_late = 0; // 20 kHz up keeps every setting within one register byte
    Serial.printf("keying %d bits, %d slots, %d ms: %d\n", bits, slots, ms, radio_send_psk(PSK_OFFSET, bits, slots, ms * 100 / slots, NULL));
  }
  if (c == 'D') {
    R.cmd = 3; while (!R.aside) vTaskDelay(1); // stop sampling
    Serial.printf("samples %u level %d gain %d zeros %u\n", R_RING, (int)R.level, R.gain, R.zeros);
    for (uint32_t k = 0; k < R_RING; k += 64) { uint32_t at = (R.wr + k) % R_RING; Serial.write((uint8_t *)(R.ring[at / R_BLOCK] + at % R_BLOCK), 128); if (k % 1024 == 0) { Serial.flush(); delay(1); } }
    Serial.println("\nend"); R.cmd = 0;
  }
  if (c == 'G') { int g = Serial.parseInt(); R.gain_hold = g > 0; if (g) { R.gain = g; rom_rx_gain_force(1, g); } Serial.printf("gain %d\n", g); }
  if (c == 'A') { R.avg = Serial.parseInt(); while (R.cmd) {} R.cmd = 2; Serial.printf("average %d\n", R.avg + 1); }
  if (c == 'F') { double f = Serial.parseInt() * 1000.0; R.tx_hz = f; radio_listen(R.sf, f - RADIO_MHZ * 1e6); Serial.printf("frequency %.0f kHz\n", f / 1000); }
  if (c == 'M') { Serial.print("missing:"); int top = Serial.parseInt(); for (int k = 0; k < top; k++) if (!(seen[k / 32] >> (k % 32) & 1)) Serial.printf(" %d", k); Serial.println(); }
  if (c == 'R' || c == 'Z') memset(seen, 0, sizeof seen);
  if (c == 'R' || c == 'Z' || c == 'G' || c == 'A' || c == 'F') { good = wrong = 0; snr_sum = 0; R.late = R.zeros = R.worst = R.failed = R.lost = 0; R.rx->n_detect = R.rx->n_lock = R.rx->n_header = R.rx->n_ok = R.rx->n_crc = 0; R.prx.n_detect = R.prx.n_lock = R.prx.n_header = R.prx.n_ok = R.prx.n_crc = 0; }
  if (todo && !radio_sending() && now - gap > 20) {
    uint8_t b[255]; b[0] = count_++; b[1] = 0;
    for (int k = 2; k < plen; k++) b[k] = (uint8_t)(b[0] * 7 + k * 31);
    int r = radio_send(psf, b, plen);
    if (r) { Serial.printf("cannot send: %d\n", r); todo = 0; } else todo--;
  }
  if (now - said >= 1000) {
    said = now;
    Serial.printf("status good %u wrong %u badsum %u lock %u detect %u snr %.1f error %.1f kHz lost %u late %u zeros %u worst %.0f us failed %u busy %u%% level %d gain %d\n",
      good, wrong, R.rx->n_crc + R.prx.n_crc, R.rx->n_lock + R.prx.n_lock, R.rx->n_detect + R.prx.n_detect, good + wrong ? snr_sum / (good + wrong) : 0, cfo / 1000, R.lost, R.late, R.zeros, R.worst / 240.0, R.failed, R.busy / 10000, R.level, R.gain);
    R.busy = 0;
  }
}
// Interrupts run on the core that sets them up, and core 1 is busy with the radio
// for 100 ms at a time. So set everything up from core 0.
static void start(void *) {
  Serial.setTxBufferSize(1024); // a full buffer would stop the receiver
  Serial.begin(115200);
  delay(1000);
  const char *e = radio_begin(7);
  if (e) Serial.println(e);
  else Serial.printf("radio_bench ready on %s, receives up to SF%d, byte write %.2f us, averages take %.2f and %.2f us, free memory %u\n", ESP.getChipModel(), EL_SF_MAX, R.write_us, R.avg_us[0], R.avg_us[1], ESP.getFreeHeap());
  vTaskDelete(NULL);
}
void setup() { xTaskCreatePinnedToCore(start, "start", 8192, NULL, 2, NULL, 0); }
void loop() { delay(1000); }
