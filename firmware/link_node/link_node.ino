// ESP32-link modem: joins the radio, the link and the USB port. EXPERIMENTAL.
// Use it with the host library or tools/linkctl. Built by tools/build_firmware.sh.
// It transmits whenever it has something to send or answer. It starts at the weakest drive;
// the host can raise it by up to DRIVE_MAX steps.
// For a licensed amateur: -DSTATION=CALLSIGN sends that call sign as the rules ask and keeps
// the signal inside the amateur band. Boards with the same call sign can set each other's drive.
#include "src/radio/el_radio_hw.h"
#include "src/node/el_node.h"

// The slowest level this board can receive. An original ESP32 lacks the memory for SF11.
// Boards tell each other, so the two kinds mix freely.
#if EL_SF_MAX >= 11
#define SLOWEST 0
#else
#define SLOWEST EL_MEET
#endif
#ifndef SERIAL_MODE
#define SERIAL_MODE 0 // 1: plain bytes in, bytes out; see port.h for flow control
#endif
#ifndef DRIVE_MAX
#define DRIVE_MAX 60
#endif
#if DRIVE_MAX > 120
#error "DRIVE_MAX is at most 120"
#endif
#define TEXT_(x) #x
#define TEXT(x) TEXT_(x)
#if FLOW_TEST
#include "flow_test.h"
#endif
#include "port.h"

static el_node node;
static bool ready;

static int hw_send(void *, int sf, const uint8_t *d, int len) { return radio_send(sf, d, len); }
static void hw_listen(void *, int sf, float freq, float trim) {
  R.tx_hz = freq;
  el_rx_set_trim(R.rx, trim);
  radio_listen(sf, freq - RADIO_MHZ * 1e6f + trim);
}
static void hw_drive(void *, int steps) { R.att = RADIO_WEAKEST - constrain(steps, 0, DRIVE_MAX); }
static int hw_busy(void *) { return el_rx_busy(R.rx); }
static float hw_airtime(void *, int sf, int len) { return el_airtime_ms(&R.rx->cfg, sf, len); }
static void to_host(void *, const uint8_t *d, int n) {
  if (SERIAL_MODE) { port_keep(d, n); return; }
  PORT.write((uint8_t)0); // ends any stray bytes, which would spoil this frame
  PORT.write(d, n);
}

void app_packet(const uint8_t *d, int len, const el_rx_info *i) { el_link_rx(&node.link, d, len, i->snr_db, i->level_db, i->cfo_hz); }
void app_sent(void) { el_link_tx_done(&node.link); }
void app_poll(uint32_t now) {
  if (!ready) {
    static const el_radio radio = { NULL, hw_send, hw_listen, hw_busy, hw_airtime, hw_drive };
    el_link_cfg c;
    el_link_defaults(&c);
    c.slow = c.home = SLOWEST;
    snprintf(c.call, sizeof c.call, "E%05X", (unsigned)(ESP.getEfuseMac() >> 24 & 0xfffff)); // this board's own number
    c.drive_max = DRIVE_MAX;
#ifdef STATION
    strlcpy(c.station, TEXT(STATION), sizeof c.station);
    c.freq_hz = 2449.7e6f;
#endif
    el_node_init(&node, SERIAL_MODE, &c, &radio, to_host, NULL, esp_random(), now);
    node.room = port_room;
    ready = true;
  }
  static uint32_t damaged;
  if (R.rx->n_crc != damaged) { damaged = R.rx->n_crc; el_link_damaged(&node.link, R.rx->crc_cfo); }
  uint8_t b[256];
  int n = min((int)sizeof b, el_node_space(&node));
  n = SERIAL_MODE ? port_read(b, n) : PORT.readBytes(b, min(PORT.available(), n));
  if (n > 0) el_node_from_host(&node, b, n);
  el_node_poll(&node, now);
  if (SERIAL_MODE) port_poll(now);
  usb_nudge(now);
}

// Interrupts run on the core that sets them up, and core 1 is busy with the radio
// for 100 ms at a time. So set everything up from core 0.
static void start(void *) {
  port_begin(SERIAL_MODE);
#if FLOW_TEST
  flow_test_begin();
#endif
  const char *e = radio_begin(el_rate_sf(SLOWEST));
  while (e) { PORT.printf("%s, %u bytes free\n", e, ESP.getFreeHeap()); delay(1000); }
  vTaskDelete(NULL);
}
void setup() { xTaskCreatePinnedToCore(start, "start", 8192, NULL, 2, NULL, 0); }
void loop() { delay(1000); }
