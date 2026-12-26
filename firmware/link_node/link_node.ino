// ESP32-link modem: joins the radio, the link and the USB port. EXPERIMENTAL.
// Use it with the host library or tools/linkctl. Built by tools/build_firmware.sh.
// It transmits whenever it has something to send or answer, at the weakest drive.
#include "src/radio/el_radio_hw.h"
#include "src/node/el_node.h"
#if CONFIG_IDF_TARGET_ESP32S3
#include "hal/usb_serial_jtag_ll.h"
#endif

// 0 = SF11, 1 = SF9, 2 = SF7. Both ends must agree. An original ESP32 has no
// memory to receive SF11; use 0 only between two ESP32-S3s.
#ifndef SLOWEST
#define SLOWEST 1
#endif
#ifndef SERIAL_MODE
#define SERIAL_MODE 0 // 1: plain bytes in, bytes out
#endif

static el_node node;
static bool ready;

static int hw_send(void *, int sf, const uint8_t *d, int len) { return radio_send(sf, d, len); }
static void hw_listen(void *, int sf, float freq, float trim) {
  R.tx_hz = freq;
  el_rx_set_trim(R.rx, trim);
  radio_listen(sf, freq - RADIO_MHZ * 1e6f + trim);
}
static int hw_busy(void *) { return el_rx_busy(R.rx); }
static float hw_airtime(void *, int sf, int len) { return el_airtime_ms(&R.rx->cfg, sf, len); }
static void to_host(void *, const uint8_t *d, int n) {
  if (!SERIAL_MODE) Serial.write((uint8_t)0); // ends any stray bytes, which would spoil this frame
  Serial.write(d, n);
}

// The core's USB driver sometimes thinks for a moment that the cable is out, and
// data written then waits for the next write. Nudge it while anything is waiting.
static void usb_nudge(uint32_t now) {
#if CONFIG_IDF_TARGET_ESP32S3
  static uint32_t since;
  static int empty;
  int room = Serial.availableForWrite();
  if (room > empty) empty = room;
  if (room == empty) since = now;
  else if (now - since >= 5) {
    since = now;
    usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
    usb_serial_jtag_ll_txfifo_flush();
  }
#endif
}

void app_packet(const uint8_t *d, int len, const el_rx_info *i) { el_link_rx(&node.link, d, len, i->snr_db, i->level_db, i->cfo_hz); }
void app_sent(void) { el_link_tx_done(&node.link); }
void app_poll(uint32_t now) {
  if (!ready) {
    static const el_radio radio = { NULL, hw_send, hw_listen, hw_busy, hw_airtime };
    el_link_cfg c;
    el_link_defaults(&c);
    c.slow = c.home = SLOWEST;
    snprintf(c.call, sizeof c.call, "E%05X", (unsigned)(ESP.getEfuseMac() >> 24 & 0xfffff)); // this board's own number
    el_node_init(&node, SERIAL_MODE, &c, &radio, to_host, NULL, esp_random(), now);
    ready = true;
  }
  uint8_t b[256];
  int n = min(Serial.available(), min((int)sizeof b, el_node_space(&node)));
  if (n > 0) el_node_from_host(&node, b, Serial.readBytes(b, n));
  el_node_poll(&node, now);
  usb_nudge(now);
}

// Interrupts run on the core that sets them up, and core 1 is busy with the radio
// for 100 ms at a time. So set everything up from core 0.
static void start(void *) {
  Serial.setTxBufferSize(2048); // a full buffer would stop the receiver
  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
  const char *e = radio_begin(el_rate_sf(SLOWEST));
  while (e) { Serial.printf("%s, %u bytes free\n", e, ESP.getFreeHeap()); delay(1000); }
  vTaskDelete(NULL);
}
void setup() { xTaskCreatePinnedToCore(start, "start", 8192, NULL, 2, NULL, 0); }
void loop() { delay(1000); }
