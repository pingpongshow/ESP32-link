// Sends a reading every 10 seconds and prints anything received.
// ESP32: modem on Serial2 (RX 16, TX 17), common ground, 3.3 V levels.
#include <esp32link.h>

static link_t modem;

static int rd(void *, uint8_t *b, int max) { int n = 0; while (n < max && Serial2.available()) b[n++] = Serial2.read(); return n; }
static int wr(void *, const uint8_t *b, int n) { return Serial2.write(b, n) == (size_t)n ? n : -1; }
static uint32_t ms(void *) { return millis(); }

static void received(void *, const char *from, const uint8_t *d, int n) { Serial.printf("%s: %.*s\n", from, n, (const char *)d); }
static void sent(void *, int handle, int ok) { Serial.printf("message %d %s\n", handle, ok ? "delivered" : "not delivered"); }

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(2048);
  Serial2.begin(115200, SERIAL_8N1, 16, 17);
  link_io_t io = { NULL, rd, wr, ms };
  link_init(&modem, &io);
  link_on_receive(&modem, received, NULL);
  link_on_sent(&modem, sent, NULL);
}

void loop() {
  static uint32_t last;
  link_poll(&modem);
  if (millis() - last >= 10000) {
    last = millis();
    char t[48];
    int n = snprintf(t, sizeof t, "up %lu s, %u bytes free", millis() / 1000, ESP.getFreeHeap());
    int r = link_send(&modem, t, n, 1);
    if (r < 0) Serial.printf("could not send: %d\n", r);
  }
}
