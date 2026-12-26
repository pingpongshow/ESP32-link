/* TEST, original ESP32 only: checks RTS/CTS with nothing wired. The modem uses the
 * second serial port and the first one plays its host, joined inside the chip.
 *   NODE_FLAGS="-DSERIAL_MODE=1 -DFLOW_TEST=1"
 * The host sends 12,000 bytes as fast as it is allowed to. What it receives comes out
 * of the USB port. After 2,000 bytes it reads nothing for 15 s. Restart the other board
 * first, or it may still hold data from an earlier run. */
#include <HardwareSerial.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "soc/io_mux_reg.h"
#define PORT Serial2
#define PORT_UART 2
#define PORT_BEGIN() PORT.begin(115200, SERIAL_8N1, 26, 25)

static void flow_host(void *) {
  Serial1.setRxBufferSize(256);
  Serial1.setTxBufferSize(0);
  Serial1.begin(115200, SERIAL_8N1, 34, 26); // 34 is replaced below
  Serial1.setPins(-1, -1, -1, 19);
  esp_rom_gpio_connect_in_signal(25, U1RXD_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(22, U1CTS_IN_IDX, false);
  for (int pin : { 19, 22, 25, 26 }) PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[pin]); // outputs that are also read
  Serial1.setRxFIFOFull(64);
  Serial1.setHwFlowCtrlMode(UART_HW_FLOWCTRL_CTS_RTS, 90);
  uint32_t t0 = millis(), held = 0, stopped = 0, checks = 0, sent = 0, got = 0, pause = 0;
  for (uint32_t said = 0;; delay(2)) {
    uint32_t t = millis() - t0;
    checks++; stopped += gpio_get_level(GPIO_NUM_22); held += gpio_get_level(GPIO_NUM_19);
    uint8_t b[64];
    for (int k = 1; k > 0 && sent < 12000; sent += k) { // only what fits
      snprintf((char *)b, sizeof b, "%05u host data\n", sent / 16);
      k = uart_tx_chars(UART_NUM_1, (char *)b + sent % 16, 16 - sent % 16);
      if (k < 0) k = 0;
    }
    if (got > 2000 && !pause) pause = t;
    int n = pause && t - pause < 15000 ? 0 : min(Serial1.available(), (int)sizeof b);
    if (n > 0) { got += n; Serial.write(b, Serial1.readBytes(b, n)); }
    if (t - said > 5000) { said = t; Serial.printf("@%u s: modem said stop %u%% of the time, host said stop %u%%\n", t / 1000, stopped * 100 / checks, held * 100 / checks); stopped = held = checks = 0; }
  }
}
static void flow_test_begin(void) {
  Serial.begin(115200);
  xTaskCreatePinnedToCore(flow_host, "host", 3072, NULL, 1, NULL, 0);
}
