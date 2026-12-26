/* The host's side of link_node: USB on an ESP32-S3, the first serial port on an
 * original ESP32. In serial mode neither direction drops anything:
 *   host to modem   the host is told to stop when the modem is full
 *   modem to host   data waits here, then in the other modem, while the host is stopped
 * On the S3 this is ordinary USB behaviour and needs no setting. */
#ifndef PORT_H
#define PORT_H
#if CONFIG_IDF_TARGET_ESP32S3
#include "hal/usb_serial_jtag_ll.h"
#else
#include "driver/uart.h"
#include "soc/uart_reg.h"
#endif

#define FLOW_NONE 0
#define FLOW_RTS_CTS 1
#define FLOW_XON_XOFF 2 // text only: bytes 0x11 and 0x13 in the data would be taken as signals
#ifndef FLOW
#define FLOW FLOW_RTS_CTS
#endif
// These pins are free on most boards. CTS is pulled to "go", so it may be left open.
#ifndef RTS_PIN
#define RTS_PIN 22
#endif
#ifndef CTS_PIN
#define CTS_PIN 19
#endif
#ifndef PORT
#define PORT Serial
#define PORT_UART 0
#define PORT_BEGIN() PORT.begin(115200)
#endif

static struct { uint8_t d[2048]; int at, n; bool stopped; uint32_t told; } H;

static void port_begin(bool plain) {
  PORT.setTxBufferSize(2048); // a full buffer would stop the receiver
#if !CONFIG_IDF_TARGET_ESP32S3
  if (plain) PORT.setTxBufferSize(0); // see port_write()
#endif
  PORT.setRxBufferSize(2048);
  PORT_BEGIN();
  if (!plain) return;
#if CONFIG_IDF_TARGET_ESP32S3
  // The core's driver throws away what its buffer cannot hold. Read the USB hardware
  // directly instead: it refuses more from the host until it has been emptied.
  usb_serial_jtag_ll_disable_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT);
#else
  PORT.setRxFIFOFull(64);
  if (FLOW == FLOW_RTS_CTS) {
    PORT.setPins(-1, -1, CTS_PIN, RTS_PIN);
    gpio_set_pull_mode((gpio_num_t)CTS_PIN, GPIO_PULLDOWN_ONLY);
    PORT.setHwFlowCtrlMode(UART_HW_FLOWCTRL_CTS_RTS, 90);
  }
  // The UART obeys the host's XOFF and removes it from the data. Ours are sent by
  // port_poll(); with these limits the UART adds none of its own.
  if (FLOW == FLOW_XON_XOFF) uart_set_sw_flow_ctrl((uart_port_t)PORT_UART, true, 0, 127);
#endif
}

// The core's USB driver sometimes thinks for a moment that the cable is out, and
// data written then waits for the next write. Nudge it while anything is waiting.
static void usb_nudge(uint32_t now) {
#if CONFIG_IDF_TARGET_ESP32S3
  static uint32_t since;
  static int empty;
  int room = PORT.availableForWrite();
  if (room > empty) empty = room;
  if (room == empty) since = now;
  else if (now - since >= 5) {
    since = now;
    usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
    usb_serial_jtag_ll_txfifo_flush();
  }
#endif
}

/* ---- serial mode ---- */
static int port_room(void *) { return FLOW == FLOW_NONE ? sizeof H.d : (int)sizeof H.d - H.n; }
static void port_keep(const uint8_t *d, int n) {
  for (int i = 0; i < n && H.n < (int)sizeof H.d; i++) H.d[(H.at + H.n++) % sizeof H.d] = d[i];
}
static int port_read(uint8_t *b, int most) {
  int n = min(PORT.available(), most);
  n = n > 0 ? PORT.readBytes(b, n) : 0;
#if CONFIG_IDF_TARGET_ESP32S3
  if (n < most) n += usb_serial_jtag_ll_read_rxfifo(b + n, most - n);
#endif
  return n;
}
// Writes what fits and never waits, because waiting would stop the radio.
static int port_write(const uint8_t *d, int n) {
#if CONFIG_IDF_TARGET_ESP32S3
  n = min(n, PORT.availableForWrite());
  return n > 0 ? PORT.write(d, n) : 0;
#else
  // Straight into the UART. The driver's own buffer reports free space without its
  // overhead, so many small writes to a stopped host would block.
  return uart_tx_chars((uart_port_t)PORT_UART, (const char *)d, n);
#endif
}
static void port_poll(uint32_t now) {
  while (H.n) {
    int k = port_write(H.d + H.at, min(H.n, (int)sizeof H.d - H.at));
    if (k <= 0) break;
    H.at = (H.at + k) % sizeof H.d; H.n -= k;
  }
#if !CONFIG_IDF_TARGET_ESP32S3
  // Say XOFF early, because a USB adapter still has data of its own on the way. This
  // goes out ahead of any waiting output.
  if (FLOW == FLOW_XON_XOFF) {
    static int had;
    int n = PORT.available();
    if (n > 768 && (!H.stopped || (n > had && now - H.told > 100))) {
      SET_PERI_REG_MASK(UART_FLOW_CONF_REG(PORT_UART), UART_SEND_XOFF);
      H.stopped = true; H.told = now; had = n;
    } else if (n < 512 && H.stopped) { // soon enough that it never runs dry
      SET_PERI_REG_MASK(UART_FLOW_CONF_REG(PORT_UART), UART_SEND_XON);
      H.stopped = false;
    }
  }
#endif
}
#endif
