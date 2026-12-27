# Host library

`host/` lets your own program use a modem board. It is plain C with no allocation, and also
an Arduino library.

## On a Mac or Linux

```c
#include "esp32link.h"
#include <poll.h>
#include <stdio.h>

static void received(void *user, const char *from, const uint8_t *data, int len)
{ printf("%s: %.*s\n", from, len, (const char *)data); }

int main(void)
{
    link_t *l = link_open("/dev/ttyACM0");
    if (!l) { perror("open"); return 1; }
    link_on_receive(l, received, 0);
    link_send(l, "hello", 5, 1);
    for (;;) {
        struct pollfd p = { link_fd(l), POLLIN, 0 };
        poll(&p, 1, 20);
        link_poll(l);
    }
}
```

    cc -Ihost/src program.c host/src/*.c

## On an Arduino

Copy or link `host/` into your `libraries` folder. `File > Examples > ESP32-link >
Telemetry` sends a reading every 10 s. It expects the modem on Serial2 (RX 16, TX 17) at
115,200 baud, 3.3 V, with a common ground. You supply three small functions, `read`, `write`
and `millis`, so any serial port works.

When an original ESP32 is the modem, its host port is its first serial port (GPIO 1 TX,
GPIO 3 RX), which is also its USB socket. An ESP32-S3 modem uses its own USB port only,
which needs a USB host at the other end.

## Functions

| Function | Notes |
|---|---|
| `link_init(l, io)` | Your own port functions. `read` must never wait |
| `link_open(port)`, `link_close(l)`, `link_fd(l)` | Mac and Linux only |
| `link_poll(l)` | Call often. Callbacks run from here, or from inside another call |
| `link_on_receive(l, cb, user)` | One call for each whole message |
| `link_on_sent(l, cb, user)` | Whether a message was delivered |
| `link_send(l, data, len, want_ack)` | Queues 1 to 1024 bytes. Returns a handle above 0, or an error |
| `link_set_rate(l, rate)` | Holds one level, `LINK_SF11` to `LINK_SF5` |
| `link_set_auto(l, slowest, fastest)` | Automatic within limits |
| `link_set_channel(l, hz)` | Set both ends alike |
| `link_get_status(l, &s)` | Level, signal both ways, offset, counters |

Calls wait up to half a second for the modem. Make them from your main loop, not from a callback.

| Error | Meaning |
|---|---|
| `LINK_ERR_FULL` | The modem holds 4 messages. Poll and try again |
| `LINK_ERR_SIZE` | Message empty or too long |
| `LINK_ERR_TIMEOUT` | The modem did not answer |
| `LINK_ERR_IO` | The port closed or failed |
| `LINK_ERR_VALUE` | Level or channel not accepted |

With `want_ack` 0 nothing is sent again, and "sent" means only that it was transmitted. A
part may be lost, and then the message is not delivered.

## Talking to the modem directly

To use another language, implement this framing. Each frame is

    COBS( command, sequence, body, CRC-16 ) 0x00

with CRC-16/CCITT (polynomial 0x1021, starting at 0xFFFF, high byte first) over everything
before it. Numbers in the body are little-endian and `float` is 32-bit IEEE. An answer
repeats the sequence number of its command. An empty frame (a lone 0x00) is harmless, and
is a good way to start.

| Command | Value | Body | Answer |
|---|---|---|---|
| SEND | 0x01 | want_ack (1), data | REPLY |
| LIMITS | 0x02 | slowest (1), fastest (1); 0 = SF11 to 6 = SF5 | REPLY |
| CHANNEL | 0x03 | frequency in Hz (4) | REPLY |
| STATUS | 0x04 | none | STATUS_IS |
| REPLY | 0x81 | handle, 0, or an error (2, signed) | |
| STATUS_IS | 0x82 | see below | |
| RECEIVED | 0x83 | sender name (7, zero-ended), data | |
| SENT | 0x84 | handle (2), delivered (1) | |

STATUS_IS, by offset: level 0, slowest 1, fastest 2, connected (bit 7) and queue length 3,
SNR 4, received level 8, offset in Hz 12, SNR at the other end 16 (four floats), other
end's name 20 (6 bytes), then packets sent 26, received 30, resent 34 (4 bytes each),
messages failed 38 (2) and recoveries 40 (4).
