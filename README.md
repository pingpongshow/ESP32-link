# ESP32-link

A long-range, low-rate 2.4 GHz data link using chirp modulation on the ESP32's
own radio. **Status: a two-way link works between an ESP32-S3 and an original ESP32 on a
bench**, at the weakest drive: messages, files, automatic rates and recovery.
Range and transmit power are not measured. The radio driver uses undocumented
functions and works only with the Arduino ESP32 core 2.0.x.

| Folder | Contents |
|---|---|
| `modem/` | Chirp modem, plain C, no ESP32 calls; also a parked BPSK experiment |
| `link/` | Packets, resends, rate control, recovery |
| `node/` | Modem-board side of the host port; plain serial mode |
| `host/` | Host library (also an Arduino library) |
| `radio/` | Radio driver for the ESP32 and ESP32-S3 (experimental) |
| `sim/` | Simulated radio path and two-station world |
| `tools/` | `linkctl` command line, `sim_ports` virtual modems, firmware build |
| `firmware/link_node` | The modem program: radio, link and USB port |
| `firmware/radio_bench` | Packet tests between two boards |
| `firmware/modem_bench` | Modem speed test on a real chip; no radio used |
| `firmware/wroom_radio_test` | Experiment: tone and chirps from the original ESP32 |
| `firmware/s3_tone_meter` | Experiment: an ESP32-S3 as a receiver, live or recording |
| `firmware/s3_live_rx` | Experiment: live packet receiver on an ESP32-S3 |
| `tools/decode_capture.c` | Decodes an S3 recording with the real modem |

## Measured speeds

Between an ESP32-S3 and an original ESP32 on a bench, weakest drive, strong signal:

| Level | One way, no answers | Files, with answers |
|---|---|---|
| SF5 | 18 to 19 kbit/s | 10 to 14 kbit/s |
| SF6 | 12 kbit/s | up to 8.9 kbit/s |
| SF7 | 7.4 kbit/s | 5.5 kbit/s |
| SF8 | 3.9 to 4.3 kbit/s | 2.9 kbit/s |
| SF9 | 2.5 kbit/s | 1.3 to 1.4 kbit/s |
| SF10 | 1.4 kbit/s | 0.6 to 0.7 kbit/s |
| SF11 | 0.75 kbit/s | simulation only so far; needs two S3s |

Each slower level hears signals about 3 dB weaker. An original ESP32 receives SF10 and
faster; an ESP32-S3 receives them all. The boards tell each other what they can receive,
so two S3s go down to SF11 and any pair with an original ESP32 stops at SF10. Nothing
needs setting.

**The channel matters.** These figures are for 2450 MHz, between Wi-Fi channels 6 and 11.
On a channel shared with a Wi-Fi access point, files arrived intact at 6 to 9 kbit/s from
the WROOM to the S3, and 9 to 12 kbit/s the other way.

A short message takes about 0.3 s. Plain serial carried 10.7 kbit/s in
all with both ends sending at once (one run of 12,000 bytes each way). Details are in `PLAN.md`.

The project is about distance at low power, so work goes into these chirp modes. A faster
BPSK mode has been tried in `radio_bench` (22 to 28 kbit/s one way, short distances only)
and may be added later. `link_node` does not have it.

## Build and test (Mac or Linux)

    cmake -S . -B build && cmake --build build -j8
    ctest --test-dir build -j8 --output-on-failure     about 2 minutes

`build/modem_sim full` uses five times as many packets per point.
`-DSANITIZE=ON` adds memory and undefined-behaviour checks.

## Try it without hardware

    build/sim_ports                       prints two port names; type a dB value to change the signal
    build/linkctl PORT_B listen
    build/linkctl PORT_A send "hello"     also: chat, sendfile, recvfile, status, rate, auto

`sim_ports --serial` gives plain bytes in, bytes out.

## Two boards

Flash `link_node` on both, then use `linkctl` as above with the boards' ports. They
use 2450 MHz and every level both can receive, at the weakest drive. `linkctl PORT
rate sf9` holds one level and `auto` goes back. `linkctl PORT channel MHZ`
changes channel; set both ends alike. It worked from 2415 to 2450 MHz.

- Both boards must run the same version; this one does not talk to earlier ones.
- `NODE_FLAGS="-DSERIAL_MODE=1"` gives plain bytes in, bytes out, with flow control.

### Flow control in serial mode

When a modem is full it stops its host. When a host stops reading, its modem fills up
and asks the other modem to wait, which in turn stops the other host. Nothing is
dropped, however long the wait. Data is still lost if the *radio* link is down for
over 60 s.

- **ESP32-S3 over USB:** automatic, any data.
- **Original ESP32, RTS/CTS (default):** any data. Wire GPIO 22 (RTS, out) to the
  host's CTS and GPIO 19 (CTS, in) to the host's RTS, low meaning "go". Change them
  with `-DRTS_PIN= -DCTS_PIN=`. Without the RTS wire the host is not stopped.
- **Original ESP32, XON/XOFF (`-DFLOW=2`):** needs no wires, so it works over the
  board's own USB socket, but for text only: bytes 0x11 and 0x13 are signals. The
  board has about 1,200 bytes to spare after it says stop.
- **On a Mac**, Apple's CP2102 driver refuses the XON/XOFF setting. The program must
  watch for 0x13 (stop) and 0x11 (go) itself, and send no faster than 11 bytes a
  millisecond, because the driver cannot take back what it has accepted.

`NODE_FLAGS="-DSERIAL_MODE=1 -DFLOW_TEST=1"` tests RTS/CTS inside an original ESP32
with nothing wired; see `firmware/link_node/flow_test.h`.

## Firmware

    tools/build_firmware.sh               needs arduino-cli and the esp32 core 2.0.17

`modem_bench` reports how much of a core the receiver needs at 250,000 samples a
second. It runs on an ESP32-S3 (up to SF11) or an original ESP32 (up to SF10).

`wroom_radio_test` sends nothing until a key is pressed. Read the notes at the
top of the file first.

## Results in simulation

Signal needed for 10% packet loss, dB in 200 kHz, 60 packets per point (so good
to about 0.3 dB). Payloads 60, 40 and 30 bytes.

| Case | SF7 | SF9 | SF11 |
|---|---|---|---|
| Ideal receiver | -9.0 | -14.8 | -20.6 |
| This receiver, no frequency error | -8.7 | -14.3 | -20.0 |
| 50 kHz error, receiver retuned | -8.5 | -14.1 | -20.0 |
| The same with 0.2 ppm/s drift | -8.6 | -14.5 | -18.8 |
| 50 kHz error, not retuned | -6.2 | -12.7 | -18.2 |
| Not retuned, with 0.2 ppm/s drift | -6.2 | -12.6 | -13.0 |

The link retunes itself after the first packet. A 20 kB file at +5 dB took 22 s
(7.1 kbps), including the start at the slowest rate.

## What a radio driver must do

Implement `el_radio` in `link/el_link.h`, and:

- Deliver 8-bit I/Q at 250 kS/s to `el_rx_push()`.
- **Replace lost samples with zeros.** Filled gaps of 0.1 ms cost almost nothing;
  a gap that is skipped loses the packet.
- **Keep the carrier phase continuous.** Gaps of 10 us between bursts cost about
  1 dB and 50 us about 3 dB, but a random phase after each gap never decodes.
- Set up every interrupt from the core that is not sampling.
- Know its transmit-to-receive time and set `turnaround_ms` on both ends.
- Report a packet in progress through `busy()`.
