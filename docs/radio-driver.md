# Radio driver

`radio/el_radio_hw.h` sends and receives chirps with the radio built into the ESP32 and
ESP32-S3. It relies on functions and registers that Espressif does not document, found by
examining the chip's ROM and the `libphy.a` library in the Arduino core. **It can break with
any other core version.** It takes over the radio: Wi-Fi and Bluetooth cannot be used at the
same time.

## Sending

The chip's calibration tone generator makes a steady carrier. The driver moves the
synthesiser under it 100,000 times a second, in steps of 458 Hz, to draw the chirp.

- The frequency is written a byte at a time. When two bytes must change, the frequency is
  briefly wrong by about 117 kHz. A middle value is written first so that the two errors
  cancel, and what is left is carried into the next step (`radio/el_chirp.h`).
- Rounding is carried forward too, so phase errors never build up.
- Drive is the tone generator's attenuation. It starts at 120, the weakest, and
  `linkctl power` lowers it by up to 60 (`DRIVE_MAX`). On an original ESP32
  each step added about 0.23 dB, 14 dB in all; the S3 has not been measured. **Never go above
  120:** the value wraps, and 136 to 248 are far louder.
- Different chips do not send the same power at the same setting. Against Wi-Fi's nominal
  2 dBm the test boards gave roughly -14 dBm (original ESP32) and +8 to +12 dBm (S3). These
  are rough estimates, not measurements with an instrument.

## Licensed stations

    NODE_FLAGS="-DSTATION=N0CALL" tools/build_firmware.sh

For a licensed amateur, with your own call sign in place of `N0CALL`:

- The board sends `DE N0CALL` in plain text after its first packet, every 9 minutes while in
  use, and once about 15 s after it goes quiet.
- The channel starts at 2449.7 MHz and cannot be set above 2449.8, so that the whole 200 kHz
  signal stays inside the US amateur band, 2390 to 2450 MHz.
- Boards with the same call sign can set each other's drive over the air. This is a check on
  a name sent in the clear, not security.

You remain responsible for following your licence.

## Receiving

The calibration hardware averages raw I and Q. The driver starts an average of 192 samples
every 4 us, which gives 250,000 complex samples a second, scaled to 8 bits.

- **Core 1** does nothing but sample or send. **Core 0** runs the modem, the link and the port.
- Samples that are missed are replaced with zeros. Skipping them would shift everything after.
- The chip's own gain control changes gain inside packets, so the driver holds the gain and
  moves it only between packets, or down during the opening chirps.
- Switching between sending and receiving takes under 0.1 ms.
- The averaging is a poor filter. A strong signal a few MHz away can still get in.

## Your own radio

The modem and link work with any radio that can deliver I/Q samples and steer its frequency.
Implement `el_radio` from `link/el_link.h`:

| Function | Must |
|---|---|
| `send` | Start sending. Call `el_link_tx_done()` once it is receiving again |
| `listen` | Receive at this SF and frequency; `trim_hz` shifts the receiver only |
| `busy` | Say whether a packet is arriving |
| `airtime_ms` | Give the length of a packet, from `el_airtime_ms()` |

and then:

- Give 8-bit I/Q at 250 kS/s to `el_rx_push()`, and decoded packets to `el_link_rx()`.
- **Replace lost samples with zeros.** Gaps of 0.1 ms filled this way cost almost nothing; a
  gap that is skipped loses the packet.
- **Keep the carrier's phase continuous.** In simulation, gaps of 10 us between bursts cost
  about 1 dB and 50 us about 3 dB, but a random phase after each gap never decodes.
- Set up every interrupt from the core that is not sampling.
- Set `turnaround_ms` on both ends to at least the send-to-receive time.
- Call `el_link_poll()` every few milliseconds.

`sim/world.c` is a complete small example.

## Related projects

These also use the ESP32 family's radio in unusual ways, and were useful background
reading. No code from them is used here.

- [espsdrtx](https://github.com/EON23/espsdrtx): raw transmit on the C3 and C6
- [esp-sdr](https://github.com/ESPARGOS/esp-sdr) and [esp-sdr-bridge](https://github.com/z2labs/esp-sdr-bridge): I/Q reception
- [esp32-sdr-trx](https://github.com/jochenhammes/esp32-sdr-trx): S3 receive and transmit
