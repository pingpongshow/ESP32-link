# ESP32-link

Long-range, low-power data over 2.4 GHz using nothing but an ESP32's own radio. Two
boards exchange messages, files or plain serial data with LoRa-style chirps. There is no
LoRa chip, no Wi-Fi network and no pairing.

> **Experimental.** The radio driver uses undocumented functions and registers of the
> chip, and works only with the Arduino ESP32 core 2.0.x. A two-way link works on a bench.
> **Tested only indoors, to about 6 m through walls. Longer range and transmit power have not been measured.** Read [Before you transmit](#before-you-transmit).

## What it does

- Works on the ESP32-S3 and the original ESP32, in any mix.
- Seven speeds, SF11 (slowest, hears the weakest signals) to SF5 (fastest), chosen automatically.
- Answers, resends, and recovery by itself after a fade or a restart.
- Follows the other board's frequency, so ordinary crystals are good enough.
- Repairs most damage from short Wi-Fi bursts.
- A command-line tool, a C host library that is also an Arduino library, and a plain
  serial mode with flow control.
- A simulator, so everything except the radio driver runs and is tested without hardware.

## Measured on the bench

An ESP32-S3 and an original ESP32, close together, weakest drive, 2450 MHz:

| Level | One way, no answers | Files, with answers | Half of short packets lost at |
|---|---|---|---|
| SF5 | 18 to 19 kbit/s | 10 to 14 kbit/s (automatic) | about -2 dB |
| SF6 | 12 kbit/s | up to 8.9 kbit/s | -5 dB |
| SF7 | 7.4 kbit/s | 5.5 kbit/s | -8 to -9 dB |
| SF8 | 3.9 to 4.3 kbit/s | 2.9 kbit/s | -10 to -11 dB |
| SF9 | 2.5 kbit/s | 1.3 to 1.4 kbit/s | -14 dB |
| SF10 | 1.4 kbit/s | 0.6 to 0.7 kbit/s | -16 to -17 dB |
| SF11 | 0.75 kbit/s | simulation only so far | below -21 dB |

The last column is signal against noise in 200 kHz: lower is better. An original ESP32 can
send SF11 but lacks the memory to receive it, so any pair with one stops at SF10. More in
[Test results](docs/test-results.md).

## Quick start

Without hardware, on a Mac or Linux:

```sh
cmake -S . -B build && cmake --build build -j8
build/sim_ports                      # prints two port names; leave it running
build/linkctl PORT_B listen          # in a second terminal
build/linkctl PORT_A send "hello"    # in a third
```

With two boards, flash a [ready-made file](docs/getting-started.md#ready-made-firmware), or build
your own after installing `arduino-cli` and the `esp32` core 2.0.17:

```sh
tools/build_firmware.sh esp32s3      # or esp32; no argument builds both
arduino-cli upload -b esp32:esp32:esp32s3 -p PORT --input-dir build-fw/esp32s3/out-link_node
build/linkctl PORT status
```

[Getting started](docs/getting-started.md) has the details.

## Documentation

| Page | For |
|---|---|
| [Getting started](docs/getting-started.md) | Building, flashing, first messages, choosing a channel, problems |
| [Command line](docs/linkctl.md) | Every `linkctl` command |
| [Host library](docs/host-library.md) | Using the modem from your own C or Arduino program |
| [Range test](docs/range-test.md) | Measuring reach with one board on a battery |
| [Serial mode](docs/serial-mode.md) | Plain bytes in and out, wiring, flow control |
| [How it works](docs/how-it-works.md) | Modem, link, speed control, recovery, packet formats |
| [Radio driver](docs/radio-driver.md) | How the chip's radio is used, and porting to other radios |
| [Test results](docs/test-results.md) | Bench and simulation measurements, and what is not tested |
| [Development](docs/development.md) | Layout, tests, simulator, bench tools |

## Before you transmit

- These are not Wi-Fi signals, so a module's Wi-Fi approval does not cover them. You are
  responsible for following the radio rules where you are.
- Start with boards close together, or through a cable and attenuators.
- Power starts at the weakest setting. Raise it with `linkctl PORT power STEPS`, a little at a
  time. In the driver itself, never set the attenuation above 120: it wraps and is far louder.
- An amplifier needs filtering, and its output checked, before it goes on an antenna.
- **Nothing is encrypted or authenticated.** Anyone nearby can read or send messages.

## Limits

- One half-duplex channel shared by two stations. It is not a network and does not relay.
- It is not compatible with LoRa devices.
- Both boards must run the same version; packet formats have changed between versions.
- SF11 between two boards needs two ESP32-S3s and has been tested only in simulation.
- No other ESP32 model is supported.

## Licence

No licence has been chosen yet, so the usual copyright rules apply.
