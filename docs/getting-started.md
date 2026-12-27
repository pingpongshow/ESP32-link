# Getting started

## What you need

- Two boards, each an **ESP32-S3** or an **original ESP32** (for example a WROOM-32) with a
  40 MHz crystal.
- A Mac or Linux computer with CMake and a C compiler. The host tools are not written for Windows.
- To build firmware: `arduino-cli` and the `esp32` core **2.0.17**. Core 3.x will not work,
  because the radio driver depends on functions inside 2.0.x.

```sh
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@2.0.17 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

## Try it without boards

```sh
cmake -S . -B build && cmake --build build -j8
build/sim_ports
```

`sim_ports` simulates two modems and the radio path between them in real time, and prints
the name of a virtual serial port for each. Use those names with `linkctl` as if they were
boards. Type a number and Return to change the signal in dB: at 5 it is strong, at -15 only
the slow levels get through.

## Ready-made firmware

Each [release](https://github.com/pingpongshow/ESP32-link/releases) has files that need no
building. Pick one for each board; both boards must use the same version.

| File ends with | Board | Use |
|---|---|---|
| `esp32s3.bin` | ESP32-S3 | Normal: `linkctl` and the host library |
| `esp32.bin` | Original ESP32 | Normal: `linkctl` and the host library |
| `esp32s3-serial.bin` | ESP32-S3 | [Serial mode](serial-mode.md) over USB |
| `esp32-serial-rtscts.bin` | Original ESP32 | Serial mode, RTS/CTS wires |
| `esp32-serial-xonxoff.bin` | Original ESP32 | Serial mode, text only, no wires |

They need 4 MB of flash or more. Write the file at address 0 with Espressif's
[esptool](https://docs.espressif.com/projects/esptool/). **This replaces what is on the board.**

```sh
pip install esptool
esptool.py --chip esp32s3 --port PORT write_flash 0x0 esp32-link-VERSION-esp32s3.bin
esptool.py --chip esp32 --port PORT write_flash 0x0 esp32-link-VERSION-esp32.bin
```

`linkctl` is not in the release. Build it as shown above; it needs only CMake and a C compiler.

## Build and flash from source

```sh
tools/build_firmware.sh esp32s3
arduino-cli upload -b esp32:esp32:esp32s3 -p PORT --input-dir build-fw/esp32s3/out-link_node

tools/build_firmware.sh esp32
arduino-cli upload -b esp32:esp32:esp32 -p PORT --input-dir build-fw/esp32/out-link_node
```

On an ESP32-S3 use the socket wired to the chip's own USB, often marked "USB" and not
"UART". If it will not enter download mode, hold BOOT, press RESET, and try again.

`arduino-cli board list` shows the port names.

## First message

```sh
build/linkctl PORT_B listen          # one terminal
build/linkctl PORT_A send "hello"    # another
build/linkctl PORT_A status
```

The first message takes a second or two while the boards find each other. After that a
short one takes 0.1 to 0.5 s. Each board names itself after its own chip number, such as
`E12345`. Nothing has to be paired.

`listen` and `status` cannot share a port: use one program per board at a time.

## Choosing a channel

The default is **2450 MHz**, between Wi-Fi channels 6 and 11. Wi-Fi is the main
interference: on the test bench an access point near 2437 MHz made the fast levels lose
most of their long packets. If the link is slow despite a good signal, try another channel
on **both** boards:

```sh
build/linkctl PORT_A channel 2425
build/linkctl PORT_B channel 2425
```

The setting is forgotten when a board restarts. 2415 to 2450 MHz has been used; the program
accepts 2400 to 2483.5 MHz. Check what is allowed where you are.

## Problems

| What you see | Try |
|---|---|
| `no answer from the modem` | Wrong port, another program has it open, or the board runs serial mode |
| `no contact` in `status` | Same channel and same version on both boards? It also shows this after 4 s without traffic, which is normal |
| Much slower than the table | See "Choosing a channel". `status` shows the level and the number of resends |
| Boards very close and packets lost | Move them a metre apart |
| Mac with a CP2102 adapter: old messages repeat | A fault in the Mac's driver after a quick reopen. Close the program, wait a few seconds, reopen |
| `not enough memory` repeated by the board | Another large feature has been added to the sketch; the receiver needs most of the free memory |
