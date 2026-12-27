# Development

## Layout

| Folder | Contents |
|---|---|
| `modem/` | Chirp modem, plain C; also a parked BPSK and QPSK experiment |
| `link/` | Packets, answers, level control, recovery |
| `node/` | Joins the host port to the link; serial mode |
| `host/` | Host library, also an Arduino library |
| `radio/` | Radio driver for the ESP32 and ESP32-S3 |
| `sim/` | Simulated radio path and a world of two stations |
| `tests/` | Tests |
| `tools/` | `linkctl`, `sim_ports`, `decode_capture`, firmware build |
| `firmware/` | Arduino sketches |

## Firmware

| Sketch | Purpose |
|---|---|
| `link_node` | The modem: this is the one to use |
| `radio_bench` | Counts packets between two boards at one level; the commands are at the top of the file |
| `modem_bench` | Measures the modem's speed on a chip. No radio |
| `s3_tone_meter` | Early experiment: an S3 as a simple receiver and recorder |
| `s3_live_rx` | Early experiment: live packet receiver on an S3 |
| `wroom_radio_test` | Early experiment: tones and chirps from an original ESP32. Read its notes first |

    tools/build_firmware.sh [esp32|esp32s3]

builds them all into `build-fw/`. It copies the shared sources beside each sketch, because
the Arduino builder does not look outside the sketch's folder. An original ESP32 is built
with `EL_SF_MAX=10`, which halves the receiver's memory.

    tools/build_release.sh

makes the ready-to-flash files that go with a release, in `build-release/`.

## Tests

    cmake -S . -B build && cmake --build build -j8
    ctest --test-dir build -j8 --output-on-failure      about 2 minutes

| Test | Checks |
|---|---|
| `units` | Coding, framing, names, transmit phase, longest packet at every level |
| `timing_sf5` to `timing_sf11` | Packets that start at any moment; long packets through a Wi-Fi beacon |
| `drift` | A sender whose clock is off, or whose frequency slides during the packet |
| `level_sf...`, `sensitivity` | Signal needed at each level, against an ideal receiver |
| `link` | Two stations: weak signals, fades, interference, mixed boards, restarts, flow control |
| `ports` | A real file through `linkctl` and two simulated modems |
| `psk` | The BPSK and QPSK experiment |

`build/test_link NAME` runs one link scenario, and the environment variable `SEED=n` repeats
it with other random numbers. Use many seeds before believing a change to the link.
`build/modem_sim full` uses five times as many packets. `-DSANITIZE=ON` adds memory and
undefined-behaviour checks.

## BPSK and QPSK

`radio_bench` can also send phase-shift packets with Reed-Solomon coding: 22 to 28 kbit/s
(BPSK) and 39 to 41 (QPSK) with 255-byte packets on the bench. BPSK needs about 10 dB more
signal than SF7. The link does not use them, because the project aims at distance and SF5
covers most of the same ground.
