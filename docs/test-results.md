# Test results

Measured in December 2026 with one ESP32-S3 and one original ESP32 (WROOM-32) close
together on a bench, at the weakest drive, except where stated. Only one board of each kind
was tested. **Range beyond about 6 m through walls, and transmit power, are not measured.**

## Every level, one way

255-byte packets without answers at 2440 MHz, before symbols were spread out. "Half lost" is
the signal against noise in 200 kHz at which half of 16-byte packets are lost, with noise
added in the receiver. Allow 1 to 2 dB.

| Level | Half lost | ESP32 to S3 | S3 to ESP32 | Speed |
|---|---|---|---|---|
| SF5 | -2 dB | see "Wi-Fi" | 39 of 40 | 18 to 19 kbit/s on a clear channel |
| SF6 | -5 dB | 25 of 25 | 25 of 25 | 12 kbit/s |
| SF7 | -8 to -9 dB | 16 of 16 | 16 of 16 | 7.4 kbit/s |
| SF8 | -10 to -11 dB | 9 of 10 | 10 of 10 | 3.9 to 4.3 kbit/s |
| SF9 | -14 dB | 6 of 6 | 6 of 6 | 2.5 kbit/s |
| SF10 | -16 to -17 dB | 4 of 4 | 4 of 4 | 1.4 kbit/s |
| SF11 | below -21 dB | 3 of 3 | the ESP32 cannot | 0.75 kbit/s |

## The whole link

At 2450 MHz unless stated, automatic levels.

| Test | Result |
|---|---|
| 6,000-byte files, both ways | 6 of 6 intact, 13 kbit/s |
| The same at 2440 and 2434 MHz, shared with Wi-Fi | 12 of 12 intact: 5.8 to 8.9 kbit/s ESP32 to S3, 9.4 to 11.7 the other way |
| Files at each level held from SF10 to SF5 | 12 of 12 intact |
| Next message after either board restarts | 0.6 s |
| Serial mode, 12,000 bytes each way at once, XON/XOFF | exact, 10.7 kbit/s in all |

With an earlier version, not repeated since: messages at 2415 and 2425 MHz, delivery 1.7 s
after a 6 s fade, and a host that stops reading for 25 s (3 of 3, nothing lost).

## Through walls, about 6 m

Weakest drive, 2450 MHz, ESP32-S3 with the computer and an original ESP32 answering. Two runs:

| Level | Answered, of 20 | Heard by the S3 | Heard by the ESP32 |
|---|---|---|---|
| SF10 | 19, 17 | -6 dB | 14 to 15 dB |
| SF9 | 20, 17 | -6 dB | 14 dB |
| SF8 | 20, 20 | -6 dB | 13 dB |
| SF7 | 20, 19 | -6 dB | 11 dB |
| SF6 | 11, 13 | -6 dB | 10 dB |
| SF5 | 6, 10 | -0.5 to -3 dB | 7 dB |

The ESP32's answers are the weak side. An earlier version got 2 or 3 of 20 at SF10 and none
above. Three things were found and changed:

- **Clock:** the ESP32's symbols came about 30 ppm slow, though its frequency showed only 12.
  The receiver now measures timing by itself.
- **Wi-Fi:** strong Wi-Fi nearby overloaded the S3's sensitive amplifier on every channel. It
  now avoids that amplifier when noise comes in bursts.
- **Supply:** on battery, the ESP32's answers sometimes faded by some 14 dB inside each packet
  and slid in frequency. The good runs above were on a mains supply. The receiver now follows
  the slide, but nothing can recover a signal that fades away. The battery is the likely
  cause, not a proven one.

### Raising the ESP32's drive

2449.7 MHz, SF10, with the ESP32 in a weaker position than above. The S3 stayed at the weakest.

| Steps above the weakest | 0 | 8 | 16 | 24 | 32 | 44 | 60 |
|---|---|---|---|---|---|---|---|
| Heard by the S3, dB | -17.1 | -15.1 | -13.3 | -11.3 | -9.5 | -5.9 | -3.4 |
| Packets answered | 8 of 81 | 8 of 11 | 8 of 10 | 8 of 9 | 8 of 8 | 8 of 8 | 8 of 8 |

At 60 steps, of 20 packets: SF10 18, SF9 19, SF8 18, SF7 20, SF6 14, SF5 14.

## Wi-Fi

Long SF5 packets were being lost in one direction. Each damaged packet had one burst of
errors about 2 ms long, always at the same point of a 102.4 ms cycle: an access point's
beacon. By channel, 255-byte SF5 packets:

| MHz | 2418 | 2427 | 2434 | 2440 | 2446 | 2450 |
|---|---|---|---|---|---|---|
| ESP32 to S3, of 30 | 30 | 19 | 9 | 13 | 25 | 30 |
| S3 to ESP32, of 20 | 20 | 19 | 20 | 20 | 20 | 20 |

The default channel moved to 2450 MHz, and the symbols of up to 16 blocks are now sent in turn:

| 255-byte packets lost | Before | After |
|---|---|---|
| Boards, 2440 MHz, SF5 | 17 of 30 | 6 of 60 |
| Boards, 2434 MHz, SF5 | 21 of 30 | 9 of 60 |
| Simulated beacon, 3 times the signal: SF5 / SF6 / SF7 | 82% / 100% / 95% | 19% / 5% / 1.5% |

The cost is a few tenths of a dB at SF5 on weak signals.

## Simulation

Signal needed for 10% packet loss, dB in 200 kHz. 60 packets a point, so good to about
0.3 dB. Payloads of 60, 40 and 30 bytes.

| Case | SF7 | SF9 | SF11 |
|---|---|---|---|
| Ideal receiver | -9.2 | -14.8 | -20.6 |
| This receiver, no frequency error | -8.7 | -14.4 | -20.1 |
| 50 kHz error, receiver retuned | -8.6 | -14.4 | -20.0 |
| The same with 0.2 ppm/s drift | -8.8 | -14.4 | -18.8 |
| 50 kHz error, not retuned | -6.2 | -12.7 | -18.3 |
| Not retuned, with 0.2 ppm/s drift | -6.2 | -12.6 | -14.1 |

In 60 s of noise at each of these levels there were no false packets. Reflections,
transmitter phase noise and more than two stations are not simulated.

Boards with and without SF11 made first contact in 1.5 s (median of 96 simulated tries), at
worst 3.6 s.

## Not tested

- Range beyond about 6 m through walls, transmit power, and the spectrum actually occupied.
- SF11 in the link over the air, which needs two ESP32-S3s.
- More than one board of each kind; other ESP32 models.
- Temperature, movement, and long unattended running.
