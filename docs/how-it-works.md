# How it works

```
your program -> host library -> USB or UART -> node -> link -> modem -> radio driver -> air
                host/                          node/   link/   modem/   radio/
```

Everything except `radio/` is plain C with no ESP32 calls, so the same code runs in the
simulator and on the chip.

## Modem

**Chirps.** Each symbol sweeps 200 kHz upwards, starting at one of 2^SF places. The
receiver multiplies by the opposite sweep and takes an FFT, which gathers the whole symbol
into one peak. One step up in SF doubles the symbol's length and gains nearly 3 dB. It is the
principle LoRa uses, but not LoRa's format.

| Level | Symbol | Raw rate |
|---|---|---|
| SF5 | 0.16 ms | 25 kbit/s |
| SF6 | 0.32 ms | 15 kbit/s |
| SF7 | 0.64 ms | 8.8 kbit/s |
| SF8 | 1.28 ms | 5 kbit/s |
| SF9 | 2.56 ms | 2.8 kbit/s |
| SF10 | 5.12 ms | 1.6 kbit/s |
| SF11 | 10.24 ms | 0.9 kbit/s |

**Packet.** 8 up-chirps, 2 sync symbols, 3 down-chirps, a header of 8 symbols, then up to
255 bytes and a CRC-32. The up- and down-chirps together separate a frequency error from a
timing error. The receiver searches 75 kHz either side.

**Error correction.** The header is coded at rate 4/8 and carries the length, a format
number and its own check. The payload is coded at 4/5 in blocks of five symbols. With soft
decisions, one badly damaged symbol per block can be repaired. The symbols of up to 16
blocks are sent in turn, so a Wi-Fi beacon of about 2 ms hits many blocks once and not a few
blocks beyond repair. A symbol received with a lot of noise is trusted less. The start of a
packet and short packets do not get this protection.

**Tracking.** After the header the receiver follows slow drift, symbol by symbol.

## Link

One packet is on the air at a time. A message of up to 1024 bytes is split into parts, and
each part is answered. The answer says how far the receiver has got, how well it heard, and
the frequency offset. Parts carry offsets, not counts, so a part may be cut differently
when sent again.

**One shared level.** A chirp receiver hears only the level it is set to, so a change must
be agreed. It is proposed in a packet and confirmed in the answer. If either is lost, the
sender tries both levels.

**Choosing the level.**
- Up: after a short run of good packets with at least 4 dB to spare. It may jump several levels.
- Down: after two losses, or when the signal is nearly too weak.
- After a loss the next part is halved, to as little as 24 bytes, and grows again on
  success. Short packets get through interference more often, and so does the request to slow down.
- A level that fails repeatedly is left alone for longer each time.

**Boards with different abilities.** Each packet states the slowest level its sender can
receive: SF11, or SF10 for an original ESP32. The slowest that both can receive is the
*home* level. Until a board capable of SF11 knows who is there, it alternates between SF11
and SF10, so either kind can find it.

**Recovery.** After 4 s without a completed exchange, both ends return to the home level on
their own, and so always meet again. A message is given up after 60 s without progress.

**Frequency.** After the first packet each receiver retunes to the other's crystal, which
gains back 2 to 3 dB lost at the filter's edge.

### Link packet

| Bytes | Content |
|---|---|
| 1 | Version (3 bits), flags (2), type (3): 1 data, 2 answer |
| 4 | Sender's name: up to 6 characters, A-Z 0-9 - / and . |
| 1 | Hash of the destination's name, 0 for anyone |
| 2 | Message number |
| 2 | Offset: of this part, or how much has been received |
| 1 | Low half: sender's slowest level. High half: level wanted or agreed |
| rest | Data; or, in an answer, SNR (1, half dB), repeats seen (1), frequency offset (2, tens of Hz) |

Version, flags and type share the first byte. The low flag is "last part" in data and "no
room, please wait" in an answer; the high flag is "answer wanted".

Names and text travel in the clear, and nothing proves who sent a packet.
