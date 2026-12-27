# Serial mode

In serial mode a pair of modems acts like a cable: bytes in at one end come out at the
other, in order. There are no commands, and `linkctl` does not work.

```sh
NODE_FLAGS="-DSERIAL_MODE=1" tools/build_firmware.sh
```

Bytes are sent after a pause of 20 ms or when 1024 have collected. The port is 115,200
baud, faster than the radio, so **your program must obey flow control** unless it sends little.

## Flow control

A full modem stops its host. When a host stops reading, its modem fills up and asks the
other modem to wait, which in turn stops the other host. Nothing is dropped, however long
the wait. Data is lost only if the *radio* link is down for over 60 s.

| Board | Method | Data | Wiring |
|---|---|---|---|
| ESP32-S3 | USB itself, automatic | any | none |
| Original ESP32 (default) | RTS/CTS | any | GPIO 22 (RTS, out) to the host's CTS; GPIO 19 (CTS, in) to the host's RTS; low means "go" |
| Original ESP32, `-DFLOW=2` | XON/XOFF | text only: bytes 0x11 and 0x13 are signals | none, so it works over the board's USB socket |
| Original ESP32, `-DFLOW=0` | none | any | none; the modem may drop data when full |

- Change the pins with `-DRTS_PIN=` and `-DCTS_PIN=`. Without the RTS wire the host is not
  stopped. CTS may be left open.
- With XON/XOFF about 1,200 bytes of space are left after the modem says stop.
- **On a Mac**, Apple's CP2102 driver refuses the XON/XOFF setting. The program must watch
  for 0x13 (stop) and 0x11 (go) itself, and send no faster than 11 bytes a millisecond,
  because the driver cannot take back what it has accepted.

Combine options like this:

```sh
NODE_FLAGS="-DSERIAL_MODE=1 -DFLOW=2" tools/build_firmware.sh esp32
```

`-DSERIAL_MODE=1 -DFLOW_TEST=1` tests RTS/CTS inside an original ESP32 with nothing wired;
see `firmware/link_node/flow_test.h`.
