# Range test

One board stays put on a battery. The other is plugged into a laptop, which you carry. The
battery board needs no computer and no special firmware: it answers every message by itself
and says how well it heard it.

The other way round works too: leave the laptop and carry the battery board, if someone at
the laptop can start each test.

## Set up

- **Use an original ESP32 on the battery** and an ESP32-S3 on the laptop. An
  ESP32-S3 with no computer on its USB port has not been tested.
- Power the battery board through its USB socket from a power bank. Some power banks switch
  off when little current is drawn; check after a few minutes that it is still on. Never put
  5 V on the 3.3 V pin.
- Use a fully charged one. A sagging supply can make every answer fade part of the way through:
  the other board hears it well at first, yet nearly all its answers are lost.
- Place it upright and high up, away from metal, with nothing over the antenna end.
- A board that has been restarted is on the default channel, so leave the other one there too.
- Both need the normal firmware, not serial mode, in the same version.

## Run it

```sh
build/linkctl PORT rangetest ~/Desktop/range.csv
```

1. Stand a few metres away, type a name such as `5 m`, and press Return.
2. Stand still for about half a minute while it tests each level.
3. Walk on, about twice as far each time, and repeat. Type `q` to finish.

Results are added to the file, so you can stop and carry on later.

## Reading the results

      level  answered   heard here  heard there
      SF10    20 of 20     -6.1 dB      -6.0 dB
      SF9     20 of 20     -6.2 dB      -6.0 dB

- **answered:** packets that reached the other board *and* whose answer came back, with no
  second tries. A normal message is sent again when lost, so half of them is still a usable link.
- **heard here / heard there:** signal against noise in each direction. If one is much lower,
  that direction limits the range. The two kinds of board do not send at the same power.
- The faster levels read a little low when the signal is strong. Compare spots at SF10.
- **no contact:** nothing was heard for 20 s, even at the slowest level. Go back a little.
- Once a level gets no answers, the faster ones are skipped.

In the open, signal falls by about 6 dB each time the distance doubles, and faster near the
ground or behind walls and trees. SF10 loses half its packets at about -16 dB.
