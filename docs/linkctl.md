# Command line: linkctl

    build/linkctl PORT command

| Command | What it does |
|---|---|
| `send TEXT` | Sends one message and waits until it is delivered or given up |
| `listen` | Prints messages as they arrive |
| `chat` | Both: each line typed is sent, and arriving messages are printed |
| `sendfile FILE` | Sends a file |
| `recvfile [FOLDER]` | Waits for one file, checks it, and saves it in FOLDER (default: here) |
| `status` | Shows level, signal, frequency offset and counters |
| `rangetest [RESULTS.csv]` | Measures every level at each spot you name; see [Range test](range-test.md) |
| `rate LEVEL` | Holds one level: `sf11` (slowest, longest reach) to `sf5` |
| `auto [SLOWEST FASTEST]` | Automatic, optionally within limits, such as `auto sf10 sf7` |
| `channel MHZ` | Changes channel; do the same on the other board |
| `power STEPS [OTHER]` | Raises the drive this many steps above the weakest, 0 to 60; `OTHER` sets the other board over the air |

`slow`, `medium` and `fast` also work, for SF11, SF9 and SF7.

- A message can be up to 1024 bytes. Undelivered messages are given up after 60 s without progress.
- Start `recvfile` before `sendfile`. It never overwrites a file, refuses unsafe names, and
  keeps the file only if its checksum is right.
- Power starts at 0, the weakest. Raise it in small steps, and keep within the rules where
  you live. Setting the other board needs both built with the same call sign; see
  [Radio driver](radio-driver.md#licensed-stations). `power 255 OTHER` leaves this board alone.
- `rate`, `auto`, `channel` and `power` last until the board restarts.
- A board cannot be set to a level it is unable to receive. If only the *other* board cannot
  receive the level you chose, the link uses the nearest that it can.
- It returns 0 on success, 1 on failure and 2 for a mistake in the command.

## Reading status

    connected, rate SF5 (limits SF10 to SF5), 0 queued
    other end E12345: heard at 9.7 dB, hears us at 7.5 dB, offset -29.7 kHz
    packets sent 169, received 502, resent 1; messages failed 0; recoveries 0

- **heard at / hears us at:** signal against noise in 200 kHz, each way. It is less exact
  at the fast levels.
- **offset:** the difference between the two crystals. The link corrects for it. Tens of kHz is normal.
- **resent:** many resends with a strong signal point to interference.
- **recoveries:** times contact was lost and both ends returned to their starting level.
