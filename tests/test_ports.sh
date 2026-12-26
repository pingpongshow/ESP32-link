#!/bin/sh
# Sends a real file between two simulated modems over virtual serial ports.
set -eu
B=${1:-build}; D=$(mktemp -d); P=
trap 'kill $P 2>/dev/null || true; wait $P 2>/dev/null || true; rm -rf "$D"' EXIT
"$B/sim_ports" > "$D/log" < /dev/null & P=$!
for i in 1 2 3 4 5 6 7 8 9 10; do grep -q signal "$D/log" && break; sleep 0.2; done
a=$(sed -n 's/^modem A: //p' "$D/log"); b=$(sed -n 's/^modem B: //p' "$D/log")
mkdir "$D/in"; head -c 12000 /dev/urandom > "$D/photo.bin"
"$B/linkctl" "$b" recvfile "$D/in" & R=$!
sleep 0.5
"$B/linkctl" "$a" sendfile "$D/photo.bin" 2>/dev/null
wait $R
cmp "$D/photo.bin" "$D/in/photo.bin"
"$B/linkctl" "$a" status
echo "ports: file arrived intact"
