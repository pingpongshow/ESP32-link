#!/bin/sh
# Compiles the ESP32 sketches with arduino-cli. Output goes to build-fw/.
#   tools/build_firmware.sh [esp32|esp32s3]     default: both
set -eu
cd "$(dirname "$0")/.."
for chip in ${1:-esp32 esp32s3}; do
  b=build-fw/$chip; rm -rf "$b"; mkdir -p "$b/modem_bench/src"
  cp firmware/modem_bench/modem_bench.ino "$b/modem_bench/"; cp modem/* "$b/modem_bench/src/"
  # The original ESP32 has no single free block big enough for SF11.
  sf=11; [ "$chip" = esp32 ] && sf=10
  echo "== modem_bench, $chip"
  arduino-cli compile -b esp32:esp32:$chip --output-dir "$b/out-bench" \
    --build-property "compiler.c.extra_flags=-O3 -ffast-math -DEL_SF_MAX=$sf" \
    --build-property "compiler.cpp.extra_flags=-DEL_SF_MAX=$sf" "$b/modem_bench"
  echo "== Telemetry, $chip"
  arduino-cli compile -b esp32:esp32:$chip --library host --output-dir "$b/out-telemetry" host/examples/Telemetry
  if [ "$chip" = esp32s3 ]; then
    echo "== s3_tone_meter, $chip"
    arduino-cli compile -b esp32:esp32:$chip:CDCOnBoot=cdc,USBMode=hwcdc \
      --output-dir "$b/out-tone" firmware/s3_tone_meter
    mkdir -p "$b/s3_live_rx/src"
    cp firmware/s3_live_rx/*.ino "$b/s3_live_rx/"; cp modem/* "$b/s3_live_rx/src/"
    echo "== s3_live_rx, $chip"
    arduino-cli compile -b esp32:esp32:$chip:CDCOnBoot=cdc,USBMode=hwcdc --output-dir "$b/out-live" \
      --build-property "compiler.c.extra_flags=-O3 -ffast-math -DEL_SF_MAX=$sf" \
      --build-property "compiler.cpp.extra_flags=-DEL_SF_MAX=$sf" "$b/s3_live_rx"
    continue
  fi
  mkdir -p "$b/wroom_radio_test/src"
  cp firmware/wroom_radio_test/*.ino "$b/wroom_radio_test/"; cp modem/* "$b/wroom_radio_test/src/"
  echo "== wroom_radio_test, $chip"
  arduino-cli compile -b esp32:esp32:$chip --output-dir "$b/out-radio" "$b/wroom_radio_test"
done
