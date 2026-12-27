#!/bin/sh
# Makes the ready-to-flash files for a release, in build-release/.
#   tools/build_release.sh VERSION
# Each .bin holds the bootloader, partition table and program: write it at address 0.
set -eu
cd "$(dirname "$0")/.."
V=${1:?usage: tools/build_release.sh VERSION}
A=${ARDUINO_DATA:-$(arduino-cli config get directories.data)}
O=$PWD/build-release; mkdir -p "$O"
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
make_one() { # chip, name, extra options
  chip=$1; name=esp32-link-$V-$2; d=$W/$2/link_node; s=$d/src
  mkdir -p "$s/modem" "$s/link" "$s/node" "$s/radio" "$s/host/src"
  cp firmware/link_node/* "$d/"; cp modem/* "$s/modem/"; cp link/* "$s/link/"; cp node/* "$s/node/"
  cp radio/* "$s/radio/"; cp host/src/esp32link_proto.* "$s/host/src/"
  sf=11; usb=:CDCOnBoot=cdc,USBMode=hwcdc; boot=0x0
  [ "$chip" = esp32 ] && { sf=10; usb=; boot=0x1000; }
  # keep this computer's folder names out of the files
  map="-ffile-prefix-map=$W=. -ffile-prefix-map=$A=arduino"
  arduino-cli compile -b "esp32:esp32:$chip$usb" --build-path "$W/$2/build" --output-dir "$W/$2/out" \
    --build-property "compiler.c.extra_flags=-O3 -ffast-math -DEL_SF_MAX=$sf $map" \
    --build-property "compiler.cpp.extra_flags=-O2 -DEL_SF_MAX=$sf ${3:-} $map" "$d" > "$W/$2.log" 2>&1 || { tail -20 "$W/$2.log"; exit 1; }
  p=$W/$2/out/link_node.ino
  esptool=$(ls "$A"/packages/esp32/tools/esptool_py/*/esptool | head -1)
  "$esptool" --chip "$chip" merge_bin -o "$O/$name.bin" --flash_mode keep --flash_freq keep --flash_size 4MB \
    $boot "$p.bootloader.bin" 0x8000 "$p.partitions.bin" \
    0xe000 "$A/packages/esp32/hardware/esp32/2.0.17/tools/partitions/boot_app0.bin" 0x10000 "$p.bin" > /dev/null
  echo "$name.bin"
}
make_one esp32s3 esp32s3 & a=$!
make_one esp32 esp32 & b=$!
wait $a; wait $b
make_one esp32s3 esp32s3-serial "-DSERIAL_MODE=1" & a=$!
make_one esp32 esp32-serial-rtscts "-DSERIAL_MODE=1" & b=$!
make_one esp32 esp32-serial-xonxoff "-DSERIAL_MODE=1 -DFLOW=2" & c=$!
wait $a; wait $b; wait $c
(cd "$O" && shasum -a 256 esp32-link-"$V"-*.bin > SHA256SUMS.txt)
