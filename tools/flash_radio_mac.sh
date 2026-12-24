#!/bin/bash
set -eu
cd "$(dirname "$0")"
if [ "$#" -ne 1 ] || [ ! -c "$1" ]; then
  echo "Usage: bash flash.sh /dev/cu.YOUR_XIAO_PORT"
  exit 2
fi
port=$1
if [ "$(uname -m)" = arm64 ]; then
  tool="./esptool"
else
  tool=$(command -v esptool || true)
  if [ -z "$tool" ]; then echo "On Intel Macs install esptool 5 first (brew install esptool)."; exit 2; fi
fi
shasum -a 256 -c SHA256SUMS.txt >/dev/null
probe=$("$tool" --port "$port" read-mac 2>&1) || { echo "$probe"; exit 1; }
echo "$probe"
case "$probe" in
  *ESP32-C6*) chip=esp32c6; folder=c6 ;;
  *ESP32-C3*) chip=esp32c3; folder=c3 ;;
  *) echo "Could not identify a supported radio. Stopping."; exit 1 ;;
esac
cd "$folder"
if [ "$tool" = ./esptool ]; then tool=../esptool; fi
"$tool" --chip "$chip" --port "$port" write-flash @flash_args
