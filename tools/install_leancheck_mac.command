#!/bin/bash
set -eu
cd "$(dirname "$0")"
cli=$(command -v arduino-cli || true)
if [[ -z "$cli" ]]; then cli='/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli'; fi
if [[ ! -x "$cli" ]]; then echo "Install Arduino IDE or Arduino CLI, then reopen this installer."; exit 1; fi
shasum -a 256 -c SHA256SUMS.txt
boards=$("$cli" board list)
ports=$(echo "$boards" | awk '$0 ~ /arduino:samd:mkrzero/ && $1 ~ /^\/dev\/cu\./ { print $1 }')
if [[ -z "$ports" || "$ports" == *$'\n'* ]]; then
  echo "Connect exactly one MKR Zero by USB and reopen this installer."
  exit 1
fi
echo "MKR Zero on $ports. Disconnect ESC motor power for the upload; leave USB connected."
read -r -p "Press Return when ready, or Control-C to exit. "
"$cli" upload --fqbn arduino:samd:mkrzero --port "$ports" --input-file mkr_stand_arduino.ino.bin --verify mkr_stand_arduino
echo "Upload verified. Your current XIAO panel accepts the new leancheck command."
