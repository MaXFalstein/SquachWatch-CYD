#!/bin/bash
# Build the ESP32-S31 coprocessor image (squach_sniff.c on an ESP-Hosted >= 3.1.0
# slave, target esp32s31). This is not the C6 image. build_image.sh stays the
# C6, on ESP-Hosted 2.12.13, because that is the host the Tab5 Arduino core
# bundles. docs/ESP32_S31_COMPANION.md says why the two cannot share a tree.
#
# The script stops before it writes a binary when the preview target or a
# 3.1 slave tree is not on this machine. That is the expected result until
# ESP-IDF's esp32s31 target and ESP-Hosted >= 3.1.0 are both installed.
set -euo pipefail

DOC="docs/ESP32_S31_COMPANION.md"
SLAVE="${S31_SLAVE_TREE:-$HOME/tab5-s31/slave-3.1}"
IDF="${IDF_PATH:-}"

say() { printf 's31 slave: %s\n' "$*"; }

if [[ ! -d "$SLAVE" ]]; then
  say "no ESP-Hosted >= 3.1 slave tree at $SLAVE"
  say "set S31_SLAVE_TREE to the slave/ directory of espressif/esp_hosted 3.1.0 or newer"
  say "see $DOC"
  exit 2
fi
if [[ -z "$IDF" || ! -f "$IDF/export.sh" ]]; then
  say "IDF_PATH is not an ESP-IDF checkout (need v6.1.1 or newer, with the esp32s31 preview target)"
  say "see $DOC"
  exit 2
fi

# shellcheck disable=SC1091
. "$IDF/export.sh" >/dev/null

if ! idf.py --list-targets 2>/dev/null | grep -qx 'esp32s31'; then
  say "this IDF does not list target esp32s31. Try: idf.py --preview set-target esp32s31"
  say "see $DOC"
  exit 2
fi

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$SLAVE"
idf.py --preview set-target esp32s31
cp "$ROOT/tools/tab5-c6/squach_sniff.c" main/
cp "$ROOT/include/radio_companion.h" main/
# sdkconfig.defaults is applied by idf.py on the next full reconfigure. The
# S31-only lines in the fragment are comments until menuconfig has the symbols.
cp "$ROOT/tools/tab5-c6/slave_sdkconfig.defaults.esp32s31" sdkconfig.defaults
say "sources copied into $SLAVE. Add squach_sniff_init() to the slave's app_main,"
say "compile with -DCOMPANION_ESP32_S31=1, then idf.py build."
say "This script does not hook app_main and does not emit a .bin on its own:"
say "the 3.1 slave's main file is upstream's, and a guessed hook would be a lie."
exit 0
