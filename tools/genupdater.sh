#!/bin/bash
# Build the F1 bootloader updater applications (one per F1 target).
# Each updater is linked at 0x08001000 (user area) and embeds the matching
# bootloader binary, written back to 0x08000000 when the updater runs.
#
# Usage: tools/genupdater.sh [target ...]   (default: all F1 targets)
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UPD="$ROOT/F1-updater"
BIN="$ROOT/F1/bootloader_only_binaries"
OUT="$UPD/updater_binaries"

TARGETS="generic_pc13 generic_pa1 generic_pa9 generic_pb0 generic_pb12 generic_pb7 generic_pb9 generic_pd1 generic_pd2 generic_pe2 generic_pe5 maple_mini midiplus_smartpad miditech4x4 mini-stm32v3"
[ $# -gt 0 ] && TARGETS="$*"

rm -rf "$UPD/build" "$UPD/updater_binaries"
mkdir -p "$OUT"
for t in $TARGETS; do
    if [ ! -f "$BIN/tkg_hid_$t.bin" ]; then
        echo "Missing bootloader binary: $BIN/tkg_hid_$t.bin" >&2
        exit 1
    fi
    make -C "$UPD" BTL_TARGET="$t" >/dev/null
    cp "$UPD/updater_binaries/tkg_btl_updater.bin" "$OUT/tkg_btl_updater_$t.bin"
    echo "Built $OUT/tkg_btl_updater_$t.bin (embedded bootloader: tkg_hid_$t.bin)"
    rm -f "$UPD/updater_binaries/tkg_btl_updater.bin"
done
rm -rf "$UPD/build"
