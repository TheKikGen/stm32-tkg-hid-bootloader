#!/bin/bash
# Full build: F1 + F4 bootloaders, uploader headers, F1 updater binaries.
# Guarantees the updater images always embed the freshly built bootloaders.
#
# Usage: tools/build_all.sh
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

echo "== F1 bootloaders =="
(cd F1 && bash make_all.sh)

echo "== F4 bootloaders =="
(cd F4 && bash make_all.sh)

echo "== Uploader headers (F1 .bin -> .bin.h) =="
GENCARRAY="$ROOT/tools/gencarray"
if [ ! -x "$GENCARRAY" ]; then
    cc -O2 -o "$GENCARRAY" "$ROOT/tools/gencarray.c"
fi
# Same relative paths as tools/genhid.sh so the generated headers keep the
# same "Generated from binary file ../F1/..." comment.
for t in generic_pc13 miditech4x4 midiplus_smartpad; do
    (cd "$ROOT/tools" && \
     "$GENCARRAY" "../F1/bootloader_only_binaries/tkg_hid_$t.bin" \
        > "tkg_hid_btl_uploader/tkg_hid_$t.bin.h")
    echo "Generated tkg_hid_$t.bin.h"
done
rm -f "$GENCARRAY"

echo "== F1 updater binaries =="
bash "$ROOT/tools/genupdater.sh"

echo "All builds done."
