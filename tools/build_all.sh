#!/bin/bash
# Full build: F1 + F4 bootloaders and F1 updater binaries.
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

echo "== F1 updater binaries =="
bash "$ROOT/tools/genupdater.sh"

echo "All builds done."
