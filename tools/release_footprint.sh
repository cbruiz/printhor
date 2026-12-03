#!/usr/bin/env bash
# Before a release: measures again, from a clean base, the flash and RAM of the firmware on every
# board (catalog/footprint.json of Printhor Studio, what its estimates come from), then checks the
# estimates against the real builds of firmwares/*.conf.
#
# Usage: tools/release_footprint.sh [--jobs N] [--tolerance PERCENT] [--profiles a,b] [--skip-measure]
#
#   --jobs N            parallel builds (default 4)
#   --tolerance P       largest error (%) of an estimate against its real build (default 3)
#   --profiles a,b      measure these profiles only (default: every board)
#   --skip-measure      only the check, with the measurements there are
#   --keep-builds       keep the build directories of the measurements (target/studio-footprint,
#                       some GB per worker; removed at the end by default)
#
# Steps:
#  1. The catalog (catalog/catalog.json) from the sources: features, their dependencies, boards.
#  2. The measurements, all again (`studio-footprint --fresh`). Per board, from its bare profile
#     (no feature): the motion stack (one block), each feature with the block it needs and enables
#     (`with-print-job` with the SD card and its bus, `with-probe` with the homing and the
#     endstops), measured alone too, the default machine of each purpose, and the sizing
#     parameters. The features that do not depend on the board (motion, kinematics, precision...)
#     are measured on one board per target. See `footprint::plan` (studio-core).
#  3. The firmwares of firmwares/*.conf, built as the release builds them, and the estimate of each
#     compared with its real size: fails when one is off by more than the tolerance.
set -euo pipefail

root=$(cd "$(dirname "$0")/.." && pwd)
jobs=4
tolerance=3
profiles=()
measure=1
keep=0
while [ $# -gt 0 ]; do
    case $1 in
        --jobs) jobs=${2:?}; shift 2 ;;
        --tolerance) tolerance=${2:?}; shift 2 ;;
        --profiles) profiles=(--profiles "${2:?}"); shift 2 ;;
        --skip-measure) measure=0; shift ;;
        --keep-builds) keep=1; shift ;;
        -h | --help) sed -n '2,24p' "$0"; exit 0 ;;
        *) echo "error: unknown argument $1" >&2; exit 2 ;;
    esac
done

studio="$root/printhor-studio"
footprint="$studio/target/release/studio-footprint"
(cd "$studio" && cargo build --release -q -p studio-extract --bin studio-extract --bin studio-footprint)

if [ $measure -eq 1 ]; then
    echo "== 1. Catalog"
    (cd "$studio" && ./target/release/studio-extract)
    echo "== 2. Measurements (clean base)"
    "$footprint" --printhor "$root" --fresh --jobs "$jobs" ${profiles[@]+"${profiles[@]}"}
    [ $keep -eq 1 ] || rm -rf "$root/target/studio-footprint"
fi

echo "== 3. Estimates against the real builds"
builds=$(mktemp -d)
trap 'rm -rf "$builds"' EXIT
for conf in "$root"/firmwares/*.conf; do
    (cd "$root" && CHANNEL=dev tools/cicd_build_firmware.sh "$conf" "$builds" > "$builds/$(basename "$conf").log" 2>&1) || {
        echo "error: $conf does not build (log: $builds/$(basename "$conf").log)" >&2
        tail -20 "$builds/$(basename "$conf").log" >&2
        exit 1
    }
done
"$footprint" --check --tolerance "$tolerance" "$builds"/*.txt
