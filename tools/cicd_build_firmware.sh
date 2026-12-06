#!/usr/bin/env bash
# Builds a firmware image from a build description (firmwares/*.conf) and writes, in the output
# directory (default: dist/), with NAME = <FRAME>-<BOARD>-<VERSION>[-beta|-dev]:
#
#   NAME.bin    the binary image, from the application base of the board: what Printhor Studio
#               flashes (it places it at that base, from its catalog) and what the SD card takes
#   NAME.txt    what was built: version, channel, target, features and parameters (Studio reads it)
#   NAME.json   the same metadata for the index of published builds
#
# Usage: tools/cicd_build_firmware.sh firmwares/<name>.conf [output dir]
#        tools/cicd_build_firmware.sh --channel <branch>   prints the channel of a branch, or `none`
#
# VERSION is the version of the printhor crate. The channel (suffix) follows the git branch, by a
# segment of its name (checked in this order):
#
#   `beta`          (`beta/0.0.6`, `cbruiz/beta/0.0.6`)        → beta, `-beta`
#   `release`       (`release/0.0.6`, `cbruiz/release/0.0.6`)  → final, no suffix
#   `dev`, `dev-…`  (`dev/0.0.5`, `cbruiz/dev`, `x/dev-motion`) → dev, `-dev`
#
# Only those branches publish (the workflows ask `--channel`). Any other branch (`main` included)
# builds as `-dev`, unpublished. The branch is FIRMWARE_BRANCH, else the one GitHub Actions builds,
# else the checked out one. CHANNEL=final|beta|dev forces the channel.
#
# The .conf file holds one KEY=VALUE per line (no quotes, `#` comments). FRAME, BOARD (the board id
# of Printhor Studio), PURPOSE (what the machine does, the purpose id of Printhor Studio: fdm, cnc,
# laser, robot or robot-arm), TARGET, PROFILE (default release-opt) and FEATURES describe the build;
# every other key is a build-time parameter, passed to cargo in the environment. Each parameter must be
# read somewhere in the sources (a typo would otherwise be ignored silently and the default kept):
# the build fails if it is not.
#
# The images are extracted with rust-objcopy (cargo-binutils) when installed, or else with the
# llvm-objcopy of the llvm-tools component (`rustup component add llvm-tools`).
set -euo pipefail

# The channel of a branch: final, beta, dev, or none (a branch that publishes nothing)
channel_of() {
    if [[ $1 =~ (^|/)beta(/|$) ]]; then
        echo beta
    elif [[ $1 =~ (^|/)release(/|$) ]]; then
        echo final
    elif [[ $1 =~ (^|/)dev(/|-|$) ]]; then
        echo dev
    else
        echo none
    fi
}
if [ "${1:-}" = --channel ]; then
    channel_of "${2:?usage: $0 --channel <branch>}"
    exit 0
fi

conf=${1:?usage: $0 firmwares/<name>.conf [output dir]}
out_dir=${2:-dist}
root=$(cd "$(dirname "$0")/.." && pwd)
[ -f "$conf" ] || { echo "error: $conf not found" >&2; exit 1; }

FRAME= BOARD= PURPOSE= TARGET= PROFILE=release-opt FEATURES=
params=()
while IFS= read -r line || [ -n "$line" ]; do
    line=${line%%#*}
    line=$(echo "$line" | sed -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//')
    [ -z "$line" ] && continue
    if ! [[ $line =~ ^[A-Z][A-Z0-9_]*=.*$ ]]; then
        echo "error: $conf: invalid line: $line" >&2
        exit 1
    fi
    key=${line%%=*}
    value=${line#*=}
    case $key in
        FRAME) FRAME=$value ;;
        BOARD) BOARD=$value ;;
        PURPOSE) PURPOSE=$value ;;
        TARGET) TARGET=$value ;;
        PROFILE) PROFILE=$value ;;
        FEATURES) FEATURES=$value ;;
        *) params+=("$key=$value") ;;
    esac
done < "$conf"

for required in FRAME BOARD PURPOSE TARGET FEATURES; do
    [ -n "${!required}" ] || { echo "error: $conf: $required is missing" >&2; exit 1; }
done
# The purposes of Printhor Studio (studio-core `machine::Purpose::id`). The builds published before
# PURPOSE was recorded have none: Studio takes them as fdm
case $PURPOSE in
    fdm | cnc | laser | robot | robot-arm) ;;
    *) echo "error: $conf: unknown PURPOSE $PURPOSE (fdm, cnc, laser, robot, robot-arm)" >&2; exit 1 ;;
esac

# Every parameter must be read by the firmware: `"KEY"` in the sources, or for a per-axis value
# (KEY = PREFIX_<AXIS>) the `env = "PREFIX"` of a vector macro
sources=(printhor printhor-hwa-common printhor-hwa-common-macros printhor-hwa-utils hwi-boards)
unknown=0
for p in ${params[@]+"${params[@]}"}; do
    key=${p%%=*}
    if ! grep -rqF --include='*.rs' "\"$key\"" "${sources[@]/#/$root/}" \
        && ! grep -rqF --include='*.rs' "\"${key%_*}\"" "${sources[@]/#/$root/}"; then
        echo "error: $conf: the parameter $key is not read anywhere in the sources" >&2
        unknown=1
    fi
done
[ $unknown -eq 0 ] || exit 1

cd "$root"

# Version and channel
version=$(sed -n 's/^version[[:space:]]*=[[:space:]]*"\(.*\)"/\1/p' printhor/Cargo.toml | head -1)
[ -n "$version" ] || { echo "error: no version in printhor/Cargo.toml" >&2; exit 1; }
branch=${FIRMWARE_BRANCH:-${GITHUB_HEAD_REF:-}}
if [ -z "$branch" ] && [ "${GITHUB_REF_TYPE:-}" = branch ]; then
    branch=${GITHUB_REF_NAME:-}
fi
[ -n "$branch" ] || branch=$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)
if [ -z "${CHANNEL:-}" ]; then
    CHANNEL=$(channel_of "$branch")
    # Not a publishing branch: a development build (the workflows publish nothing from it)
    [ "$CHANNEL" = none ] && CHANNEL=dev
fi
case $CHANNEL in
    final) suffix= ;;
    beta | dev) suffix=-$CHANNEL ;;
    *) echo "error: unknown channel $CHANNEL (final, beta, dev)" >&2; exit 1 ;;
esac
commit=$(git rev-parse HEAD 2>/dev/null || echo unknown)
revision=$(git describe --tags --always --dirty 2>/dev/null || echo unknown)
built=$(date -u +%Y-%m-%dT%H:%M:%SZ)

rustup target add "$TARGET" >/dev/null 2>&1 || true

# The parameters are read at build time by const_env and the vector macros, which cargo does not
# always track: hwa-common is touched so that a local build does not reuse objects built with other
# values (a fresh CI checkout does not need it)
touch printhor-hwa-common/src/contract.rs

name="$FRAME-$BOARD-$version$suffix"
echo "Building $name ($TARGET, $PROFILE, branch $branch)"
# The image is the executable that cargo reports (its JSON messages on stdout; the diagnostics are
# still rendered on stderr), wherever the target directory is (CARGO_TARGET_DIR, build.target-dir):
# a fixed `target/` path packaged, without notice, an older build left there
elf=$(env ${params[@]+"${params[@]}"} cargo build --profile "$PROFILE" --no-default-features \
    --features "$FEATURES" --target "$TARGET" --bin printhor --message-format=json-render-diagnostics \
    | sed -n '/"name":"printhor"/s/.*"executable":"\([^"]*\)".*/\1/p' | tail -1)
[ -n "$elf" ] && [ -f "$elf" ] || { echo "error: cargo reported no printhor executable" >&2; exit 1; }
# As shown in the .txt: relative to the checkout when it is inside it
elf_shown=${elf#"$root"/}
mkdir -p "$out_dir"
out="$out_dir/$name"

if command -v rust-objcopy >/dev/null 2>&1; then
    objcopy=rust-objcopy
else
    objcopy=$(find "$(rustc --print sysroot)/lib/rustlib" -name llvm-objcopy -type f | head -1)
    [ -n "$objcopy" ] || { echo "error: no objcopy: rustup component add llvm-tools" >&2; exit 1; }
fi
"$objcopy" -O binary "$elf" "$out.bin"

size=$(wc -c < "$out.bin" | tr -d ' ')
# The static RAM (.data, .bss...: the sections that live in RAM, 0x20000000 to 0x40000000 on the
# supported MCUs), which the binary image does not tell: Printhor Studio shows it (no ELF published)
if command -v rust-size >/dev/null 2>&1; then
    sizetool=rust-size
else
    sizetool=$(find "$(rustc --print sysroot)/lib/rustlib" -name llvm-size -type f | head -1)
    [ -n "$sizetool" ] || { echo "error: no llvm-size: rustup component add llvm-tools" >&2; exit 1; }
fi
ram=$("$sizetool" -A -d "$elf" | awk '$3 >= 536870912 && $3 < 1073741824 { ram += $2 } END { print ram + 0 }')
# Where the code ends: bytes from the start of the image (the lowest section in flash) to the end of
# .text. The STM32G0B1 keeps the flash prefetch on only when the code fits in its first flash bank
# (the constant data after it does not count): Printhor Studio warns of it
code=$("$sizetool" -A -d "$elf" | awk '$2 ~ /^[0-9]+$/ && $3 ~ /^[0-9]+$/ && $3 > 0 && $3 < 536870912 {
        if (start == "" || $3 < start) start = $3
        if ($1 == ".text") end = $3 + $2
    } END { if (start != "" && end != "") print end - start }')
sha256=$( (sha256sum "$out.bin" 2>/dev/null || shasum -a 256 "$out.bin") | cut -d' ' -f1)

# Read by Printhor Studio (studio-core `prebuilt`): `Key: value` lines, then the sections, their
# items indented
{
    echo "Printhor firmware: $name"
    echo
    echo "Frame:       $FRAME"
    echo "Board:       $BOARD"
    echo "Purpose:     $PURPOSE"
    echo "Version:     $version"
    echo "Channel:     $CHANNEL"
    echo "Target:      $TARGET"
    echo "Profile:     $PROFILE"
    echo "Branch:      $branch"
    echo "Revision:    $revision"
    echo "Commit:      $commit"
    echo "Built:       $built"
    echo "Toolchain:   $(rustc --version)"
    echo "Size:        $size bytes"
    echo "Static RAM:  $ram bytes"
    if [ -n "$code" ]; then
        echo "Code:        $code bytes"
    fi
    echo "SHA-256:     $sha256"
    echo "Description: $(basename "$conf")"
    echo
    echo "Features:"
    tr ',' '\n' <<< "$FEATURES" | sed 's/^/  /'
    echo
    echo "Build-time parameters:"
    if [ ${#params[@]} -eq 0 ]; then
        echo "  (none: board defaults)"
    else
        printf '  %s\n' "${params[@]}"
    fi
    echo
    echo "Command line:"
    echo "  ${params[*]+${params[*]}} cargo build --profile $PROFILE --no-default-features --features $FEATURES --target $TARGET --bin printhor"
    echo "  $objcopy -O binary $elf_shown $name.bin"
} > "$out.txt"

# The entry of the index of published builds (the files go to <channel>/<version>/ there)
cat > "$out.json" <<EOF
{
  "name": "$name",
  "frame": "$FRAME",
  "board": "$BOARD",
  "purpose": "$PURPOSE",
  "version": "$version",
  "channel": "$CHANNEL",
  "dir": "$CHANNEL/$version",
  "target": "$TARGET",
  "branch": "$branch",
  "revision": "$revision",
  "commit": "$commit",
  "built": "$built",
  "size": $size,
  "ram": $ram,
  "code": ${code:-null},
  "sha256": "$sha256"
}
EOF

echo "Wrote $out.bin, $out.txt and $out.json"
