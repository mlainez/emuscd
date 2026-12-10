#!/bin/sh
# Trains an EMUSC_PGO=generate build: renders each given song once, on one
# thread, and throws the audio away. The profile lands in the build's
# EMUSC_PGO_DIR as a side effect.
#
#   cmake/pgo-train.sh <build-dir> <rom-dir> <device>=<file.mid> ...
#
# Give every device the build will be used for at least one dense song; a
# device that is not trained is compiled as if there were no profile.
#
#   PGO_RATE     sample rate to render at (default 48000, the daemons' own)
#   PGO_RUNNER   command that runs the binary, for a cross build: "wine",
#                "qemu-arm -L /usr/arm-linux-gnueabihf", ...
set -eu

if [ $# -lt 3 ]; then
  sed -n '2,14p' "$0" >&2
  exit 1
fi

build=$1
roms=$2
shift 2

render=$build/libemusc/tools/emusc-render
[ -f "$render" ] || render=$render.exe
if [ ! -f "$render" ]; then
  echo "pgo-train: no emusc-render in $build/libemusc/tools" >&2
  exit 1
fi

out=$(mktemp "${TMPDIR:-/tmp}/pgo-train.XXXXXX")
trap 'rm -f "$out"' EXIT

for song in "$@"; do
  device=${song%%=*}
  file=${song#*=}
  echo "pgo-train: $device $file"
  # shellcheck disable=SC2086
  ${PGO_RUNNER:-} "$render" --device "$device" --rom-dir "$roms" --threads 1 \
    --rate "${PGO_RATE:-48000}" "$file" "$out" >/dev/null
done
