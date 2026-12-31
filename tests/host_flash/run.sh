#!/bin/sh
set -eu
ROOT="$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)"
OUT="${TMPDIR:-/tmp}/rp2040-host-flash-test"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror \
  -DPICO_FLASH_SIZE_BYTES=2097152 \
  -I"$ROOT/tests/host_flash/include" \
  -I"$ROOT/src" \
  "$ROOT/src/config/fc_config_flash.c" \
  "$ROOT/tests/host_flash/test_flash.c" \
  -o "$OUT"
"$OUT"
