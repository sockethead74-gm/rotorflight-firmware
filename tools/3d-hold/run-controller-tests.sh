#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
touch "$tmp/platform.h"
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DHOLD3D_CONTROLLER_HOST_TEST -I"$tmp" -Isrc/main tests/position_controller_3d.c src/main/flight/position_controller.c -lm -o "$tmp/run"
"$tmp/run"
