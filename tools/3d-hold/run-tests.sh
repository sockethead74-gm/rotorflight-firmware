#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
touch "$tmp/platform.h"
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -Wdouble-promotion -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DHOLD3D_HOST_TEST -DUSE_POSHOLD_SHADOW -DUSE_IMU_SHADOW -DUSE_GPS -DUSE_ACC -DUSE_MAG -I"$tmp" -Isrc/main tests/position_estimator_3d.c src/main/flight/position_estimator.c src/main/flight/poshold_shadow_filter.c -lm -o "$tmp/run"
"$tmp/run"

"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -Wdouble-promotion -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DHOLD3D_CONTROLLER_HOST_TEST -I"$tmp" -Isrc/main tests/position_controller_3d.c src/main/flight/position_controller.c -lm -o "$tmp/controller"
"$tmp/controller"
