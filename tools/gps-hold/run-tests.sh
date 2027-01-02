#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
touch "$tmp/platform.h"
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -Wdouble-promotion -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DGPS_HOLD_HOST_TEST -DGPS_HOLD_CONFIG_HOST_TEST -DUSE_GPS -DUSE_ACC -DUSE_MAG -I"$tmp" -Isrc/main tests/gps_hold_estimator.c src/main/flight/gps_hold_estimator.c src/main/flight/gps_hold_kalman.c -lm -o "$tmp/run"
"$tmp/run"

"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -Wdouble-promotion -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DGPS_HOLD_CONTROLLER_HOST_TEST -I"$tmp" -Isrc/main tests/gps_hold_controller.c src/main/flight/gps_hold_controller.c -lm -o "$tmp/controller"
"$tmp/controller"

"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 -DGPS_HOLD_CONFIG_HOST_TEST -Isrc/main tests/gps_hold_migration.c -o "$tmp/migrate"
"$tmp/migrate"

"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DGPS_HOLD_CONTROLLER_HOST_TEST -I"$tmp" -Isrc/main tests/gps_hold_slew_sim.c src/main/flight/gps_hold_controller.c -lm -o "$tmp/slew-sim"
"$tmp/slew-sim"

"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DGPS_HOLD_CONTROLLER_HOST_TEST -I"$tmp" -Isrc/main tests/gps_hold_slew_ramp.c src/main/flight/gps_hold_controller.c -lm -o "$tmp/slew-ramp"
"$tmp/slew-ramp"

"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all -DGPS_HOLD_CONTROLLER_HOST_TEST -I"$tmp" -Isrc/main tests/gps_hold_path_brake.c src/main/flight/gps_hold_controller.c -lm -o "$tmp/path-brake"
"$tmp/path-brake"
