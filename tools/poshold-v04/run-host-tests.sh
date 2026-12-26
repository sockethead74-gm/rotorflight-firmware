#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 1 ]]; then echo "usage: $0 /path/to/patched/RF-4.6.x" >&2; exit 2; fi
tests="$(cd "$(dirname "$0")" && pwd)"
rf="$(cd "$1" && pwd)"
temp="$(mktemp -d)"
trap 'rm -rf "$temp"' EXIT
cd "$rf"
# Enable actual AHRS when exercising source units for SITL, not a target edit.
sed 's/^#undef USE_IMU_CALC$/#define USE_IMU_CALC/' src/main/target/SITL/target.h > "$temp/target.h"
grep -q '^#define USE_IMU_CALC$' "$temp/target.h"
cc="${CC:-gcc}"
flags=(-DUSE_IMU_SHADOW -DUSE_POSHOLD_SHADOW -I"$temp" -I./src/main -I./src/main/common -I./src/main/target
    -I./src/main/startup -I./lib/main/dyad -I./lib/main/MAVLink -I./src/main/target/SITL
    -I./lib/main/google/olc -std=gnu17 -Wall -Wextra -Werror -Wpedantic -Wdouble-promotion
    -Wstrict-prototypes -Wunsafe-loop-optimizations -ffunction-sections -fdata-sections -fno-common
    -DTARGET_FLASH_SIZE=2048 -DHSE_VALUE=8000000 -D_GNU_SOURCE '-D__unused=__attribute__((unused))' -DUSE_STDPERIPH_DRIVER -DSITL -DSIMULATOR_BUILD)
for test in vertical_estimator_shadow vertical_shadow_controller; do
    "$cc" -std=c11 -Wall -Wextra -Werror -O2 "tests/$test.c" -lm -o "$temp/$test"
    "$temp/$test"
done
fusion=(src/main/flight/poshold_fusion.c src/main/flight/poshold_shadow_controller.c src/main/flight/poshold_shadow_filter.c src/main/flight/poshold_shadow_rf.c)
"$cc" "${flags[@]}" -O2 -flto -ffast-math -fsanitize=undefined -fno-sanitize-recover=all \
    "$tests/test_shadow_mode.c" "${fusion[@]}" src/main/flight/leveling.c src/main/pg/poshold_shadow.c \
    src/main/fc/rc_modes.c src/main/common/bitarray.c src/main/msp/msp_box.c src/main/io/piniobox.c src/main/build/debug.c -Wl,--gc-sections -lm -lpthread -o "$temp/test"
"$temp/test"
"$cc" "${flags[@]}" -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all \
    "$tests/test_native_pvt.c" src/main/pg/gps.c src/main/common/gps_conversion.c -Wl,--gc-sections -lm -lpthread -o "$temp/test-pvt"
"$temp/test-pvt"
"$cc" "${flags[@]}" -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all \
    "$tests/test_gps_log.c" -Wl,--gc-sections -lm -lpthread -o "$temp/test-gps-log"
"$temp/test-gps-log"
"$cc" "${flags[@]}" -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all \
    "$tests/test_arming.c" src/main/pg/arming.c src/main/pg/motor.c -Wl,--gc-sections -lm -lpthread -o "$temp/test-arming"
"$temp/test-arming"
"$cc" "${flags[@]}" -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all \
    "$tests/test_governor_arming.c" -Wl,--gc-sections -lm -lpthread -o "$temp/test-governor"
"$temp/test-governor"
# Isolate the exact production mapping for the host; the STM32 target build
# compiles the whole DShot driver, including DMA and telemetry.
python3 - "$temp/dshot_conversion_under_test.inc" <<'PYTEST'
from pathlib import Path
import sys
s = Path("src/main/drivers/dshot.c").read_text()
start = s.index("uint16_t dshotConvertToInternal(")
end = s.index("\nFAST_CODE uint16_t prepareDshotPacket(", start)
Path(sys.argv[1]).write_text(s[start:end])
PYTEST
"$cc" "${flags[@]}" -O2 -ffast-math -fsanitize=undefined -fno-sanitize-recover=all \
    "$tests/test_dshot_conversion.c" src/main/pg/motor.c -Wl,--gc-sections -lm -lpthread -o "$temp/test-dshot"
"$temp/test-dshot"
for file in fc/core fc/tasks fc/rc_modes msp/msp_box io/piniobox build/debug blackbox/blackbox flight/leveling flight/imu flight/poshold_fusion flight/poshold_shadow_controller flight/poshold_shadow_filter flight/poshold_shadow_rf io/gps pg/gps pg/poshold_shadow cli/settings; do
    "$cc" "${flags[@]}" -Os -flto -ffast-math -c "src/main/$file.c" -o "$temp/${file##*/}.o"
    echo "PASS enabled source compile: $file.c"
done
for file in fc/core fc/tasks fc/rc_modes msp/msp_box io/piniobox build/debug blackbox/blackbox flight/leveling flight/poshold_fusion flight/poshold_shadow_controller flight/poshold_shadow_filter flight/poshold_shadow_rf; do
    "$cc" "${flags[@]}" -UUSE_POSHOLD_SHADOW -Os -flto -ffast-math -c "src/main/$file.c" -o "$temp/${file##*/}.o"
    echo "PASS disabled source compile: $file.c"
done

