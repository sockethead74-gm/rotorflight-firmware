"""Embed only the pinned manufacturer board defaults, preserving firmware bytes.
Adapted from the existing stock-nexus-x workflow in this repository.
Requires intelhex 2.3.0. Does not alter or flash any connected hardware.
"""
from pathlib import Path
from intelhex import IntelHex
import struct
import re
import sys

VERSION = sys.argv[1] if len(sys.argv)>1 else "4.6.0-poshold-v0.4-dshot"
source = Path(f"obj/rotorflight_{VERSION}_STM32F7X2.hex")
target = Path(f"obj/rotorflight_{VERSION}_NEXUS_X.hex")
board_config = Path(__file__).with_name("RDMS-NEXUS_X.config")
image = IntelHex(str(source))
original = image.todict()
assert (VERSION + "\0").encode("ascii") in bytes(image.tobinarray()), "Firmware label mismatch"
start, end = struct.unpack("<II", bytes(original[a] for a in range(0x08002800, 0x08002808)))
assert (start, end) == (0x08002808, 0x08004000), (hex(start), hex(end))
lines = board_config.read_text(encoding="ascii").splitlines()
assert lines[0].startswith("# Rotorflight / STM32F7X2")
cleaned = [lines[0]]
for line in lines[1:]:
    line = re.sub(r"[ \t]+", " ", line.split("#", 1)[0].rstrip(" \t"), count=1)
    if line.strip():
        cleaned.append(line)
assert "board_name NEXUS_X" in cleaned
assert "manufacturer_id RDMS" in cleaned
assert "board_design F7C5" in cleaned
assert all(f"resource SERVO {i} {pin}" in cleaned for i, pin in enumerate(("B04", "B05", "B00", "A15"), 1))
assert all(line in cleaned for line in ("timer B04 AF2", "timer B05 AF2", "timer B00 AF2", "timer A15 AF1"))
info = ["## Rotorflight Custom Defaults", "# config: RDMS-NEXUS_X.config", "# board: NEXUS_X", "# make: RDMS",
        "# hash: 1d9cb4dc6f85c7895c2b089f4b8aa776ca3d3bd3", "##"]
payload = ("\n".join(info + cleaned) + "\n\0").encode("ascii")
assert len(payload) <= end - start
assert not any(a in original for a in range(start, start + len(payload)))
image.puts(start, payload)
image.write_hex_file(str(target))
expected = dict(original)
expected.update({start + i: b for i, b in enumerate(payload)})
assert IntelHex(str(target)).todict() == expected
print(f"NEXUS_X: validated {len(payload)} board-default bytes at {start:#010x}; all original bytes preserved.")
