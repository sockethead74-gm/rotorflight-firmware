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
BOARD = sys.argv[2] if len(sys.argv)>2 else "NEXUS_X"
assert BOARD in ("NEXUS_X", "NEXUS_XR")
target = Path(f"obj/rotorflight_{VERSION}_{BOARD}.hex")
board_config = Path(__file__).with_name(f"RDMS-{BOARD}.config")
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
assert f"board_name {BOARD}" in cleaned
if BOARD == "NEXUS_XR":
    assert all(line in cleaned for line in ("resource SERIAL_TX 5 C12", "resource SERIAL_RX 5 D02", "resource PINIO 1 C08", "serial 4 64 115200 57600 0 115200", "set pinio_config = 129,1,1,1"))
assert "manufacturer_id RDMS" in cleaned
assert "board_design F7C5" in cleaned
assert all(f"resource SERVO {i} {pin}" in cleaned for i, pin in enumerate(("B04", "B05", "B00", "A15"), 1))
assert all(line in cleaned for line in ("timer B04 AF2", "timer B05 AF2", "timer B00 AF2", "timer A15 AF1"))
info = ["## Rotorflight Custom Defaults", f"# config: RDMS-{BOARD}.config", f"# board: {BOARD}", "# make: RDMS",
        "# hash: 1d9cb4dc6f85c7895c2b089f4b8aa776ca3d3bd3", "##"]
payload = ("\n".join(info + cleaned) + "\n\0").encode("ascii")
assert len(payload) <= end - start
assert not any(a in original for a in range(start, start + len(payload)))
image.puts(start, payload)
image.write_hex_file(str(target))
expected = dict(original)
expected.update({start + i: b for i, b in enumerate(payload)})
assert IntelHex(str(target)).todict() == expected
print(f"{BOARD}: validated {len(payload)} board-default bytes at {start:#010x}; all original bytes preserved.")
