#!/usr/bin/env python3
"""Checks that a built firmware image carries the firmware version of the sources.

The application descriptor (esp_app_desc_t) of the image holds the version text
at offset 16 of the descriptor. It must equal BC2_FW_MAJOR.MINOR.PATCH from
components/bc2_protocol/include/bc2_protocol.h.

Usage: tools/check_image_version.py IMAGE.bin [HEADER.h]
Works on the merged image and on the plain application binary. Exit code 0 on
success, 1 on a mismatch, 2 on unusable input.
"""
import re
import struct
import sys
from pathlib import Path

APP_DESC_MAGIC = 0xABCD5432   # first word of esp_app_desc_t
VERSION_OFFSET = 16           # magic(4) secure_version(4) reserved(8) -> version[32]
FIELD_LENGTH = 32
PROJECT_NAME_OFFSET = 48      # project_name[32] follows the version
DEFAULT_HEADER = Path(__file__).resolve().parent.parent / "components/bc2_protocol/include/bc2_protocol.h"


def header_version(header: Path) -> str:
    """Returns "x.y.z" parsed from the BC2_FW_* defines of the header."""
    text = header.read_text()
    parts = []
    for name in ("BC2_FW_MAJOR", "BC2_FW_MINOR", "BC2_FW_PATCH"):
        match = re.search(rf"^#define\s+{name}\s+(\d+)", text, re.MULTILINE)
        if not match:
            raise ValueError(f"{name} not found in {header}")
        parts.append(match.group(1))
    return ".".join(parts)


def _text(image: bytes, offset: int) -> str:
    """Zero terminated ASCII field of the descriptor."""
    return image[offset:offset + FIELD_LENGTH].split(b"\0", 1)[0].decode("ascii", "replace")


def image_versions(image: bytes) -> list:
    """Returns (project, version) of every app descriptor found (the bootloader has one too)."""
    found = []
    magic = struct.pack("<I", APP_DESC_MAGIC)
    pos = image.find(magic)
    while pos >= 0:
        found.append((_text(image, pos + PROJECT_NAME_OFFSET), _text(image, pos + VERSION_OFFSET)))
        pos = image.find(magic, pos + 4)
    return found


def main(argv: list) -> int:
    """Compares the version of the bc2-usb-advertiser descriptor with the header."""
    if len(argv) not in (2, 3):
        print(__doc__)
        return 2
    try:
        expected = header_version(Path(argv[2]) if len(argv) == 3 else DEFAULT_HEADER)
        descriptors = image_versions(Path(argv[1]).read_bytes())
    except (OSError, ValueError) as error:
        print(f"error: {error}")
        return 2
    mine = [version for project, version in descriptors if project == "bc2-usb-advertiser"]
    if len(mine) != 1:
        print(f"error: expected one bc2-usb-advertiser descriptor, found {descriptors}")
        return 2
    if mine[0] != expected:
        print(f"MISMATCH: image carries '{mine[0]}', header says '{expected}'")
        return 1
    print(f"OK: image version {mine[0]} matches the header")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
