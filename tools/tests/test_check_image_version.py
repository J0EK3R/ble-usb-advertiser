"""Tests of tools/check_image_version.py with synthetic images (no firmware build needed)."""
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import check_image_version as civ  # noqa: E402


def descriptor(project: str, version: str) -> bytes:
    """Builds the leading part of an esp_app_desc_t."""
    return (struct.pack("<II8x", civ.APP_DESC_MAGIC, 0)
            + version.encode().ljust(32, b"\0") + project.encode().ljust(32, b"\0"))


class CheckImageVersionTest(unittest.TestCase):
    def test_header_version_matches_real_header(self):
        self.assertRegex(civ.header_version(civ.DEFAULT_HEADER), r"^\d+\.\d+\.\d+$")

    def test_bootloader_descriptor_is_ignored(self):
        image = b"\xff" * 64 + descriptor("bootloader", "v5.5.6") + b"\xff" * 64 + descriptor("bc2-usb-advertiser", "0.4.4")
        with tempfile.TemporaryDirectory() as tmp:
            header = Path(tmp) / "h.h"
            header.write_text("#define BC2_FW_MAJOR 0\n#define BC2_FW_MINOR 4\n#define BC2_FW_PATCH 4\n")
            path = Path(tmp) / "i.bin"
            path.write_bytes(image)
            self.assertEqual(civ.main(["x", str(path), str(header)]), 0)
            header.write_text("#define BC2_FW_MAJOR 0\n#define BC2_FW_MINOR 4\n#define BC2_FW_PATCH 5\n")
            self.assertEqual(civ.main(["x", str(path), str(header)]), 1)

    def test_git_text_is_a_mismatch(self):
        self.assertEqual(civ.image_versions(descriptor("bc2-usb-advertiser", "8e1e742")),
                         [("bc2-usb-advertiser", "8e1e742")])


if __name__ == "__main__":
    unittest.main()
