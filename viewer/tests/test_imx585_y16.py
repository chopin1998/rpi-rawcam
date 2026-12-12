import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from rawcam_viewer.protocol import (
    FLAG_CCMP, FLAG_HDR, FLAG_LOSSLESS, FrameHeader, FramePacket,
    HEADER_STRUCT, PixelFormat, save_frame, unpack_to_u16,
)


class ClearHDRTest(unittest.TestCase):
    def test_sensor_byte_order_and_padding(self):
        raw = bytes.fromhex("01 23 fe dc 99 99 80 01 00 02 99 99")
        header = HEADER_STRUCT.pack(b"RAWC", 1, PixelFormat.Y16_BE, FLAG_LOSSLESS | FLAG_HDR,
                                    2, 2, 6, 12, 1000, 9, 0, 0, 1000, 16, 0, 0, 0)
        frame = FramePacket(FrameHeader.unpack(header), raw)
        values = [[0x123, 0xfedc], [0x8001, 2]]
        np.testing.assert_array_equal(unpack_to_u16(frame), values)
        self.assertEqual(frame.header.readout_label, "ClearHDR")
        with tempfile.TemporaryDirectory() as d:
            path = save_frame(frame, Path(d) / "shot.png")
            with Image.open(path) as img:
                self.assertEqual(json.loads(img.info["Description"])["readout"], "ClearHDR")
                np.testing.assert_array_equal(np.asarray(img), values)
            path = save_frame(frame, Path(d) / "shot.tiff")
            with Image.open(path) as img:
                self.assertEqual(json.loads(img.tag_v2[270])["pixel_format"], "Y16_BE")
        frame.header.flags |= FLAG_CCMP
        self.assertEqual(frame.header.readout_label, "ClearHDR-CCMP")
