import unittest

import numpy as np

from rawcam_web.bad_pixels import BPX4_HEADER, BPX4_RECORD, WebBadPixelMap
from rawcam_web.protocol import FLAG_LOSSLESS, FrameHeader, FramePacket, PixelFormat


class TestWebBadPixelMap(unittest.TestCase):
    def test_cluster_uses_second_ring_and_preserves_pixels_without_neighbors(self):
        for size in (3, 5):
            with self.subTest(cluster_size=size):
                coords = [(x, y) for y in range(2, 2 + size) for x in range(2, 2 + size)]
                payload = BPX4_HEADER.pack(len(coords), 1.0, 0.0)
                payload += b"".join(BPX4_RECORD.pack(x + 8, y + 4, 0.0, 1000.0) for x, y in coords)
                table = WebBadPixelMap(payload, 32, 32, 12)
                image = np.full((10, 10), 200, dtype="<u2")
                image[2:2 + size, 2:2 + size] = 2500
                data = image.tobytes()
                header = FrameHeader(b"RAWC", 1, PixelFormat.Y12, FLAG_LOSSLESS, 10, 10, 20,
                                     len(data), 500_000, 1, 0, 0, 100, 12, 8, 4, 0)
                frame = FramePacket(header, data)
                result, count = table.correct(frame)
                expected = np.full_like(image, 200)
                if size == 5:
                    expected[4, 4] = 2500
                np.testing.assert_array_equal(np.frombuffer(result.payload, dtype="<u2").reshape(image.shape), expected)
                self.assertEqual(count, size * size - (size == 5))
