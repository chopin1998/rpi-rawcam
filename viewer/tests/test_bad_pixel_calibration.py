import unittest

import numpy as np

from rawcam_viewer.calibration import (
    BadPixelMap,
    analyze_dark_group,
    encode_bpx4,
    fit_dark_current_model,
)
from rawcam_viewer.protocol import FLAG_LOSSLESS, FrameHeader, FramePacket, PixelFormat, unpack_to_u16


def raw_frame(image, exposure=500_000, gain=0, roi=(0, 0), fmt=PixelFormat.Y12, bit_depth=12):
    arr = np.asarray(image, dtype=np.uint16)
    height, width = arr.shape
    if fmt in (PixelFormat.Y10, PixelFormat.Y12):
        payload = arr.astype("<u2").tobytes()
        stride = width * 2
    elif fmt == PixelFormat.Y12P:
        assert width % 2 == 0
        packed = np.empty((height, width // 2, 3), dtype=np.uint8)
        p0 = arr[:, 0::2]
        p1 = arr[:, 1::2]
        packed[:, :, 0] = (p0 >> 4) & 0xFF
        packed[:, :, 1] = (p1 >> 4) & 0xFF
        packed[:, :, 2] = (p0 & 0xF) | ((p1 & 0xF) << 4)
        payload = packed.tobytes()
        stride = (width // 2) * 3
    elif fmt == PixelFormat.Y10P:
        assert width % 4 == 0
        packed = np.empty((height, width // 4, 5), dtype=np.uint8)
        for slot in range(4):
            packed[:, :, slot] = (arr[:, slot::4] >> 2) & 0xFF
        packed[:, :, 4] = (
            (arr[:, 0::4] & 0x3)
            | ((arr[:, 1::4] & 0x3) << 2)
            | ((arr[:, 2::4] & 0x3) << 4)
            | ((arr[:, 3::4] & 0x3) << 6)
        )
        payload = packed.tobytes()
        stride = (width // 4) * 5
    else:
        raise ValueError(fmt)
    hdr = FrameHeader(
        b"RAWC", 1, fmt, FLAG_LOSSLESS, width, height, stride,
        len(payload), exposure, 1, 0, gain, 100, bit_depth, *roi, 0,
    )
    return FramePacket(hdr, payload)


def make_map(pixels, width=16, height=16, bit_depth=12, base_noise=1.5, gain_slope=0.8):
    xs = np.array([p[0] for p in pixels], dtype=np.uint16)
    ys = np.array([p[1] for p in pixels], dtype=np.uint16)
    offsets = np.array([p[2] if len(p) == 4 else 0.0 for p in pixels], dtype=np.float32)
    rates = np.array([p[3] if len(p) == 4 else p[2] for p in pixels], dtype=np.float32)
    bpx = encode_bpx4(base_noise, gain_slope, xs, ys, offsets, rates)
    return BadPixelMap.from_server(bpx, {"width": width, "height": height}, bit_depth)


class TestBadPixelCalibration(unittest.TestCase):
    def test_master_dark_rejects_single_frame_transient_and_detects_persistent_hot_pixel(self):
        rng = np.random.default_rng(42)
        frames = [np.clip(60 + rng.normal(0, 1.5, (16, 16)), 0, 4095).astype(np.uint16) for _ in range(5)]
        for f in frames:
            f[4, 5] = 220
        frames[0][9, 9] = 3000
        frames[1][9, 9] = 2800
        _master, _res, _sigma, mask = analyze_dark_group(frames, 12)
        self.assertEqual(np.argwhere(mask).tolist(), [[4, 5]])

    def test_bright_unshielded_dark_frame_is_rejected(self):
        bright = [np.full((16, 16), 2000, dtype=np.uint16) for _ in range(3)]
        with self.assertRaises(ValueError):
            analyze_dark_group(bright, 12)

    def test_two_parameter_model_captures_both_dark_current_and_readout_offset_defects(self):
        # Pixel (4, 3): pure dark-current leak (b=0, r=200 DN/s)
        # Pixel (6, 6): pure readout offset defect like (886, 358) (b=9.0 DN/G, r=0 DN/s -> +143 DN at 24 dB, independent of t!)
        groups = {}
        for exp_us in (250_000, 500_000, 1_000_000, 2_500_000):
            for gain_x10 in (0, 120, 240):
                t = exp_us / 1_000_000.0
                g = 10.0 ** ((gain_x10 / 10.0) / 20.0)
                frames = []
                for _ in range(3):
                    img = np.full((16, 16), 60, dtype=np.float64)
                    img[3, 4] += min(4035.0, 200.0 * t * g)
                    img[6, 6] += min(4035.0, 9.0 * g)
                    frames.append(np.clip(img, 0, 4095).astype(np.uint16))
                groups[(exp_us, gain_x10)] = analyze_dark_group(frames, 12)

        base_n, slope_n, xs, ys, offs, rates = fit_dark_current_model(groups, 16, 16, 12)
        table = BadPixelMap.from_server(
            encode_bpx4(base_n, slope_n, xs, ys, offs, rates), {"width": 16, "height": 16}, 12
        )
        self.assertEqual(table.pixel_count, 2)

        # At 500ms / 24 dB AND even at 10ms / 24 dB: readout-offset pixel (6, 6) MUST be repaired!
        for exp_us in (10_000, 500_000):
            img = np.full((16, 16), 60, dtype=np.uint16)
            img[6, 6] = 200
            _corr, rep = table.correct(raw_frame(img, exposure=exp_us, gain=240))
            self.assertIsNotNone(rep)
            self.assertIn((6, 6), set(zip(rep.x.tolist(), rep.y.tolist())))

        # At 500ms / 0 dB: readout-offset pixel (6, 6) is only +9 DN, so NOT falsely flagged!
        img_low_gain = np.full((16, 16), 60, dtype=np.uint16)
        img_low_gain[6, 6] = 69
        img_low_gain[3, 4] = 160
        _corr_lg, rep_lg = table.correct(raw_frame(img_low_gain, exposure=500_000, gain=0))
        self.assertIsNotNone(rep_lg)
        self.assertEqual(list(zip(rep_lg.x.tolist(), rep_lg.y.tolist())), [(4, 3)])

    def test_gradient_adaptive_interpolation_preserves_sharp_edge_and_no_overshoot(self):
        table = make_map([(3, 3, 500.0)], width=8, height=8)
        image = np.full((8, 8), 65, dtype=np.uint16)
        image[:, 4:] = 1400
        image[3, 3] = 3800
        corrected, repairs = table.correct(raw_frame(image, exposure=500_000, gain=0))
        self.assertIsNotNone(repairs)
        out = unpack_to_u16(corrected)
        self.assertGreaterEqual(int(out[3, 3]), 65)
        self.assertLessEqual(int(out[3, 3]), 75)

    def test_packed_mipi_y12p_and_y10p_adjacent_pixels_sharing_low_byte(self):
        for fmt, depth in ((PixelFormat.Y12P, 12), (PixelFormat.Y10P, 10)):
            y, x = np.indices((8, 8))
            base = (100 + y * 10 + x * 5).astype(np.uint16)
            damaged = base.copy()
            damaged[3, 2] = (1 << depth) - 1
            damaged[3, 3] = (1 << depth) - 1
            table = make_map([(2, 3, 1000.0), (3, 3, 1000.0)], width=8, height=8, bit_depth=depth)
            corrected, repairs = table.correct(raw_frame(damaged, exposure=500_000, gain=0, fmt=fmt, bit_depth=depth))
            self.assertIsNotNone(repairs)
            out = unpack_to_u16(corrected)
            self.assertLessEqual(abs(int(out[3, 2]) - int(base[3, 2])), 6)
            self.assertLessEqual(abs(int(out[3, 3]) - int(base[3, 3])), 6)
            out[3, 2] = base[3, 2]
            out[3, 3] = base[3, 3]
            np.testing.assert_array_equal(out, base)

    def test_pixel_with_zero_valid_neighbors_is_left_untouched_not_zeroed(self):
        cluster = [(x, y, 1000.0) for y in range(2, 7) for x in range(2, 7)]
        table = make_map(cluster, width=10, height=10)
        img = np.full((10, 10), 200, dtype=np.uint16)
        for x, y, _ in cluster:
            img[y, x] = 2500
        corrected, _ = table.correct(raw_frame(img, exposure=500_000, gain=0))
        out = unpack_to_u16(corrected)
        self.assertEqual(int(out[4, 4]), 2500)
        self.assertEqual(int(out[2, 2]), 200)
