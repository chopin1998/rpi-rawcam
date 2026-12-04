"""BPX4 two-parameter pixel-defect map client & gradient-adaptive repair for rawcam-web."""

from __future__ import annotations

import json
import math
import socket
import struct

import numpy as np

from .protocol import FrameHeader, FramePacket, PixelFormat, recv_exact

BPX4_HEADER = struct.Struct("<Iff")
BPX4_RECORD = struct.Struct("<HHff")
_MAP_LIMIT = 1024 * 1024

_OFFSETS_8 = np.array([
    (0, -1), (0, 1),
    (-1, 0), (1, 0),
    (-1, -1), (1, 1),
    (-1, 1), (1, -1),
], dtype=np.int64)
_PAIR_LEFT = np.array([0, 2, 4, 6], dtype=np.int64)
_PAIR_RIGHT = np.array([1, 3, 5, 7], dtype=np.int64)
_PAIR_DIST_W = np.array([1.0, 1.0, 0.5, 0.5], dtype=np.float64)
_NEIGHBOR_DIST_W = np.array([1.0, 1.0, 1.0, 1.0, 0.5, 0.5, 0.5, 0.5], dtype=np.float64)

_RING2_OFFSETS = np.array(
    [(dy, dx) for dy in range(-2, 3) for dx in range(-2, 3) if max(abs(dy), abs(dx)) == 2],
    dtype=np.int64,
)


def fetch_bpx4_from_server(
    host: str, snap_port: int, serial: int, bit_depth: int, timeout: float = 3.0,
) -> bytes | None:
    req = {
        "cmd": "get_bad_pixel_map",
        "camera_serial": int(serial),
        "bit_depth": int(bit_depth),
        "map_version": 4,
    }
    encoded = (json.dumps(req, separators=(",", ":")) + "\n").encode("utf-8")
    with socket.create_connection((host, snap_port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(timeout)
        sock.sendall(encoded)
        prefix = recv_exact(sock, 4)
        if prefix == b"NONE":
            return None
        if prefix == b"ERR ":
            chunks = []
            while True:
                b = sock.recv(1)
                if not b or b == b"\n":
                    break
                chunks.append(b)
            raise RuntimeError(b"".join(chunks).decode("utf-8", errors="replace").strip())
        if prefix != b"BPX4":
            raise ValueError(f"Unrecognized bad-pixel map reply: {prefix!r}")
        size, = struct.unpack("!I", recv_exact(sock, 4))
        if not 12 <= size <= _MAP_LIMIT or (size - 12) % 12:
            raise ValueError("Invalid BPX4 map size")
        return recv_exact(sock, size)


def _read_pixels(data: np.ndarray, hdr: FrameHeader, y: np.ndarray, x: np.ndarray) -> np.ndarray:
    row = y * hdr.stride
    if hdr.pixel_format in (PixelFormat.Y10, PixelFormat.Y12):
        offset = row + x * 2
        return data[offset].astype(np.uint16) | (data[offset + 1].astype(np.uint16) << 8)
    group, bits = (4, 2) if hdr.pixel_format == PixelFormat.Y10P else (2, 4)
    offset = row + (x // group) * (group + 1)
    slot = x % group
    high = data[offset + slot].astype(np.uint16)
    low = (data[offset + group] >> (slot * bits)) & ((1 << bits) - 1)
    return (high << bits) | low


def _write_pixels(corrected: np.ndarray, hdr: FrameHeader, y: np.ndarray, x: np.ndarray, fitted: np.ndarray) -> None:
    row = y * hdr.stride
    if hdr.pixel_format in (PixelFormat.Y10, PixelFormat.Y12):
        offset = row + 2 * x
        corrected[offset] = fitted & 0xFF
        corrected[offset + 1] = fitted >> 8
        return
    group, bits = (4, 2) if hdr.pixel_format == PixelFormat.Y10P else (2, 4)
    offset = row + (x // group) * (group + 1)
    slot = x % group
    shift = slot * bits
    mask = (1 << bits) - 1
    corrected[offset + slot] = fitted >> bits
    np.bitwise_and.at(corrected, offset + group, ~((mask << shift).astype(np.uint8)))
    np.bitwise_or.at(corrected, offset + group, ((fitted & mask) << shift).astype(np.uint8))


class WebBadPixelMap:
    """Compact BPX4 two-parameter bad-pixel map for rawcam-web."""

    def __init__(self, data: bytes, width: int, height: int, bit_depth: int) -> None:
        if len(data) < BPX4_HEADER.size or (len(data) - BPX4_HEADER.size) % BPX4_RECORD.size != 0:
            raise ValueError("Invalid BPX4 map payload")
        count, base_noise, gain_slope = BPX4_HEADER.unpack_from(data, 0)
        if count * BPX4_RECORD.size != len(data) - BPX4_HEADER.size:
            raise ValueError("Truncated BPX4 map payload")
        self.width = int(width)
        self.height = int(height)
        self.bit_depth = int(bit_depth)
        self.base_noise_dn = float(base_noise)
        self.gain_noise_slope = float(gain_slope)
        if count:
            rec_dtype = np.dtype([("x", "<u2"), ("y", "<u2"), ("offset", "<f4"), ("rate", "<f4")])
            recs = np.frombuffer(data, dtype=rec_dtype, count=count, offset=BPX4_HEADER.size)
            self._x = recs["x"].astype(np.int64)
            self._y = recs["y"].astype(np.int64)
            self._offsets = recs["offset"].astype(np.float32)
            self._rates = recs["rate"].astype(np.float32)
        else:
            self._x = np.empty(0, dtype=np.int64)
            self._y = np.empty(0, dtype=np.int64)
            self._offsets = np.empty(0, dtype=np.float32)
            self._rates = np.empty(0, dtype=np.float32)
        self.pixel_count = len(self._x)

    def correct(self, frame: FramePacket) -> tuple[FramePacket, int]:
        hdr = frame.header
        raw_formats = (PixelFormat.Y10P, PixelFormat.Y12P, PixelFormat.Y10, PixelFormat.Y12)
        if not self.pixel_count or not hdr.is_lossless or hdr.bit_depth != self.bit_depth or hdr.pixel_format not in raw_formats:
            return frame, 0
        t_sec = max(hdr.exposure_us, 1) / 1_000_000.0
        g_lin = math.pow(10.0, (hdr.gain_db_x10 / 10.0) / 20.0)
        noise = self.base_noise_dn + self.gain_noise_slope * g_lin
        thresh_dn = max(float(12 << (self.bit_depth - 10)), 7.5 * noise)
        active = ((self._offsets + self._rates * t_sec) * g_lin) >= thresh_dn
        if not active.any():
            return frame, 0

        px = self._x[active] - hdr.roi_x
        py = self._y[active] - hdr.roi_y
        inside_roi = (0 <= px) & (px < hdr.width) & (0 <= py) & (py < hdr.height)
        x, y = px[inside_roi], py[inside_roi]
        if not len(x):
            return frame, 0

        bad = np.zeros((hdr.height, hdr.width), dtype=bool)
        bad[y, x] = True
        dy8, dx8 = _OFFSETS_8.T
        ny = y[:, None] + dy8
        nx = x[:, None] + dx8
        inside = (0 <= ny) & (ny < hdr.height) & (0 <= nx) & (nx < hdr.width)
        ny = ny.clip(0, hdr.height - 1)
        nx = nx.clip(0, hdr.width - 1)
        valid8 = inside & ~bad[ny, nx]
        has_any = valid8.any(axis=1)
        pair_valid = valid8[:, _PAIR_LEFT] & valid8[:, _PAIR_RIGHT]

        native = np.frombuffer(frame.payload, dtype=np.uint8)
        samples = _read_pixels(native, hdr, ny, nx).astype(np.float64)
        eps = max(2.0, noise)
        left = samples[:, _PAIR_LEFT]
        right = samples[:, _PAIR_RIGHT]
        weights = np.where(pair_valid, _PAIR_DIST_W / np.square(np.abs(left - right) + eps), 0.0)
        w_sum = weights.sum(axis=1)

        fitted = np.empty(len(x), dtype=np.float64)
        has_pairs = w_sum > 0.0
        if has_pairs.any():
            fitted[has_pairs] = (weights[has_pairs] * 0.5 * (left[has_pairs] + right[has_pairs])).sum(axis=1) / w_sum[has_pairs]
        no_pairs = ~has_pairs
        if no_pairs.any():
            fb_w = np.where(valid8[no_pairs], _NEIGHBOR_DIST_W, 0.0)
            fb_sum = fb_w.sum(axis=1)
            ok_fb = fb_sum > 0.0
            fb_vals = np.zeros(int(no_pairs.sum()), dtype=np.float64)
            if ok_fb.any():
                fb_vals[ok_fb] = (samples[no_pairs][ok_fb] * fb_w[ok_fb]).sum(axis=1) / fb_sum[ok_fb]
            fitted[no_pairs] = fb_vals

        low = np.where(valid8[has_any], samples[has_any], float(hdr.max_value)).min(axis=1)
        high = np.where(valid8[has_any], samples[has_any], 0.0).max(axis=1)
        fitted[has_any] = np.clip(fitted[has_any], low, high)

        # A cluster can hide all immediate neighbors while leaving the second ring usable.
        ring_idx = np.flatnonzero(~has_any)
        if len(ring_idx):
            ry = y[ring_idx, None] + _RING2_OFFSETS[:, 0]
            rx = x[ring_idx, None] + _RING2_OFFSETS[:, 1]
            inside = (0 <= ry) & (ry < hdr.height) & (0 <= rx) & (rx < hdr.width)
            ry = ry.clip(0, hdr.height - 1)
            rx = rx.clip(0, hdr.width - 1)
            valid = inside & ~bad[ry, rx]
            counts = valid.sum(axis=1)
            usable = counts > 0
            if usable.any():
                ring_samples = _read_pixels(native, hdr, ry[usable], rx[usable])
                fitted[ring_idx[usable]] = np.where(valid[usable], ring_samples, 0).sum(axis=1) / counts[usable]
                has_any[ring_idx[usable]] = True

        fitted_u16 = np.rint(np.clip(fitted, 0.0, float(hdr.max_value))).astype(np.uint16)
        original = _read_pixels(native, hdr, y, x)
        min_delta = max(float(4 << (self.bit_depth - 10)), 1.5 * noise)
        apply_mask = has_any & ((original.astype(np.float64) - fitted_u16.astype(np.float64)) >= min_delta)
        if not apply_mask.any():
            return frame, 0
        corrected = native.copy()
        _write_pixels(corrected, hdr, y[apply_mask], x[apply_mask], fitted_u16[apply_mask])
        return FramePacket(hdr, corrected.tobytes(), frame.restore_warning), int(apply_mask.sum())
