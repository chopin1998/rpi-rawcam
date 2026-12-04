"""Dark-frame acquisition, physical dark-current modeling, and hot-pixel repair."""

from __future__ import annotations

import json
import math
import struct
from bisect import bisect_left
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .protocol import FLAG_LOSSLESS, FrameHeader, FramePacket, PixelFormat, unpack_to_u16
from .transport import ControlClient, grab_dark_shot, store_bad_pixel_map

DEFAULT_EXPOSURES = "250ms,500ms,1s,2.5s"
DEFAULT_GAINS = "0,6,12,24"
DEFAULT_FRAMES = 3

BPX4_HEADER = struct.Struct("<Iff")
BPX4_RECORD = struct.Struct("<HHff")

# 8-connected neighbors grouped as 4 opposite pairs: H, V, Diag \, Diag /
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
_RING2_OFFSETS = np.array([
    (dy, dx) for dy in range(-2, 3) for dx in range(-2, 3)
    if max(abs(dy), abs(dx)) == 2
], dtype=np.int64)


def camera_identity(status: dict, host: str, control_port: int) -> dict:
    serial = int(status.get("camera_serial", 0))
    return {
        "model": status["camera_model"], "serial": serial,
        "width": status["sensor_width"], "height": status["sensor_height"],
        "endpoint": None if serial else f"{host.lower()}:{control_port}",
    }


def gain_db_to_linear(gain_db: float) -> float:
    return math.pow(10.0, gain_db / 20.0)


def _spatial_median_8(img: np.ndarray) -> np.ndarray:
    """Fast 3x3 (8-neighbor, excluding center) spatial median using O(n) partition."""
    padded = np.pad(img, 1, mode="reflect")
    h, w = img.shape
    nb = np.empty((8, h, w), dtype=img.dtype)
    nb[0] = padded[1:-1, :-2]
    nb[1] = padded[1:-1, 2:]
    nb[2] = padded[:-2, 1:-1]
    nb[3] = padded[2:, 1:-1]
    nb[4] = padded[:-2, :-2]
    nb[5] = padded[2:, 2:]
    nb[6] = padded[:-2, 2:]
    nb[7] = padded[2:, :-2]
    part = np.partition(nb, (3, 4), axis=0)
    return (part[3].astype(np.float32) + part[4].astype(np.float32)) * 0.5


def analyze_dark_group(
    images: Sequence[np.ndarray], bit_depth: int,
) -> tuple[np.ndarray, np.ndarray, float, np.ndarray]:
    """Build a temporal-median Master Dark and detect hot pixels adaptively.

    Returns (master_dark, spatial_residual, robust_sigma, hot_mask).
    """
    if not images:
        raise ValueError("At least one dark frame is required")
    stack = np.stack([np.asarray(im, dtype=np.float32) for im in images], axis=0)
    master = np.median(stack, axis=0).astype(np.float32)

    max_val = float((1 << bit_depth) - 1)
    if float(np.median(master)) > max_val * 0.25:
        raise ValueError(
            "Dark frames appear too bright (median > 25% full scale) — "
            "verify that the lens or sensor is completely covered"
        )

    bg = _spatial_median_8(master)
    residual = master - bg
    center = float(np.median(residual))
    sigma = float(1.4826 * np.median(np.abs(residual - center)))
    sigma = max(sigma, 0.5)

    # Adaptive threshold: 10 sigma above master-dark noise (~6 sigma single-frame),
    # with a 1.5-gray-level (8-bit) floor (6 DN at 10-bit, 24 DN at 12-bit) to exclude
    # the normal CMOS warm-pixel tail that is invisible in real scenes.
    quant_floor = float(6 << (bit_depth - 10))
    threshold = max(quant_floor, 10.0 * sigma)
    hot_mask = (residual - center) > threshold

    # For N >= 3, also guard against a single extreme transient if N is small:
    # the temporal median already rejects 1 outlier in 3 frames and 2 in 5 frames.
    return master, residual - center, sigma, hot_mask


def fit_dark_current_model(
    group_results: dict[tuple[int, int], tuple[np.ndarray, np.ndarray, float, np.ndarray]],
    width: int,
    height: int,
    bit_depth: int,
) -> tuple[float, float, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Fit a 2-parameter physical pixel-defect model across (exposure, gain) groups:

      - Sensor noise: sigma(g_lin) = base_noise_dn + gain_noise_slope * g_lin
      - Defect excess: delta_dn(t, g_lin) = (offset_dn + rate_dn_per_s * t_sec) * g_lin
        * offset_dn: exposure-independent readout/source-follower offset (DN at G=1)
        * rate_dn_per_s: photodiode dark-current slope (DN/s at G=1)

    Returns (base_noise_dn, gain_noise_slope, x_u16, y_u16, offsets_f32, rates_f32)
    strictly sorted by y * width + x.
    """
    if not group_results:
        raise ValueError("No dark calibration groups available")

    max_val = float((1 << bit_depth) - 1)
    sat_limit = max_val * 0.92

    # 1. Fit sensor noise vs linear gain: sigma(g) = base + slope * g
    g_vals = []
    s_vals = []
    union_mask = np.zeros((height, width), dtype=bool)
    for (_exp_us, gain_x10), (_master, _res, sigma, mask) in group_results.items():
        g_vals.append(gain_db_to_linear(gain_x10 / 10.0))
        s_vals.append(sigma * 1.5)
        union_mask |= mask

    g_arr = np.asarray(g_vals, dtype=np.float64)
    s_arr = np.asarray(s_vals, dtype=np.float64)
    if np.ptp(g_arr) > 0.25:
        A = np.column_stack((np.ones_like(g_arr), g_arr))
        coef, *_ = np.linalg.lstsq(A, s_arr, rcond=None)
        base_noise = float(max(0.5, coef[0]))
        gain_slope = float(max(0.0, coef[1]))
    else:
        base_noise = float(max(0.5, np.median(s_arr)))
        gain_slope = 0.0

    cand_y, cand_x = np.nonzero(union_mask)
    if len(cand_x) == 0:
        return (
            base_noise, gain_slope,
            np.empty(0, dtype=np.uint16),
            np.empty(0, dtype=np.uint16),
            np.empty(0, dtype=np.float32),
            np.empty(0, dtype=np.float32),
        )

    # 2. Exact closed-form 2-variable non-negative weighted least squares (NNLS):
    #    fit y_k = res_k / G_k ~= offset + rate * t_k with offset >= 0, rate >= 0
    ordered_keys = sorted(
        group_results.keys(),
        key=lambda k: (k[0] / 1_000_000.0) * gain_db_to_linear(k[1] / 10.0),
    )
    M, N = len(ordered_keys), len(cand_x)
    T = np.zeros((M, 1), dtype=np.float64)
    Y = np.zeros((M, N), dtype=np.float64)
    W = np.zeros((M, N), dtype=np.float64)
    fallback_rates = np.full(N, np.nan, dtype=np.float64)

    for idx, key in enumerate(ordered_keys):
        exp_us, gain_x10 = key
        master, res, sigma, _mask = group_results[key]
        t_sec = exp_us / 1_000_000.0
        g_lin = gain_db_to_linear(gain_x10 / 10.0)
        scale = t_sec * g_lin
        if scale <= 0.0:
            continue
        T[idx, 0] = t_sec
        m_vals = master[cand_y, cand_x]
        r_vals = res[cand_y, cand_x]
        unsat = m_vals < sat_limit
        Y[idx] = r_vals / g_lin
        W[idx] = np.where(unsat, (g_lin / max(sigma, 0.5)) ** 2, 0.0)

        need_fb = np.isnan(fallback_rates) & (r_vals > 0.0)
        fallback_rates[need_fb] = r_vals[need_fb] / scale

    S0 = W.sum(axis=0)
    St = (W * T).sum(axis=0)
    Stt = (W * T * T).sum(axis=0)
    Sy = (W * Y).sum(axis=0)
    Sty = (W * T * Y).sum(axis=0)
    det = S0 * Stt - St * St

    offsets = np.zeros(N, dtype=np.float64)
    rates = np.zeros(N, dtype=np.float64)

    has_2t = det > 1e-9 * S0 * S0
    b0 = np.where(has_2t, (Stt * Sy - St * Sty) / np.where(has_2t, det, 1.0), -1.0)
    r0 = np.where(has_2t, (S0 * Sty - St * Sy) / np.where(has_2t, det, 1.0), -1.0)

    both_ok = has_2t & (b0 >= 0.0) & (r0 >= 0.0)
    offsets[both_ok] = b0[both_ok]
    rates[both_ok] = r0[both_ok]

    rem = ~both_ok & (S0 > 0.0)
    if rem.any():
        r_only = np.maximum(0.0, Sty[rem] / np.maximum(Stt[rem], 1e-12))
        b_only = np.maximum(0.0, Sy[rem] / np.maximum(S0[rem], 1e-12))
        err_r = (W[:, rem] * np.square(Y[:, rem] - T * r_only[None, :])).sum(axis=0)
        err_b = (W[:, rem] * np.square(Y[:, rem] - b_only[None, :])).sum(axis=0)
        # Only attribute to pure readout offset when >=2 distinct exposures confirm flat slope
        can_b = has_2t[rem] & (err_b < err_r)
        offsets[rem] = np.where(can_b, b_only, 0.0)
        rates[rem] = np.where(can_b, 0.0, r_only)

    always_sat = (S0 <= 0.0) & ~np.isnan(fallback_rates)
    if always_sat.any():
        rates[always_sat] = fallback_rates[always_sat]

    # Prune single-group noise blips whose fitted strength is negligible even at long exp / high gain
    max_t = max(2.5, float(T.max()))
    min_strength = 0.5 * float(1 << (bit_depth - 10))
    keep = (
        np.isfinite(offsets) & np.isfinite(rates)
        & ((offsets > 0.0) | (rates > 0.0))
        & ((offsets + max_t * rates) >= min_strength)
    )
    cand_x = cand_x[keep]
    cand_y = cand_y[keep]
    offsets = offsets[keep]
    rates = rates[keep]

    order = np.argsort(cand_y.astype(np.int64) * width + cand_x.astype(np.int64))
    return (
        base_noise,
        gain_slope,
        cand_x[order].astype(np.uint16),
        cand_y[order].astype(np.uint16),
        offsets[order].astype(np.float32),
        rates[order].astype(np.float32),
    )


def encode_bpx4(
    base_noise_dn: float, gain_noise_slope: float,
    x: np.ndarray, y: np.ndarray, offsets: np.ndarray, rates: np.ndarray,
) -> bytes:
    """Encode 2-parameter defect map into BPX4 payload bytes (without 4-byte magic)."""
    count = len(x)
    buf = bytearray(BPX4_HEADER.size + count * BPX4_RECORD.size)
    BPX4_HEADER.pack_into(buf, 0, count, float(base_noise_dn), float(gain_noise_slope))
    if count:
        rec_dtype = np.dtype([("x", "<u2"), ("y", "<u2"), ("offset", "<f4"), ("rate", "<f4")])
        arr = np.empty(count, dtype=rec_dtype)
        arr["x"] = x
        arr["y"] = y
        arr["offset"] = offsets
        arr["rate"] = rates
        buf[BPX4_HEADER.size:] = arr.tobytes()
    return bytes(buf)


def map_json(
    identity: dict, bit_depth: int,
    base_noise_dn: float, gain_noise_slope: float,
    x: np.ndarray, y: np.ndarray, offsets: np.ndarray, rates: np.ndarray,
) -> dict:
    return {
        "version": 4,
        "camera": identity,
        "bit_depth": bit_depth,
        "base_noise_dn": round(float(base_noise_dn), 4),
        "gain_noise_slope": round(float(gain_noise_slope), 4),
        "pixels": [
            [int(px), int(py), round(float(b), 3), round(float(r), 3)]
            for px, py, b, r in zip(x, y, offsets, rates)
        ],
    }


def _unpack_raw_file(path: Path, pixel_format: PixelFormat, width: int, height: int, stride: int, bit_depth: int) -> np.ndarray:
    payload = path.read_bytes()
    hdr = FrameHeader(
        b"RAWC", 1, pixel_format, FLAG_LOSSLESS,
        width, height, stride, len(payload),
        0, 0, 0, 0, 0, bit_depth, 0, 0, 0,
    )
    return unpack_to_u16(FramePacket(hdr, payload))


def rebuild_from_dark_dir(dark_dir: Path, *, write_json: bool = True) -> tuple[BadPixelMap, Path]:
    """Offline-rebuild a v3 physical dark-current BadPixelMap from an existing dark capture directory."""
    meta = json.loads((dark_dir / "capture.json").read_text(encoding="utf-8"))
    identity = meta["camera"]
    width, height = int(identity["width"]), int(identity["height"])
    bit_depth = int(meta["bit_depth"])

    grouped_files: dict[tuple[int, int], list[tuple[Path, PixelFormat, int]]] = {}
    frames_log = dark_dir / "frames.jsonl"
    if frames_log.exists():
        for line in frames_log.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            rec = json.loads(line)
            exp_us = int(rec.get("actual_exposure_us") or rec["requested_exposure_us"])
            gain_x10 = round(float(rec.get("actual_gain_db", rec["requested_gain_db"])) * 10)
            pfmt = PixelFormat[rec["pixel_format"]]
            stride = int(rec["stride"])
            grouped_files.setdefault((exp_us, gain_x10), []).append((dark_dir / rec["file"], pfmt, stride))
    else:
        raise FileNotFoundError(f"Missing frames.jsonl in {dark_dir}")

    group_results = {}
    for key, entries in sorted(grouped_files.items()):
        images = [
            _unpack_raw_file(p, pfmt, width, height, stride, bit_depth)
            for p, pfmt, stride in entries if p.exists()
        ]
        if images:
            group_results[key] = analyze_dark_group(images, bit_depth)

    base_noise, gain_slope, x, y, offsets, rates = fit_dark_current_model(group_results, width, height, bit_depth)
    table = BadPixelMap.from_model(identity, bit_depth, base_noise, gain_slope, x, y, offsets, rates)
    out_path = dark_dir / "bad-pixels.json"
    if write_json:
        out_path.write_text(
            json.dumps(map_json(identity, bit_depth, base_noise, gain_slope, x, y, offsets, rates), separators=(",", ":")) + "\n",
            encoding="utf-8",
        )
    return table, out_path


def capture_dark_series(
    host: str, control_port: int, snap_port: int,
    exposures: Sequence[int], gains: Sequence[float], count: int, *,
    output: Path | None = None,
    archive: bool = True, timeout: float = 5.0,
    progress: Callable[[int, int], None] = lambda done, total: None,
    cancelled: Callable[[], bool] = lambda: False,
) -> tuple[BadPixelMap, Path | None]:
    """Capture dark frames (archived on SoC by default), fit v3 dark-current model, and upload to SoC."""
    client = ControlClient()
    try:
        status = client.connect(host, control_port, timeout, read_timeout=timeout)
    finally:
        client.close()

    identity = camera_identity(status, host, control_port)
    width, height = identity["width"], identity["height"]
    bit_depth = status["bit_depth"]
    if status.get("sensor_type") != "mono":
        raise ValueError("Dark hot-pixel calibration requires a monochrome camera")
    if (status["roi_x"], status["roi_y"], status["width"], status["height"]) != (0, 0, width, height):
        raise ValueError("Select the full sensor ROI before starting dark capture")
    step = status.get("analog_gain_step_x10", 0)
    if not step:
        raise ValueError("This server does not report a verified analogue gain range for dark capture")
    if not exposures or not gains or not 3 <= count <= 9 or count % 2 == 0:
        raise ValueError("Provide exposures, gains and 3, 5, 7 or 9 frames per setting")
    if len(set(exposures)) != len(exposures) or len(set(gains)) != len(gains):
        raise ValueError("Dark exposures and gains must be distinct")
    for exposure in exposures:
        if not status["min_exposure_us"] <= exposure <= status["max_exposure_us"]:
            raise ValueError(f"Exposure {exposure} µs is outside the camera's supported range")
    for gain in gains:
        gain_x10 = round(gain * 10)
        if (abs(gain * 10 - gain_x10) > 0.001 or gain_x10 % step or
                not 0 <= gain_x10 <= min(status["analog_gain_max_x10"], round(status["max_gain_db"] * 10))):
            raise ValueError(f"Gain {gain:g} dB is outside the analogue range or step ({step / 10:g} dB)")

    can_store_server = bool(
        status.get("bad_pixel_map_storage")
        and status.get("bad_pixel_map_version") == 4
        and identity["serial"]
    )
    if output is None and not can_store_server:
        raise ValueError(
            "SoC bad-pixel storage requires a camera serial number and a v4 server; "
            "specify a local output directory (-o) instead"
        )
    archive = archive and bool(status.get("dark_archive_available"))
    if output is None and not archive:
        raise ValueError("Cannot skip SoC dark archive when no local output directory is set")
    log = None
    if output is not None:
        output.mkdir(parents=True, exist_ok=False)
        metadata = {
            "camera": identity, "bit_depth": bit_depth, "exposures_us": list(exposures),
            "analogue_gains_db": list(gains), "frames_per_setting": count,
            "archive_requested": archive,
        }
        (output / "capture.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        log = (output / "frames.jsonl").open("w", encoding="utf-8")

    group_results = {}
    done, total = 0, len(exposures) * len(gains) * count
    progress(done, total)
    try:
        for exposure in exposures:
            for gain in gains:
                images = []
                for index in range(1, count + 1):
                    if cancelled():
                        raise RuntimeError("Dark capture cancelled.")
                    frame = grab_dark_shot(
                        host, snap_port, exposure, gain, identity["serial"], bit_depth,
                        archive=archive, timeout=timeout,
                    )
                    hdr = frame.header
                    if (not hdr.is_lossless or hdr.bit_depth != bit_depth or
                            (hdr.roi_x, hdr.roi_y, hdr.width, hdr.height) != (0, 0, width, height) or
                            hdr.stride * height != len(frame.payload) or
                            abs(hdr.exposure_us - exposure) > max(100, exposure // 100) or
                            hdr.gain_db_x10 != round(gain * 10)):
                        raise ValueError("Dark frame does not match the requested sensor format, exposure or gain")
                    image = unpack_to_u16(frame)
                    images.append(image)
                    if output is not None and log is not None:
                        name = f"{exposure}us_{round(gain * 10):03}dBx10_{index:02}.raw"
                        temp = output / (name + ".part")
                        temp.write_bytes(frame.payload)
                        temp.rename(output / name)
                        log.write(json.dumps({
                            "file": name, "requested_exposure_us": exposure, "requested_gain_db": gain,
                            "actual_exposure_us": hdr.exposure_us, "actual_gain_db": hdr.gain_db_x10 / 10,
                            "fps": hdr.fps_x100 / 100, "pixel_format": hdr.pixel_format.name,
                            "width": hdr.width, "height": hdr.height, "stride": hdr.stride,
                            "frame_seq": hdr.frame_seq, "timestamp_ns": hdr.timestamp_ns,
                            "mean_dn": float(np.mean(image)),
                            "median_dn": float(np.median(image)),
                            "warning": frame.restore_warning,
                        }) + "\n")
                        log.flush()
                    done += 1
                    progress(done, total)
                    if frame.restore_warning:
                        raise RuntimeError(frame.restore_warning)
                group_results[exposure, round(gain * 10)] = analyze_dark_group(images, bit_depth)
    finally:
        if log is not None:
            log.close()

    base_noise, gain_slope, x, y, offsets, rates = fit_dark_current_model(group_results, width, height, bit_depth)
    table = BadPixelMap.from_model(identity, bit_depth, base_noise, gain_slope, x, y, offsets, rates)

    saved_path: Path | None = None
    if output is not None:
        saved_path = output / "bad-pixels.json"
        saved_path.write_text(
            json.dumps(map_json(identity, bit_depth, base_noise, gain_slope, x, y, offsets, rates), separators=(",", ":")) + "\n",
            encoding="utf-8",
        )

    if can_store_server:
        try:
            store_bad_pixel_map(
                host, snap_port, identity["serial"], bit_depth,
                table.to_bpx4(), timeout=timeout,
            )
        except (OSError, RuntimeError, ValueError) as exc:
            where = f" Local map saved at {saved_path}." if saved_path else ""
            raise RuntimeError(f"Server upload failed: {exc}.{where}") from exc
    return table, saved_path


@dataclass(frozen=True)
class PixelRepairs:
    x: np.ndarray
    y: np.ndarray
    original: np.ndarray
    fitted: np.ndarray
    offsets: np.ndarray
    rates: np.ndarray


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
    # Bad pixels in the same MIPI group share the low-bits packing byte.
    np.bitwise_and.at(corrected, offset + group, ~((mask << shift).astype(np.uint8)))
    np.bitwise_or.at(corrected, offset + group, ((fitted & mask) << shift).astype(np.uint8))


class BadPixelMap:
    """Two-parameter physical pixel-defect map with 8-neighbor gradient-adaptive repair."""

    def __init__(self, path: Path, identity: dict) -> None:
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or data.get("camera") != identity:
            raise ValueError("Bad-pixel map belongs to a different camera")
        if data.get("version") != 4 or not isinstance(data.get("pixels"), list):
            raise ValueError("Unsupported bad-pixel map version (expected v4). Rebuild from dark frames.")
        base_noise = float(data.get("base_noise_dn", 0.0))
        gain_slope = float(data.get("gain_noise_slope", -1.0))
        pixels = data["pixels"]
        if pixels:
            x = np.array([int(p[0]) for p in pixels], dtype=np.int64)
            y = np.array([int(p[1]) for p in pixels], dtype=np.int64)
            offsets = np.array([float(p[2]) for p in pixels], dtype=np.float32)
            rates = np.array([float(p[3]) for p in pixels], dtype=np.float32)
        else:
            x = np.empty(0, dtype=np.int64)
            y = np.empty(0, dtype=np.int64)
            offsets = np.empty(0, dtype=np.float32)
            rates = np.empty(0, dtype=np.float32)
        self._initialize(identity, int(data.get("bit_depth", 0)), base_noise, gain_slope, x, y, offsets, rates)

    @classmethod
    def from_model(
        cls, identity: dict, bit_depth: int,
        base_noise_dn: float, gain_noise_slope: float,
        x: np.ndarray, y: np.ndarray, offsets: np.ndarray, rates: np.ndarray,
    ) -> BadPixelMap:
        inst = cls.__new__(cls)
        inst._initialize(
            identity, bit_depth, base_noise_dn, gain_noise_slope,
            np.asarray(x, dtype=np.int64),
            np.asarray(y, dtype=np.int64),
            np.asarray(offsets, dtype=np.float32),
            np.asarray(rates, dtype=np.float32),
        )
        return inst

    @classmethod
    def from_server(cls, data: bytes, identity: dict, bit_depth: int) -> BadPixelMap:
        if len(data) < BPX4_HEADER.size or (len(data) - BPX4_HEADER.size) % BPX4_RECORD.size != 0:
            raise ValueError("Invalid BPX4 bad-pixel map size")
        count, base_noise, gain_slope = BPX4_HEADER.unpack_from(data, 0)
        if count * BPX4_RECORD.size != len(data) - BPX4_HEADER.size:
            raise ValueError("Truncated BPX4 bad-pixel map")
        if count:
            rec_dtype = np.dtype([("x", "<u2"), ("y", "<u2"), ("offset", "<f4"), ("rate", "<f4")])
            recs = np.frombuffer(data, dtype=rec_dtype, count=count, offset=BPX4_HEADER.size)
            x = recs["x"].astype(np.int64)
            y = recs["y"].astype(np.int64)
            offsets = recs["offset"].astype(np.float32)
            rates = recs["rate"].astype(np.float32)
        else:
            x = np.empty(0, dtype=np.int64)
            y = np.empty(0, dtype=np.int64)
            offsets = np.empty(0, dtype=np.float32)
            rates = np.empty(0, dtype=np.float32)
        return cls.from_model(identity, bit_depth, base_noise, gain_slope, x, y, offsets, rates)

    def _initialize(
        self, identity: dict, bit_depth: int,
        base_noise_dn: float, gain_noise_slope: float,
        x: np.ndarray, y: np.ndarray, offsets: np.ndarray, rates: np.ndarray,
    ) -> None:
        if bit_depth not in (10, 12):
            raise ValueError("Unsupported bit depth in bad-pixel map")
        if not (math.isfinite(base_noise_dn) and base_noise_dn > 0.0 and
                math.isfinite(gain_noise_slope) and gain_noise_slope >= 0.0):
            raise ValueError("Invalid noise parameters in bad-pixel map")
        self.bit_depth = bit_depth
        self.base_noise_dn = float(base_noise_dn)
        self.gain_noise_slope = float(gain_noise_slope)
        self._width = int(identity["width"])
        self._height = int(identity["height"])

        if len(x):
            if ((x < 0) | (x >= self._width) | (y < 0) | (y >= self._height)).any():
                raise ValueError("Bad-pixel coordinate outside sensor bounds")
            if (~np.isfinite(offsets) | (offsets < 0.0) | ~np.isfinite(rates) | (rates < 0.0) |
                    ((offsets <= 0.0) & (rates <= 0.0))).any():
                raise ValueError("Invalid defect parameters in bad-pixel map")
            row_order = np.argsort(y * self._width + x)
            self._sensor_x = x[row_order].astype(np.int64)
            self._sensor_y = y[row_order].astype(np.int64)
            self._offsets = offsets[row_order].astype(np.float32)
            self._rates = rates[row_order].astype(np.float32)
        else:
            self._sensor_x = np.empty(0, dtype=np.int64)
            self._sensor_y = np.empty(0, dtype=np.int64)
            self._offsets = np.empty(0, dtype=np.float32)
            self._rates = np.empty(0, dtype=np.float32)

        self.pixel_count = len(self._sensor_x)
        self._prepared_key: tuple[tuple[int, int, int, int], bytes] | None = None

    def to_bpx4(self) -> bytes:
        return encode_bpx4(
            self.base_noise_dn, self.gain_noise_slope,
            self._sensor_x.astype(np.uint16),
            self._sensor_y.astype(np.uint16),
            self._offsets,
            self._rates,
        )

    def frame_noise_dn(self, hdr: FrameHeader) -> float:
        g_lin = gain_db_to_linear(hdr.gain_db_x10 / 10.0)
        return self.base_noise_dn + self.gain_noise_slope * g_lin

    def active_indices(self, hdr: FrameHeader) -> np.ndarray:
        """Return indices of defect pixels whose predicted excess >= threshold at (exp, gain)."""
        if not self.pixel_count:
            return np.empty(0, dtype=np.int64)
        t_sec = max(hdr.exposure_us, 1) / 1_000_000.0
        g_lin = gain_db_to_linear(hdr.gain_db_x10 / 10.0)
        noise = self.base_noise_dn + self.gain_noise_slope * g_lin
        thresh_dn = max(float(12 << (self.bit_depth - 10)), 7.5 * noise)
        pred_dn = (self._offsets + self._rates * t_sec) * g_lin
        return np.flatnonzero(pred_dn >= thresh_dn)

    def _prepare(self, hdr: FrameHeader, idx: np.ndarray) -> None:
        roi = (hdr.roi_x, hdr.roi_y, hdr.width, hdr.height)
        key = (roi, idx.tobytes())
        if key == self._prepared_key:
            return
        x0, y0, width, height = roi
        if x0 + width > self._width or y0 + height > self._height:
            raise ValueError("Frame ROI lies outside the bad-pixel map")

        px = self._sensor_x[idx] - x0
        py = self._sensor_y[idx] - y0
        po = self._offsets[idx]
        pr = self._rates[idx]
        inside_roi = (0 <= px) & (px < width) & (0 <= py) & (py < height)
        x = px[inside_roi]
        y = py[inside_roi]
        offsets = po[inside_roi]
        rates = pr[inside_roi]

        bad = np.zeros((height, width), dtype=bool)
        bad[y, x] = True

        dy8, dx8 = _OFFSETS_8.T
        ny = y[:, None] + dy8
        nx = x[:, None] + dx8
        inside = (0 <= ny) & (ny < height) & (0 <= nx) & (nx < width)
        ny = ny.clip(0, height - 1)
        nx = nx.clip(0, width - 1)
        valid8 = inside & ~bad[ny, nx]

        pair_valid = valid8[:, _PAIR_LEFT] & valid8[:, _PAIR_RIGHT]

        need_ring2 = np.flatnonzero(~valid8.any(axis=1))
        if len(need_ring2):
            ry_fb = y[need_ring2][:, None] + _RING2_OFFSETS[:, 0]
            rx_fb = x[need_ring2][:, None] + _RING2_OFFSETS[:, 1]
            in_fb = (0 <= ry_fb) & (ry_fb < height) & (0 <= rx_fb) & (rx_fb < width)
            ry_fb = ry_fb.clip(0, height - 1)
            rx_fb = rx_fb.clip(0, width - 1)
            val_fb = in_fb & ~bad[ry_fb, rx_fb]
            self._ring2_idx = need_ring2
            self._ring2_x = rx_fb
            self._ring2_y = ry_fb
            self._ring2_valid = val_fb
        else:
            self._ring2_idx = np.empty(0, dtype=np.int64)

        self._x = x
        self._y = y
        self._active_offsets = offsets
        self._active_rates = rates
        self._nx8 = nx
        self._ny8 = ny
        self._valid8 = valid8
        self._pair_valid = pair_valid
        self._prepared_key = key

    def correct(self, frame: FramePacket, *, apply: bool = True) -> tuple[FramePacket, PixelRepairs | None]:
        hdr = frame.header
        raw_formats = (PixelFormat.Y10P, PixelFormat.Y12P, PixelFormat.Y10, PixelFormat.Y12)
        if not hdr.is_lossless or hdr.bit_depth != self.bit_depth or hdr.pixel_format not in raw_formats:
            return frame, None
        idx = self.active_indices(hdr)
        if not len(idx):
            return frame, None
        self._prepare(hdr, idx)
        x, y = self._x, self._y
        if not len(x):
            return frame, None

        native = np.frombuffer(frame.payload, dtype=np.uint8)
        samples = _read_pixels(native, hdr, self._ny8, self._nx8).astype(np.float64)
        noise = self.frame_noise_dn(hdr)
        eps = max(2.0, noise)

        # Gradient-adaptive 4-direction symmetric pair interpolation:
        # - Flat regions: all 4 pairs contribute smoothly (~8-neighbor weighted mean).
        # - Sharp edges: weight concentrates on the lowest-gradient direction along the edge.
        left = samples[:, _PAIR_LEFT]
        right = samples[:, _PAIR_RIGHT]
        grad = np.abs(left - right)
        pair_mean = 0.5 * (left + right)
        weights = np.where(self._pair_valid, _PAIR_DIST_W / np.square(grad + eps), 0.0)
        w_sum = weights.sum(axis=1)

        fitted = np.empty(len(x), dtype=np.float64)
        has_pairs = w_sum > 0.0
        if has_pairs.any():
            fitted[has_pairs] = (weights[has_pairs] * pair_mean[has_pairs]).sum(axis=1) / w_sum[has_pairs]

        # Fallback for border/cluster pixels without opposite valid pairs: inverse-distance 8-neighbor mean
        no_pairs = ~has_pairs
        if no_pairs.any():
            fb_w = np.where(self._valid8[no_pairs], _NEIGHBOR_DIST_W, 0.0)
            fb_sum = fb_w.sum(axis=1)
            ok_fb = fb_sum > 0.0
            fb_vals = np.zeros(int(no_pairs.sum()), dtype=np.float64)
            if ok_fb.any():
                fb_vals[ok_fb] = (samples[no_pairs][ok_fb] * fb_w[ok_fb]).sum(axis=1) / fb_sum[ok_fb]
            fitted[no_pairs] = fb_vals

        # Strict local min/max clamp from valid 8-neighbors (no overshoot)
        has_any8 = self._valid8.any(axis=1)
        if has_any8.any():
            low = np.where(self._valid8[has_any8], samples[has_any8], float(hdr.max_value)).min(axis=1)
            high = np.where(self._valid8[has_any8], samples[has_any8], 0.0).max(axis=1)
            fitted[has_any8] = np.clip(fitted[has_any8], low, high)

        # Track which pixels actually have at least one valid neighbor (in 3x3 or 5x5)
        has_valid_nb = has_any8.copy()

        # Rare 5x5 outer-ring fallback when all 8 immediate neighbors are bad/out-of-bounds
        if len(self._ring2_idx):
            s2 = _read_pixels(native, hdr, self._ring2_y, self._ring2_x).astype(np.float64)
            v2 = self._ring2_valid
            c2 = v2.sum(axis=1)
            ok2 = c2 > 0
            if ok2.any():
                fitted[self._ring2_idx[ok2]] = np.where(v2[ok2], s2[ok2], 0.0).sum(axis=1) / c2[ok2]
                has_valid_nb[self._ring2_idx[ok2]] = True

        fitted_u16 = np.rint(np.clip(fitted, 0.0, float(hdr.max_value))).astype(np.uint16)
        original = _read_pixels(native, hdr, y, x)

        # Hot pixels only add positive dark current; skip sites without valid neighbors or where
        # the actual frame is already at/below neighbors (e.g. saturated highlights). Using a gentle
        # 1.5*noise floor avoids frame-to-frame marker/repair flickering at high gain.
        min_delta = max(float(4 << (self.bit_depth - 10)), 1.5 * noise)
        apply_mask = has_valid_nb & ((original.astype(np.float64) - fitted_u16.astype(np.float64)) >= min_delta)
        if not apply_mask.any():
            return frame, None

        ax = x[apply_mask]
        ay = y[apply_mask]
        aorig = original[apply_mask]
        afit = fitted_u16[apply_mask]
        aoff = self._active_offsets[apply_mask]
        arates = self._active_rates[apply_mask]
        repairs = PixelRepairs(ax, ay, aorig, afit, aoff, arates)
        if not apply:
            return frame, repairs

        corrected = native.copy()
        _write_pixels(corrected, hdr, ay, ax, afit)
        return FramePacket(hdr, corrected.tobytes(), frame.restore_warning), repairs

    def apply(self, frame: FramePacket) -> FramePacket:
        return self.correct(frame)[0]
