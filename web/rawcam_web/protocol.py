"""Wire protocol helpers, lossless RAW unpackers, and image encoders for rawcam-web."""

from __future__ import annotations

import io
import json
import socket
import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

import numpy as np
from PIL import Image

FRAME_MAGIC = b"RAWC"
HEADER_STRUCT = struct.Struct("<4sHHIIIIIIQQIIHHHH")
assert HEADER_STRUCT.size == 64


class PixelFormat(IntEnum):
    Y16_BE = 8      # RP1-CFE pass-through, high byte first
    Y10P = 1
    Y12P = 2
    Y10 = 3
    Y12 = 4
    Y8_PREVIEW = 5
    H264 = 6
    MJPEG = 7


FLAG_LOSSLESS = 1 << 0
FLAG_HDR = 1 << 4
FLAG_CCMP = 1 << 5
FLAG_BINNING = 1 << 6
FLAG_PREVIEW = 1 << 1
FLAG_KEYFRAME = 1 << 2
FLAG_RESTORE_WARNING = 1 << 3


@dataclass(slots=True)
class FrameHeader:
    magic: bytes
    version: int
    pixel_format: PixelFormat
    flags: int
    width: int
    height: int
    stride: int
    payload_size: int
    exposure_us: int
    frame_seq: int
    timestamp_ns: int
    gain_db_x10: int
    fps_x100: int
    bit_depth: int
    roi_x: int
    roi_y: int
    reserved1: int

    @property
    def is_lossless(self) -> bool:
        return bool(self.flags & FLAG_LOSSLESS)

    @property
    def max_value(self) -> int:
        if self.pixel_format in (PixelFormat.Y8_PREVIEW, PixelFormat.H264, PixelFormat.MJPEG):
            return 255
        return (1 << self.bit_depth) - 1

    @classmethod
    def unpack(cls, buf: bytes | memoryview) -> FrameHeader:
        fields = HEADER_STRUCT.unpack(buf)
        if fields[0] != FRAME_MAGIC:
            raise ValueError(f"Invalid frame magic: {fields[0]!r}")
        return cls(
            magic=fields[0],
            version=fields[1],
            pixel_format=PixelFormat(fields[2]),
            flags=fields[3],
            width=fields[4],
            height=fields[5],
            stride=fields[6],
            payload_size=fields[7],
            exposure_us=fields[8],
            frame_seq=fields[9],
            timestamp_ns=fields[10],
            gain_db_x10=fields[11],
            fps_x100=fields[12],
            bit_depth=fields[13],
            roi_x=fields[14],
            roi_y=fields[15],
            reserved1=fields[16],
        )


@dataclass(slots=True)
class FramePacket:
    header: FrameHeader
    payload: bytes
    restore_warning: str = ""


def recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        chunk = sock.recv_into(view[got:], n - got)
        if chunk == 0:
            raise ConnectionError("Connection closed by rawcamd")
        got += chunk
    return bytes(buf)


def send_control_cmd(host: str, port: int, payload: dict[str, Any], timeout: float = 5.0) -> dict[str, Any]:
    data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(timeout)
        sock.sendall(data)
        with sock.makefile("rb") as reader:
            line = reader.readline()
    if not line:
        raise ConnectionError("Control server closed connection")
    resp = json.loads(line.decode("utf-8"))
    if not resp.get("ok", False):
        raise RuntimeError(resp.get("error", "Camera control error"))
    return resp["status"]


def _read_status_line(sock: socket.socket) -> str:
    with sock.makefile("rb") as reader:
        line = reader.readline(512)
    if not line.endswith(b"\n") or not line.strip():
        raise ValueError("Incomplete status message from rawcamd")
    return line.decode("utf-8", errors="replace").strip()


def grab_raw_frame(
    host: str,
    snap_port: int,
    *,
    exposure_us: int | None = None,
    gain_db: float | None = None,
    timeout: float = 5.0,
) -> FramePacket:
    """Grab either an instant 10/12-bit lossless snap or a parameterized single shot."""
    if exposure_us is None and gain_db is None:
        req: dict[str, Any] = {"cmd": "snap"}
        read_timeout = max(timeout, 5.0)
    else:
        req = {"cmd": "long_shot"}
        if exposure_us is not None:
            req["exposure_us"] = int(exposure_us)
        if gain_db is not None:
            req["gain_db"] = float(gain_db)
        exp_s = (exposure_us or 500_000) / 1_000_000.0
        read_timeout = 2.0 * exp_s + max(timeout, 6.0)

    raw_req = (json.dumps(req, separators=(",", ":")) + "\n").encode("utf-8")
    with socket.create_connection((host, snap_port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(read_timeout)
        sock.sendall(raw_req)
        prefix = recv_exact(sock, 4)
        if prefix == b"ERR ":
            raise RuntimeError(_read_status_line(sock))
        hdr_bytes = prefix + recv_exact(sock, HEADER_STRUCT.size - 4)
        hdr = FrameHeader.unpack(hdr_bytes)
        if hdr.payload_size <= 0 or hdr.payload_size > 32 * 1024 * 1024:
            raise ValueError(f"Invalid payload_size: {hdr.payload_size}")
        payload = recv_exact(sock, hdr.payload_size)
        warning = ""
        if hdr.flags & FLAG_RESTORE_WARNING:
            try:
                warning = _read_status_line(sock)
            except (OSError, ValueError):
                warning = "Live settings or stream could not be restored"
        return FramePacket(header=hdr, payload=payload, restore_warning=warning)


def unpack_to_u16(frame: FramePacket) -> np.ndarray:
    h = frame.header.height
    w = frame.header.width
    stride = frame.header.stride
    fmt = frame.header.pixel_format
    raw = np.frombuffer(frame.payload, dtype=np.uint8)
    rows = raw[: h * stride].reshape(h, stride)

    if fmt == PixelFormat.Y12P:
        pairs = w // 2
        packed = rows[:, : pairs * 3].reshape(h, pairs, 3).astype(np.uint16)
        out = np.empty((h, pairs * 2), dtype=np.uint16)
        out[:, 0::2] = (packed[:, :, 0] << 4) | (packed[:, :, 2] & 0x0F)
        out[:, 1::2] = (packed[:, :, 1] << 4) | (packed[:, :, 2] >> 4)
        return out

    if fmt == PixelFormat.Y10P:
        quads = w // 4
        packed = rows[:, : quads * 5].reshape(h, quads, 5).astype(np.uint16)
        out = np.empty((h, quads * 4), dtype=np.uint16)
        b4 = packed[:, :, 4]
        out[:, 0::4] = (packed[:, :, 0] << 2) | (b4 & 0x03)
        out[:, 1::4] = (packed[:, :, 1] << 2) | ((b4 >> 2) & 0x03)
        out[:, 2::4] = (packed[:, :, 2] << 2) | ((b4 >> 4) & 0x03)
        out[:, 3::4] = (packed[:, :, 3] << 2) | ((b4 >> 6) & 0x03)
        return out

    if fmt == PixelFormat.Y16_BE:
        return rows[:, : w * 2].view(">u2").astype(np.uint16)

    if fmt in (PixelFormat.Y10, PixelFormat.Y12):
        return rows[:, : w * 2].view('<u2').copy()

    if fmt == PixelFormat.Y8_PREVIEW:
        return rows[:, :w].astype(np.uint16)

    raise ValueError(f"Unsupported pixel format for unpack: {fmt}")


def encode_lossless_bytes(frame: FramePacket, fmt: str) -> tuple[bytes, str, str]:
    """Return (file_bytes, content_type, extension) for png / tiff / raw."""
    fmt = fmt.lower()
    if fmt == "raw":
        return frame.payload, "application/octet-stream", "raw"

    arr = unpack_to_u16(frame)
    img = Image.fromarray(arr.astype(np.uint8), mode="L") if frame.header.pixel_format == PixelFormat.Y8_PREVIEW else Image.fromarray(arr)
    bio = io.BytesIO()
    if fmt in ("tif", "tiff"):
        img.save(bio, format="TIFF")
        return bio.getvalue(), "image/tiff", "tiff"
    img.save(bio, format="PNG")
    return bio.getvalue(), "image/png", "png"


def encode_preview_jpeg(arr_u16: np.ndarray, bit_depth: int = 12, auto_stretch: bool = True, quality: int = 88) -> bytes:
    """Create an 8-bit JPEG preview from a 10/12-bit uint16 array."""
    if auto_stretch:
        sub = arr_u16[::4, ::4]
        lo, hi = np.percentile(sub, [0.5, 99.5])
        if hi <= lo:
            hi = lo + 1.0
        scaled = np.clip((arr_u16.astype(np.float32) - float(lo)) * (255.0 / float(hi - lo)), 0, 255).astype(np.uint8)
    else:
        shift = max(0, bit_depth - 8)
        scaled = np.clip(arr_u16 >> shift, 0, 255).astype(np.uint8)
    bio = io.BytesIO()
    Image.fromarray(scaled, mode="L").save(bio, format="JPEG", quality=quality)
    return bio.getvalue()
