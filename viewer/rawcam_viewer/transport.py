"""Socket clients shared by the desktop viewer and command-line interface."""

from __future__ import annotations

import json
import socket
import struct
import threading
from typing import Any

from .protocol import FLAG_RESTORE_WARNING, FrameHeader, FramePacket, HEADER_STRUCT


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        try:
            chunk = sock.recv_into(view[got:], n - got)
        except socket.timeout as exc:
            if got:
                raise ConnectionError("Timed out receiving a partial frame") from exc
            raise
        if chunk == 0:
            raise ConnectionError("Connection closed by server")
        got += chunk
    return bytes(buf)


def grab_lossless_snapshot(host: str, port: int = 5602, timeout: float = 5.0) -> FramePacket:
    """Connect to RPi snapshot port (5602) and fetch one genuine 10/12-bit lossless RAW frame."""
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(timeout)
        sock.sendall(b'{"cmd":"snap"}\n')
        prefix = _recv_exact(sock, 4)
        if prefix == b"ERR ":
            raise RuntimeError(_read_shot_message(sock))
        hdr_bytes = prefix + _recv_exact(sock, HEADER_STRUCT.size - len(prefix))
        hdr = FrameHeader.unpack(hdr_bytes)
        if hdr.payload_size <= 0 or hdr.payload_size > 32 * 1024 * 1024:
            raise ValueError(f"Invalid snapshot payload_size: {hdr.payload_size}")
        payload = _recv_exact(sock, hdr.payload_size)
        return FramePacket(header=hdr, payload=payload)


def grab_long_shot(
    host: str, exposure_us: int, gain_db: float | None, port: int = 5602, *, timeout: float = 5.0,
) -> FramePacket:
    """Request a dedicated long-exposure (>500ms) single-shot 10/12-bit lossless frame."""
    request = {"cmd": "long_shot", "exposure_us": int(exposure_us)}
    if gain_db is not None:
        request["gain_db"] = float(gain_db)
    return _grab_single_shot(host, port, request, timeout)


def grab_dark_shot(
    host: str, port: int, exposure_us: int, gain_db: float, serial: int, bit_depth: int,
    *, archive: bool, timeout: float,
) -> FramePacket:
    request = {
        "cmd": "dark_shot", "dark_confirmed": 1, "exposure_us": exposure_us, "gain_db": gain_db,
        "camera_serial": serial, "bit_depth": bit_depth, "archive": int(archive),
    }
    return _grab_single_shot(host, port, request, timeout)


def _grab_single_shot(host: str, port: int, request: dict, timeout: float) -> FramePacket:
    req = (json.dumps(request, separators=(",", ":")) + "\n").encode("utf-8")
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        exposure = request["exposure_us"] / 1_000_000.0
        # Dark shots always flush frame zero. Allow for both capture polls and restoration.
        margin = 12.0 if request["cmd"] == "dark_shot" else 6.0
        sock.settimeout(2.0 * exposure + max(timeout, margin))
        sock.sendall(req)
        prefix = _recv_exact(sock, 4)
        if prefix == b"ERR ":
            raise RuntimeError(_read_shot_message(sock))
        hdr_bytes = prefix + _recv_exact(sock, HEADER_STRUCT.size - len(prefix))
        hdr = FrameHeader.unpack(hdr_bytes)
        if hdr.payload_size <= 0 or hdr.payload_size > 32 * 1024 * 1024:
            raise ValueError(f"Invalid long-shot payload_size: {hdr.payload_size}")
        payload = _recv_exact(sock, hdr.payload_size)
        warning = ""
        if hdr.flags & FLAG_RESTORE_WARNING:
            try:
                warning = _read_shot_message(sock)
            except (OSError, ValueError):
                warning = "Live settings or stream could not be restored"
        return FramePacket(header=hdr, payload=payload, restore_warning=warning)


def _read_shot_message(sock: socket.socket) -> str:
    with sock.makefile("rb") as reader:
        line = reader.readline(512)
    if not line.endswith(b"\n") or not line.strip():
        raise ValueError("Incomplete single-shot status message")
    return line.decode("utf-8", errors="replace").strip()


_MAP_LIMIT = 1024 * 1024


def _request_map(
    host: str, port: int, serial: int, bit_depth: int, timeout: float, pixels: bytes | None,
) -> bytes | None:
    request = {"cmd": "get_bad_pixel_map", "camera_serial": serial, "bit_depth": bit_depth, "map_version": 4}
    if pixels is not None:
        if not 12 <= len(pixels) <= _MAP_LIMIT or (len(pixels) - 12) % 12:
            raise ValueError("Invalid size for camera bad-pixel map")
        request.update(cmd="put_bad_pixel_map", size=len(pixels))
    encoded = (json.dumps(request, separators=(",", ":")) + "\n").encode()
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.sendall(encoded)
        prefix = _recv_exact(sock, 4)
        if prefix == b"RDY1" and pixels is not None:
            if pixels:
                sock.sendall(pixels)
            prefix = _recv_exact(sock, 4)
        if prefix == b"ERR ":
            raise RuntimeError(_read_shot_message(sock))
        if prefix == b"OKAY" and pixels is not None:
            return None
        if prefix == b"NONE" and pixels is None:
            return None
        if prefix != b"BPX4" or pixels is not None:
            raise ValueError("Unrecognized reply for the bad-pixel map")
        size, = struct.unpack("!I", _recv_exact(sock, 4))
        if not 12 <= size <= _MAP_LIMIT or (size - 12) % 12:
            raise ValueError("Invalid size for camera bad-pixel map")
        return _recv_exact(sock, size)


def fetch_bad_pixel_map(host: str, port: int, serial: int, bit_depth: int, timeout: float = 2.0) -> bytes | None:
    return _request_map(host, port, serial, bit_depth, timeout, None)


def store_bad_pixel_map(host: str, port: int, serial: int, bit_depth: int, pixels: bytes, timeout: float = 5.0) -> None:
    _request_map(host, port, serial, bit_depth, timeout, pixels)


class ControlClient:
    """Thread-safe newline-delimited JSON control client (port 5600)."""

    def __init__(self) -> None:
        self._sock: socket.socket | None = None
        self._file = None
        self._lock = threading.Lock()

    def connect(
        self, host: str, port: int = 5600, timeout: float = 3.0, *, read_timeout: float = 5.0,
    ) -> dict[str, Any]:
        with self._lock:
            self._close_locked()
            sock = socket.create_connection((host, port), timeout=timeout)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(read_timeout)
            self._sock = sock
            self._file = sock.makefile("rwb", buffering=0)
        return self.send_cmd({"cmd": "get_status"})

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _close_locked(self) -> None:
        if self._file is not None:
            try:
                self._file.close()
            except OSError:
                pass
            self._file = None
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def send_cmd(self, payload: dict[str, Any]) -> dict[str, Any]:
        data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self._lock:
            if self._sock is None or self._file is None:
                raise ConnectionError("Not connected to camera control server")
            try:
                self._sock.sendall(data)
                line = self._file.readline()
            except OSError:
                # A timed-out buffered readline cannot safely be reused.
                self._close_locked()
                raise
            if not line:
                self._close_locked()
                raise ConnectionError("Control server closed connection")
            resp = json.loads(line.decode("utf-8"))
            if not resp.get("ok", False):
                raise RuntimeError(resp.get("error", "Unknown camera error"))
            return resp["status"]
