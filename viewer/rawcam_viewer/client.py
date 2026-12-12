"""Network clients for RPi RAWCam control (5600), stream + H.264 HW decode (5601), and 12-bit snapshot (5602)."""

from __future__ import annotations

import os
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Any

import av
from PySide6.QtCore import QThread, Signal

from .calibration import BadPixelMap, capture_dark_series
from .protocol import FrameHeader, FramePacket, HEADER_STRUCT, PixelFormat
from .transport import ControlClient, _recv_exact, fetch_bad_pixel_map, grab_long_shot, grab_lossless_snapshot


class LongShotWorker(QThread):
    """Non-blocking worker thread for long-exposure (>500ms) single-shot capture."""

    finished_frame = Signal(object)  # FramePacket
    failed = Signal(str)

    def __init__(self, host: str, port: int, exposure_us: int, gain_db: float, parent=None) -> None:
        super().__init__(parent)
        self._host = host
        self._port = port
        self._exposure_us = exposure_us
        self._gain_db = gain_db

    def run(self) -> None:
        try:
            frame = grab_long_shot(self._host, self._exposure_us, self._gain_db, self._port)
            self.finished_frame.emit(frame)
        except Exception as exc:
            self.failed.emit(str(exc))


class BadPixelMapLoader(QThread):
    """Background worker to fetch a BPX3 bad-pixel map from the SoC server without blocking UI."""

    loaded = Signal(object, object, object)  # (key, BadPixelMap | None, identity)
    failed = Signal(object, str)             # (key, error_msg)

    def __init__(
        self, host: str, snap_port: int, identity: dict, bit_depth: int,
        key: tuple[int, int], parent=None,
    ) -> None:
        super().__init__(parent)
        self._host = host
        self._snap_port = snap_port
        self._identity = identity
        self._bit_depth = bit_depth
        self._key = key

    def run(self) -> None:
        try:
            data = fetch_bad_pixel_map(self._host, self._snap_port, self._identity["serial"], self._bit_depth)
            table = (
                BadPixelMap.from_server(data, self._identity, self._bit_depth)
                if data is not None else None
            )
            self.loaded.emit(self._key, table, self._identity)
        except (OSError, RuntimeError, ValueError) as exc:
            self.failed.emit(self._key, str(exc))


class DarkCaptureWorker(QThread):
    progress = Signal(int, int)
    completed = Signal(object, object)  # (BadPixelMap, Path | None)
    failed = Signal(str)

    def __init__(
        self, host: str, control_port: int, snap_port: int,
        exposures: list[int], gains: list[float], count: int,
        output: Path | None = None, archive: bool = True, parent=None,
    ) -> None:
        super().__init__(parent)
        self.capture_args = (host, control_port, snap_port, exposures, gains, count)
        self.output = output
        self.archive = archive

    def run(self) -> None:
        try:
            table, saved_path = capture_dark_series(
                *self.capture_args, output=self.output, archive=self.archive,
                progress=self.progress.emit, cancelled=self.isInterruptionRequested,
            )
            self.completed.emit(table, saved_path)
        except (OSError, ValueError, RuntimeError) as exc:
            self.failed.emit(str(exc))


class H264Decoder:
    """Low-latency H.264 Annex-B decoder with cross-platform HW accel + safe SW fallback."""

    def __init__(self) -> None:
        self._codec = None
        self.hw_active = False
        self._hw_disabled = False
        self._open(try_hw=True)

    def _open(self, try_hw: bool) -> None:
        self.hw_active = False
        if try_hw and not self._hw_disabled:
            candidates: list[tuple[str, str | None]] = []
            if sys.platform.startswith("linux") and os.path.exists("/dev/dri/renderD128"):
                candidates.append(("vaapi", "/dev/dri/renderD128"))
            elif sys.platform == "darwin":
                candidates.append(("videotoolbox", None))
            elif sys.platform == "win32":
                candidates.append(("d3d11va", None))

            for dev_type, dev_path in candidates:
                try:
                    from av.codec.hwaccel import HWAccel

                    hw = HWAccel(
                        device_type=dev_type,
                        device=dev_path,
                        allow_software_fallback=False,
                    )
                    ctx = av.CodecContext.create("h264", "r", hwaccel=hw)
                    ctx.flags |= av.codec.context.Flags.low_delay
                    self._codec = ctx
                    self.hw_active = True
                    return
                except Exception:
                    continue

        # Fallback: multi-threaded software H.264 decoder
        ctx = av.CodecContext.create("h264", "r")
        ctx.thread_type = "SLICE"
        ctx.flags |= av.codec.context.Flags.low_delay
        self._codec = ctx

    def reset(self, disable_hw: bool = False) -> None:
        if disable_hw:
            self._hw_disabled = True
        self._open(try_hw=not self._hw_disabled)

    def decode_y8(self, nal_bytes: bytes) -> tuple[int, int, int, bytes] | None:
        """Decode one H.264 access unit and return (width, height, y_stride, y_bytes)."""
        if self._codec is None:
            return None
        pkt = av.Packet(nal_bytes)
        try:
            frames = self._codec.decode(pkt)
        except av.error.InvalidDataError:
            return None
        except Exception:
            # If HW decode failed at runtime, permanently fall back to SW decode
            if self.hw_active:
                self.reset(disable_hw=True)
                try:
                    frames = self._codec.decode(pkt)
                except Exception:
                    return None
            else:
                self.reset(disable_hw=False)
                return None

        if not frames:
            return None
        frame = frames[-1]
        fmt_name = frame.format.name
        if fmt_name in ("yuv420p", "yuvj420p", "nv12", "nv21", "gray"):
            plane0 = frame.planes[0]
            return frame.width, frame.height, plane0.line_size, bytes(plane0)

        # Hardware surface (vaapi / videotoolbox / d3d11 / etc.): download Y plane as gray
        gray = frame.to_ndarray(format="gray")
        h, w = gray.shape
        return w, h, w, gray.tobytes()


class MjpegDecoder:
    """Low-latency single-frame JPEG decoder for RK3399 Hantro hardware MJPEG stream."""

    def __init__(self) -> None:
        self._codec = av.CodecContext.create("mjpeg", "r")
        self._codec.thread_type = "SLICE"
        self._codec.flags |= av.codec.context.Flags.low_delay

    def decode_y8(self, jpeg_bytes: bytes, target_w: int, target_h: int) -> tuple[int, int, int, bytes] | None:
        pkt = av.Packet(jpeg_bytes)
        try:
            frames = self._codec.decode(pkt)
        except Exception:
            self._codec = av.CodecContext.create("mjpeg", "r")
            self._codec.thread_type = "SLICE"
            self._codec.flags |= av.codec.context.Flags.low_delay
            return None
        if not frames:
            return None
        frame = frames[-1]
        fmt_name = frame.format.name
        if fmt_name in ("yuvj420p", "yuv420p", "yuvj422p", "yuv422p", "nv12", "gray"):
            plane0 = frame.planes[0]
            stride = plane0.line_size
            w = min(target_w, frame.width) if target_w > 0 else frame.width
            h = min(target_h, frame.height) if target_h > 0 else frame.height
            raw = memoryview(plane0)
            need = stride * h
            return w, h, stride, bytes(raw[:need])
        gray = frame.to_ndarray(format="gray")
        h, w = gray.shape
        if target_w > 0 and target_h > 0 and (w > target_w or h > target_h):
            gray = gray[:target_h, :target_w]
            h, w = gray.shape
        return w, h, w, gray.tobytes()


class ControlWorker(QThread):
    """Non-blocking background worker for camera control RPCs with command coalescing."""

    sensor_received = Signal(dict)
    status_received = Signal(dict, bool)  # status, sync_inputs
    error_occurred = Signal(str)

    def __init__(self, ctrl: ControlClient, parent=None) -> None:
        super().__init__(parent)
        self._ctrl = ctrl
        self._stop_event = threading.Event()
        self._cv = threading.Condition()
        self._pending: dict[str, tuple[dict[str, Any], bool]] = {}
        self._order: list[str] = []

    def enqueue(self, payload: dict[str, Any], sync_inputs: bool = False) -> None:
        cmd = str(payload.get("cmd", ""))
        if cmd == "set_sensor_control":
            cmd += "/" + str(payload["name"])
        with self._cv:
            if cmd not in self._pending:
                self._order.append(cmd)
            self._pending[cmd] = (payload, sync_inputs)
            self._cv.notify()

    def stop(self) -> None:
        self._stop_event.set()
        with self._cv:
            self._cv.notify_all()

    def run(self) -> None:
        while not self._stop_event.is_set():
            with self._cv:
                while not self._order and not self._stop_event.is_set():
                    self._cv.wait(timeout=0.25)
                if self._stop_event.is_set():
                    break
                cmd = self._order.pop(0)
                payload, sync_inputs = self._pending.pop(cmd)

            if not self._ctrl.connected:
                continue
            try:
                st = self._ctrl.send_cmd(payload)
                if payload["cmd"] in ("get_sensor_controls", "set_sensor_control"):
                    self.sensor_received.emit(st)
                    if payload["cmd"] == "set_sensor_control":
                        self.enqueue({"cmd": "get_status"}, sync_inputs=True)
                else:
                    self.status_received.emit(st, sync_inputs)
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.error_occurred.emit(f"{payload.get('cmd')}: {exc}")


class StreamReceiver(QThread):
    """High-throughput binary frame receiver + hardware H.264 decoder thread (port 5601)."""

    frame_available = Signal()
    stats_updated = Signal(float, float, int, str)  # rx_fps, mb_per_s, dropped_seq, decode_tag
    connection_lost = Signal(str)

    def __init__(self, host: str, port: int = 5601, parent=None) -> None:
        super().__init__(parent)
        self._host = host
        self._port = port
        self._stop_event = threading.Event()
        self._sock: socket.socket | None = None
        self._frame_lock = threading.Lock()
        self._latest_frame: FramePacket | None = None

    def take_latest_frame(self) -> FramePacket | None:
        with self._frame_lock:
            frame = self._latest_frame
            self._latest_frame = None
            return frame

    def stop(self) -> None:
        self._stop_event.set()
        sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def run(self) -> None:
        try:
            sock = socket.create_connection((self._host, self._port), timeout=3.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
            except OSError:
                pass
            sock.settimeout(2.0)
            self._sock = sock
        except OSError as exc:
            if not self._stop_event.is_set():
                self.connection_lost.emit(f"Stream connect failed: {exc}")
            return

        decoder: H264Decoder | None = None
        mjpeg_decoder: MjpegDecoder | None = None
        last_h264_dims = (0, 0)

        t0 = time.monotonic()
        frames = 0
        total_bytes = 0
        last_seq = 0
        dropped = 0
        decode_tag = ""

        try:
            while not self._stop_event.is_set():
                try:
                    hdr_bytes = _recv_exact(sock, HEADER_STRUCT.size)
                except socket.timeout:
                    continue
                hdr = FrameHeader.unpack(hdr_bytes)
                if hdr.payload_size > 32 * 1024 * 1024:
                    raise ValueError(f"Unreasonable payload_size: {hdr.payload_size}")
                payload = _recv_exact(sock, hdr.payload_size)

                if last_seq > 0 and hdr.frame_seq > last_seq + 1:
                    dropped += hdr.frame_seq - last_seq - 1
                last_seq = hdr.frame_seq
                total_bytes += HEADER_STRUCT.size + hdr.payload_size

                if hdr.pixel_format == PixelFormat.H264:
                    if decoder is None or last_h264_dims != (hdr.width, hdr.height):
                        decoder = H264Decoder()
                        last_h264_dims = (hdr.width, hdr.height)
                    dec = decoder.decode_y8(payload)
                    if dec is None:
                        continue
                    dw, dh, dstride, y_bytes = dec
                    hdr.pixel_format = PixelFormat.Y8_PREVIEW
                    hdr.width = dw
                    hdr.height = dh
                    hdr.stride = dstride
                    hdr.payload_size = len(y_bytes)
                    payload = y_bytes
                    decode_tag = "H264 VA-API" if decoder.hw_active else "H264 SW"
                elif hdr.pixel_format == PixelFormat.MJPEG:
                    if mjpeg_decoder is None:
                        mjpeg_decoder = MjpegDecoder()
                    dec = mjpeg_decoder.decode_y8(payload, hdr.width, hdr.height)
                    if dec is None:
                        continue
                    dw, dh, dstride, y_bytes = dec
                    hdr.pixel_format = PixelFormat.Y8_PREVIEW
                    hdr.width = dw
                    hdr.height = dh
                    hdr.stride = dstride
                    hdr.payload_size = len(y_bytes)
                    payload = y_bytes
                    decode_tag = "MJPEG HW"
                else:
                    decode_tag = "LOSSLESS" if hdr.is_lossless else "PREVIEW-8"

                pkt = FramePacket(header=hdr, payload=payload)
                with self._frame_lock:
                    was_empty = self._latest_frame is None
                    self._latest_frame = pkt
                if was_empty:
                    self.frame_available.emit()

                frames += 1
                now = time.monotonic()
                dt = now - t0
                if dt >= 0.5:
                    rx_fps = frames / dt
                    mb_s = (total_bytes / (1024.0 * 1024.0)) / dt
                    self.stats_updated.emit(rx_fps, mb_s, dropped, decode_tag)
                    frames = 0
                    total_bytes = 0
                    t0 = now
        except Exception as exc:
            if not self._stop_event.is_set():
                self.connection_lost.emit(str(exc))
        finally:
            try:
                sock.close()
            except OSError:
                pass
            self._sock = None
