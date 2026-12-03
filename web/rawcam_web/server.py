"""Zero-client Web gateway (aiohttp) for rawcamd."""

from __future__ import annotations

import argparse
import asyncio
import datetime
import io
import json
import time
import uuid
from pathlib import Path
from typing import Any

import av
import numpy as np
from aiohttp import web
from PIL import Image

from .bad_pixels import WebBadPixelMap, fetch_bpx4_from_server
from .fmp4 import H264Fmp4Remuxer
from .protocol import (
    FLAG_KEYFRAME,
    FrameHeader,
    FramePacket,
    HEADER_STRUCT,
    PixelFormat,
    encode_lossless_bytes,
    encode_preview_jpeg,
    grab_raw_frame,
    send_control_cmd,
    unpack_to_u16,
)

STATIC_DIR = Path(__file__).parent / "static"


class RawcamWebApp:
    def __init__(self, cam_host: str, ctrl_port: int, stream_port: int, snap_port: int) -> None:
        self.cam_host = cam_host
        self.ctrl_port = ctrl_port
        self.stream_port = stream_port
        self.snap_port = snap_port
        # Keep the last few captured 12-bit RAW frames in memory for instant PNG/TIFF/RAW download
        self._captures: dict[str, tuple[FramePacket, bytes]] = {}
        self._capture_order: list[str] = []

        # Background-loaded SoC bad-pixel map + foreground pause/resume switch
        self._bp_map: WebBadPixelMap | None = None
        self._bp_key: tuple[int, int] | None = None
        self._bp_enabled: bool = True
        self._bp_loading: bool = False
        self._bp_error: str = ""
        self._bp_task: asyncio.Task | None = None

    def _bp_state_dict(self) -> dict[str, Any]:
        return {
            "loaded": self._bp_map is not None,
            "loading": self._bp_loading,
            "enabled": self._bp_enabled,
            "count": self._bp_map.pixel_count if self._bp_map is not None else 0,
            "bit_depth": self._bp_map.bit_depth if self._bp_map is not None else None,
            "error": self._bp_error,
        }

    def _schedule_bp_load(self, status: dict[str, Any], *, force: bool = False) -> None:
        if (not status.get("bad_pixel_map_storage") or
                status.get("bad_pixel_map_version") != 4 or
                status.get("sensor_type") != "mono"):
            return
        serial = int(status.get("camera_serial", 0))
        bit_depth = int(status.get("bit_depth", 0))
        if not serial or bit_depth not in (10, 12):
            return
        key = (serial, bit_depth)
        if not force and key == self._bp_key:
            return
        if self._bp_task is not None and not self._bp_task.done():
            return
        self._bp_key = key
        self._bp_loading = True
        self._bp_error = ""
        width = int(status.get("sensor_width", 0))
        height = int(status.get("sensor_height", 0))
        self._bp_task = asyncio.create_task(self._load_bp_background(key, width, height))

    async def _load_bp_background(self, key: tuple[int, int], width: int, height: int) -> None:
        serial, bit_depth = key
        try:
            data = await asyncio.to_thread(
                fetch_bpx4_from_server, self.cam_host, self.snap_port, serial, bit_depth,
            )
            if key != self._bp_key:
                return
            if data is None:
                self._bp_map = None
                self._bp_error = ""
            else:
                self._bp_map = WebBadPixelMap(data, width, height, bit_depth)
                self._bp_error = ""
        except Exception as exc:
            if key == self._bp_key:
                self._bp_error = str(exc)
                self._bp_key = None
        finally:
            self._bp_loading = False

    async def handle_bad_pixels_status(self, _request: web.Request) -> web.Response:
        return web.json_response({"ok": True, **self._bp_state_dict()})

    async def handle_bad_pixels_toggle(self, request: web.Request) -> web.Response:
        try:
            body = await request.json() if request.can_read_body else {}
        except Exception:
            body = {}
        if "enabled" in body:
            self._bp_enabled = bool(body["enabled"])
        else:
            self._bp_enabled = not self._bp_enabled
        try:
            await asyncio.to_thread(
                send_control_cmd, self.cam_host, self.ctrl_port,
                {"cmd": "set_preview_dpc", "enabled": int(self._bp_enabled)},
            )
        except Exception:
            pass
        return web.json_response({"ok": True, **self._bp_state_dict()})

    async def handle_bad_pixels_reload(self, _request: web.Request) -> web.Response:
        try:
            st = await asyncio.to_thread(send_control_cmd, self.cam_host, self.ctrl_port, {"cmd": "get_status"})
            self._schedule_bp_load(st, force=True)
            return web.json_response({"ok": True, **self._bp_state_dict()})
        except Exception as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=502)

    def _store_capture(self, frame: FramePacket, preview_jpg: bytes) -> str:
        cid = uuid.uuid4().hex[:12]
        self._captures[cid] = (frame, preview_jpg)
        self._capture_order.append(cid)
        while len(self._capture_order) > 4:
            old = self._capture_order.pop(0)
            self._captures.pop(old, None)
        return cid

    async def handle_index(self, _request: web.Request) -> web.Response:
        return web.FileResponse(STATIC_DIR / "index.html")

    async def handle_status(self, _request: web.Request) -> web.Response:
        try:
            st = await asyncio.to_thread(send_control_cmd, self.cam_host, self.ctrl_port, {"cmd": "get_status"})
            self._schedule_bp_load(st)
            return web.json_response({"ok": True, "status": st, "bad_pixels": self._bp_state_dict()})
        except Exception as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=502)

    async def handle_cmd(self, request: web.Request) -> web.Response:
        try:
            body = await request.json()
            if not isinstance(body, dict) or "cmd" not in body:
                return web.json_response({"ok": False, "error": "Missing 'cmd'"}, status=400)
            st = await asyncio.to_thread(send_control_cmd, self.cam_host, self.ctrl_port, body)
            return web.json_response({"ok": True, "status": st})
        except Exception as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=502)

    async def handle_capture_json(self, request: web.Request) -> web.Response:
        """Capture a 10/12-bit lossless RAW frame (instant or with specified exposure/gain),
        cache it for instant download in PNG/TIFF/RAW, and return metadata + preview URL."""
        try:
            body = await request.json() if request.can_read_body else {}
        except Exception:
            body = {}

        exp_us = body.get("exposure_us")
        gain_db = body.get("gain_db")
        if exp_us is not None:
            exp_us = int(exp_us)
        if gain_db is not None:
            gain_db = float(gain_db)

        try:
            t0 = time.monotonic()
            frame = await asyncio.to_thread(
                grab_raw_frame,
                self.cam_host,
                self.snap_port,
                exposure_us=exp_us,
                gain_db=gain_db,
            )
            dt = time.monotonic() - t0
            repaired_count = 0
            if self._bp_enabled and self._bp_map is not None:
                frame, repaired_count = await asyncio.to_thread(self._bp_map.correct, frame)
            arr = await asyncio.to_thread(unpack_to_u16, frame)
            preview_jpg = await asyncio.to_thread(encode_preview_jpeg, arr, frame.header.bit_depth, True)
            cid = self._store_capture(frame, preview_jpg)

            return web.json_response({
                "ok": True,
                "capture_id": cid,
                "elapsed_s": round(dt, 2),
                "width": frame.header.width,
                "height": frame.header.height,
                "bit_depth": frame.header.bit_depth,
                "pixel_format": frame.header.pixel_format.name,
                "lossless": frame.header.is_lossless,
                "exposure_us": frame.header.exposure_us,
                "gain_db": round(frame.header.gain_db_x10 / 10.0, 1),
                "hot_pixels_corrected": repaired_count,
                "min": int(arr.min()),
                "max": int(arr.max()),
                "mean": round(float(arr.mean()), 1),
                "restore_warning": frame.restore_warning,
                "preview_url": f"/api/capture/{cid}/preview.jpg",
                "download_png": f"/api/capture/{cid}/download?format=png",
                "download_tiff": f"/api/capture/{cid}/download?format=tiff",
                "download_raw": f"/api/capture/{cid}/download?format=raw",
            })
        except Exception as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=502)

    async def handle_capture_preview(self, request: web.Request) -> web.Response:
        cid = request.match_info["cid"]
        entry = self._captures.get(cid)
        if entry is None:
            return web.Response(status=404, text="Capture not found")
        return web.Response(body=entry[1], content_type="image/jpeg")

    async def handle_capture_download(self, request: web.Request) -> web.Response:
        cid = request.match_info["cid"]
        fmt = request.query.get("format", "png").lower()
        entry = self._captures.get(cid)
        if entry is None:
            return web.Response(status=404, text="Capture not found")
        frame = entry[0]
        data, ctype, ext = await asyncio.to_thread(encode_lossless_bytes, frame, fmt)
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        fname = f"rawcam_{frame.header.width}x{frame.header.height}_RAW{frame.header.bit_depth}_{frame.header.pixel_format.name}_{ts}.{ext}"
        return web.Response(
            body=data,
            content_type=ctype,
            headers={
                "Content-Disposition": f'attachment; filename="{fname}"',
                "X-Rawcam-Width": str(frame.header.width),
                "X-Rawcam-Height": str(frame.header.height),
                "X-Rawcam-BitDepth": str(frame.header.bit_depth),
                "X-Rawcam-Exposure-Us": str(frame.header.exposure_us),
                "X-Rawcam-Gain-Db": f"{frame.header.gain_db_x10 / 10.0:.1f}",
            },
        )

    async def handle_direct_capture(self, request: web.Request) -> web.Response:
        """One-step direct download endpoint for curl/scripts:
        GET /api/raw?exposure_us=1500000&gain_db=3.0&format=png"""
        exp_q = request.query.get("exposure_us")
        gain_q = request.query.get("gain_db")
        fmt = request.query.get("format", "png").lower()
        try:
            frame = await asyncio.to_thread(
                grab_raw_frame,
                self.cam_host,
                self.snap_port,
                exposure_us=int(exp_q) if exp_q else None,
                gain_db=float(gain_q) if gain_q is not None else None,
            )
            repaired_count = 0
            if self._bp_enabled and self._bp_map is not None:
                frame, repaired_count = await asyncio.to_thread(self._bp_map.correct, frame)
            data, ctype, ext = await asyncio.to_thread(encode_lossless_bytes, frame, fmt)
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            fname = f"rawcam_{frame.header.width}x{frame.header.height}_RAW{frame.header.bit_depth}_{frame.header.pixel_format.name}_{ts}.{ext}"
            return web.Response(
                body=data,
                content_type=ctype,
                headers={
                    "Content-Disposition": f'attachment; filename="{fname}"',
                    "X-Rawcam-Exposure-Us": str(frame.header.exposure_us),
                    "X-Rawcam-Gain-Db": f"{frame.header.gain_db_x10 / 10.0:.1f}",
                    "X-Rawcam-HotPixels-Corrected": str(repaired_count),
                    "X-Rawcam-Warning": frame.restore_warning,
                },
            )
        except Exception as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=502)

    async def handle_mjpeg_stream(self, request: web.Request) -> web.StreamResponse:
        """Universal MJPEG HTTP stream (zero-copy pass-through when rawcamd is in MJPEG mode,
        on-the-fly decode/JPEG conversion for H.264 / preview8 / lossless modes)."""
        resp = web.StreamResponse(
            status=200,
            headers={
                "Content-Type": "multipart/x-mixed-replace; boundary=frame",
                "Cache-Control": "no-cache, no-store, must-revalidate",
                "Pragma": "no-cache",
            },
        )
        await resp.prepare(request)

        reader, writer = await asyncio.open_connection(self.cam_host, self.stream_port)
        h264_codec = None
        last_h264_dims = (0, 0)

        try:
            while True:
                hdr_bytes = await reader.readexactly(HEADER_STRUCT.size)
                hdr = FrameHeader.unpack(hdr_bytes)
                if hdr.payload_size > 32 * 1024 * 1024:
                    break
                payload = await reader.readexactly(hdr.payload_size)

                jpg: bytes | None = None
                if hdr.pixel_format == PixelFormat.MJPEG:
                    jpg = payload
                elif hdr.pixel_format == PixelFormat.H264:
                    if h264_codec is None or last_h264_dims != (hdr.width, hdr.height):
                        h264_codec = av.CodecContext.create("h264", "r")
                        h264_codec.thread_type = "SLICE"
                        last_h264_dims = (hdr.width, hdr.height)
                    try:
                        frames = h264_codec.decode(av.Packet(payload))
                    except Exception:
                        frames = []
                    if frames:
                        f = frames[-1]
                        y_plane = np.frombuffer(bytes(f.planes[0]), dtype=np.uint8)
                        y2d = y_plane[: f.height * f.planes[0].line_size].reshape(f.height, f.planes[0].line_size)[:, : f.width]
                        bio = io.BytesIO()
                        Image.fromarray(y2d, mode="L").save(bio, format="JPEG", quality=82)
                        jpg = bio.getvalue()
                elif hdr.pixel_format == PixelFormat.Y8_PREVIEW:
                    raw = np.frombuffer(payload, dtype=np.uint8)[: hdr.height * hdr.stride].reshape(hdr.height, hdr.stride)[:, : hdr.width]
                    bio = io.BytesIO()
                    Image.fromarray(raw, mode="L").save(bio, format="JPEG", quality=82)
                    jpg = bio.getvalue()
                else:
                    arr = unpack_to_u16(FramePacket(hdr, payload))
                    jpg = encode_preview_jpeg(arr, hdr.bit_depth, auto_stretch=False, quality=82)

                if jpg:
                    part = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        + jpg
                        + b"\r\n"
                    )
                    await resp.write(part)
        except (asyncio.CancelledError, ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except Exception:
                pass
        return resp

    async def handle_ws_h264(self, request: web.Request) -> web.WebSocketResponse:
        """Low-latency WebSocket pushing fMP4 chunks for native browser MSE hardware decode."""
        ws = web.WebSocketResponse(max_msg_size=8 * 1024 * 1024)
        await ws.prepare(request)

        reader, writer = await asyncio.open_connection(self.cam_host, self.stream_port)
        remuxer: H264Fmp4Remuxer | None = None
        last_dims = (0, 0)
        sent_mime = False

        try:
            while not ws.closed:
                hdr_bytes = await reader.readexactly(HEADER_STRUCT.size)
                hdr = FrameHeader.unpack(hdr_bytes)
                if hdr.payload_size > 32 * 1024 * 1024:
                    break
                payload = await reader.readexactly(hdr.payload_size)

                if hdr.pixel_format != PixelFormat.H264:
                    await ws.send_json({"type": "fallback", "pixel_format": hdr.pixel_format.name})
                    break

                if remuxer is None or last_dims != (hdr.width, hdr.height):
                    if remuxer is not None:
                        remuxer.close()
                    fps = max(1.0, hdr.fps_x100 / 100.0) if hdr.fps_x100 else 30.0
                    remuxer = H264Fmp4Remuxer(hdr.width, hdr.height, fps=fps)
                    last_dims = (hdr.width, hdr.height)
                    sent_mime = False

                chunks = remuxer.push_annexb(payload, bool(hdr.flags & FLAG_KEYFRAME))
                if chunks and not sent_mime:
                    await ws.send_json({"type": "mime", "mime": remuxer.codec_mime, "width": hdr.width, "height": hdr.height})
                    sent_mime = True
                for chunk in chunks:
                    await ws.send_bytes(chunk)
        except (asyncio.CancelledError, ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            if remuxer is not None:
                remuxer.close()
            writer.close()
            try:
                await writer.wait_closed()
            except Exception:
                pass
        return ws

    def build_app(self) -> web.Application:
        app = web.Application()
        app.router.add_get("/", self.handle_index)
        app.router.add_get("/api/status", self.handle_status)
        app.router.add_get("/api/bad-pixels", self.handle_bad_pixels_status)
        app.router.add_post("/api/bad-pixels/toggle", self.handle_bad_pixels_toggle)
        app.router.add_post("/api/bad-pixels/reload", self.handle_bad_pixels_reload)
        app.router.add_post("/api/cmd", self.handle_cmd)
        app.router.add_post("/api/capture", self.handle_capture_json)
        app.router.add_get("/api/capture/{cid}/preview.jpg", self.handle_capture_preview)
        app.router.add_get("/api/capture/{cid}/download", self.handle_capture_download)
        app.router.add_get("/api/raw", self.handle_direct_capture)
        app.router.add_get("/stream/mjpeg", self.handle_mjpeg_stream)
        app.router.add_get("/ws/h264", self.handle_ws_h264)
        return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Zero-client Web UI gateway for rawcamd")
    parser.add_argument("--bind", default="0.0.0.0", help="HTTP bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default: 8080)")
    parser.add_argument("--cam-host", default="127.0.0.1", help="rawcamd host (default: 127.0.0.1)")
    parser.add_argument("--ctrl-port", type=int, default=5600, help="rawcamd control port (default: 5600)")
    parser.add_argument("--stream-port", type=int, default=5601, help="rawcamd stream port (default: 5601)")
    parser.add_argument("--snap-port", type=int, default=5602, help="rawcamd snapshot port (default: 5602)")
    args = parser.parse_args()

    srv = RawcamWebApp(args.cam_host, args.ctrl_port, args.stream_port, args.snap_port)
    print(f"[rawcam-web] http://{args.bind}:{args.port} -> rawcamd {args.cam_host}:{args.ctrl_port}/{args.stream_port}/{args.snap_port}")
    web.run_app(srv.build_app(), host=args.bind, port=args.port, print=None)


if __name__ == "__main__":
    main()
