"""Command-line client for rawcamd."""

from __future__ import annotations

import argparse
import json
import math
import re
import signal
import socket
import sys
from pathlib import Path

from .protocol import FLAG_KEYFRAME, HEADER_STRUCT, FrameHeader, PixelFormat, save_frame
from .transport import ControlClient, _recv_exact, grab_long_shot, grab_lossless_snapshot


def positive_int(value: str) -> int:
    parsed = int(value)
    if parsed < 1:
        raise argparse.ArgumentTypeError("expected a positive integer")
    return parsed


def port_number(value: str) -> int:
    port = positive_int(value)
    if port > 65535:
        raise argparse.ArgumentTypeError("expected a port from 1 to 65535")
    return port


def positive_float(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed <= 0:
        raise argparse.ArgumentTypeError("expected a positive, finite number")
    return parsed


def gain_db(value: str) -> float:
    parsed = float(value)
    if not 0 <= parsed <= 48:
        raise argparse.ArgumentTypeError("expected gain from 0 to 48 dB")
    return parsed


def exposure_us(value: str) -> int:
    match = re.fullmatch(r"(\d+(?:\.\d+)?|\.\d+)(us|ms|s)", value)
    if not match:
        raise argparse.ArgumentTypeError("specify a duration with us, ms or s (e.g. 12.5ms)")
    scale = {"us": 1, "ms": 1000, "s": 1_000_000}[match[2]]
    duration = float(match[1]) * scale
    if not 10 <= duration <= 10_000_000:
        raise argparse.ArgumentTypeError("expected an exposure from 10us to 10s")
    return round(duration)


def roi_fields(value: str) -> dict[str, int]:
    match = re.fullmatch(r"([1-9]\d*)x([1-9]\d*)\+(\d+)\+(\d+)", value)
    if not match:
        raise argparse.ArgumentTypeError("expected WxH+X+Y (e.g. 1280x720+0+0)")
    keys = ("width", "height", "roi_x", "roi_y")
    fields = {key: int(part) for key, part in zip(keys, match.groups())}
    if any(part > 65535 for part in fields.values()):
        raise argparse.ArgumentTypeError("ROI dimensions and offsets must be at most 65535")
    return fields


def parse_args(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="rawcam", description="Control a rawcamd server and capture frames.", allow_abbrev=False,
    )
    parser.add_argument("-H", "--host", default="localhost", help="camera server (default: localhost)")
    parser.add_argument("-t", "--timeout", type=positive_float, default=5.0, metavar="SECONDS",
                        help="socket timeout in seconds (default: 5)")
    parser.add_argument("--control-port", type=port_number, default=5600, metavar="PORT",
                        help="control port (default: 5600)")
    commands = parser.add_subparsers(dest="command", required=True)

    status = commands.add_parser("status", help="show camera settings and capabilities", allow_abbrev=False)
    status.add_argument("-j", "--json", action="store_true", help="print the complete status as JSON")

    settings = commands.add_parser(
        "set", help="change live camera settings", allow_abbrev=False,
        description="Apply settings in order: format, exposure, gain, frame rate, stream mode.",
    )
    settings.add_argument("-e", "--exposure", type=exposure_us, metavar="TIME", help="live exposure (e.g. 10ms)")
    settings.add_argument("-g", "--gain", type=gain_db, metavar="DB", help="analogue gain in dB")
    settings.add_argument("--fps", type=positive_float, metavar="FPS", help="target frame rate")
    settings.add_argument("--roi", type=roi_fields, metavar="WxH+X+Y", help="capture region in sensor pixels")
    settings.add_argument("--bit-depth", type=int, choices=(10, 12), help="RAW capture bit depth")
    settings.add_argument("--mode", choices=("h264", "mjpeg", "lossless", "preview8"), help="live stream format")
    settings.add_argument("-j", "--json", action="store_true", help="print the resulting status as JSON")

    snap = commands.add_parser("snap", help="save one lossless RAW frame", allow_abbrev=False)
    snap.add_argument("-o", "--output", required=True, metavar="FILE",
                      help="write .png, .tif, .tiff or .raw (use '-' for native RAW on stdout)")
    snap.add_argument("-e", "--exposure", type=exposure_us, metavar="TIME", help="request a long exposure (over 500ms, up to 10s)")
    snap.add_argument("-g", "--gain", type=gain_db, metavar="DB",
                      help="gain for the long exposure (default: current target gain)")
    snap.add_argument("--snap-port", type=port_number, default=5602, metavar="PORT", help="snapshot port (default: 5602)")

    stream = commands.add_parser("stream", help="write the current H.264 or MJPEG stream to stdout", allow_abbrev=False)
    stream.add_argument("-n", "--frames", type=positive_int, metavar="N", help="stop after N frames")
    stream.add_argument("--stream-port", type=port_number, default=5601, metavar="PORT", help="stream port (default: 5601)")

    args = parser.parse_args(argv)
    if args.command == "set":
        if all(value is None for value in (args.exposure, args.gain, args.fps, args.roi, args.bit_depth, args.mode)):
            settings.error("specify at least one setting")
        if args.fps is not None and args.fps > 240:
            settings.error("--fps must be at most 240")
    if args.command == "snap":
        if args.output != "-" and Path(args.output).suffix.lower() not in {".png", ".tif", ".tiff", ".raw"}:
            snap.error("--output must end in .png, .tif, .tiff or .raw, or be '-'")
        if args.exposure is not None and args.exposure <= 500_000:
            snap.error("--exposure must exceed 500ms; use 'set --exposure' for live exposure")
        if args.gain is not None and args.exposure is None:
            snap.error("--gain requires --exposure")
    return args


def print_status(status: dict, as_json: bool) -> None:
    if as_json:
        print(json.dumps(status, separators=(",", ":")))
        return

    print(f"{status['camera_model']} ({status['platform']})")
    print(f"Capture  {status['width']}x{status['height']}+{status['roi_x']}+{status['roi_y']}"
          f" RAW{status['bit_depth']}")
    print(f"Stream   {status['stream_mode']}  {status['measured_fps']:g} fps"
          f" (target {status['target_fps']:g})")
    print(f"Exposure {status['actual_exposure_us']} us  Gain {status['actual_gain_db']:g} dB")
    print(f"Modes    {', '.join(status['available_stream_modes'])}")


def control_command(args: argparse.Namespace) -> None:
    client = ControlClient()
    try:
        status = client.connect(args.host, args.control_port, args.timeout, read_timeout=args.timeout)
        if args.command == "set":
            raw_format = dict(args.roi or {})
            if args.bit_depth is not None:
                raw_format["bit_depth"] = args.bit_depth
            requests = [("set_format", raw_format)] if raw_format else []
            for command, field, value in (
                ("set_exposure", "exposure_us", args.exposure),
                ("set_gain", "gain_db", args.gain),
                ("set_fps", "target_fps", args.fps),
                ("set_stream_mode", "mode", args.mode),
            ):
                if value is not None:
                    requests.append((command, {field: value}))
            for command, fields in requests:
                try:
                    status = client.send_cmd({"cmd": command, **fields})
                except RuntimeError as exc:
                    raise RuntimeError(f"{command}: {exc}") from exc
        print_status(status, args.json)
    finally:
        client.close()


def snapshot_command(args: argparse.Namespace) -> None:
    if args.exposure is None:
        frame = grab_lossless_snapshot(args.host, args.snap_port, args.timeout)
    else:
        frame = grab_long_shot(args.host, args.exposure, args.gain, args.snap_port, timeout=args.timeout)
    if not frame.header.is_lossless:
        raise ValueError("server returned a preview frame for a lossless capture")
    if args.output == "-":
        sys.stdout.buffer.write(frame.payload)
        sys.stdout.buffer.flush()
    else:
        save_frame(frame, args.output)
    if frame.restore_warning:
        print(f"rawcam: warning: {frame.restore_warning}", file=sys.stderr)


def stream_command(args: argparse.Namespace) -> None:
    count = 0
    pixel_format = None
    with socket.create_connection((args.host, args.stream_port), timeout=args.timeout) as sock:
        while args.frames is None or count < args.frames:
            header = FrameHeader.unpack(_recv_exact(sock, HEADER_STRUCT.size))
            if header.pixel_format not in (PixelFormat.H264, PixelFormat.MJPEG):
                raise ValueError("camera is not streaming H.264 or MJPEG; check 'rawcam status'")
            if pixel_format is not None and header.pixel_format != pixel_format:
                raise ValueError("stream format changed during capture")
            if not 0 < header.payload_size <= 32 * 1024 * 1024:
                raise ValueError(f"invalid stream payload size: {header.payload_size}")
            payload = _recv_exact(sock, header.payload_size)
            if not count and header.pixel_format == PixelFormat.H264 and not (header.flags & FLAG_KEYFRAME):
                continue
            pixel_format = header.pixel_format
            sys.stdout.buffer.write(payload)
            sys.stdout.buffer.flush()
            count += 1


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.command == "stream" or (args.command == "snap" and args.output == "-"):
        if sys.stdout.isatty():
            print("rawcam: redirect binary output to a file or pipe", file=sys.stderr)
            return 2
    try:
        if args.command in ("status", "set"):
            control_command(args)
        elif args.command == "snap":
            snapshot_command(args)
        elif args.command == "stream":
            stream_command(args)
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"rawcam: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


def run() -> int:
    # Let the shell handle a downstream consumer closing its pipe.
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    return main()


if __name__ == "__main__":
    raise SystemExit(run())
