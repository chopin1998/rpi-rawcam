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

from .calibration import (
    BadPixelMap, DEFAULT_EXPOSURES, DEFAULT_FRAMES, DEFAULT_GAINS,
    camera_identity, capture_dark_series, rebuild_from_dark_dir,
)
from .protocol import FLAG_KEYFRAME, HEADER_STRUCT, FrameHeader, PixelFormat, save_frame
from .transport import (
    ControlClient, _recv_exact, fetch_bad_pixel_map, grab_long_shot,
    grab_lossless_snapshot, store_bad_pixel_map,
)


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
    if not 0 <= parsed <= 72:
        raise argparse.ArgumentTypeError("expected gain from 0 to 72 dB")
    return parsed


def exposure_us(value: str, *, default_unit: str | None = None) -> int:
    match = re.fullmatch(r"(\d+(?:\.\d+)?|\.\d+)(us|ms|s)?", value)
    if not match or not (unit := match[2] or default_unit):
        raise argparse.ArgumentTypeError("specify a duration with us, ms or s (e.g. 12.5ms)")
    scale = {"us": 1, "ms": 1000, "s": 1_000_000}[unit]
    duration = float(match[1]) * scale
    if not 10 <= duration <= 0xffffffff:
        raise argparse.ArgumentTypeError("expected an exposure in the 32-bit microsecond range (minimum 10us)")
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


def dark_settings(
    exposures: str, gains: str, *, default_exposure_unit: str | None = None,
) -> tuple[list[int], list[float]]:
    return ([exposure_us(value.strip(), default_unit=default_exposure_unit) for value in exposures.split(",")],
            [gain_db(value.strip()) for value in gains.split(",")])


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

    sensor = commands.add_parser("sensor", help="inspect or set IMX585 native V4L2 controls", allow_abbrev=False)
    sensor.add_argument("name", nargs="?", help="control name (e.g. exposure_lines or test_pattern)")
    sensor.add_argument("value", nargs="?", type=int, help="integer value to set; omit to read")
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

    snap.add_argument("--bad-pixels", metavar="MAP",
                      help="correct hot pixels using 'server' (SoC map) or a local v3 map JSON path")

    dark = commands.add_parser("dark", help="capture a dark RAW series (saved on SoC) and build a v3 hot-pixel map",
                               allow_abbrev=False)
    dark.add_argument("-o", "--output", type=Path, default=None,
                      help="optional local directory to also save dark RAW frames and bad-pixels.json")
    dark.add_argument("-e", "--exposures", default=DEFAULT_EXPOSURES, help="comma-separated integration times")
    dark.add_argument("-g", "--gains", default=DEFAULT_GAINS, help="comma-separated analogue gains in dB")
    dark.add_argument("-n", "--frames", type=int, choices=(3, 5, 7, 9), default=DEFAULT_FRAMES,
                      help="frames per exposure and gain combination")
    dark.add_argument("--confirm-dark", action="store_true", required=True, help="confirm the sensor is fully covered")
    dark.add_argument("--local-only", action="store_true", help="skip SoC archive")
    dark.add_argument("--snap-port", type=port_number, default=5602)

    rebuild = commands.add_parser("dark-rebuild", help="rebuild a v3 bad-pixel map from an existing dark directory",
                                  allow_abbrev=False)
    rebuild.add_argument("dark_dir", type=Path, help="directory containing capture.json, frames.jsonl and .raw files")
    rebuild.add_argument("--upload", action="store_true", help="upload the rebuilt v3 map to the SoC server")
    rebuild.add_argument("--snap-port", type=port_number, default=5602)

    stream = commands.add_parser("stream", help="write encoded video or framed RAWC data to stdout", allow_abbrev=False)
    stream.add_argument("--rawc", action="store_true", help="keep each 64-byte RAWC header and payload (all stream modes)")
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
    if args.command == "dark":
        try:
            args.exposures, args.gains = dark_settings(args.exposures, args.gains)
        except (ValueError, argparse.ArgumentTypeError) as exc:
            dark.error(str(exc))
    return args


def print_status(status: dict, as_json: bool) -> None:
    if as_json:
        print(json.dumps(status, separators=(",", ":")))
        return

    print(f"{status['camera_model']} ({status['platform']})")
    if status.get("camera_serial"):
        print(f"Serial   {status['camera_serial']:08x}")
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
        if args.command == "sensor":
            request = {"cmd": "get_sensor_controls"}
            if args.value is not None:
                request = {"cmd": "set_sensor_control", "name": args.name, "value": args.value}
            controls = client.send_cmd(request)
            if args.name is not None and args.name not in controls:
                raise ValueError(f"unknown sensor control: {args.name}")
            print(json.dumps(controls if args.name is None else controls[args.name], indent=2))
            return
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
                    if command == "set_gain" and not status["min_gain_db"] <= fields["gain_db"] <= status["max_gain_db"]:
                        raise ValueError("Gain outside the current sensor mode's range")
                    if command == "set_exposure" and not status["min_exposure_us"] <= fields["exposure_us"] <= status["max_exposure_us"]:
                        raise ValueError("Exposure outside the current sensor mode's range")
                    status = client.send_cmd({"cmd": command, **fields})
                except RuntimeError as exc:
                    raise RuntimeError(f"{command}: {exc}") from exc
        print_status(status, args.json)
    finally:
        client.close()


def snapshot_command(args: argparse.Namespace) -> None:
    correction = None
    if args.bad_pixels:
        client = ControlClient()
        try:
            status = client.connect(args.host, args.control_port, args.timeout, read_timeout=args.timeout)
        finally:
            client.close()
        if status.get("sensor_type") != "mono":
            raise ValueError("Bad-pixel correction requires a monochrome camera")
        identity = camera_identity(status, args.host, args.control_port)
        if args.bad_pixels == "server":
            data = fetch_bad_pixel_map(args.host, args.snap_port, identity["serial"], status["bit_depth"], args.timeout)
            if data is None:
                raise ValueError("No bad-pixel map stored on server for this camera and bit depth")
            correction = BadPixelMap.from_server(data, identity, status["bit_depth"])
        else:
            correction = BadPixelMap(Path(args.bad_pixels), identity)
    if args.exposure is None:
        frame = grab_lossless_snapshot(args.host, args.snap_port, args.timeout)
    else:
        frame = grab_long_shot(args.host, args.exposure, args.gain, args.snap_port, timeout=args.timeout)
    if not frame.header.is_lossless:
        raise ValueError("server returned a preview frame for a lossless capture")
    if correction:
        if frame.header.readout_label != "SDR":
            raise ValueError("SDR bad-pixel correction is unavailable for this readout")
        if frame.header.bit_depth != correction.bit_depth:
            raise ValueError("Snapshot RAW bit depth differs from the bad-pixel map")
        frame = correction.apply(frame)
    if args.output == "-":
        sys.stdout.buffer.write(frame.payload)
        sys.stdout.buffer.flush()
    else:
        save_frame(frame, args.output)
    if frame.restore_warning:
        print(f"rawcam: warning: {frame.restore_warning}", file=sys.stderr)


def dark_command(args: argparse.Namespace) -> None:
    table, saved_path = capture_dark_series(
        args.host, args.control_port, args.snap_port, args.exposures, args.gains, args.frames,
        output=args.output, archive=not args.local_only, timeout=args.timeout,
        progress=lambda done, total: print(f"Dark frames {done}/{total}", file=sys.stderr),
    )
    where = f" (local copy: {saved_path})" if saved_path else " (stored on SoC)"
    print(f"Built v4 bad-pixel map: {table.pixel_count} hot pixels, "
          f"noise={table.base_noise_dn:.2f}+{table.gain_noise_slope:.2f}*G DN{where}")


def dark_rebuild_command(args: argparse.Namespace) -> None:
    table, out_path = rebuild_from_dark_dir(args.dark_dir, write_json=True)
    msg = (f"Rebuilt {out_path}: {table.pixel_count} hot pixels, "
           f"noise={table.base_noise_dn:.2f}+{table.gain_noise_slope:.2f}*G DN")
    if args.upload:
        meta = json.loads((args.dark_dir / "capture.json").read_text(encoding="utf-8"))
        serial = int(meta["camera"].get("serial", 0))
        if not serial:
            raise ValueError("Cannot upload map without a camera serial number in capture.json")
        store_bad_pixel_map(args.host, args.snap_port, serial, table.bit_depth, table.to_bpx4(), timeout=args.timeout)
        msg += f" (uploaded to {args.host}:{args.snap_port})"
    print(msg)


def stream_command(args: argparse.Namespace) -> None:
    count = 0
    pixel_format = None
    with socket.create_connection((args.host, args.stream_port), timeout=args.timeout) as sock:
        while args.frames is None or count < args.frames:
            wire_header = _recv_exact(sock, HEADER_STRUCT.size)
            header = FrameHeader.unpack(wire_header)
            if not args.rawc and header.pixel_format not in (PixelFormat.H264, PixelFormat.MJPEG):
                raise ValueError("use --rawc for RAW and preview8 streams, or select H.264/MJPEG")
            if pixel_format is not None and header.pixel_format != pixel_format:
                raise ValueError("stream format changed during capture")
            if not 0 < header.payload_size <= 32 * 1024 * 1024:
                raise ValueError(f"invalid stream payload size: {header.payload_size}")
            payload = _recv_exact(sock, header.payload_size)
            if not count and header.pixel_format == PixelFormat.H264 and not (header.flags & FLAG_KEYFRAME):
                continue
            pixel_format = header.pixel_format
            if args.rawc:
                sys.stdout.buffer.write(wire_header)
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
        if args.command in ("status", "set", "sensor"):
            control_command(args)
        elif args.command == "snap":
            snapshot_command(args)
        elif args.command == "dark":
            dark_command(args)
        elif args.command == "dark-rebuild":
            dark_rebuild_command(args)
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
