"""Lightweight Annex-B H.264 -> Fragmented MP4 (MSE) remuxer without re-encoding."""

from __future__ import annotations

import io
import struct
from fractions import Fraction

import av


def _split_annexb_nals(data: bytes) -> list[bytes]:
    """Split Annex-B byte stream into individual NAL units (without start codes)."""
    nals: list[bytes] = []
    i = 0
    n = len(data)
    starts: list[tuple[int, int]] = []
    while i < n - 2:
        if data[i] == 0 and data[i + 1] == 0:
            if data[i + 2] == 1:
                starts.append((i, 3))
                i += 3
                continue
            if i + 3 < n and data[i + 2] == 0 and data[i + 3] == 1:
                starts.append((i, 4))
                i += 4
                continue
        i += 1
    for idx, (pos, sc_len) in enumerate(starts):
        end = starts[idx + 1][0] if idx + 1 < len(starts) else n
        nal = data[pos + sc_len : end]
        if nal:
            nals.append(nal)
    return nals


def _build_avcc(sps: bytes, pps: bytes) -> bytes:
    """Build AVCDecoderConfigurationRecord (avcC) from raw SPS and PPS NALs."""
    profile = sps[1] if len(sps) > 1 else 0x64
    compat = sps[2] if len(sps) > 2 else 0x00
    level = sps[3] if len(sps) > 3 else 0x2A
    return (
        bytes([1, profile, compat, level, 0xFF, 0xE1])
        + struct.pack(">H", len(sps))
        + sps
        + bytes([1])
        + struct.pack(">H", len(pps))
        + pps
    )


def _annexb_to_avcc_sample(nals: list[bytes]) -> bytes:
    out = bytearray()
    for nal in nals:
        nt = nal[0] & 0x1F
        if nt in (7, 8):  # Skip SPS/PPS inside sample payload (already in avcC)
            continue
        out.extend(struct.pack(">I", len(nal)))
        out.extend(nal)
    return bytes(out)


class _ChunkSink:
    """File-like sink that captures every fMP4 write into a retrievable buffer."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def write(self, data: bytes | bytearray | memoryview) -> int:
        self._buf.extend(data)
        return len(data)

    def flush(self) -> None:
        pass

    def take(self) -> bytes:
        if not self._buf:
            return b""
        out = bytes(self._buf)
        self._buf.clear()
        return out


class H264Fmp4Remuxer:
    """Zero-reencode Annex-B H.264 -> MSE fMP4 remuxer."""

    def __init__(self, width: int, height: int, fps: float = 30.0) -> None:
        self.width = width
        self.height = height
        self.fps = max(1.0, min(120.0, fps))
        self.codec_mime = "video/mp4; codecs=\"avc1.64002a\""
        self._sink = _ChunkSink()
        self._container = None
        self._stream = None
        self._pts = 0
        self._step = max(1, int(round(90000.0 / self.fps)))
        self._sps: bytes | None = None
        self._pps: bytes | None = None

    def _init_muxer(self, sps: bytes, pps: bytes) -> bytes:
        avcc = _build_avcc(sps, pps)
        profile = sps[1] if len(sps) > 1 else 0x64
        compat = sps[2] if len(sps) > 2 else 0x00
        level = sps[3] if len(sps) > 3 else 0x2A
        self.codec_mime = f'video/mp4; codecs="avc1.{profile:02x}{compat:02x}{level:02x}"'

        container = av.open(
            self._sink,
            mode="w",
            format="mp4",
            options={
                "movflags": "frag_keyframe+empty_moov+default_base_moof+omit_tfhd_offset",
                "frag_duration": "1",
            },
        )
        stream = container.add_stream("h264", rate=int(round(self.fps)))
        stream.width = self.width
        stream.height = self.height
        stream.pix_fmt = "yuv420p"
        stream.time_base = Fraction(1, 90000)
        stream.codec_context.extradata = avcc
        self._container = container
        self._stream = stream
        return self._sink.take()

    def push_annexb(self, data: bytes, is_keyframe: bool) -> list[bytes]:
        """Push one Annex-B H.264 access unit; returns list of fMP4 chunks ready for MSE."""
        nals = _split_annexb_nals(data)
        if not nals:
            return []

        for nal in nals:
            nt = nal[0] & 0x1F
            if nt == 7:
                self._sps = nal
            elif nt == 8:
                self._pps = nal
            elif nt == 5:
                is_keyframe = True

        chunks: list[bytes] = []
        if self._container is None:
            if not (self._sps and self._pps and is_keyframe):
                return []
            init_seg = self._init_muxer(self._sps, self._pps)
            if init_seg:
                chunks.append(init_seg)

        sample = _annexb_to_avcc_sample(nals)
        if not sample:
            return chunks

        pkt = av.Packet(sample)
        pkt.stream = self._stream
        pkt.pts = self._pts
        pkt.dts = self._pts
        pkt.duration = self._step
        pkt.time_base = Fraction(1, 90000)
        pkt.is_keyframe = is_keyframe
        self._pts += self._step

        self._container.mux(pkt)
        frag = self._sink.take()
        if frag:
            chunks.append(frag)
        return chunks

    def close(self) -> None:
        if self._container is not None:
            try:
                self._container.close()
            except Exception:
                pass
            self._container = None
            self._stream = None
