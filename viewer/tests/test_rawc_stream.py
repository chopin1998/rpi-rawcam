import io
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch

from rawcam_viewer.cli import stream_command
from rawcam_viewer.protocol import HEADER_STRUCT, PixelFormat


class RawcStreamTest(unittest.TestCase):
    def test_raw12_preserves_every_header_and_row_padding(self):
        payload = bytes([0x12, 0x34, 0x56, 0xee])
        wire = b"".join(HEADER_STRUCT.pack(b"RAWC", 1, PixelFormat.Y12P, 1, 2, 1, 4, 4,
                                           1000, seq, 0, 0, 1000, 12, 0, 0, 0) + payload
                        for seq in [4, 7])
        input_stream = io.BytesIO(wire)

        @contextmanager
        def connect(*args, **kwargs):
            yield SimpleNamespace(recv_into=lambda buf, size: input_stream.readinto(buf[:size]))

        args = SimpleNamespace(rawc=True, frames=2, host="unused", stream_port=5601, timeout=1)
        output = io.BytesIO()
        with patch("rawcam_viewer.cli.socket.create_connection", connect), \
                patch("rawcam_viewer.cli.sys.stdout", SimpleNamespace(buffer=output)):
            stream_command(args)
        self.assertEqual(output.getvalue(), wire)
