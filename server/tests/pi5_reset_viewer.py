"""Exercise the Qt Reset Camera button on a live Pi. Run with PYTHONPATH=viewer."""
import os
import socket
import sys
import tempfile
import time

from PySide6.QtWidgets import QApplication
from rawcam_viewer.app import MainWindow
from rawcam_viewer.transport import ControlClient


def test_reset(host):
    def wait_for(condition):
        deadline = time.monotonic() + 15
        while not condition():
            app.processEvents()
            if time.monotonic() >= deadline:
                raise AssertionError(window.status_lbl.text())
            time.sleep(.02)

    app = QApplication([])
    window = MainWindow()
    window.host_edit.setText(host)
    check = ControlClient()
    before = check.connect(host)
    original = check.send_cmd({"cmd": "get_sensor_controls"})
    try:
        # Start disconnected. One click must connect, reset and show new video.
        assert window.reset_camera_btn.isEnabled()
        window.reset_camera_btn.click()
        wait_for(lambda: window._recovery_attempts > before["recovery_attempts"] and
                 window._recovery_state == "ok" and window._latest_frame is not None)
        first = window._latest_frame.header.frame_seq
        print("Disconnected button recovered frame", first, flush=True)
        # Close only this test client's video connection. Keep the control RPC.
        old = window._stream
        old._sock.shutdown(socket.SHUT_RDWR)
        wait_for(lambda: window._video_lost and old.isFinished())
        assert window._ctrl.connected and window.reset_camera_btn.isEnabled()
        attempts = window._recovery_attempts
        window.reset_camera_btn.click()
        wait_for(lambda: window._recovery_attempts > attempts and not window._video_lost and
                 window._stream is not old and window._latest_frame.header.frame_seq > first)
        print("Video-only disconnect recovered frame", window._latest_frame.header.frame_seq, flush=True)
        after = check.send_cmd({"cmd":"get_sensor_controls"})
        changed = {key: (item["value"], after[key]["value"]) for key, item in original.items()
                   if isinstance(item, dict) and after[key]["value"] != item["value"]}
        assert not changed, f"Controls changed during reset test: {changed}"
    finally:
        check.close()
        window.close()
        app.processEvents()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        os.environ["XDG_CONFIG_HOME"] = directory
        test_reset(sys.argv[1])
