"""On-board integration test, run with viewer dependencies and PYTHONPATH=viewer."""
import socket
import sys
import time
from rawcam_viewer.protocol import FrameHeader, HEADER_STRUCT, PixelFormat, unpack_to_u16
from rawcam_viewer.transport import ControlClient, _recv_exact, grab_long_shot, grab_lossless_snapshot

def test_camera(host, photometric=False):
    c = ControlClient()
    orig = c.connect(host)
    def cmd(command, **args):
        return c.send_cmd(dict(cmd=command, **args))
    def reject(command, **args):
        try:
            cmd(command, **args)
        except RuntimeError:
            return
        raise AssertionError(f"unexpectedly accepted {command} {args}")
    def live(fmt):
        with socket.create_connection((host, 5601), timeout=8) as sock:
            seq = -1
            for _ in range(3):
                h = FrameHeader.unpack(_recv_exact(sock, HEADER_STRUCT.size))
                assert h.pixel_format == fmt and h.frame_seq > seq
                assert h.width == 3856 and h.height == 2180 and h.payload_size == h.stride*h.height
                _recv_exact(sock,h.payload_size)
                seq = h.frame_seq
    native = cmd("get_sensor_controls")
    def put(name, value):
        return cmd("set_sensor_control",name=name,value=value)
    try:
        assert orig["platform"] == "rpi5" and 12 in orig["available_bit_depths"]
        assert orig["camera_model"] == "IMX585" and not orig["dark_archive_available"]
        for mode, fmt in (("preview8",PixelFormat.Y8_PREVIEW),("lossless",PixelFormat.Y12P)):
            cmd("set_stream_mode",mode=mode)
            time.sleep(.2)
            live(fmt)
        cmd("set_format",bit_depth=12,width=3856,height=2180,roi_x=0,roi_y=0)
        for mode in ("h264","mjpeg"):
            reject("set_stream_mode",mode=mode)
        if 10 in orig["available_bit_depths"]:
            cmd("set_format", bit_depth=10)
            cmd("set_format", bit_depth=12)
        else:
            reject("set_format", bit_depth=10)
        reject("set_format", width=640,height=480)
        assert native["pixel_rate_hz"] > 0 and native["link_frequency_hz"] > 0
        if "digital_clamp" in native:
            expected_us = (orig["width"] + native["hblank"]["value"]) / (8 * 74.25)
            assert abs(native["line_us"]/expected_us - 1) < .03, "Check CAM1 reference clock"
        else:
            assert native["line_us"] > 0
        assert not native["rotation_deg"]["writable"]
        assert len(native["test_pattern"]["options"]) == 13
        put("hcg",0)
        cmd("set_gain",gain_db=0)
        reject("set_sensor_control",name="hcg",value=1)
        cmd("set_gain",gain_db=12)
        assert put("hcg",1)["gain_code"]["min"] == 34
        reject("set_gain",gain_db=6)
        assert cmd("get_status")["min_gain_db"] == 10.2
        put("hcg",0)
        assert put("black_level",51)["black_level"]["value"] == 51
        reject("set_sensor_control",name="black_level",value=1024)
        put("black_level",50)
        put("test_pattern",0)
        hb = native["hblank"]
        put("hblank",hb["min"])
        cmd("set_exposure",exposure_us=12000)
        cmd("set_fps",target_fps=29)
        slow = put("hblank",2*hb["min"]+3856)
        time.sleep(2)
        timing = cmd("get_status")
        print("Double HMAX",slow["line_us"],"us/line, measured fps",timing["measured_fps"])
        assert abs(timing["measured_fps"] - timing["effective_fps"]) < .6, timing
        assert 13 < timing["measured_fps"] < 16
        put("hblank",hb["min"])
        if photometric:
            import numpy as np
            def level():
                time.sleep(.65)
                return float(np.median([np.median(unpack_to_u16(grab_lossless_snapshot(host))[400:-400:4,500:-500:4]) for _ in range(3)]))
            cmd("set_exposure",exposure_us=12000)
            values=[]
            for db in (0,12,24,0):
                cmd("set_gain",gain_db=db)
                values.append(level())
            print("RAW12 ROI medians (0,12,24,0 dB)",values)
            assert 205 < values[0] < values[1] < values[2] < 4050, "use steady, unsaturated illumination"
            assert values[1]-200 > 2*(values[0]-200) and values[2]-200 > 2*(values[1]-200)
            put("black_level",100)
            delta=level()-values[-1]
            print("Black level 50 → 100, measured change",delta,"DN")
            assert 150 < delta < 250
            put("black_level",50)
        reject("set_sensor_control",name="hblank",value=1)
        reject("set_sensor_control",name="gain_code",value=10000)
        for key in ("hflip","vflip"):
            val = native[key]["value"]
            assert put(key,1-val)[key]["value"] == 1-val
            put(key,val)
        assert put("gain_code",10)["gain_code"]["value"] == 10
        assert put("exposure_lines",200)["exposure_lines"]["value"] == 200
        assert put("vblank",2320)["vblank"]["value"] == 2320
        levels = []
        for pattern in (1,2):
            assert put("test_pattern",pattern)["test_pattern"]["value"] == pattern
            time.sleep(.35)
            image = unpack_to_u16(grab_lossless_snapshot(host))
            levels.append(int(image[image.shape[0]//2, image.shape[1]//2]))
        print("Sensor test patterns (black, white)", levels)
        assert levels[1]-levels[0] > 3500, levels
        put("test_pattern",native["test_pattern"]["value"])
        cmd("set_exposure",exposure_us=20000)
        cmd("set_gain",gain_db=6)
        cmd("set_fps",target_fps=10)
        time.sleep(1.3)
        s = cmd("get_status")
        assert abs(s["measured_fps"]-10) < .4, s
        packet = grab_lossless_snapshot(host)
        h = packet.header
        assert h.pixel_format == PixelFormat.Y12P and h.stride == 5792
        assert h.payload_size == len(packet.payload) == 12626560
        assert abs(h.exposure_us-20000) <= 16 and h.gain_db_x10 == 60
        pixels = unpack_to_u16(packet)
        assert pixels.shape == (2180,3856) and 0 <= pixels.min() < pixels.max() <= 4095
        print("Live RAW12",h.frame_seq, h.exposure_us,h.gain_db_x10,h.fps_x100, "range",pixels.min(),pixels.max())
        shot = grab_long_shot(host,750000,3)
        assert not shot.restore_warning and abs(shot.header.exposure_us-750000) <= 16
        assert shot.header.gain_db_x10 == 30 and len(shot.payload) == h.payload_size
        print("Single shot",shot.header.exposure_us,"us",shot.header.gain_db_x10/10,"dB")
        assert cmd("get_status")["target_exposure_us"] == 20000
        cmd("reset_camera")
        for _ in range(40):
            time.sleep(.2)
            s = cmd("get_status")
            if s["camera_recovery"]=="ok" and s["recovery_attempts"]>orig["recovery_attempts"]:
                break
        assert s["camera_recovery"]=="ok" and s["recovery_attempts"]>orig["recovery_attempts"]
        p = grab_lossless_snapshot(host)
        assert abs(p.header.exposure_us-20000)<=16 and p.header.gain_db_x10==60
    finally:
        try:
            put("hcg",0)
            for key in ("hblank","hflip","vflip","test_pattern","black_level"):
                put(key,native[key]["value"])
            cmd("set_exposure",exposure_us=orig["target_exposure_us"])
            cmd("set_gain",gain_db=orig["target_gain_db"])
            put("hcg",native["hcg"]["value"])
            cmd("set_fps",target_fps=orig["target_fps"])
            cmd("set_stream_mode",mode=orig["stream_mode"])
        finally:
            c.close()

if __name__ == "__main__":
    test_camera(sys.argv[1], "--photometric" in sys.argv[2:])
    print("PASS")
