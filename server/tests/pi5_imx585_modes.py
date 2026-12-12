"""Run against an idle full-frame SDR12 rawcam server on a Raspberry Pi 5."""
import sys
import time

import numpy as np
from rawcam_viewer.protocol import FLAG_BINNING, FLAG_CCMP, FLAG_HDR, PixelFormat, unpack_to_u16
from rawcam_viewer.transport import ControlClient, grab_lossless_snapshot


def exercise(host):
    client = ControlClient()
    saved = client.connect(host, read_timeout=20)
    def cmd(command, **params):
        return client.send_cmd(dict(cmd=command, **params))
    def put(name, value):
        return cmd("set_sensor_control", name=name, value=value)
    original = cmd("get_sensor_controls")
    assert original["readout_mode"]["value"] == 0 and saved["width"] == 3856
    print("CSI lanes", original["data_lanes"]["value"], flush=True)
    try:
        put("hcg", 0)
        cmd("set_exposure", exposure_us=12000)
        cmd("set_gain", gain_db=0)
        for mode, dims, fmt, flags in (
            (1,(3856,2180),PixelFormat.Y10P,0),
            (2,(1920,1080),PixelFormat.Y12P,FLAG_BINNING),
            (3,(3840,2200),PixelFormat.Y16_BE,FLAG_HDR),
            (4,(3840,2160),PixelFormat.Y12P,FLAG_HDR|FLAG_CCMP),
            (0,(3856,2180),PixelFormat.Y12P,0),
        ):
            native = put("readout_mode",mode)
            assert native["readout_mode"]["value"] == mode
            assert native["ccmp_knee1"]["writable"] == (mode==4)
            assert native["hdr_blend"]["writable"] == (mode in (3,4))
            levels=[]
            for pattern in (1,2,0):
                put("test_pattern",pattern)
                time.sleep(.8)
                frame=grab_lossless_snapshot(host,timeout=8)
                hdr=frame.header
                assert (hdr.width,hdr.height)==dims and hdr.pixel_format==fmt
                assert hdr.flags & (FLAG_BINNING|FLAG_CCMP|FLAG_HDR)==flags
                assert hdr.payload_size==hdr.stride*hdr.height==len(frame.payload)
                arr=unpack_to_u16(frame)
                roi=arr[100:-100:4,100:-100:4]
                levels.append(int(np.median(roi)))
            assert levels[:2]==[0,(1<<hdr.bit_depth)-1],levels
            if mode in (0,1,2):
                assert np.ptp(roi)>0, "Use a lit, unsaturated scene for this integration test"
            # Correlation between neighbouring image samples is diagnostic only.
            a=roi[:,:-1].astype(float).flatten()
            b=roi[:,1:].astype(float).flatten()
            corr=np.corrcoef(a,b)[0,1] if a.std() and b.std() else float('nan')
            print("mode",mode,"shape",arr.shape,"levels",levels,"spatial correlation",round(corr,3),flush=True)
        st = cmd("set_format",bit_depth=10,roi_x=64,roi_y=40,width=1280,height=960)
        frame=grab_lossless_snapshot(host)
        assert (frame.header.roi_x,frame.header.roi_y,frame.header.width,frame.header.height)==(64,40,1280,960)
        assert st["bit_depth"]==frame.header.bit_depth==10
        print("RAW10 ROI",frame.header.width,frame.header.height,flush=True)
    finally:
        put("readout_mode",0)
        cmd("set_format",bit_depth=12,roi_x=0,roi_y=0,width=3856,height=2180)
        for key in ("hblank","test_pattern"):
            put(key,original[key]["value"])
        cmd("set_gain",gain_db=saved["target_gain_db"])
        put("hcg",original["hcg"]["value"])
        cmd("set_exposure",exposure_us=saved["target_exposure_us"])
        cmd("set_fps",target_fps=saved["target_fps"])
        client.close()


if __name__=="__main__":
    exercise(sys.argv[1])
    print("PASS")
