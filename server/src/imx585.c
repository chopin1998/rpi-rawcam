#include "imx585.h"
#include "imx585m-controls.h"
#include <errno.h>
#include <fcntl.h>
#include <linux/media.h>
#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int call(int fd, unsigned long req, void *p) {
    int rc;
    do rc = ioctl(fd, req, p); while (rc < 0 && errno == EINTR);
    return rc;
}

static bool devnode(const struct media_entity_desc *e, char *out, size_t n) {
    char path[80], link[512];
    snprintf(path, sizeof(path), "/sys/dev/char/%u:%u", e->dev.major, e->dev.minor);
    ssize_t len = readlink(path, link, sizeof(link)-1);
    if (len <= 0 || (size_t)len >= sizeof(link)-1) return false;
    link[len] = 0;
    const char *base = strrchr(link, '/');
    return base && snprintf(out, n, "/dev/%s", base+1) < (int)n;
}

bool imx585_discover(Camera *cam) {
    for (int i = 0; i < 64; ++i) {
        char path[64];
        snprintf(path, sizeof(path), "/dev/media%d", i);
        int fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0) continue;
        struct media_device_info info = {0};
        struct media_entity_desc e = {0}, sensor = {0}, csi = {0}, ch = {0};
        if (call(fd, MEDIA_IOC_DEVICE_INFO, &info) == 0 && !strcmp(info.driver, "rp1-cfe")) {
            while ((e.id |= MEDIA_ENT_ID_FLAG_NEXT), call(fd, MEDIA_IOC_ENUM_ENTITIES, &e) == 0) {
                if (!strncmp(e.name, "imx585 ", 7)) sensor = e;
                else if (!strcmp(e.name, "csi2")) csi = e;
                else if (!strcmp(e.name, "rp1-cfe-csi2_ch0")) ch = e;
            }
        }
        close(fd);
        if (!sensor.id || !csi.id || !ch.id ||
            !devnode(&sensor, cam->status.subdev_dev, sizeof(cam->status.subdev_dev)) ||
            !devnode(&csi, cam->csi_subdev, sizeof(cam->csi_subdev)) ||
            !devnode(&ch, cam->status.video_dev, sizeof(cam->status.video_dev))) continue;
        snprintf(cam->media_dev, sizeof(cam->media_dev), "%s", path);
        cam->rp1_csi_id = csi.id;
        cam->rp1_ch_id = ch.id;
        cam->backend = CAM_BACKEND_RP1_IMX585;
        strcpy(cam->status.platform, "rpi5");
        strcpy(cam->status.camera_model, "IMX585");
        int sfd = open(cam->status.subdev_dev, O_RDWR | O_CLOEXEC);
        if (sfd >= 0) {
            struct v4l2_queryctrl q = { .id = IMX585M_CID_MODE };
            bool full_drv = call(sfd, VIDIOC_QUERYCTRL, &q) == 0;
            close(sfd);
            fprintf(stderr, "[imx585] Bound subdev %s (%s driver)\n",
                    cam->status.subdev_dev,
                    full_drv ? "imx585m full" : "rawcam-imx585 fallback SDR12-only");
        }
        return true;
    }
    return false;
}

static bool get(Camera *cam, unsigned id, int *v);
static bool set(Camera *cam, unsigned id, int v);

/* rawcam ROI coordinates start at the first active row. The subdevice
 * selection API includes 20 optical-black rows above that origin. */
bool imx585_layout(Camera *cam, int mode, unsigned x, unsigned y,
                   unsigned w, unsigned h, char *err, size_t n) {
    int old;
    if (!get(cam, IMX585M_CID_MODE, &old)) {
        if (mode == 0 && !x && !y && (!w || (w == 3856 && h == 2180))) return true;
        snprintf(err,n,"Installed IMX585 driver supports only full-frame SDR12");
        return false;
    }
    if (old != mode && !set(cam,IMX585M_CID_MODE,mode)) {
        snprintf(err,n,"Readout switch failed (%s). Disable HCG before selecting HDR",strerror(errno));
        return false;
    }
    if (mode >= IMX585M_BIN12) {
        if (!w) return true;
        struct v4l2_subdev_format f = {.which=V4L2_SUBDEV_FORMAT_ACTIVE};
        if (call(cam->subdev_fd, VIDIOC_SUBDEV_G_FMT, &f) == 0 && !x && !y &&
            f.format.width == w && f.format.height == h) return true;
    } else {
        if (!w) { w=3856; h=2180; }
        if (w >= 1024 && w <= 3856 && h >= 956 && h <= 2180 &&
            x <= 3856-w && y <= 2180-h && !(w%16 || h%4 || x%2 || y%4)) {
            struct v4l2_subdev_selection sel = {.which=V4L2_SUBDEV_FORMAT_ACTIVE,
                .target=V4L2_SEL_TGT_CROP, .r={x,y+20,w,h}};
            struct v4l2_subdev_selection current=sel;
            if (call(cam->subdev_fd, VIDIOC_SUBDEV_G_SELECTION, &current)==0 &&
                !memcmp(&current.r,&sel.r,sizeof(sel.r))) return true;
            if (call(cam->subdev_fd, VIDIOC_SUBDEV_S_SELECTION, &sel) == 0 &&
                sel.r.left == (int)x && sel.r.top == (int)y+20 && sel.r.width == w && sel.r.height == h)
                return true;
        }
    }
    snprintf(err,n,"Invalid crop for this readout (SDR alignment x/2, y/4, width/16, height/4)");
    return false;
}

bool imx585_configure(Camera *cam, char *err, size_t n) {
    CameraStatus *s = &cam->status;
    struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
    if (call(cam->subdev_fd, VIDIOC_SUBDEV_G_FMT, &f) < 0) goto fail;
    const uint32_t w = f.format.width, h = f.format.height, code=f.format.code;
    unsigned depth, fourcc;
    switch (code) {
    case MEDIA_BUS_FMT_Y10_1X10: depth=10; fourcc=V4L2_PIX_FMT_Y10P; break;
    case MEDIA_BUS_FMT_Y12_1X12: depth=12; fourcc=V4L2_PIX_FMT_Y12P; break;
    case MEDIA_BUS_FMT_Y16_1X16: depth=16; fourcc=V4L2_PIX_FMT_Y16; break;
    default: snprintf(err,n,"Unsupported IMX585 monochrome bus code 0x%x",code); return false;
    }
    int media = open(cam->media_dev, O_RDWR | O_CLOEXEC);
    if (media < 0) goto fail;
    struct media_link_desc l = {
        .source = { .entity = cam->rp1_csi_id, .index = 4 },
        .sink = { .entity = cam->rp1_ch_id, .index = 0 },
        .flags = MEDIA_LNK_FL_ENABLED,
    };
    int rc = call(media, MEDIA_IOC_SETUP_LINK, &l);
    close(media);
    if (rc < 0) goto fail;
    int csi = open(cam->csi_subdev, O_RDWR | O_CLOEXEC);
    if (csi < 0) goto fail;
    for (unsigned pad = 0; pad <= 4; pad += 4) {
        f.pad = pad;
        f.format.field = V4L2_FIELD_NONE;
        if (call(csi, VIDIOC_SUBDEV_S_FMT, &f) < 0 ||
            f.format.width != w || f.format.height != h || f.format.code != code) {
            close(csi);
            snprintf(err,n,"RP1 CSI2 rejected sensor format on pad %u",pad);
            return false;
        }
    }
    close(csi);
    struct v4l2_format vf = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
    vf.fmt.pix = (struct v4l2_pix_format){ .width=w, .height=h, .pixelformat=fourcc, .field=V4L2_FIELD_NONE };
    if (call(cam->video_fd, VIDIOC_S_FMT, &vf) < 0) goto fail;
    if (vf.fmt.pix.pixelformat != fourcc || vf.fmt.pix.width != w ||
        vf.fmt.pix.height != h || vf.fmt.pix.bytesperline < w*depth/8 ||
        (uint64_t)vf.fmt.pix.bytesperline*h > vf.fmt.pix.sizeimage) {
        snprintf(err,n,"RP1 capture node did not accept sensor layout");
        return false;
    }
    int mode=0;
    bool extended=get(cam,IMX585M_CID_MODE,&mode);
    bool crop=extended && mode <= IMX585M_SDR10;
    struct v4l2_subdev_selection sel = {.which=V4L2_SUBDEV_FORMAT_ACTIVE,
                                         .target=V4L2_SEL_TGT_CROP};
    if (crop && call(cam->subdev_fd, VIDIOC_SUBDEV_G_SELECTION,&sel)<0) goto fail;
    s->imx_mode = mode;
    s->roi_x = crop ? sel.r.left : 0;
    s->roi_y = crop ? sel.r.top-20 : 0;
    s->width=w; s->sensor_width=crop ? 3856 : w; s->min_roi_width=crop ? 1024 : w;
    s->height=h; s->sensor_height=crop ? 2180 : h; s->min_roi_height=crop ? 956 : h;
    s->stride=vf.fmt.pix.bytesperline;
    s->bit_depth=depth;
    s->format_cap_mask=crop ? 6 : (depth==16 ? 8 : 4);
    return true;
fail:
    snprintf(err,n,"Configuring IMX585 RP1 media graph: %s",strerror(errno));
    return false;
}

static bool get(Camera *cam, unsigned id, int *v) {
    struct v4l2_control c = { .id=id };
    if (call(cam->subdev_fd, VIDIOC_G_CTRL, &c) < 0) return false;
    *v = c.value;
    return true;
}
static bool set(Camera *cam, unsigned id, int v) {
    struct v4l2_control c = { .id=id, .value=v };
    return call(cam->subdev_fd, VIDIOC_S_CTRL, &c) == 0;
}
static bool range(Camera *cam, unsigned id, struct v4l2_queryctrl *q) {
    *q = (struct v4l2_queryctrl){ .id=id };
    return call(cam->subdev_fd, VIDIOC_QUERYCTRL, q) == 0;
}

/* STREAMOFF has already released the DMA buffers. Closing the capture node
 * drops the receiver's file state, while the subdevice keeps user controls.
 */
const char *imx585_reset_stopped(Camera *cam) {
    if (cam->video_fd >= 0) close(cam->video_fd);
    cam->video_fd=open(cam->status.video_dev,O_RDWR|O_NONBLOCK|O_CLOEXEC);
    if (cam->video_fd < 0) return "Cannot reopen RP1 capture node. Check the camera and retry Reset Camera";
    struct v4l2_queryctrl q;
    if (!range(cam,IMX585M_CID_REINITIALIZE,&q)) {
        if (errno == EINVAL) return NULL; /* Earlier driver only supports a pipeline restart. */
        return "Cannot contact the camera subdevice. Check power and cable before retrying";
    }
    if (!set(cam,IMX585M_CID_REINITIALIZE,0)) {
        fprintf(stderr,"[recovery] IMX585 reinitialization failed: %s\n",strerror(errno));
        return "IMX585 did not reinitialize. Check the camera connection and retry Reset Camera";
    }
    return NULL;
}

bool imx585_measurement_setup(Camera *cam) {
    struct v4l2_queryctrl q;
    if (!range(cam, IMX585M_CID_HCG, &q) ||
        !range(cam, V4L2_CID_HBLANK, &q) || !set(cam,V4L2_CID_HBLANK,q.minimum)) return false;
    if (!range(cam, V4L2_CID_VBLANK, &q) || q.minimum < 0 || q.step < 1) return false;
    cam->vb_min = q.minimum;
    cam->vb_step = q.step;
    cam->vb_max = q.minimum + (q.maximum-q.minimum)/q.step*q.step;
    return set(cam,V4L2_CID_VBLANK,q.minimum);
}

static void update_line_time(Camera *cam, double line_us, int min_exp) {
    CameraStatus *s = &cam->status;
    cam->line_us = line_us;
    int min_lines = (int)s->height + cam->vb_min, max_lines = (int)s->height + cam->vb_max;
    s->min_exposure_us = lround(min_exp*line_us);
    s->max_exposure_us = fmin(UINT32_MAX, floor((max_lines-cam->exp_margin)*line_us));
    s->sensor_min_fps = 1e6/(max_lines*line_us);
    s->sensor_max_fps = 1e6/(min_lines*line_us);
}

bool imx585_set_limits(Camera *cam, double line_us) {
    struct v4l2_queryctrl exp, gain;
    CameraStatus *s = &cam->status;
    if (!isfinite(line_us) || line_us <= 0 ||
        !range(cam,V4L2_CID_EXPOSURE,&exp) || !range(cam,V4L2_CID_ANALOGUE_GAIN,&gain)) return false;
    int hb;
    if (!get(cam,V4L2_CID_HBLANK,&hb)) return false;
    cam->measured_line_per_pixel = line_us/(s->width+hb);
    int min_lines = (int)s->height + cam->vb_min;
    cam->exp_margin = min_lines-exp.maximum;
    if (cam->exp_margin < 0 || cam->exp_margin >= min_lines) return false;
    update_line_time(cam,line_us,exp.minimum);
    s->min_gain_db = gain.minimum * 0.3;
    s->max_gain_db = gain.maximum * 0.3;
    return true;
}

bool imx585_timing(Camera *cam, uint32_t us, double fps, char *err, size_t n) {
    CameraStatus *s = &cam->status;
    if (!cam->line_us || !isfinite(fps) || fps <= 0) return false;
    us = fmin(fmax(us,s->min_exposure_us),s->max_exposure_us);
    double requested = fmin(fmax(fps,s->sensor_min_fps),s->sensor_max_fps);
    struct v4l2_queryctrl q;
    if (!range(cam,V4L2_CID_EXPOSURE,&q) || q.step < 1) return false;
    int exposure=q.minimum + q.step*lround((us/cam->line_us-q.minimum)/q.step);
    exposure=fmin((int)s->height+cam->vb_max-cam->exp_margin,fmax(q.minimum,exposure));
    int period = ceil(1e6/(requested*cam->line_us) - 1e-8);
    int vb = fmax(period,exposure+cam->exp_margin) - (int)s->height;
    vb = fmax(cam->vb_min,vb);
    vb = cam->vb_min + (vb-cam->vb_min+cam->vb_step-1)/cam->vb_step*cam->vb_step;
    vb = fmin(cam->vb_max,vb);
    if (!set(cam,V4L2_CID_VBLANK,vb) || !set(cam,V4L2_CID_EXPOSURE,exposure)) {
        snprintf(err,n,"IMX585 VBLANK/exposure: %s",strerror(errno)); return false;
    }
    s->target_exposure_us = us;
    s->target_fps = fps;
    s->fps_clamped_by_exposure = exposure+cam->exp_margin > period;
    return true;
}

bool imx585_gain(Camera *cam, double db) {
    struct v4l2_queryctrl q;
    if (!isfinite(db) || !range(cam,V4L2_CID_ANALOGUE_GAIN,&q)) return false;
    int code = lround(db/0.3);
    if (code < q.minimum || code > q.maximum) { errno = ERANGE; return false; }
    return set(cam,V4L2_CID_ANALOGUE_GAIN,code);
}

bool imx585_readback(Camera *cam, uint32_t *us, uint32_t *gain_x10, uint32_t *fps_x100) {
    int exp,gain,vb;
    if (!get(cam,V4L2_CID_EXPOSURE,&exp) || !get(cam,V4L2_CID_ANALOGUE_GAIN,&gain) ||
        !get(cam,V4L2_CID_VBLANK,&vb) || cam->line_us <= 0) return false;
    *us = lround(exp*cam->line_us);
    *gain_x10 = gain*3;
    cam->status.effective_fps = 1e6/((cam->status.height+vb)*cam->line_us);
    *fps_x100 = lround(100*cam->status.effective_fps);
    return true;
}

/* The mode control is handled by camera.c because it changes the media graph. */
static const struct native_control {
    const char *name;
    unsigned id;
    bool writable;
} controls[] = {
    {"readout_mode", IMX585M_CID_MODE, true},
    {"digital_clamp", IMX585M_CID_CLAMP, true},
    {"pattern_width", IMX585M_CID_PATTERN_WIDTH, true},
    {"hdr_gain_adder", IMX585M_CID_HDR_GAIN, true},
    {"hdr_blend", IMX585M_CID_HDR_BLEND, true},
    {"hdr_low", IMX585M_CID_HDR_LOW, true},
    {"hdr_high", IMX585M_CID_HDR_HIGH, true},
    {"ccmp_knee1", IMX585M_CID_KNEE1, true},
    {"ccmp_knee2", IMX585M_CID_KNEE2, true},
    {"ccmp_slope1", IMX585M_CID_SLOPE1, true},
    {"ccmp_slope2", IMX585M_CID_SLOPE2, true},
    {"data_lanes", IMX585M_CID_LANES, false},
    {"sync_mode", IMX585M_CID_SYNC, false},
    {"exposure_lines", V4L2_CID_EXPOSURE, true},
    {"gain_code",      V4L2_CID_ANALOGUE_GAIN, true},
    {"vblank",         V4L2_CID_VBLANK, true},
    {"hblank",         V4L2_CID_HBLANK, true},
    {"hcg",            IMX585M_CID_HCG, true},
    {"black_level",    IMX585M_CID_BLACK_LEVEL, true},
    {"orientation",    V4L2_CID_CAMERA_ORIENTATION, false},
    {"rotation_deg",   V4L2_CID_CAMERA_SENSOR_ROTATION, false},
    {"hflip",          V4L2_CID_HFLIP, true},
    {"vflip",          V4L2_CID_VFLIP, true},
    {"test_pattern",   V4L2_CID_TEST_PATTERN, true},
};

bool imx585_set_native(Camera *cam, const char *name, int value, char *err, size_t n) {
    for (size_t i = 0; i < sizeof(controls)/sizeof(*controls); ++i) {
        const struct native_control *c = &controls[i];
        if (strcmp(name,c->name)) continue;
        struct v4l2_queryctrl q;
        if (!c->writable || !range(cam,c->id,&q) ||
            (q.flags & (V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_INACTIVE | V4L2_CTRL_FLAG_DISABLED | V4L2_CTRL_FLAG_GRABBED))) {
            snprintf(err,n,"%s cannot be changed during capture",c->name); return false;
        }
        if (value < q.minimum || value > q.maximum || (q.step > 0 && (value-q.minimum)%q.step)) {
            snprintf(err,n,"%s expects %d..%d step %d",c->name,q.minimum,q.maximum,q.step); return false;
        }
        if (c->id == IMX585M_CID_HCG && value) {
            int gain;
            if (!get(cam,V4L2_CID_ANALOGUE_GAIN,&gain) || gain < 34) {
                snprintf(err,n,"HCG requires gain_code >= 34 (10.2 dB)"); return false;
            }
        }
        if (!set(cam,c->id,value)) {
            snprintf(err,n,"%s: %s",c->name,strerror(errno)); return false;
        }
        if (c->id == IMX585M_CID_HCG || c->id == IMX585M_CID_HDR_GAIN) {
            if (!range(cam,V4L2_CID_ANALOGUE_GAIN,&q)) return false;
            cam->status.min_gain_db = q.minimum*0.3;
            cam->status.max_gain_db = q.maximum*0.3;
        }
        if (c->id == V4L2_CID_HBLANK) {
            if (!range(cam,V4L2_CID_EXPOSURE,&q)) return false;
            update_line_time(cam,cam->measured_line_per_pixel*(cam->status.width+value),q.minimum);
        }
        uint32_t us,gain,fps;
        if (!imx585_readback(cam,&us,&gain,&fps)) {
            snprintf(err,n,"Control applied, readback failed"); return false;
        }
        if (c->id == V4L2_CID_EXPOSURE || c->id == V4L2_CID_VBLANK || c->id == V4L2_CID_HBLANK) cam->status.target_exposure_us = us;
        if (c->id == V4L2_CID_ANALOGUE_GAIN) cam->status.target_gain_db = gain/10.0;
        if (c->id == V4L2_CID_VBLANK || c->id == V4L2_CID_HBLANK) {
            int vb;
            if (!get(cam,V4L2_CID_VBLANK,&vb)) return false;
            cam->status.target_fps = 1e6/((cam->status.height+vb)*cam->line_us);
            cam->status.fps_clamped_by_exposure = false;
        }
        return true;
    }
    snprintf(err,n,"Unknown or read-only IMX585 control");
    return false;
}

bool imx585_native_json(Camera *cam, char *out, size_t n) {
    size_t used = 0;
    /* Only fixed control names and numbers are emitted. */
#define APPEND(...) do { int written = snprintf(out+used,n-used,__VA_ARGS__); \
    if (written < 0 || (size_t)written >= n-used) return false; \
    used += (size_t)written; } while (0)
    APPEND("{\"ok\":true,\"status\":{\"line_us\":%.6f",cam->line_us);
    struct v4l2_ext_control rate = {.id = V4L2_CID_PIXEL_RATE};
    struct v4l2_ext_controls ext = {.count=1,.controls=&rate};
    if (call(cam->subdev_fd,VIDIOC_G_EXT_CTRLS,&ext) == 0)
        APPEND(",\"pixel_rate_hz\":%lld",(long long)rate.value64);
    int index;
    if (get(cam,V4L2_CID_LINK_FREQ,&index)) {
        struct v4l2_querymenu m = {.id = V4L2_CID_LINK_FREQ, .index=(unsigned)index};
        if (call(cam->subdev_fd,VIDIOC_QUERYMENU,&m) == 0)
            APPEND(",\"link_frequency_hz\":%lld",(long long)m.value);
    }
    for (size_t i=0; i<sizeof(controls)/sizeof(*controls); ++i) {
        const struct native_control *c = &controls[i];
        struct v4l2_queryctrl q;
        int value;
        if (!range(cam,c->id,&q)) continue;
        if (!get(cam,c->id,&value)) return false;
        bool writable = c->writable && !(q.flags & (V4L2_CTRL_FLAG_READ_ONLY |
                                        V4L2_CTRL_FLAG_INACTIVE | V4L2_CTRL_FLAG_DISABLED | V4L2_CTRL_FLAG_GRABBED));
        if (c->id == IMX585M_CID_MODE) writable=true; /* The server stops capture for mode changes. */
        APPEND(",\"%s\":{\"value\":%d,\"min\":%d,\"max\":%d,\"step\":%d,\"writable\":%s",
               c->name,value,q.minimum,q.maximum,q.step,writable?"true":"false");
        if (c->id == V4L2_CID_TEST_PATTERN || c->id == IMX585M_CID_MODE) {
            APPEND(",\"options\":[");
            for (int k=q.minimum;k<=q.maximum;++k) {
                struct v4l2_querymenu m = {.id=c->id,.index=(unsigned)k};
                if (call(cam->subdev_fd,VIDIOC_QUERYMENU,&m) < 0) return false;
                /* The dedicated driver's fixed menu contains only ASCII letters, digits, spaces and '/'. */
                APPEND("%s\"%s\"", k==q.minimum?"":",",(const char *)m.name);
            }
            APPEND("]");
        }
        APPEND("}");
    }
    APPEND("}}\n");
#undef APPEND
    return true;
}
