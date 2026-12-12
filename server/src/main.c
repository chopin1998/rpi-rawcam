#include "camera.h"
#include "protocol.h"

#include <arpa/inet.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static atomic_bool g_stop = false;
static const char *dark_dir;

static void signal_handler(int sig) {
    (void)sig;
    atomic_store(&g_stop, true);
}

/* ---------------- Minimal flat JSON helpers ---------------- */

static bool json_get_string(const char *json, const char *key, char *out, size_t out_sz) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    p = strchr(p + 1, '"');
    if (!p) return false;
    ++p;
    const char *end = strchr(p, '"');
    if (!end) return false;
    size_t n = (size_t)(end - p);
    if (n >= out_sz) n = out_sz - 1;
    memcpy(out, p, n);
    out[n] = '\0';
    return true;
}

static bool json_get_double(const char *json, const char *key, double *out) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    ++p;
    while (*p == ' ' || *p == '\t') ++p;
    char *endptr = NULL;
    double v = strtod(p, &endptr);
    if (endptr == p) return false;
    *out = v;
    return true;
}

static bool json_get_u32(const char *json, const char *key, uint32_t *out) {
    double v = 0;
    if (!json_get_double(json, key, &v) || !isfinite(v) || v < 0 || v > UINT32_MAX) return false;
    *out = (uint32_t)round(v);
    return true;
}

static void load_bpx4_file_into_camera(Camera *cam, uint32_t serial, uint16_t depth);

static int format_status_json(const CameraStatus *s, char *buf, size_t sz) {
    const char *recovery = "ok";
    if (s->recovery == CAM_RECOVERY_PENDING) recovery = "pending";
    else if (s->recovery == CAM_RECOVERY_RUNNING) recovery = "recovering";
    else if (s->recovery == CAM_RECOVERY_FAILED) recovery = "failed";

    char modes[96];
    int mpos = 0;
    mpos += snprintf(modes + mpos, sizeof(modes) - (size_t)mpos, "[");
    if (s->h264_supported) {
        mpos += snprintf(modes + mpos, sizeof(modes) - (size_t)mpos, "\"h264\",");
    }
    if (s->mjpeg_supported) {
        mpos += snprintf(modes + mpos, sizeof(modes) - (size_t)mpos, "\"mjpeg\",");
    }
    snprintf(modes + mpos, sizeof(modes) - (size_t)mpos, "\"lossless\",\"preview8\"]");

    char bdepths[32];
    int bpos = 0;
    bpos += snprintf(bdepths + bpos, sizeof(bdepths) - (size_t)bpos, "[");
    bool has12 = (s->format_cap_mask & 0x4u) != 0;
    bool has10 = (s->format_cap_mask & 0x2u) != 0;
    if (s->format_cap_mask & 8u) bpos += snprintf(bdepths+bpos,sizeof(bdepths)-(size_t)bpos,"16");
    else if (!has12 && !has10) { has12 = true; has10 = true; }
    if (has12) bpos += snprintf(bdepths + bpos, sizeof(bdepths) - (size_t)bpos, "12%s", has10 ? "," : "");
    if (has10) bpos += snprintf(bdepths + bpos, sizeof(bdepths) - (size_t)bpos, "10");
    snprintf(bdepths + bpos, sizeof(bdepths) - (size_t)bpos, "]");

    return snprintf(
        buf, sz,
        "{\"ok\":true,\"status\":{"
        "\"platform\":\"%s\",\"sensor_type\":\"%s\","
        "\"camera_model\":\"%s\",\"video_dev\":\"%s\",\"subdev_dev\":\"%s\",\"i2c_dev\":\"%s\","
        "\"camera_serial\":%u,\"analog_gain_max_x10\":%u,\"analog_gain_step_x10\":%u,\"dark_archive_available\":%s,"
        "\"bad_pixel_map_storage\":%s,\"bad_pixel_map_version\":4,"
        "\"preview_dpc\":%s,\"preview_dpc_pixels\":%u,"
        "\"sensor_width\":%u,\"sensor_height\":%u,\"min_roi_width\":%u,\"min_roi_height\":%u,"
        "\"available_bit_depths\":%s,"
        "\"bit_depth\":%u,\"roi_x\":%u,\"roi_y\":%u,\"width\":%u,\"height\":%u,\"stride\":%u,"
        "\"stream_mode\":\"%s\",\"available_stream_modes\":%s,\"exposure_mode\":\"%s\","
        "\"min_exposure_us\":%u,\"max_exposure_us\":%u,"
        "\"target_exposure_us\":%u,\"actual_exposure_us\":%u,"
        "\"gain_mode\":\"%s\",\"min_gain_db\":%.2f,\"max_gain_db\":%.2f,\"target_gain_db\":%.2f,\"actual_gain_db\":%.2f,"
        "\"target_fps\":%.5f,\"effective_fps\":%.5f,\"sensor_min_fps\":%.5f,\"sensor_max_fps\":%.2f,\"measured_fps\":%.2f,"
        "\"fps_clamped_by_exposure\":%s,"
        "\"frame_seq\":%llu,\"dropped_frames\":%llu,\"streaming\":%s,"
        "\"camera_recovery\":\"%s\",\"recovery_attempts\":%llu,\"recovery_error\":\"%s\"}}\n",
        s->platform[0] ? s->platform : "unknown",
        s->sensor_type[0] ? s->sensor_type : "mono",
        s->camera_model, s->video_dev, s->subdev_dev, s->i2c_dev,
        s->camera_serial, s->analog_gain_max_x10, s->analog_gain_step_x10,
        dark_dir && s->camera_serial ? "true" : "false",
        dark_dir && s->camera_serial ? "true" : "false",
        s->preview_dpc_enabled ? "true" : "false", s->preview_dpc_pixels,
        s->sensor_width, s->sensor_height, s->min_roi_width, s->min_roi_height,
        bdepths,
        s->bit_depth, s->roi_x, s->roi_y, s->width, s->height, s->stride,
        s->stream_mode, modes, s->exposure_mode,
        s->min_exposure_us, s->max_exposure_us,
        s->target_exposure_us, s->actual_exposure_us,
        s->gain_mode, s->min_gain_db, s->max_gain_db, s->target_gain_db, s->actual_gain_db,
        s->target_fps, s->effective_fps, s->sensor_min_fps, s->sensor_max_fps, s->measured_fps,
        s->fps_clamped_by_exposure ? "true" : "false",
        (unsigned long long)s->frame_seq, (unsigned long long)s->dropped_frames,
        s->streaming ? "true" : "false",
        recovery, (unsigned long long)s->recovery_attempts, s->recovery_error ? s->recovery_error : ""
    );
}

/* ---------------- Socket helpers ---------------- */

static int create_listen_socket(uint16_t port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 8) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static bool send_all(int fd, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    size_t sent = 0;
    while (sent < len && !atomic_load(&g_stop)) {
        ssize_t n = send(fd, p + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        sent += (size_t)n;
    }
    return sent == len;
}

/* ---------------- Command dispatcher ---------------- */

static void handle_command(Camera *cam, const char *line, char *resp, size_t resp_sz) {
    char cmd[32];
    if (!json_get_string(line, "cmd", cmd, sizeof(cmd))) {
        snprintf(resp, resp_sz, "{\"ok\":false,\"error\":\"missing cmd\"}\n");
        return;
    }

    char err[256] = { 0 };
    bool ok = true;
    CameraStatus st;

    if (strcmp(cmd, "get_status") == 0) {
        /* return status below */
    } else if (!strcmp(cmd, "get_sensor_controls") || !strcmp(cmd, "set_sensor_control")) {
        char name[32];
        double value = 0;
        bool write = !strcmp(cmd, "set_sensor_control");
        if (write && (!json_get_string(line, "name", name, sizeof(name)) ||
                      !json_get_double(line, "value", &value) || !isfinite(value) ||
                      value < 0 || value > INT_MAX || floor(value) != value)) {
            snprintf(resp, resp_sz, "{\"ok\":false,\"error\":\"expected a control name and integer value\"}\n");
            return;
        }
        ok = camera_native_controls(cam, write ? name : NULL, (int)value, resp, resp_sz, err, sizeof(err));
        if (ok) return;
    } else if (strcmp(cmd, "reset_camera") == 0) {
        camera_request_reset(cam);
    } else if (strcmp(cmd, "set_exposure") == 0) {
        camera_get_status(cam, &st);
        char mode[16];
        snprintf(mode, sizeof(mode), "%s", st.exposure_mode);
        uint32_t exp_us = st.target_exposure_us;
        json_get_string(line, "mode", mode, sizeof(mode));
        json_get_u32(line, "exposure_us", &exp_us);
        ok = camera_set_exposure(cam, mode, exp_us, err, sizeof(err));
    } else if (strcmp(cmd, "set_gain") == 0) {
        camera_get_status(cam, &st);
        char mode[16];
        snprintf(mode, sizeof(mode), "%s", st.gain_mode);
        double gain_db = st.target_gain_db;
        json_get_string(line, "mode", mode, sizeof(mode));
        json_get_double(line, "gain_db", &gain_db);
        ok = camera_set_gain(cam, mode, gain_db, err, sizeof(err));
    } else if (strcmp(cmd, "set_fps") == 0) {
        double fps = 30.0;
        if (!json_get_double(line, "target_fps", &fps)) {
            snprintf(resp, resp_sz, "{\"ok\":false,\"error\":\"missing target_fps\"}\n");
            return;
        }
        ok = camera_set_fps(cam, fps, err, sizeof(err));
    } else if (strcmp(cmd, "set_format") == 0) {
        camera_get_status(cam, &st);
        uint32_t bd = st.bit_depth, rx = st.roi_x, ry = st.roi_y, w = st.width, h = st.height;
        json_get_u32(line, "bit_depth", &bd);
        json_get_u32(line, "roi_x", &rx);
        json_get_u32(line, "roi_y", &ry);
        json_get_u32(line, "width", &w);
        json_get_u32(line, "height", &h);
        uint32_t prev_bd = st.bit_depth;
        ok = camera_set_format(cam, (uint16_t)bd, rx, ry, w, h, err, sizeof(err));
        if (ok && bd != prev_bd && st.camera_serial) {
            load_bpx4_file_into_camera(cam, st.camera_serial, (uint16_t)bd);
        }
    } else if (strcmp(cmd, "set_preview_dpc") == 0) {
        uint32_t enabled = 1;
        json_get_u32(line, "enabled", &enabled);
        camera_set_preview_dpc_enabled(cam, enabled != 0);
    } else if (strcmp(cmd, "set_stream_mode") == 0) {
        char mode[16];
        if (!json_get_string(line, "mode", mode, sizeof(mode))) {
            snprintf(resp, resp_sz, "{\"ok\":false,\"error\":\"missing mode\"}\n");
            return;
        }
        ok = camera_set_stream_mode(cam, mode, err, sizeof(err));
    } else {
        snprintf(resp, resp_sz, "{\"ok\":false,\"error\":\"unknown cmd\"}\n");
        return;
    }

    if (!ok) {
        snprintf(resp, resp_sz, "{\"ok\":false,\"error\":\"%s\"}\n", err);
        return;
    }
    camera_get_status(cam, &st);
    format_status_json(&st, resp, resp_sz);
}

/* ---------------- Client worker threads ---------------- */

typedef struct {
    int     cfd;
    Camera *cam;
    char    peer[64];
} ClientArg;

static void *ctrl_client_thread(void *arg) {
    ClientArg *ca = (ClientArg *)arg;
    int cfd = ca->cfd;
    Camera *cam = ca->cam;
    free(ca);

    int nodelay = 1;
    setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    char buf[4096];
    size_t used = 0;
    char resp[8192];

    while (!atomic_load(&g_stop)) {
        struct pollfd pfd = { cfd, POLLIN, 0 };
        int pr = poll(&pfd, 1, 250);
        if (pr == 0) continue;
        if (pr < 0) break;
        if (used >= sizeof(buf) - 1) used = 0;
        ssize_t n = recv(cfd, buf + used, sizeof(buf) - 1 - used, 0);
        if (n <= 0) break;
        used += (size_t)n;
        buf[used] = '\0';

        char *start = buf;
        char *nl;
        while ((nl = strchr(start, '\n')) != NULL) {
            *nl = '\0';
            if (nl > start) {
                handle_command(cam, start, resp, sizeof(resp));
                if (!send_all(cfd, resp, strlen(resp))) {
                    close(cfd);
                    return NULL;
                }
            }
            start = nl + 1;
        }
        size_t rem = strlen(start);
        if (rem > 0 && start != buf) memmove(buf, start, rem);
        used = rem;
    }
    close(cfd);
    return NULL;
}

static void *stream_client_thread(void *arg) {
    ClientArg *ca = (ClientArg *)arg;
    int cfd = ca->cfd;
    Camera *cam = ca->cam;
    char peer[64];
    snprintf(peer, sizeof(peer), "%s", ca->peer);
    free(ca);

    int nodelay = 1;
    setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    int sndbuf = 8 * 1024 * 1024;
    setsockopt(cfd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    printf("[stream] client connected: %s\n", peer);
    fflush(stdout);
    camera_request_keyframe(cam);

    FrameBuffer frame;
    framebuf_init(&frame);
    uint64_t last_seq = 0;

    while (!atomic_load(&g_stop)) {
        if (!camera_wait_next_frame(cam, last_seq, &frame, 500)) {
            struct pollfd pfd = { cfd, POLLRDHUP, 0 };
            if (poll(&pfd, 1, 0) > 0) break;
            continue;
        }
        last_seq = frame.header.frame_seq;
        if (!send_all(cfd, &frame.header, sizeof(frame.header))) break;
        if (!send_all(cfd, frame.data.data, frame.header.payload_size)) break;
    }

    framebuf_free(&frame);
    printf("[stream] client disconnected: %s\n", peer);
    fflush(stdout);
    close(cfd);
    return NULL;
}

static bool recv_line(int fd, char *buf, size_t sz, int timeout_ms) {
    struct timespec start;
    clock_gettime(CLOCK_MONOTONIC, &start);
    size_t used = 0;

    while (used + 1 < sz && !atomic_load(&g_stop)) {
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        int elapsed = (int)((now.tv_sec - start.tv_sec) * 1000 +
                            (now.tv_nsec - start.tv_nsec) / 1000000);
        int rem = timeout_ms - elapsed;
        if (rem <= 0) return false;

        struct pollfd pfd = { fd, POLLIN, 0 };
        int pr = poll(&pfd, 1, rem);
        if (pr <= 0) return false;

        ssize_t n = recv(fd, buf + used, sz - 1 - used, 0);
        if (n <= 0) return false;
        used += (size_t)n;
        buf[used] = '\0';

        char *nl = strchr(buf, '\n');
        if (nl) {
            *nl = '\0';
            return true;
        }
    }
    return false;
}

/* Store native header + payload, atomically publishing a complete .rawc file. */
static bool archive_dark_frame(uint32_t serial, uint32_t exposure_us,
                               double gain_db, const FrameBuffer *raw) {
    char dir[PATH_MAX], tmp[PATH_MAX], path[PATH_MAX];
    int n = snprintf(dir, sizeof(dir), "%s/%08x", dark_dir, serial);
    if (n < 0 || (size_t)n >= sizeof(dir)) return false;
    if (mkdir(dir, 0700) < 0 && errno != EEXIST) return false;
    struct timespec now;
    if (clock_gettime(CLOCK_REALTIME, &now) < 0) return false;
    n = snprintf(tmp, sizeof(tmp), "%s/%lld.%09ld_%u-us_%03u-gain_%llu_XXXXXX",
                 dir, (long long)now.tv_sec, now.tv_nsec, exposure_us,
                 (unsigned)llround(gain_db * 10.0), (unsigned long long)raw->header.frame_seq);
    if (n < 0 || (size_t)n + sizeof(".rawc") > sizeof(tmp)) return false;
    int fd = mkstemp(tmp);
    if (fd < 0) return false;

    FILE *f = fdopen(fd, "wb");
    bool ok = false;
    if (f) {
        ok = fwrite(&raw->header, sizeof(raw->header), 1, f) == 1 &&
             fwrite(raw->data.data, raw->data.size, 1, f) == 1 && fflush(f) == 0 && fsync(fd) == 0;
        if (fclose(f) != 0) ok = false;
    } else {
        close(fd);
    }
    if (ok) {
        memcpy(path, tmp, (size_t)n);
        memcpy(path + n, ".rawc", sizeof(".rawc"));
        ok = rename(tmp, path) == 0;
    }
    if (!ok) unlink(tmp);
    return ok;
}

/* BPX4 stores a 2-parameter physical pixel-defect model:
 *   delta_DN(t, G) = (offset_dn + rate_dn_per_s * t_sec) * G_linear
 * 12-byte header: u32 count, f32 base_noise_dn, f32 gain_noise_slope (all LE),
 * followed by `count` 12-byte records: u16 x, u16 y, f32 offset_dn, f32 rate_dn_per_s (LE),
 * strictly sorted by y * sensor_width + x. */
#define MAP_LIMIT (1024u * 1024u)
#define MAP_MAGIC "BPX4"

static uint32_t map_le_u32(const uint8_t *data) {
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static float map_le_f32(const uint8_t *data) {
    uint32_t bits = map_le_u32(data);
    float v = 0.0f;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static bool map_bpx4_valid(const uint8_t *data, size_t size, const CameraStatus *st) {
    if (size < 12 || (size - 12) % 12 != 0) return false;
    uint32_t count = map_le_u32(data);
    float base_noise = map_le_f32(data + 4);
    float gain_slope = map_le_f32(data + 8);
    if (!isfinite(base_noise) || base_noise <= 0.0f ||
        !isfinite(gain_slope) || gain_slope < 0.0f) {
        return false;
    }
    if ((size - 12) / 12 != count) return false;
    uint32_t previous = 0;
    const uint8_t *rec = data + 12;
    for (uint32_t i = 0; i < count; ++i, rec += 12) {
        uint32_t x = (uint32_t)rec[0] | ((uint32_t)rec[1] << 8);
        uint32_t y = (uint32_t)rec[2] | ((uint32_t)rec[3] << 8);
        float offset_dn = map_le_f32(rec + 4);
        float rate = map_le_f32(rec + 8);
        if (x >= st->sensor_width || y >= st->sensor_height) return false;
        if (!isfinite(offset_dn) || offset_dn < 0.0f ||
            !isfinite(rate) || rate < 0.0f ||
            (offset_dn <= 0.0f && rate <= 0.0f)) {
            return false;
        }
        uint32_t pixel = y * st->sensor_width + x;
        if (i && pixel <= previous) return false;
        previous = pixel;
    }
    return true;
}

static bool apply_bpx4_to_camera(Camera *cam, uint16_t depth, const uint8_t *data, size_t size) {
    uint32_t count = map_le_u32(data);
    float base_noise = map_le_f32(data + 4);
    float gain_slope = map_le_f32(data + 8);
    BadPixelEntry *entries = NULL;
    if (count > 0) {
        entries = (BadPixelEntry *)malloc((size_t)count * sizeof(BadPixelEntry));
        if (!entries) return false;
        const uint8_t *rec = data + 12;
        for (uint32_t i = 0; i < count; ++i, rec += 12) {
            entries[i].x = (uint16_t)((uint32_t)rec[0] | ((uint32_t)rec[1] << 8));
            entries[i].y = (uint16_t)((uint32_t)rec[2] | ((uint32_t)rec[3] << 8));
            entries[i].offset_dn = map_le_f32(rec + 4);
            entries[i].rate_dn_per_s = map_le_f32(rec + 8);
        }
    }
    (void)size;
    bool ok = camera_set_preview_dpc_map(cam, depth, base_noise, gain_slope, entries, count);
    free(entries);
    return ok;
}

static void load_bpx4_file_into_camera(Camera *cam, uint32_t serial, uint16_t depth) {
    if (!dark_dir || !serial || (depth != 10 && depth != 12)) return;
    char path[PATH_MAX];
    int n = snprintf(path, sizeof(path), "%s/%08x/bad-pixels-raw%u-v4.bpx", dark_dir, serial, depth);
    if (n < 0 || (size_t)n >= sizeof(path)) return;
    FILE *f = fopen(path, "rb");
    if (!f) {
        camera_set_preview_dpc_map(cam, depth, 1.0f, 0.0f, NULL, 0);
        return;
    }
    struct stat info;
    char magic[4];
    CameraStatus st;
    camera_get_status(cam, &st);
    if (fstat(fileno(f), &info) == 0 && S_ISREG(info.st_mode) &&
        info.st_size >= 16 && info.st_size <= (off_t)MAP_LIMIT + 4 && (info.st_size - 16) % 12 == 0 &&
        fread(magic, 1, 4, f) == 4 && memcmp(magic, MAP_MAGIC, 4) == 0) {
        size_t size = (size_t)(info.st_size - 4);
        uint8_t *data = (uint8_t *)malloc(size);
        if (data && fread(data, 1, size, f) == size && map_bpx4_valid(data, size, &st)) {
            apply_bpx4_to_camera(cam, depth, data, size);
            printf("[dpc] Loaded %u hot pixels into hardware preview DPC (RAW%u)\n",
                   map_le_u32(data), depth);
        }
        free(data);
    }
    fclose(f);
}

static bool write_bad_pixel_map(const char *path, const uint8_t *data, size_t size) {
    char tmp[PATH_MAX];
    int n = snprintf(tmp, sizeof(tmp), "%s.XXXXXX", path);
    if (n < 0 || (size_t)n >= sizeof(tmp)) return false;
    int fd = mkstemp(tmp);
    if (fd < 0) return false;

    FILE *f = fdopen(fd, "wb");
    bool ok = false;
    if (f) {
        ok = fwrite(MAP_MAGIC, 1, 4, f) == 4 && fwrite(data, 1, size, f) == size &&
             fflush(f) == 0 && fsync(fd) == 0;
        if (fclose(f) != 0) ok = false;
    } else {
        close(fd);
    }
    if (ok) ok = rename(tmp, path) == 0;
    if (!ok) unlink(tmp);
    return ok;
}

static const char *handle_bad_pixel_map(Camera *cam, int fd, const char *req, bool put) {
    CameraStatus st;
    camera_get_status(cam, &st);
    uint32_t serial = 0, depth = 0, size = 0, version = 0;
    if (!json_get_u32(req, "map_version", &version) || version != 4)
        return "This service requires a v4 two-parameter bad-pixel map";
    if (!dark_dir || !st.camera_serial ||
        !json_get_u32(req, "camera_serial", &serial) || serial != st.camera_serial ||
        !json_get_u32(req, "bit_depth", &depth) || (depth != 10 && depth != 12) ||
        !(st.format_cap_mask & (depth == 10 ? 0x2u : 0x4u))) {
        return "Map storage requires the current camera serial and a supported RAW bit depth";
    }
    char dir[PATH_MAX], path[PATH_MAX];
    int n = snprintf(dir, sizeof(dir), "%s/%08x", dark_dir, serial);
    if (n < 0 || (size_t)n >= sizeof(dir)) return "Camera map directory path is too long";
    n = snprintf(path, sizeof(path), "%s/bad-pixels-raw%u-v4.bpx", dir, depth);
    if (n < 0 || (size_t)n >= sizeof(path)) return "Camera map file path is too long";

    if (put) {
        if (!json_get_u32(req, "size", &size) || size < 12 || size > MAP_LIMIT || (size - 12) % 12 != 0)
            return "Invalid map size";
        uint8_t *data = malloc(size);
        if (!data) return "Cannot allocate memory for camera map";
        struct timeval timeout = {5, 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        if (!send_all(fd, "RDY1", 4)) {
            free(data);
            return NULL;
        }
        ssize_t got = recv(fd, data, size, MSG_WAITALL);
        const char *error = NULL;
        if (got != (ssize_t)size || !map_bpx4_valid(data, size, &st)) {
            error = "Incomplete or invalid bad-pixel model";
        } else if ((mkdir(dir, 0700) < 0 && errno != EEXIST) || !write_bad_pixel_map(path, data, size)) {
            error = "Cannot store bad-pixel map on server";
        } else {
            CameraStatus cur;
            camera_get_status(cam, &cur);
            if (cur.bit_depth == depth) {
                apply_bpx4_to_camera(cam, (uint16_t)depth, data, size);
            }
            send_all(fd, "OKAY", 4);
        }
        free(data);
        return error;
    }

    FILE *f = fopen(path, "rb");
    if (!f) {
        if (errno != ENOENT) return "Cannot open bad-pixel map on server";
        send_all(fd, "NONE", 4);
        return NULL;
    }
    struct stat info;
    char magic[4];
    if (fstat(fileno(f), &info) < 0 || !S_ISREG(info.st_mode) ||
        info.st_size < 16 || info.st_size > (off_t)MAP_LIMIT + 4 || (info.st_size - 16) % 12 != 0 ||
        fread(magic, 1, 4, f) != 4 || memcmp(magic, MAP_MAGIC, 4) != 0) {
        fclose(f);
        return "Invalid bad-pixel map on server";
    }
    size = (uint32_t)(info.st_size - 4);
    uint8_t *data = malloc(size);
    bool ok = data && fread(data, 1, size, f) == size && map_bpx4_valid(data, size, &st);
    fclose(f);
    if (ok) {
        uint32_t network_size = htonl(size);
        if (send_all(fd, MAP_MAGIC, 4) && send_all(fd, &network_size, sizeof(network_size))) {
            send_all(fd, data, size);
        }
    }
    free(data);
    return ok ? NULL : "Cannot read valid bad-pixel coordinates on server";
}

static void *snap_client_thread(void *arg) {
    ClientArg *ca = (ClientArg *)arg;
    int cfd = ca->cfd;
    Camera *cam = ca->cam;
    char peer[64];
    snprintf(peer, sizeof(peer), "%s", ca->peer);
    free(ca);

    int nodelay = 1;
    setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    char req_line[512] = { 0 };
    if (!recv_line(cfd, req_line, sizeof(req_line), 2000)) {
        fprintf(stderr, "[snap] missing or incomplete request line from %s\n", peer);
        close(cfd);
        return NULL;
    }

    char cmd[32] = { 0 };
    if (!json_get_string(req_line, "cmd", cmd, sizeof(cmd))) {
        fprintf(stderr, "[snap] invalid JSON request from %s: %s\n", peer, req_line);
        close(cfd);
        return NULL;
    }

    if (strcmp(cmd, "get_bad_pixel_map") == 0 || strcmp(cmd, "put_bad_pixel_map") == 0) {
        struct timeval timeout = {5, 0};
        setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        const char *error = handle_bad_pixel_map(cam, cfd, req_line, strcmp(cmd, "put_bad_pixel_map") == 0);
        if (error) {
            send_all(cfd, "ERR ", 4);
            send_all(cfd, error, strlen(error));
            send_all(cfd, "\n", 1);
        }
        close(cfd);
        return NULL;
    }

    FrameBuffer raw;
    framebuf_init(&raw);
    bool ok = false;

    char err[256] = { 0 };
    if (strcmp(cmd, "long_shot") == 0) {
        CameraStatus st;
        camera_get_status(cam, &st);
        uint32_t exp_us = st.target_exposure_us;
        double gain_db = st.target_gain_db;
        json_get_u32(req_line, "exposure_us", &exp_us);
        json_get_double(req_line, "gain_db", &gain_db);
        printf("[snap] long_shot exp=%.1fms gain=%.1fdB for %s\n", exp_us / 1000.0, gain_db, peer);
        fflush(stdout);
        ok = camera_capture_long_shot(cam, exp_us, gain_db, &raw, err, sizeof(err));
        if (err[0]) {
            fprintf(stderr, "[snap] long shot: %s\n", err);
            if (ok) raw.header.flags |= FLAG_RESTORE_WARNING;
        }
    } else if (strcmp(cmd, "dark_shot") == 0) {
        uint32_t confirmed = 0, depth = 0, serial = 0, exposure = 0, archive = 0;
        double gain = 0.0;
        if (!json_get_u32(req_line, "dark_confirmed", &confirmed) || confirmed != 1 ||
            !json_get_u32(req_line, "bit_depth", &depth) || (depth != 10 && depth != 12) ||
            !json_get_u32(req_line, "camera_serial", &serial) ||
            !json_get_u32(req_line, "exposure_us", &exposure) ||
            !json_get_double(req_line, "gain_db", &gain)) {
            snprintf(err, sizeof(err), "Dark shot needs darkness confirmation, camera identity, exposure and gain");
        } else {
            json_get_u32(req_line, "archive", &archive);
            if (archive && (!dark_dir || !serial)) {
                snprintf(err, sizeof(err), "Dark archive requires a camera serial and a configured state directory");
            } else {
                const DarkShotIdentity identity = { serial, (uint16_t)depth };
                ok = camera_capture_dark_shot(cam, exposure, gain, &identity, &raw, err, sizeof(err));
                if (ok && archive && !archive_dark_frame(serial, exposure, gain, &raw)) {
                    size_t used = strlen(err);
                    snprintf(err + used, sizeof(err) - used, "%sDark frame could not be archived on server",
                             used ? "; " : "");
                }
                if (ok && err[0]) raw.header.flags |= FLAG_RESTORE_WARNING;
            }
        }
    } else if (strcmp(cmd, "snap") == 0) {
        ok = camera_get_latest_raw_frame(cam, &raw);
        if (!ok) {
            CameraStatus st;
            camera_get_status(cam, &st);
            snprintf(err, sizeof(err), "%s", st.recovery_error ? st.recovery_error :
                     (st.recovery == CAM_RECOVERY_OK ? "No fresh camera frame" : "Camera recovery in progress"));
        }
    } else {
        fprintf(stderr, "[snap] unknown cmd '%s' from %s\n", cmd, peer);
    }

    if (ok) {
        send_all(cfd, &raw.header, sizeof(raw.header));
        send_all(cfd, raw.data.data, raw.header.payload_size);
        printf("[snap] sent lossless RAW%u (%ux%u, exp=%.2fms) to %s\n",
               raw.header.bit_depth, raw.header.width, raw.header.height,
               raw.header.exposure_us / 1000.0, peer);
        fflush(stdout);
    }

    if (err[0]) {
        if (!ok) send_all(cfd, "ERR ", 4);
        send_all(cfd, err, strlen(err));
        send_all(cfd, "\n", 1);
    }

    framebuf_free(&raw);
    close(cfd);
    return NULL;
}

/* ---------------- Accept loops ---------------- */

typedef struct {
    int     lfd;
    Camera *cam;
    void *(*handler)(void *);
} AcceptArg;

static void *accept_loop(void *arg) {
    AcceptArg *aa = (AcceptArg *)arg;
    while (!atomic_load(&g_stop)) {
        struct pollfd pfd = { aa->lfd, POLLIN, 0 };
        int pr = poll(&pfd, 1, 250);
        if (pr <= 0) continue;

        struct sockaddr_in caddr;
        socklen_t clen = sizeof(caddr);
        int cfd = accept(aa->lfd, (struct sockaddr *)&caddr, &clen);
        if (cfd < 0) continue;

        ClientArg *ca = (ClientArg *)malloc(sizeof(*ca));
        if (!ca) {
            close(cfd);
            continue;
        }
        ca->cfd = cfd;
        ca->cam = aa->cam;
        char ip[INET_ADDRSTRLEN] = { 0 };
        inet_ntop(AF_INET, &caddr.sin_addr, ip, sizeof(ip));
        snprintf(ca->peer, sizeof(ca->peer), "%s:%u", ip, ntohs(caddr.sin_port));

        pthread_t tid;
        if (pthread_create(&tid, NULL, aa->handler, ca) == 0) {
            pthread_detach(tid);
        } else {
            close(cfd);
            free(ca);
        }
    }
    return NULL;
}

static const char *prepare_dark_dir(void) {
    static char path[PATH_MAX];
    const char *override = getenv("RAWCAM_DARK_DIR");
    if (override && *override) {
        int n = snprintf(path, sizeof(path), "%s", override);
        if (n < 0 || (size_t)n >= sizeof(path)) return NULL;
    } else {
        ssize_t length = readlink("/proc/self/exe", path, sizeof(path) - 1);
        if (length < 0 || (size_t)length >= sizeof(path) - 1) return NULL;
        path[length] = '\0';
        char *filename = strrchr(path, '/');
        if (!filename) return NULL;
        *filename = '\0';
        char *bin_dir = strrchr(path, '/');
        if (!bin_dir || (size_t)(bin_dir - path) + sizeof("/dark") > sizeof(path)) return NULL;
        strcpy(bin_dir, "/dark");
    }

    if (mkdir(path, 0700) < 0 && errno != EEXIST) return NULL;
    struct stat st;
    return stat(path, &st) == 0 && S_ISDIR(st.st_mode) && access(path, W_OK | X_OK) == 0 ? path : NULL;
}

int main(int argc, char **argv) {
    uint16_t ctrl_port = 5600;
    uint16_t stream_port = 5601;
    uint16_t snap_port = 5602;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--ctrl-port") == 0 && i + 1 < argc) {
            ctrl_port = (uint16_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--stream-port") == 0 && i + 1 < argc) {
            stream_port = (uint16_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--snap-port") == 0 && i + 1 < argc) {
            snap_port = (uint16_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Usage: %s [--ctrl-port 5600] [--stream-port 5601] [--snap-port 5602]\n", argv[0]);
            return 0;
        }
    }

    dark_dir = prepare_dark_dir();
    if (dark_dir) printf("[dark] Archive directory: %s\n", dark_dir);
    else fprintf(stderr, "[dark] Could not prepare archive directory\n");

    signal(SIGPIPE, SIG_IGN);
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    Camera cam;
    char err[256] = { 0 };
    if (!camera_init(&cam, err, sizeof(err))) {
        fprintf(stderr, "[error] Camera init failed: %s\n", err);
        return 1;
    }
    CameraStatus st0;
    camera_get_status(&cam, &st0);
    if (st0.camera_serial) {
        load_bpx4_file_into_camera(&cam, st0.camera_serial, st0.bit_depth);
    }

    if (!camera_start_capture(&cam, err, sizeof(err))) {
        fprintf(stderr, "[error] Camera start_capture failed: %s\n", err);
        camera_shutdown(&cam);
        return 1;
    }

    CameraStatus st;
    camera_get_status(&cam, &st);
    printf("[rawcamd] Model=%s video=%s subdev=%s i2c=%s fmt=%ux%u RAW%u stride=%u mode=%s max_fps=%.2f\n",
           st.camera_model, st.video_dev, st.subdev_dev, st.i2c_dev,
           st.width, st.height, st.bit_depth, st.stride, st.stream_mode, st.sensor_max_fps);

    int ctrl_lfd = create_listen_socket(ctrl_port);
    int stream_lfd = create_listen_socket(stream_port);
    int snap_lfd = create_listen_socket(snap_port);
    if (ctrl_lfd < 0 || stream_lfd < 0 || snap_lfd < 0) {
        fprintf(stderr, "[error] Failed to bind ports %u/%u/%u: %s\n",
                ctrl_port, stream_port, snap_port, strerror(errno));
        if (ctrl_lfd >= 0) close(ctrl_lfd);
        if (stream_lfd >= 0) close(stream_lfd);
        if (snap_lfd >= 0) close(snap_lfd);
        camera_shutdown(&cam);
        return 1;
    }

    printf("[rawcamd] Listening on ctrl:%u stream:%u snap:%u\n", ctrl_port, stream_port, snap_port);
    fflush(stdout);

    AcceptArg ctrl_arg   = { ctrl_lfd,   &cam, ctrl_client_thread };
    AcceptArg stream_arg = { stream_lfd, &cam, stream_client_thread };
    AcceptArg snap_arg   = { snap_lfd,   &cam, snap_client_thread };

    pthread_t ctrl_thr, stream_thr, snap_thr;
    pthread_create(&ctrl_thr, NULL, accept_loop, &ctrl_arg);
    pthread_create(&stream_thr, NULL, accept_loop, &stream_arg);
    pthread_create(&snap_thr, NULL, accept_loop, &snap_arg);

    while (!atomic_load(&g_stop)) {
        camera_poll_recovery(&cam);
        usleep(200000);
    }

    printf("[rawcamd] Shutting down...\n");
    close(ctrl_lfd);
    close(stream_lfd);
    close(snap_lfd);
    pthread_join(ctrl_thr, NULL);
    pthread_join(stream_thr, NULL);
    pthread_join(snap_thr, NULL);
    camera_shutdown(&cam);
    return 0;
}
