#ifndef RAWCAM_IMX585_H
#define RAWCAM_IMX585_H

#include "camera.h"

/* Match all camera nodes in one RP1-CFE media graph. */
bool imx585_discover(Camera *cam);
bool imx585_layout(Camera *cam, int mode, unsigned x, unsigned y, unsigned w, unsigned h, char *err, size_t n);
const char *imx585_reset_stopped(Camera *cam);
bool imx585_configure(Camera *cam, char *err, size_t n);
bool imx585_measurement_setup(Camera *cam);
bool imx585_set_limits(Camera *cam, double line_us);
bool imx585_timing(Camera *cam, uint32_t us, double fps, char *err, size_t n);
bool imx585_gain(Camera *cam, double db);
bool imx585_readback(Camera *cam, uint32_t *us, uint32_t *gain_x10, uint32_t *fps_x100);
bool imx585_native_json(Camera *cam, char *out, size_t n);
bool imx585_set_native(Camera *cam, const char *name, int value, char *err, size_t n);
#endif
