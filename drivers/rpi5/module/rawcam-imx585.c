// SPDX-License-Identifier: GPL-2.0
/*
 * TC-IMX585 mono SDR driver derived from raspberrypi/linux rpi-6.18.y
 * drivers/media/i2c/sony-starvis2.c. Retains the RP1 full-frame RAW12 mode.
 *
 * Copyright (C) 2026 Ideas On Board Oy.
 *
 * Based on Sony IMX678 driver prepared by Will Whang & Soho Enterprise Ltd.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/property.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-rect.h>
#include <media/v4l2-subdev.h>

/* Standby or streaming mode */
#define STARVIS2_REG_MODE_SELECT          CCI_REG8(0x3000)
#define STARVIS2_MODE_STANDBY             0x01
#define STARVIS2_MODE_STREAMING           0x00
#define STARVIS2_STREAM_DELAY_US          25000
#define STARVIS2_STREAM_DELAY_RANGE_US    1000

/* XVS/XHS sync control */
#define STARVIS2_REG_XMSTA                CCI_REG8(0x3002)
#define STARVIS2_REG_XXS_DRV              CCI_REG8(0x30a6)
#define STARVIS2_REG_XXS_OUTSEL           CCI_REG8(0x30a4)

/* Clk selection */
#define STARVIS2_REG_INCK_SEL             CCI_REG8(0x3014)

/* Link Speed */
#define STARVIS2_REG_DATARATE_SEL         CCI_REG8(0x3015)

/* Lane Count */
#define STARVIS2_REG_LANEMODE             CCI_REG8(0x3040)

/* VMAX - Frame Length in Lines */
#define STARVIS2_REG_VMAX                 CCI_REG24_LE(0x3028)
#define STARVIS2_VMAX_MAX                 0xfffff

/* HMAX - Line Length in Cycles (8 Pixels) */
#define STARVIS2_REG_HMAX                 CCI_REG16_LE(0x302c)
#define STARVIS2_HMAX_MAX                 0xffff

/* SHR internal */
#define STARVIS2_REG_SHR                  CCI_REG24_LE(0x3050)
#define STARVIS2_SHR_MIN                  8

/* SDR integration is VMAX - SHR0. Both registers count in steps of two lines. */
#define STARVIS2_EXPOSURE_MIN             2
#define STARVIS2_EXPOSURE_STEP            2
#define STARVIS2_EXPOSURE_DEFAULT         1000

/*
 * Gain control
 * Range is from 0 to 100 (0dB - 30dB) analogue gain with 0.3dB step size
 * Values from 101 to 240 are valid but correspond to additional digital gain
 * (0.3dB - 42dB).
 */
#define STARVIS2_REG_GAIN			CCI_REG16_LE(0x306c)
#define STARVIS2_ANA_GAIN_MIN_NORMAL      0
#define STARVIS2_ANA_GAIN_MIN_HCG         34
#define STARVIS2_ANA_GAIN_MAX_NORMAL      240
#define STARVIS2_ANA_GAIN_STEP            1
#define STARVIS2_ANA_GAIN_DEFAULT         0

#define STARVIS2_REG_FDG_SEL0		CCI_REG8(0x3030)
#define STARVIS2_FDG_SEL0_HCG		BIT(0)

/* Crop */
#define STARVIS2_REG_WINMODE		CCI_REG8(0x3018)
#define STARVIS2_REG_WINMODE_MASK	0x0f
#define STARVIS2_REG_PIX_HST		CCI_REG16_LE(0x303c)
#define STARVIS2_REG_PIX_HWIDTH		CCI_REG16_LE(0x303e)
#define STARVIS2_REG_PIX_VST		CCI_REG16_LE(0x3044)
#define STARVIS2_REG_PIX_VWIDTH		CCI_REG16_LE(0x3046)

/* Flip */
#define STARVIS2_REG_WINMODEH             CCI_REG8(0x3020)
#define STARVIS2_REG_WINMODEV             CCI_REG8(0x3021)

/* Sensor Identification */
#define STARVIS2_REG_MONOCHROME		CCI_REG8(0x5a18)
#define STARVIS2_TYPE			BIT(0)
#define IMX678_MODULE_ID_DELAY		80000

/* Common configuration registers */
#define STARVIS2_REG_WDMODE               CCI_REG8(0x301a)
#define STARVIS2_REG_ADDMODE              CCI_REG8(0x301b)
#define STARVIS2_REG_THIN_V_EN            CCI_REG8(0x301c)
#define STARVIS2_REG_VCMODE               CCI_REG8(0x301e)
#define STARVIS2_REG_ADBIT                CCI_REG8(0x3022)
#define IMX585_ADBIT_12BIT                0x02
#define STARVIS2_REG_MDBIT                CCI_REG8(0x3023)
#define STARVIS2_REG_GAIN_PGC_FIDMD       CCI_REG8(0x3400)

/* Test pattern generator */
#define STARVIS2_REG_TPG_EN_DUOUT		CCI_REG8(0x30e0)
#define STARVIS2_REG_TPG_PATSEL_DUOUT	CCI_REG8(0x30e2)
#define STARVIS2_TPG_ALL_000		0
#define STARVIS2_TPG_ALL_FFF		1
#define STARVIS2_TPG_ALL_555		2
#define STARVIS2_TPG_ALL_AAA		3
#define STARVIS2_TPG_TOG_555_AAA	4
#define STARVIS2_TPG_TOG_AAA_555	5
#define STARVIS2_TPG_TOG_000_555	6
#define STARVIS2_TPG_TOG_555_000	7
#define STARVIS2_TPG_TOG_000_FFF	8
#define STARVIS2_TPG_TOG_FFF_000	9
#define STARVIS2_TPG_H_COLOR_BARS	10
#define STARVIS2_TPG_V_COLOR_BARS	11
#define STARVIS2_REG_TPG_COLORWIDTH	CCI_REG8(0x30e4)
#define STARVIS2_TPG_COLORWIDTH_80PIX	0
#define STARVIS2_TPG_COLORWIDTH_160PIX	1
#define STARVIS2_TPG_COLORWIDTH_320PIX	2
#define STARVIS2_TPG_COLORWIDTH_640PIX	3

#define STARVIS2_REG_INTERFACE_SEL	CCI_REG8(0x4e3c)
#define STARVIS2_INTERFACE_2L_4L	0x07
#define STARVIS2_INTERFACE_8L_2x4L	0x7f

/* Minimum output resolution */
#define IMX678_PIXEL_ARRAY_MIN_WIDTH	1040
#define IMX678_PIXEL_ARRAY_MIN_HEIGHT	956

/* Sensor windowing register alignment */
#define IMX678_CROP_HWIDTH_ALIGN	16
#define IMX678_CROP_VWIDTH_ALIGN	4
#define IMX678_CROP_HST_ALIGN		4
#define IMX678_CROP_VST_ALIGN		4

/* Subdev pads */
#define STARVIS2_SOURCE_PAD		0

enum starvis2_type {
	STARVIS2_COLOR = 0,
	STARVIS2_MONOCHROME = 1,
};

enum starvis2_lanemode {
	STARVIS2_LANEMODE_2L = 1,
	STARVIS2_LANEMODE_4L = 3,
};

/* Link frequency setup (DDR: lane rate = 2 x link freq) */
enum {
	STARVIS2_LINK_FREQ_1188MHZ = 0x00,
	STARVIS2_LINK_FREQ_1039MHZ = 0x01,
	STARVIS2_LINK_FREQ_891MHZ = 0x02,
	STARVIS2_LINK_FREQ_720MHZ = 0x03,
	STARVIS2_LINK_FREQ_594MHZ = 0x04,
	STARVIS2_LINK_FREQ_445MHZ = 0x05,
	STARVIS2_LINK_FREQ_360MHZ = 0x06,
	STARVIS2_LINK_FREQ_297MHZ = 0x07,
};

static const u64 link_freqs[] = {
	[STARVIS2_LINK_FREQ_297MHZ]  = 297000000,
	[STARVIS2_LINK_FREQ_360MHZ]  = 360000000,
	[STARVIS2_LINK_FREQ_445MHZ]  = 445500000,
	[STARVIS2_LINK_FREQ_594MHZ]  = 594000000,
	[STARVIS2_LINK_FREQ_720MHZ]  = 720000000,
	[STARVIS2_LINK_FREQ_891MHZ]  = 891000000,
	[STARVIS2_LINK_FREQ_1039MHZ] = 1039500000,
	[STARVIS2_LINK_FREQ_1188MHZ] = 1188000000,
};

struct starvis2_inck_cfg {
	u32 xclk_hz;   /* platform clock rate  */
	u8  inck_sel;  /* value for reg        */
};

static const struct starvis2_inck_cfg starvis2_inck_table[] = {
	{ 74250000, 0x00 },
	{ 37125000, 0x01 },
	{ 72000000, 0x02 },
	{ 27000000, 0x03 },
	{ 24000000, 0x04 },
	{ 36000000, 0x05 },
	{ 18000000, 0x06 },
	{ 13500000, 0x07 },
};

static const char * const starvis2_tpg_menu[] = {
	"Disabled",
	"All 000h",
	"All FFFh",
	"All 555h",
	"All AAAh",
	"Toggle 555/AAAh",
	"Toggle AAA/555h",
	"Toggle 000/555h",
	"Toggle 555/000h",
	"Toggle 000/FFFh",
	"Toggle FFF/000h",
	"Horizontal color bars",
	"Vertical color bars",
};

static const int starvis2_tpg_val[] = {
	STARVIS2_TPG_ALL_000,
	STARVIS2_TPG_ALL_000,
	STARVIS2_TPG_ALL_FFF,
	STARVIS2_TPG_ALL_555,
	STARVIS2_TPG_ALL_AAA,
	STARVIS2_TPG_TOG_555_AAA,
	STARVIS2_TPG_TOG_AAA_555,
	STARVIS2_TPG_TOG_000_555,
	STARVIS2_TPG_TOG_555_000,
	STARVIS2_TPG_TOG_000_FFF,
	STARVIS2_TPG_TOG_FFF_000,
	STARVIS2_TPG_H_COLOR_BARS,
	STARVIS2_TPG_V_COLOR_BARS,
};

/* Common configuration */
static const u32 codes_monochrome[] = {
	MEDIA_BUS_FMT_Y12_1X12,
};

struct starvis2_variant {
	const char *name;
	u32 id_reg;
	u32 id_mask;
	u32 id_value;
	struct v4l2_rect native_area;
	struct v4l2_rect active_area;
	u64 pixel_rate;
	unsigned int pix_per_clk;
	const struct cci_reg_sequence *common_regs;
	unsigned int num_common_regs;
	unsigned int vmax_default;
	const u16 *hmax_min_link_freq;
	u16 hmax_min_pixel_array;
};

static const struct cci_reg_sequence imx585_common_regs[] = {
	{ STARVIS2_REG_THIN_V_EN, 0x00 },
	{ STARVIS2_REG_VCMODE, 0x01 },
	{ CCI_REG8(0x306b), 0x00 },
	{ STARVIS2_REG_GAIN_PGC_FIDMD, 0x01 },

	{ CCI_REG8(0x3460), 0x21 },
	{ CCI_REG8(0x3478), 0xa1 },
	{ CCI_REG8(0x347c), 0x01 },
	{ CCI_REG8(0x3480), 0x01 },
	{ CCI_REG8(0x3930), 0x0c },
	{ CCI_REG8(0x3931), 0x01 },
	{ CCI_REG8(0x3a4c), 0x39 },
	{ CCI_REG8(0x3a4d), 0x01 },
	{ CCI_REG8(0x3a4e), 0x14 },
	{ CCI_REG8(0x3a50), 0x48 },
	{ CCI_REG8(0x3a51), 0x01 },
	{ CCI_REG8(0x3a52), 0x14 },
	{ CCI_REG8(0x3a56), 0x00 },
	{ CCI_REG8(0x3a5a), 0x00 },
	{ CCI_REG8(0x3a5e), 0x00 },
	{ CCI_REG8(0x3a62), 0x00 },
	{ CCI_REG8(0x3a6a), 0x20 },
	{ CCI_REG8(0x3a6c), 0x42 },
	{ CCI_REG8(0x3a6e), 0xa0 },
	{ CCI_REG8(0x3b2c), 0x0c },
	{ CCI_REG8(0x3b30), 0x1c },
	{ CCI_REG8(0x3b34), 0x0c },
	{ CCI_REG8(0x3b38), 0x1c },
	{ CCI_REG8(0x3ba0), 0x0c },
	{ CCI_REG8(0x3ba4), 0x1c },
	{ CCI_REG8(0x3ba8), 0x0c },
	{ CCI_REG8(0x3bac), 0x1c },
	{ CCI_REG8(0x3d3c), 0x11 },
	{ CCI_REG8(0x3d46), 0x0b },
	{ CCI_REG8(0x3de0), 0x3f },
	{ CCI_REG8(0x3de1), 0x08 },
	{ CCI_REG8(0x3e10), 0x10 },
	{ CCI_REG8(0x3e14), 0x87 },
	{ CCI_REG8(0x3e16), 0x91 },
	{ CCI_REG8(0x3e18), 0x91 },
	{ CCI_REG8(0x3e1a), 0x87 },
	{ CCI_REG8(0x3e1c), 0x78 },
	{ CCI_REG8(0x3e1e), 0x50 },
	{ CCI_REG8(0x3e20), 0x50 },
	{ CCI_REG8(0x3e22), 0x50 },
	{ CCI_REG8(0x3e24), 0x87 },
	{ CCI_REG8(0x3e26), 0x91 },
	{ CCI_REG8(0x3e28), 0x91 },
	{ CCI_REG8(0x3e2a), 0x87 },
	{ CCI_REG8(0x3e2c), 0x78 },
	{ CCI_REG8(0x3e2e), 0x50 },
	{ CCI_REG8(0x3e30), 0x50 },
	{ CCI_REG8(0x3e32), 0x50 },
	{ CCI_REG8(0x3e34), 0x87 },
	{ CCI_REG8(0x3e36), 0x91 },
	{ CCI_REG8(0x3e38), 0x91 },
	{ CCI_REG8(0x3e3a), 0x87 },
	{ CCI_REG8(0x3e3c), 0x78 },
	{ CCI_REG8(0x3e3e), 0x50 },
	{ CCI_REG8(0x3e40), 0x50 },
	{ CCI_REG8(0x3e42), 0x50 },
	{ CCI_REG8(0x4054), 0x64 },
	{ CCI_REG8(0x4148), 0xfe },
	{ CCI_REG8(0x4149), 0x05 },
	{ CCI_REG8(0x414a), 0xff },
	{ CCI_REG8(0x414b), 0x05 },
	{ CCI_REG8(0x420a), 0x03 },
	{ CCI_REG8(0x4231), 0x08 },
	{ CCI_REG8(0x423d), 0x9c },
	{ CCI_REG8(0x4242), 0xb4 },
	{ CCI_REG8(0x4246), 0xb4 },
	{ CCI_REG8(0x424e), 0xb4 },
	{ CCI_REG8(0x425c), 0xb4 },
	{ CCI_REG8(0x425e), 0xb6 },
	{ CCI_REG8(0x426c), 0xb4 },
	{ CCI_REG8(0x426e), 0xb6 },
	{ CCI_REG8(0x428c), 0xb4 },
	{ CCI_REG8(0x428e), 0xb6 },
	{ CCI_REG8(0x4708), 0x00 },
	{ CCI_REG8(0x4709), 0x00 },
	{ CCI_REG8(0x470a), 0xff },
	{ CCI_REG8(0x470b), 0x03 },
	{ CCI_REG8(0x470c), 0x00 },
	{ CCI_REG8(0x470d), 0x00 },
	{ CCI_REG8(0x470e), 0xff },
	{ CCI_REG8(0x470f), 0x03 },
	{ CCI_REG8(0x47eb), 0x1c },
	{ CCI_REG8(0x47f0), 0xa6 },
	{ CCI_REG8(0x47f2), 0xa6 },
	{ CCI_REG8(0x47f4), 0xa0 },
	{ CCI_REG8(0x47f6), 0x96 },
	{ CCI_REG8(0x4808), 0xa6 },
	{ CCI_REG8(0x480a), 0xa6 },
	{ CCI_REG8(0x480c), 0xa0 },
	{ CCI_REG8(0x480e), 0x96 },
	{ CCI_REG8(0x492c), 0xb2 },
	{ CCI_REG8(0x4930), 0x03 },
	{ CCI_REG8(0x4932), 0x03 },
	{ CCI_REG8(0x4936), 0x5b },
	{ CCI_REG8(0x4938), 0x82 },
	{ CCI_REG8(0x493c), 0x23 },
	{ CCI_REG8(0x493e), 0x23 },
	{ CCI_REG8(0x4940), 0x23 },
	{ CCI_REG8(0x4ba8), 0x1c },
	{ CCI_REG8(0x4ba9), 0x03 },
	{ CCI_REG8(0x4bac), 0x1c },
	{ CCI_REG8(0x4bad), 0x1c },
	{ CCI_REG8(0x4bae), 0x1c },
	{ CCI_REG8(0x4baf), 0x1c },
	{ CCI_REG8(0x4bb0), 0x1c },
	{ CCI_REG8(0x4bb1), 0x1c },
	{ CCI_REG8(0x4bb2), 0x1c },
	{ CCI_REG8(0x4bb3), 0x1c },
	{ CCI_REG8(0x4bb4), 0x1c },
	{ CCI_REG8(0x4bb8), 0x03 },
	{ CCI_REG8(0x4bb9), 0x03 },
	{ CCI_REG8(0x4bba), 0x03 },
	{ CCI_REG8(0x4bbb), 0x03 },
	{ CCI_REG8(0x4bbc), 0x03 },
	{ CCI_REG8(0x4bbd), 0x03 },
	{ CCI_REG8(0x4bbe), 0x03 },
	{ CCI_REG8(0x4bbf), 0x03 },
	{ CCI_REG8(0x4bc0), 0x03 },
	{ CCI_REG8(0x4c14), 0x87 },
	{ CCI_REG8(0x4c16), 0x91 },
	{ CCI_REG8(0x4c18), 0x91 },
	{ CCI_REG8(0x4c1a), 0x87 },
	{ CCI_REG8(0x4c1c), 0x78 },
	{ CCI_REG8(0x4c1e), 0x50 },
	{ CCI_REG8(0x4c20), 0x50 },
	{ CCI_REG8(0x4c22), 0x50 },
	{ CCI_REG8(0x4c24), 0x87 },
	{ CCI_REG8(0x4c26), 0x91 },
	{ CCI_REG8(0x4c28), 0x91 },
	{ CCI_REG8(0x4c2a), 0x87 },
	{ CCI_REG8(0x4c2c), 0x78 },
	{ CCI_REG8(0x4c2e), 0x50 },
	{ CCI_REG8(0x4c30), 0x50 },
	{ CCI_REG8(0x4c32), 0x50 },
	{ CCI_REG8(0x4c34), 0x87 },
	{ CCI_REG8(0x4c36), 0x91 },
	{ CCI_REG8(0x4c38), 0x91 },
	{ CCI_REG8(0x4c3a), 0x87 },
	{ CCI_REG8(0x4c3c), 0x78 },
	{ CCI_REG8(0x4c3e), 0x50 },
	{ CCI_REG8(0x4c40), 0x50 },
	{ CCI_REG8(0x4c42), 0x50 },
	{ CCI_REG8(0x4d12), 0x1f },
	{ CCI_REG8(0x4d13), 0x1e },
	{ CCI_REG8(0x4d26), 0x33 },
	{ CCI_REG8(0x4e0e), 0x59 },
	{ CCI_REG8(0x4e14), 0x55 },
	{ CCI_REG8(0x4e16), 0x59 },
	{ CCI_REG8(0x4e1e), 0x3b },
	{ CCI_REG8(0x4e20), 0x47 },
	{ CCI_REG8(0x4e22), 0x54 },
	{ CCI_REG8(0x4e26), 0x81 },
	{ CCI_REG8(0x4e2c), 0x7d },
	{ CCI_REG8(0x4e2e), 0x81 },
	{ CCI_REG8(0x4e36), 0x63 },
	{ CCI_REG8(0x4e38), 0x6f },
	{ CCI_REG8(0x4e3a), 0x7c },
	{ CCI_REG8(0x4f3a), 0x3c },
	{ CCI_REG8(0x4f3c), 0x46 },
	{ CCI_REG8(0x4f3e), 0x59 },
	{ CCI_REG8(0x4f42), 0x64 },
	{ CCI_REG8(0x4f44), 0x6e },
	{ CCI_REG8(0x4f46), 0x81 },
	{ CCI_REG8(0x4f4a), 0x82 },
	{ CCI_REG8(0x4f5a), 0x81 },
	{ CCI_REG8(0x4f62), 0xaa },
	{ CCI_REG8(0x4f72), 0xa9 },
	{ CCI_REG8(0x4f78), 0x36 },
	{ CCI_REG8(0x4f7a), 0x41 },
	{ CCI_REG8(0x4f7c), 0x61 },
	{ CCI_REG8(0x4f7d), 0x01 },
	{ CCI_REG8(0x4f7e), 0x7c },
	{ CCI_REG8(0x4f7f), 0x01 },
	{ CCI_REG8(0x4f80), 0x77 },
	{ CCI_REG8(0x4f82), 0x7b },
	{ CCI_REG8(0x4f88), 0x37 },
	{ CCI_REG8(0x4f8a), 0x40 },
	{ CCI_REG8(0x4f8c), 0x62 },
	{ CCI_REG8(0x4f8d), 0x01 },
	{ CCI_REG8(0x4f8e), 0x76 },
	{ CCI_REG8(0x4f8f), 0x01 },
	{ CCI_REG8(0x4f90), 0x5e },
	{ CCI_REG8(0x4f91), 0x02 },
	{ CCI_REG8(0x4f92), 0x69 },
	{ CCI_REG8(0x4f93), 0x02 },
	{ CCI_REG8(0x4f94), 0x89 },
	{ CCI_REG8(0x4f95), 0x02 },
	{ CCI_REG8(0x4f96), 0xa4 },
	{ CCI_REG8(0x4f97), 0x02 },
	{ CCI_REG8(0x4f98), 0x9f },
	{ CCI_REG8(0x4f99), 0x02 },
	{ CCI_REG8(0x4f9a), 0xa3 },
	{ CCI_REG8(0x4f9b), 0x02 },
	{ CCI_REG8(0x4fa0), 0x5f },
	{ CCI_REG8(0x4fa1), 0x02 },
	{ CCI_REG8(0x4fa2), 0x68 },
	{ CCI_REG8(0x4fa3), 0x02 },
	{ CCI_REG8(0x4fa4), 0x8a },
	{ CCI_REG8(0x4fa5), 0x02 },
	{ CCI_REG8(0x4fa6), 0x9e },
	{ CCI_REG8(0x4fa7), 0x02 },
	{ CCI_REG8(0x519e), 0x79 },
	{ CCI_REG8(0x51a6), 0xa1 },
	{ CCI_REG8(0x51f0), 0xac },
	{ CCI_REG8(0x51f2), 0xaa },
	{ CCI_REG8(0x51f4), 0xa5 },
	{ CCI_REG8(0x51f6), 0xa0 },
	{ CCI_REG8(0x5200), 0x9b },
	{ CCI_REG8(0x5202), 0x91 },
	{ CCI_REG8(0x5204), 0x87 },
	{ CCI_REG8(0x5206), 0x82 },
	{ CCI_REG8(0x5208), 0xac },
	{ CCI_REG8(0x520a), 0xaa },
	{ CCI_REG8(0x520c), 0xa5 },
	{ CCI_REG8(0x520e), 0xa0 },
	{ CCI_REG8(0x5210), 0x9b },
	{ CCI_REG8(0x5212), 0x91 },
	{ CCI_REG8(0x5214), 0x87 },
	{ CCI_REG8(0x5216), 0x82 },
	{ CCI_REG8(0x5218), 0xac },
	{ CCI_REG8(0x521a), 0xaa },
	{ CCI_REG8(0x521c), 0xa5 },
	{ CCI_REG8(0x521e), 0xa0 },
	{ CCI_REG8(0x5220), 0x9b },
	{ CCI_REG8(0x5222), 0x91 },
	{ CCI_REG8(0x5224), 0x87 },
	{ CCI_REG8(0x5226), 0x82 },
	{ CCI_REG8(0x5b3c), 0x07 },

	{ STARVIS2_REG_WDMODE, 0x00 },
	{ STARVIS2_REG_MDBIT, 0x01 },
	{ STARVIS2_REG_XXS_DRV, 0x00 },
};

static const u16 imx585_min_hmax_2lane[] = {
	[STARVIS2_LINK_FREQ_297MHZ] = 2984,
	[STARVIS2_LINK_FREQ_360MHZ] = 2464,
	[STARVIS2_LINK_FREQ_445MHZ] = 2004,
	[STARVIS2_LINK_FREQ_594MHZ] = 1512,
	[STARVIS2_LINK_FREQ_720MHZ] = 1226,
	[STARVIS2_LINK_FREQ_891MHZ] = 996,
	[STARVIS2_LINK_FREQ_1039MHZ] = 856,
	[STARVIS2_LINK_FREQ_1188MHZ] = 856,
};

const struct starvis2_variant imx585_variant_def = {
	.name = "imx585",
	.id_reg = CCI_REG16_LE(0x5a1d),
	.id_mask = 0x3ff,
	.id_value = 0x259,
	.native_area = {
		.top = 0,
		.left = 0,
		.width = 3857,
		.height = 2201,
	},
	.active_area = {
		.top = 20,
		.left = 0,
		.width = 3856,
		.height = 2180,
	},
	.pixel_rate = 594000000,
	.pix_per_clk = 8,
	.common_regs = imx585_common_regs,
	.num_common_regs = ARRAY_SIZE(imx585_common_regs),
	.vmax_default = 2250,
	.hmax_min_link_freq = imx585_min_hmax_2lane,
	.hmax_min_pixel_array = 550,
};

struct starvis2_model_info {
	enum starvis2_type type;
	const u32 *codes;
	unsigned int num_codes;
	const struct starvis2_variant *variant;

	const struct starvis2_model_info *auto_detect_colour;
	const struct starvis2_model_info *auto_detect_mono;
};

static const struct starvis2_model_info imx585_aamr_info = {
	.type = STARVIS2_MONOCHROME,
	.codes = codes_monochrome,
	.num_codes = ARRAY_SIZE(codes_monochrome),
	.variant = &imx585_variant_def,
};

static const char * const starvis2_supply_name[] = {
	"avdd",  /* Analog (3.3V) supply */
	"dvdd",  /* Digital Core (1.1V) supply */
	"ovdd",  /* IF (1.8V) supply */
};

struct starvis2 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *cci;

	const struct starvis2_model_info *info;
	const struct starvis2_variant *variant;

	struct clk *xclk;
	u32 xclk_freq;

	/* chosen INCK_SEL register value */
	u8 inck_sel_val;

	/* Link configurations */
	enum starvis2_lanemode lane_mode;
	unsigned long link_freq_bitmap;

	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(starvis2_supply_name)];

	struct v4l2_ctrl_handler ctrl_handler;

	/* V4L2 Controls */
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *hcg;

	/* Track VMAX for exposure updates */
	u32 vmax;
};

static inline struct starvis2 *to_starvis2(struct v4l2_subdev *_sd)
{
	return container_of_const(_sd, struct starvis2, sd);
}

static u32 starvis2_default_mbus_code(struct starvis2 *starvis2)
{
	return starvis2->info->codes[0];
}

static bool starvis2_mbus_code_supported(struct starvis2 *starvis2, u32 code)
{
	for (unsigned int i = 0; i < starvis2->info->num_codes; i++) {
		if (starvis2->info->codes[i] == code)
			return true;
	}

	return false;
}

#include "rawcam-imx585-controls.h"

static int starvis2_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct starvis2 *starvis2 = container_of_const(ctrl->handler, struct
						       starvis2, ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&starvis2->sd);
	const struct starvis2_variant *variant = starvis2->variant;
	const struct v4l2_mbus_framefmt *format;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&starvis2->sd);
	format = v4l2_subdev_state_get_format(state, STARVIS2_SOURCE_PAD);

	if (ctrl->id == RAWCAM_CID_HCG && ctrl->val &&
	    starvis2->gain->val < STARVIS2_ANA_GAIN_MIN_HCG)
		return -ERANGE;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 current_exposure = starvis2->exposure->cur.val;

		starvis2->vmax = format->height + ctrl->val;

		current_exposure = clamp_t(u32, current_exposure,
					   STARVIS2_EXPOSURE_MIN,
					   starvis2->vmax - STARVIS2_SHR_MIN);
		ret = __v4l2_ctrl_modify_range(starvis2->exposure,
					       STARVIS2_EXPOSURE_MIN,
					       starvis2->vmax - STARVIS2_SHR_MIN,
					       STARVIS2_EXPOSURE_STEP,
					       current_exposure);
		if (ret)
			return ret;
	}

	if (ctrl->id == V4L2_CID_LINK_FREQ) {
		u32 hmax = variant->hmax_min_link_freq[ctrl->val];
		s32 hblank;

		if (starvis2->lane_mode == STARVIS2_LANEMODE_4L)
			hmax = max(hmax >> 1, variant->hmax_min_pixel_array);

		hblank = hmax * variant->pix_per_clk -
					variant->active_area.width;

		ret = __v4l2_ctrl_modify_range(starvis2->hblank,
					       hblank,
					       starvis2->hblank->maximum,
					       starvis2->hblank->step,
					       hblank);
		if (ret)
			return ret;
	}

	/*
	 * Only apply control values when device is powered on (RPM ACTIVE)
	 * and streaming (usage count != 0)
	 */
	if (!pm_runtime_get_if_in_use(&client->dev))
		goto update_limits;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		cci_write(starvis2->cci, STARVIS2_REG_VMAX, starvis2->vmax,
			  &ret);
		fallthrough; /* SHR = VMAX - exposure, so update it */
	case V4L2_CID_EXPOSURE: {
		u32 shr = starvis2->vmax - starvis2->exposure->val;

		cci_write(starvis2->cci, STARVIS2_REG_SHR, shr, &ret);
		break;
	}
	case RAWCAM_CID_HCG:
		cci_write(starvis2->cci, STARVIS2_REG_FDG_SEL0, ctrl->val, &ret);
		break;
	case RAWCAM_CID_BLACK_LEVEL:
		cci_write(starvis2->cci, CCI_REG16_LE(0x30dc), ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(starvis2->cci, STARVIS2_REG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_HBLANK: {
		u32 hmax = (format->width + ctrl->val) /
						starvis2->variant->pix_per_clk;

		cci_write(starvis2->cci, STARVIS2_REG_HMAX, hmax, &ret);
		break;
	}
	case V4L2_CID_TEST_PATTERN: {
		cci_write(starvis2->cci, STARVIS2_REG_TPG_COLORWIDTH,
			  STARVIS2_TPG_COLORWIDTH_160PIX, &ret);
		cci_write(starvis2->cci, STARVIS2_REG_TPG_PATSEL_DUOUT,
			  starvis2_tpg_val[ctrl->val], &ret);
		cci_write(starvis2->cci, STARVIS2_REG_TPG_EN_DUOUT,
			  (ctrl->val) ? 1 : 0,
			  &ret);
		break;
	}
	case V4L2_CID_HFLIP:
		cci_write(starvis2->cci, STARVIS2_REG_WINMODEH, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_VFLIP:
		cci_write(starvis2->cci, STARVIS2_REG_WINMODEV, ctrl->val,
			  &ret);
		break;
	case V4L2_CID_LINK_FREQ:
		/* The STARVIS2_LINK_FREQ_ enums match up with the register */
		cci_write(starvis2->cci, STARVIS2_REG_DATARATE_SEL, ctrl->val,
			  &ret);
		break;

	default:
		dev_warn(&client->dev,
			 "ctrl(id:0x%x,val:0x%x) is not handled\n",
			 ctrl->id, ctrl->val);
		break;
	}

	pm_runtime_put(&client->dev);
update_limits:
	if (!ret && ctrl->id == RAWCAM_CID_HCG) {
		int min = ctrl->val ? STARVIS2_ANA_GAIN_MIN_HCG : 0;

		ret = __v4l2_ctrl_modify_range(starvis2->gain, min, 240, 1, min);
	}

	return ret;
}

static const struct v4l2_ctrl_ops starvis2_ctrl_ops = {
	.s_ctrl = starvis2_set_ctrl,
};

static int starvis2_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	struct starvis2 *starvis2 = to_starvis2(sd);

	if (code->index >= starvis2->info->num_codes)
		return -EINVAL;

	code->code = starvis2->info->codes[code->index];

	return 0;
}

static int starvis2_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *sd_state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	struct starvis2 *starvis2 = to_starvis2(sd);
	const struct v4l2_rect *crop;

	if (fse->index)
		return -EINVAL;

	if (!starvis2_mbus_code_supported(starvis2, fse->code))
		return -EINVAL;

	crop = v4l2_subdev_state_get_crop(sd_state, fse->pad);

	fse->min_width = crop->width;
	fse->max_width = fse->min_width;
	fse->min_height = crop->height;
	fse->max_height = fse->min_height;

	return 0;
}

static int starvis2_get_selection(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_selection *sel)
{
	struct starvis2 *starvis2 = to_starvis2(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, sel->pad);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = starvis2->variant->native_area;
		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = starvis2->variant->active_area;
		return 0;
	}

	return -EINVAL;
}

static int starvis2_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct starvis2 *starvis2 = to_starvis2(sd);
	struct v4l2_mbus_framefmt *format;
	struct v4l2_rect *crop;

	crop = v4l2_subdev_state_get_crop(state, STARVIS2_SOURCE_PAD);
	*crop = starvis2->variant->active_area;

	format = v4l2_subdev_state_get_format(state, STARVIS2_SOURCE_PAD);
	format->code = starvis2_default_mbus_code(starvis2);
	format->width = starvis2->variant->active_area.width;
	format->height = starvis2->variant->active_area.height;
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_RAW;
	format->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	format->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	format->xfer_func = V4L2_XFER_FUNC_NONE;

	return 0;
}

static const struct cci_reg_sequence imx585_sdr_regs[] = {
	{ CCI_REG8(0x301a), 0x00 },
	{ CCI_REG8(0x3024), 0x00 },
	{ CCI_REG8(0x3069), 0x00 },
	{ CCI_REG8(0x3074), 0x64 },
	{ CCI_REG8(0x3081), 0x00 },
	{ CCI_REG8(0x3930), 0x0c },
	{ CCI_REG8(0x3931), 0x01 },
	{ CCI_REG8(0x3a4c), 0x39 },
	{ CCI_REG8(0x3a4d), 0x01 },
	{ CCI_REG8(0x3a50), 0x48 },
	{ CCI_REG8(0x3a51), 0x01 },
	{ CCI_REG8(0x3e10), 0x10 },
	{ CCI_REG8(0x493c), 0x23 },
	{ CCI_REG8(0x4940), 0x23 },
};

static int starvis2_write_common(struct starvis2 *starvis2)
{
	int ret = 0;

	cci_multi_reg_write(starvis2->cci, starvis2->variant->common_regs,
			    starvis2->variant->num_common_regs, &ret);

	cci_write(starvis2->cci, STARVIS2_REG_INCK_SEL, starvis2->inck_sel_val,
		  &ret);
	cci_write(starvis2->cci, STARVIS2_REG_LANEMODE, starvis2->lane_mode,
		  &ret);

	cci_write(starvis2->cci, STARVIS2_REG_INTERFACE_SEL,
		  STARVIS2_INTERFACE_2L_4L, &ret);

	return ret;
}

static int starvis2_program_window(struct starvis2 *starvis2,
				   const struct v4l2_rect *crop)
{
	int ret = 0;

	cci_multi_reg_write(starvis2->cci, imx585_sdr_regs,
			    ARRAY_SIZE(imx585_sdr_regs), &ret);
	cci_write(starvis2->cci, CCI_REG8(0x3019), 0x01, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_ADDMODE, 0x00, &ret);
	cci_write(starvis2->cci, CCI_REG8(0x30d5), 0x04, &ret);
	cci_update_bits(starvis2->cci, STARVIS2_REG_WINMODE,
			STARVIS2_REG_WINMODE_MASK, 0x04, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_PIX_HST,
		  crop->left - starvis2->variant->active_area.left, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_PIX_HWIDTH, crop->width, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_PIX_VST,
		  crop->top - starvis2->variant->active_area.top, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_PIX_VWIDTH, crop->height, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_ADBIT, IMX585_ADBIT_12BIT, &ret);
	cci_write(starvis2->cci, STARVIS2_REG_MDBIT, 0x01, &ret);
	/* Disable digital OB clamp to prevent AVDD ripple from strobing whole frames. */
	cci_write(starvis2->cci, CCI_REG8(0x3458), 0x00, &ret);

	return ret;
}

static int starvis2_enable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 mask)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct starvis2 *starvis2 = to_starvis2(sd);
	const struct v4l2_rect *crop;
	int ret;

	ret = pm_runtime_resume_and_get(&client->dev);
	if (ret < 0)
		return ret;

	ret = starvis2_write_common(starvis2);
	if (ret)
		goto err_rpm_put;

	crop = v4l2_subdev_state_get_crop(state, pad);
	ret = starvis2_program_window(starvis2, crop);
	if (ret) {
		dev_err(&client->dev, "%s failed to set mode\n", __func__);
		goto err_rpm_put;
	}

	ret = __v4l2_ctrl_handler_setup(starvis2->sd.ctrl_handler);
	if (ret) {
		dev_err(&client->dev, "%s failed to apply user values\n",
			__func__);
		goto err_rpm_put;
	}

	cci_write(starvis2->cci, STARVIS2_REG_MODE_SELECT,
		  STARVIS2_MODE_STREAMING, &ret);
	usleep_range(STARVIS2_STREAM_DELAY_US, STARVIS2_STREAM_DELAY_US +
		     STARVIS2_STREAM_DELAY_RANGE_US);
	cci_write(starvis2->cci, STARVIS2_REG_XMSTA, 0x00, &ret);

	if (ret) {
		dev_err(&client->dev, "%s failed to start streaming\n",
			__func__);
		goto err_rpm_put;
	}

	__v4l2_ctrl_grab(starvis2->link_freq, true);
	return 0;

err_rpm_put:
	pm_runtime_put(&client->dev);

	return ret;
}

static int starvis2_disable_streams(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    u32 pad, u64 mask)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct starvis2 *starvis2 = to_starvis2(sd);
	int ret = 0;

	/* Master mode disable */
	cci_write(starvis2->cci, STARVIS2_REG_XMSTA, 0x01, &ret);
	/* Standby */
	cci_write(starvis2->cci, STARVIS2_REG_MODE_SELECT,
		  STARVIS2_MODE_STANDBY, &ret);
	if (ret)
		dev_err(&client->dev, "%s failed to stop stream\n", __func__);

	__v4l2_ctrl_grab(starvis2->link_freq, false);

	pm_runtime_put(&client->dev);

	return ret;
}

static int starvis2_power_on(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct starvis2 *starvis2 = to_starvis2(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(starvis2_supply_name),
				    starvis2->supplies);
	if (ret) {
		dev_err(&client->dev, "%s: failed to enable regulators\n",
			__func__);
		return ret;
	}

	fsleep(1); /* Tlow > 500ns */

	gpiod_set_value_cansleep(starvis2->reset_gpio, 0);

	fsleep(1); /* T3 > 1us */

	ret = clk_prepare_enable(starvis2->xclk);
	if (ret) {
		dev_err(&client->dev, "%s: failed to enable clock\n",
			__func__);
		goto reg_off;
	}

	fsleep(20); /* T4 > 20us */

	return 0;

reg_off:
	gpiod_set_value_cansleep(starvis2->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(starvis2_supply_name),
			       starvis2->supplies);

	return ret;
}

static int starvis2_power_off(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct starvis2 *starvis2 = to_starvis2(sd);

	clk_disable_unprepare(starvis2->xclk);
	gpiod_set_value_cansleep(starvis2->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(starvis2_supply_name),
			       starvis2->supplies);

	return 0;
}

static int starvis2_identify_model(struct starvis2 *sensor)
{
	struct device *dev = sensor->sd.dev;
	u64 id = 0, mono = 0;
	int ret = 0;

	cci_write(sensor->cci, STARVIS2_REG_MODE_SELECT, 0, &ret);
	fsleep(IMX678_MODULE_ID_DELAY);
	cci_read(sensor->cci, imx585_variant_def.id_reg, &id, &ret);
	cci_read(sensor->cci, STARVIS2_REG_MONOCHROME, &mono, &ret);
	cci_write(sensor->cci, STARVIS2_REG_MODE_SELECT, STARVIS2_MODE_STANDBY, &ret);
	if (ret)
		return ret;
	if ((id & imx585_variant_def.id_mask) != imx585_variant_def.id_value ||
	    !(mono & STARVIS2_TYPE))
		return dev_err_probe(dev, -ENODEV, "expected a monochrome IMX585\n");

	sensor->info = &imx585_aamr_info;
	sensor->variant = sensor->info->variant;
	return 0;
}

static const struct v4l2_subdev_video_ops starvis2_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops starvis2_pad_ops = {
	.enum_mbus_code = starvis2_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = v4l2_subdev_get_fmt,
	.get_selection = starvis2_get_selection,
	.enum_frame_size = starvis2_enum_frame_size,
	.enable_streams = starvis2_enable_streams,
	.disable_streams = starvis2_disable_streams,
};

static const struct v4l2_subdev_ops starvis2_subdev_ops = {
	.video = &starvis2_video_ops,
	.pad = &starvis2_pad_ops,
};

static const struct v4l2_subdev_internal_ops starvis2_internal_ops = {
	.init_state = starvis2_init_state,
};

static int starvis2_init_controls(struct starvis2 *starvis2)
{
	struct v4l2_ctrl_handler *ctrl_hdlr;
	struct i2c_client *client = v4l2_get_subdevdata(&starvis2->sd);
	const struct starvis2_variant *variant = starvis2->variant;
	struct v4l2_fwnode_device_properties props;
	s32 hblank, max_hblank, vblank, max_vblank;
	u32 hmax;
	int ret;

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret < 0)
		return ret;

	ctrl_hdlr = &starvis2->ctrl_handler;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 11);
	if (ret)
		return ret;

	starvis2->vmax = starvis2->variant->vmax_default;

	/* PIXEL_RATE is fixed and read-only */
	v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  starvis2->variant->pixel_rate,
			  starvis2->variant->pixel_rate, 1,
			  starvis2->variant->pixel_rate);

	starvis2->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &starvis2_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       __fls(starvis2->link_freq_bitmap),
				       __ffs(starvis2->link_freq_bitmap),
				       link_freqs);
	__v4l2_ctrl_modify_range(starvis2->link_freq,
				 __ffs(starvis2->link_freq_bitmap),
				 __fls(starvis2->link_freq_bitmap),
				 ~(starvis2->link_freq_bitmap),
				 __ffs(starvis2->link_freq_bitmap));

	vblank = starvis2->vmax - starvis2->variant->active_area.height;
	max_vblank = STARVIS2_VMAX_MAX - starvis2->variant->active_area.height;
	starvis2->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops,
					     V4L2_CID_VBLANK, vblank, max_vblank,
					     2, vblank);

	hmax = variant->hmax_min_link_freq[starvis2->link_freq->val];
	if (starvis2->lane_mode == STARVIS2_LANEMODE_4L)
		hmax = max(hmax >> 1, variant->hmax_min_pixel_array);

	hblank = hmax * starvis2->variant->pix_per_clk -
					starvis2->variant->active_area.width;
	max_hblank = STARVIS2_HMAX_MAX * starvis2->variant->pix_per_clk -
		     starvis2->variant->active_area.width;
	starvis2->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops,
					     V4L2_CID_HBLANK, hblank, max_hblank,
					     starvis2->variant->pix_per_clk,
					     hblank);

	starvis2->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops,
					       V4L2_CID_EXPOSURE,
					       STARVIS2_EXPOSURE_MIN,
					       starvis2->variant->vmax_default -
					       STARVIS2_SHR_MIN,
					       STARVIS2_EXPOSURE_STEP,
					       STARVIS2_EXPOSURE_DEFAULT);

	starvis2->gain = v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops,
					   V4L2_CID_ANALOGUE_GAIN, 0, 240, 1, 0);
	static const struct v4l2_ctrl_config hcg = {
		.ops = &starvis2_ctrl_ops, .id = RAWCAM_CID_HCG,
		.name = "High Conversion Gain", .type = V4L2_CTRL_TYPE_BOOLEAN,
		.min = 0, .max = 1, .step = 1, .def = 0,
	};
	static const struct v4l2_ctrl_config black_level = {
		.ops = &starvis2_ctrl_ops, .id = RAWCAM_CID_BLACK_LEVEL,
		.name = "Black Level Code", .type = V4L2_CTRL_TYPE_INTEGER,
		.min = 0, .max = 1023, .step = 1, .def = 50,
	};
	starvis2->hcg = v4l2_ctrl_new_custom(ctrl_hdlr, &hcg, NULL);
	v4l2_ctrl_new_custom(ctrl_hdlr, &black_level, NULL);

	v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops, V4L2_CID_HFLIP,
			  0, 1, 1, 0);
	v4l2_ctrl_new_std(ctrl_hdlr, &starvis2_ctrl_ops, V4L2_CID_VFLIP,
			  0, 1, 1, 0);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &starvis2_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(starvis2_tpg_menu) - 1, 0, 0,
				     starvis2_tpg_menu);

	v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &starvis2_ctrl_ops, &props);

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "%s control init failed (%d)\n",
			__func__, ret);
		v4l2_ctrl_handler_free(ctrl_hdlr);
		return ret;
	}

	starvis2->sd.ctrl_handler = ctrl_hdlr;

	return 0;
}

static int starvis2_check_hwcfg(struct device *dev, struct starvis2 *starvis2)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint ep_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	int ret = -EINVAL;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0, 0);
	if (!endpoint) {
		dev_err(dev, "endpoint node not found\n");
		return -EINVAL;
	}

	if (v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep_cfg)) {
		dev_err(dev, "could not parse endpoint\n");
		goto error_out;
	}

	switch (ep_cfg.bus.mipi_csi2.num_data_lanes) {
	case 2:
		starvis2->lane_mode = STARVIS2_LANEMODE_2L;
		break;
	case 4:
		starvis2->lane_mode = STARVIS2_LANEMODE_4L;
		break;
	default:
		dev_err(dev,
			"only 2 or 4 CSI2 data lanes are currently supported\n");
		goto error_out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, ep_cfg.link_frequencies,
				       ep_cfg.nr_of_link_frequencies,
				       link_freqs, ARRAY_SIZE(link_freqs),
				       &starvis2->link_freq_bitmap);

error_out:
	v4l2_fwnode_endpoint_free(&ep_cfg);
	fwnode_handle_put(endpoint);

	return ret;
}

static int starvis2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct starvis2 *starvis2;
	int ret, i;

	starvis2 = devm_kzalloc(&client->dev, sizeof(*starvis2), GFP_KERNEL);
	if (!starvis2)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&starvis2->sd, client, &starvis2_subdev_ops);

	starvis2->cci = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(starvis2->cci))
		return dev_err_probe(dev, PTR_ERR(starvis2->cci),
				     "failed to init CCI\n");

	if (starvis2_check_hwcfg(dev, starvis2))
		return -EINVAL;

	starvis2->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(starvis2->xclk))
		return dev_err_probe(dev, PTR_ERR(starvis2->xclk),
				     "failed to get xclk\n");

	starvis2->xclk_freq = clk_get_rate(starvis2->xclk);

	for (i = 0; i < ARRAY_SIZE(starvis2_inck_table); ++i) {
		if (starvis2_inck_table[i].xclk_hz == starvis2->xclk_freq) {
			starvis2->inck_sel_val = starvis2_inck_table[i].inck_sel;
			break;
		}
	}

	if (i == ARRAY_SIZE(starvis2_inck_table))
		return dev_err_probe(dev, -EINVAL,
				     "unsupported XCLK rate %u Hz\n",
				     starvis2->xclk_freq);

	for (i = 0; i < ARRAY_SIZE(starvis2_supply_name); i++)
		starvis2->supplies[i].supply = starvis2_supply_name[i];

	ret = devm_regulator_bulk_get(&client->dev,
				      ARRAY_SIZE(starvis2_supply_name),
				      starvis2->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	starvis2->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						       GPIOD_OUT_HIGH);
	if (IS_ERR(starvis2->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(starvis2->reset_gpio),
				     "failed to get reset GPIO\n");

	ret = starvis2_power_on(dev);
	if (ret)
		return ret;

	ret = starvis2_identify_model(starvis2);
	if (ret)
		goto error_power_off;

	v4l2_i2c_subdev_set_name(&starvis2->sd, client, starvis2->variant->name,
				 NULL);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);


	ret = starvis2_init_controls(starvis2);
	if (ret)
		goto error_pm_runtime;

	starvis2->sd.internal_ops = &starvis2_internal_ops;
	starvis2->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	starvis2->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	starvis2->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&starvis2->sd.entity, 1, &starvis2->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init entity pads\n");
		goto error_handler_free;
	}

	starvis2->sd.state_lock = starvis2->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&starvis2->sd);
	if (ret < 0) {
		dev_err_probe(dev, ret, "subdev init error\n");
		goto error_media_entity;
	}

	ret = v4l2_async_register_subdev_sensor(&starvis2->sd);
	if (ret < 0) {
		dev_err_probe(dev, ret,
			      "failed to register sensor sub-device\n");
		goto error_subdev_cleanup;
	}

	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&starvis2->sd);

error_media_entity:
	media_entity_cleanup(&starvis2->sd.entity);

error_handler_free:
	v4l2_ctrl_handler_free(starvis2->sd.ctrl_handler);

error_pm_runtime:
	pm_runtime_disable(&client->dev);
	pm_runtime_set_suspended(&client->dev);

error_power_off:
	starvis2_power_off(&client->dev);

	return ret;
}

static void starvis2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct starvis2 *starvis2 = to_starvis2(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(starvis2->sd.ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		starvis2_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops starvis2_pm_ops = {
	SET_RUNTIME_PM_OPS(starvis2_power_off, starvis2_power_on, NULL)
};

static const struct of_device_id starvis2_of_match[] = {
	{ .compatible = "rawcam,tc-imx585-mono", .data = &imx585_aamr_info },
	{ }
};

MODULE_DEVICE_TABLE(of, starvis2_of_match);

static struct i2c_driver starvis2_i2c_driver = {
	.driver = {
		.name = "rawcam-imx585",
		.of_match_table = starvis2_of_match,
		.pm = pm_ptr(&starvis2_pm_ops),
	},
	.probe = starvis2_probe,
	.remove = starvis2_remove,
};

module_i2c_driver(starvis2_i2c_driver);

MODULE_AUTHOR("Will Whang <will@willwhang.com>");
MODULE_AUTHOR("Tetsuya NOMURA <tetsuya.nomura@soho-enterprise.com>");
MODULE_AUTHOR("Jai Luthra <jai.luthra@ideasonboard.com>");
MODULE_DESCRIPTION("Rawcam TC-IMX585 monochrome RAW12 sensor driver");
MODULE_LICENSE("GPL");
