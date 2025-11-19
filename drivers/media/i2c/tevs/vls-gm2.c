#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
#include <asm/unaligned.h>
#else
#include <linux/unaligned.h>
#endif
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/gpio.h>
#include <linux/media.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>
#include <media/i2c/tevs.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 10, 0)
#include <media/mipi-csi2.h>
#endif
#include "tevs_tbls.h"

#define DRIVER_NAME "vlsgm2"

/* Define host command register of TEVS information page */
#define HOST_COMMAND_TEVS_INFO_VERSION_MSB 						(0x3000)
#define HOST_COMMAND_TEVS_INFO_VERSION_LSB 						(0x3002)
#define HOST_COMMAND_TEVS_BOOT_STATE 							(0x3004)

/* Define host command register of ISP control page */
#define HOST_COMMAND_ISP_CTRL_PREVIEW_WIDTH 					(0x3100)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_HEIGHT 					(0x3102)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_FORMAT 					(0x3104)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_SENSOR_MODE 				(0x3106)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_THROUGHPUT 				(0x3108)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_MAX_FPS 					(0x310A)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_EXP_TIME_UPPER_MSB 		(0x310C)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_EXP_TIME_UPPER_LSB 		(0x310E)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_EXP_TIME_MAX_MSB 			(0x3110)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_EXP_TIME_MAX_LSB 			(0x3112)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_HINF_CTRL 				(0x3114)
#define HOST_COMMAND_ISP_CTRL_AE_MODE 							(0x3116)
#define HOST_COMMAND_ISP_CTRL_EXP_TIME_MSB 						(0x3118)
#define HOST_COMMAND_ISP_CTRL_EXP_TIME_LSB 						(0x311A)
#define HOST_COMMAND_ISP_CTRL_EXP_TIME_MAX_MSB 					(0x311C)
#define HOST_COMMAND_ISP_CTRL_EXP_TIME_MAX_LSB 					(0x311E)
#define HOST_COMMAND_ISP_CTRL_EXP_TIME_MIN_MSB 					(0x3120)
#define HOST_COMMAND_ISP_CTRL_EXP_TIME_MIN_LSB 					(0x3122)
#define HOST_COMMAND_ISP_CTRL_EXP_GAIN						 	(0x3124)
#define HOST_COMMAND_ISP_CTRL_EXP_GAIN_MAX 						(0x3126)
#define HOST_COMMAND_ISP_CTRL_EXP_GAIN_MIN 						(0x3128)
#define HOST_COMMAND_ISP_CTRL_CURRENT_EXP_TIME_MSB 				(0x312A)
#define HOST_COMMAND_ISP_CTRL_CURRENT_EXP_TIME_LSB 				(0x312C)
#define HOST_COMMAND_ISP_CTRL_CURRENT_EXP_GAIN 					(0x312E)
#define HOST_COMMAND_ISP_CTRL_BACKLIGHT_COMPENSATION 			(0x3130)
#define HOST_COMMAND_ISP_CTRL_BACKLIGHT_COMPENSATION_MAX 		(0x3132)
#define HOST_COMMAND_ISP_CTRL_BACKLIGHT_COMPENSATION_MIN 		(0x3134)
#define HOST_COMMAND_ISP_CTRL_AWB_MODE 							(0x3136)
#define HOST_COMMAND_ISP_CTRL_AWB_TEMP 							(0x3138)
#define HOST_COMMAND_ISP_CTRL_AWB_TEMP_MAX 						(0x313A)
#define HOST_COMMAND_ISP_CTRL_AWB_TEMP_MIN 						(0x313C)
#define HOST_COMMAND_ISP_CTRL_BRIGHTNESS 						(0x313E)
#define HOST_COMMAND_ISP_CTRL_BRIGHTNESS_MAX 					(0x3140)
#define HOST_COMMAND_ISP_CTRL_BRIGHTNESS_MIN 					(0x3142)
#define HOST_COMMAND_ISP_CTRL_CONTRAST 							(0x3144)
#define HOST_COMMAND_ISP_CTRL_CONTRAST_MAX 						(0x3146)
#define HOST_COMMAND_ISP_CTRL_CONTRAST_MIN 						(0x3148)
#define HOST_COMMAND_ISP_CTRL_SATURATION 						(0x314A)
#define HOST_COMMAND_ISP_CTRL_SATURATION_MAX 					(0x314C)
#define HOST_COMMAND_ISP_CTRL_SATURATION_MIN 					(0x314E)
#define HOST_COMMAND_ISP_CTRL_GAMMA 							(0x3150)
#define HOST_COMMAND_ISP_CTRL_GAMMA_MAX 						(0x3152)
#define HOST_COMMAND_ISP_CTRL_GAMMA_MIN 						(0x3154)
#define HOST_COMMAND_ISP_CTRL_DENOISE 							(0x3156)
#define HOST_COMMAND_ISP_CTRL_DENOISE_MAX 						(0x3158)
#define HOST_COMMAND_ISP_CTRL_DENOISE_MIN 						(0x315A)
#define HOST_COMMAND_ISP_CTRL_SHARPEN 							(0x315C)
#define HOST_COMMAND_ISP_CTRL_SHARPEN_MAX 						(0x315E)
#define HOST_COMMAND_ISP_CTRL_SHARPEN_MIN 						(0x3160)
#define HOST_COMMAND_ISP_CTRL_FLIP 								(0x3162)
#define HOST_COMMAND_ISP_CTRL_EFFECT 							(0x3164)
#define HOST_COMMAND_ISP_CTRL_ZOOM_TYPE 						(0x3166)
#define HOST_COMMAND_ISP_CTRL_ZOOM_TIMES 						(0x3168)
#define HOST_COMMAND_ISP_CTRL_ZOOM_TIMES_MAX 					(0x316A)
#define HOST_COMMAND_ISP_CTRL_ZOOM_TIMES_MIN 					(0x316C)
#define HOST_COMMAND_ISP_CTRL_CT_X 								(0x316E)
#define HOST_COMMAND_ISP_CTRL_CT_Y 								(0x3170)
#define HOST_COMMAND_ISP_CTRL_CT_MAX 							(0x3172)
#define HOST_COMMAND_ISP_CTRL_CT_MIN 							(0x3174)
#define HOST_COMMAND_ISP_CTRL_SYSTEM_START 						(0x3176)
#define HOST_COMMAND_ISP_CTRL_ISP_RESET 						(0x3178)
#define HOST_COMMAND_ISP_CTRL_TRIGGER_MODE 						(0x317A)
#define HOST_COMMAND_ISP_CTRL_FLICK_CTRL					 	(0x317C)
#define HOST_COMMAND_ISP_CTRL_MIPI_FREQ 						(0x317E)
#define HOST_COMMAND_ISP_CTRL_JPEG_QUAL							(0x3180)
#define HOST_COMMAND_ISP_CTRL_PREVIEW_MIPI_CTRL 				(0x3182)

/* Define host command register of ISP bootdata page */
#define HOST_COMMAND_ISP_BOOTDATA_1                             (0x4000)
#define HOST_COMMAND_ISP_BOOTDATA_2                             (0x4002)
#define HOST_COMMAND_ISP_BOOTDATA_3                             (0x4004)
#define HOST_COMMAND_ISP_BOOTDATA_4                             (0x4006)
#define HOST_COMMAND_ISP_BOOTDATA_5                             (0x4008)
#define HOST_COMMAND_ISP_BOOTDATA_6                             (0x400A)
#define HOST_COMMAND_ISP_BOOTDATA_7                             (0x400C)
#define HOST_COMMAND_ISP_BOOTDATA_8                             (0x400E)
#define HOST_COMMAND_ISP_BOOTDATA_9                             (0x4010)
#define HOST_COMMAND_ISP_BOOTDATA_10                            (0x4012)
#define HOST_COMMAND_ISP_BOOTDATA_11                            (0x4014)
#define HOST_COMMAND_ISP_BOOTDATA_12                            (0x4016)
#define HOST_COMMAND_ISP_BOOTDATA_13                            (0x4018)
#define HOST_COMMAND_ISP_BOOTDATA_14                            (0x401A)
#define HOST_COMMAND_ISP_BOOTDATA_15                            (0x401C)
#define HOST_COMMAND_ISP_BOOTDATA_16                            (0x401E)
#define HOST_COMMAND_ISP_BOOTDATA_17                            (0x4020)
#define HOST_COMMAND_ISP_BOOTDATA_18                            (0x4022)
#define HOST_COMMAND_ISP_BOOTDATA_19                            (0x4024)
#define HOST_COMMAND_ISP_BOOTDATA_20                            (0x4026)
#define HOST_COMMAND_ISP_BOOTDATA_21                            (0x4028)
#define HOST_COMMAND_ISP_BOOTDATA_22                            (0x402A)
#define HOST_COMMAND_ISP_BOOTDATA_23                            (0x402C)
#define HOST_COMMAND_ISP_BOOTDATA_24                            (0x402E)
#define HOST_COMMAND_ISP_BOOTDATA_25                            (0x4030)
#define HOST_COMMAND_ISP_BOOTDATA_26                            (0x4032)
#define HOST_COMMAND_ISP_BOOTDATA_27                            (0x4034)
#define HOST_COMMAND_ISP_BOOTDATA_28                            (0x4036)
#define HOST_COMMAND_ISP_BOOTDATA_29                            (0x4038)
#define HOST_COMMAND_ISP_BOOTDATA_30                            (0x403A)
#define HOST_COMMAND_ISP_BOOTDATA_31                            (0x403C)
#define HOST_COMMAND_ISP_BOOTDATA_32                            (0x403E)
#define HOST_COMMAND_ISP_BOOTDATA_33                            (0x4040)
#define HOST_COMMAND_ISP_BOOTDATA_34                            (0x4042)
#define HOST_COMMAND_ISP_BOOTDATA_35                            (0x4044)
#define HOST_COMMAND_ISP_BOOTDATA_36                            (0x4046)
#define HOST_COMMAND_ISP_BOOTDATA_37                            (0x4048)
#define HOST_COMMAND_ISP_BOOTDATA_38                            (0x404A)
#define HOST_COMMAND_ISP_BOOTDATA_39                            (0x404C)
#define HOST_COMMAND_ISP_BOOTDATA_40                            (0x404E)
#define HOST_COMMAND_ISP_BOOTDATA_41                            (0x4050)
#define HOST_COMMAND_ISP_BOOTDATA_42                            (0x4052)
#define HOST_COMMAND_ISP_BOOTDATA_43                            (0x4054)
#define HOST_COMMAND_ISP_BOOTDATA_44                            (0x4056)
#define HOST_COMMAND_ISP_BOOTDATA_45                            (0x4058)
#define HOST_COMMAND_ISP_BOOTDATA_46                            (0x405A)
#define HOST_COMMAND_ISP_BOOTDATA_47                            (0x405C)
#define HOST_COMMAND_ISP_BOOTDATA_48                            (0x405E)
#define HOST_COMMAND_ISP_BOOTDATA_49                            (0x4060)
#define HOST_COMMAND_ISP_BOOTDATA_50                            (0x4062)
#define HOST_COMMAND_ISP_BOOTDATA_51                            (0x4064)
#define HOST_COMMAND_ISP_BOOTDATA_52                            (0x4066)
#define HOST_COMMAND_ISP_BOOTDATA_53                            (0x4068)
#define HOST_COMMAND_ISP_BOOTDATA_54                            (0x406A)
#define HOST_COMMAND_ISP_BOOTDATA_55                            (0x406C)
#define HOST_COMMAND_ISP_BOOTDATA_56                            (0x406E)
#define HOST_COMMAND_ISP_BOOTDATA_57                            (0x4070)
#define HOST_COMMAND_ISP_BOOTDATA_58                            (0x4072)
#define HOST_COMMAND_ISP_BOOTDATA_59                            (0x4074)
#define HOST_COMMAND_ISP_BOOTDATA_60                            (0x4076)
#define HOST_COMMAND_ISP_BOOTDATA_61                            (0x4078)
#define HOST_COMMAND_ISP_BOOTDATA_62                            (0x407A)
#define HOST_COMMAND_ISP_BOOTDATA_63                            (0x407C)

/* Define special method for controlling ISP with I2C */
#define HOST_COMMAND_ISP_CTRL_I2C_ADDR                          (0xF000)
#define HOST_COMMAND_ISP_CTRL_I2C_DATA                          (0xF002)

#define TEVS_BRIGHTNESS 						HOST_COMMAND_ISP_CTRL_BRIGHTNESS
#define TEVS_BRIGHTNESS_MAX 					HOST_COMMAND_ISP_CTRL_BRIGHTNESS_MAX
#define TEVS_BRIGHTNESS_MIN 					HOST_COMMAND_ISP_CTRL_BRIGHTNESS_MIN
#define TEVS_BRIGHTNESS_MASK 					(0xFFFF)
#define TEVS_CONTRAST 							HOST_COMMAND_ISP_CTRL_CONTRAST
#define TEVS_CONTRAST_MAX 						HOST_COMMAND_ISP_CTRL_CONTRAST_MAX
#define TEVS_CONTRAST_MIN 						HOST_COMMAND_ISP_CTRL_CONTRAST_MIN
#define TEVS_CONTRAST_MASK 						(0xFFFF)
#define TEVS_SATURATION 						HOST_COMMAND_ISP_CTRL_SATURATION
#define TEVS_SATURATION_MAX 					HOST_COMMAND_ISP_CTRL_SATURATION_MAX
#define TEVS_SATURATION_MIN 					HOST_COMMAND_ISP_CTRL_SATURATION_MIN
#define TEVS_SATURATION_MASK 					(0xFFFF)
#define TEVS_AWB_CTRL_MODE 						HOST_COMMAND_ISP_CTRL_AWB_MODE
#define TEVS_AWB_CTRL_MODE_MASK 				(0x00FF)
#define TEVS_AWB_CTRL_MODE_MANUAL_TEMP 			(7U << 0)
#define TEVS_AWB_CTRL_MODE_AUTO 				(15U << 0)
#define TEVS_AWB_CTRL_MODE_MANUAL_TEMP_IDX 		(0U << 0)
#define TEVS_AWB_CTRL_MODE_AUTO_IDX 			(1U << 0)
#define TEVS_GAMMA 								HOST_COMMAND_ISP_CTRL_GAMMA
#define TEVS_GAMMA_MAX 							HOST_COMMAND_ISP_CTRL_GAMMA_MAX
#define TEVS_GAMMA_MIN 							HOST_COMMAND_ISP_CTRL_GAMMA_MIN
#define TEVS_GAMMA_MASK 						(0xFFFF)
#define TEVS_AE_AUTO_EXP_TIME_UPPER				HOST_COMMAND_ISP_CTRL_PREVIEW_EXP_TIME_UPPER_MSB
#define TEVS_AE_AUTO_EXP_TIME_MAX				HOST_COMMAND_ISP_CTRL_PREVIEW_EXP_TIME_MAX_MSB
#define TEVS_AE_AUTO_EXP_TIME_MASK				(0xFFFFFFFF)
#define TEVS_AE_MANUAL_EXP_TIME 				HOST_COMMAND_ISP_CTRL_EXP_TIME_MSB
#define TEVS_AE_MANUAL_EXP_TIME_MAX 			HOST_COMMAND_ISP_CTRL_EXP_TIME_MAX_MSB
#define TEVS_AE_MANUAL_EXP_TIME_MIN 			HOST_COMMAND_ISP_CTRL_EXP_TIME_MIN_MSB
#define TEVS_AE_MANUAL_EXP_TIME_MASK 			(0xFFFFFFFF)
#define TEVS_AE_MANUAL_GAIN 					HOST_COMMAND_ISP_CTRL_EXP_GAIN
#define TEVS_AE_MANUAL_GAIN_MAX 				HOST_COMMAND_ISP_CTRL_EXP_GAIN_MAX
#define TEVS_AE_MANUAL_GAIN_MIN 				HOST_COMMAND_ISP_CTRL_EXP_GAIN_MIN
#define TEVS_AE_MANUAL_GAIN_MASK 				(0x00FF)
#define TEVS_ORIENTATION 						HOST_COMMAND_ISP_CTRL_FLIP
#define TEVS_ORIENTATION_HFLIP_BIT 				(0U)
#define TEVS_ORIENTATION_HFLIP 					BIT(TEVS_ORIENTATION_HFLIP_BIT)
#define TEVS_ORIENTATION_VFLIP_BIT 				(1U)
#define TEVS_ORIENTATION_VFLIP 					BIT(TEVS_ORIENTATION_VFLIP_BIT)
#define TEVS_FLICK_CTRL    						HOST_COMMAND_ISP_CTRL_FLICK_CTRL
#define TEVS_FLICK_CTRL_MASK					(0xFFFF) // TEVS_REG_16BIT(0x5440)
#define TEVS_FLICK_CTRL_FREQ(n)					((n) << 8)
#define TEVS_FLICK_CTRL_ETC_IHDR_UP				BIT(6)
#define TEVS_FLICK_CTRL_ETC_DIS					BIT(5)
#define TEVS_FLICK_CTRL_FRC_OVERRIDE_MAX_ET		BIT(4)
#define TEVS_FLICK_CTRL_FRC_OVERRIDE_UPPER_ET	BIT(3)
#define TEVS_FLICK_CTRL_FRC_EN					BIT(2)
#define TEVS_FLICK_CTRL_MODE_MASK				(3U << 0)
#define TEVS_FLICK_CTRL_MODE_DISABLED			(0U << 0)
#define TEVS_FLICK_CTRL_MODE_MANUAL				(1U << 0)
#define TEVS_FLICK_CTRL_MODE_AUTO				(2U << 0)
#define TEVS_FLICK_CTRL_FREQ_MASK			    (0xFF00)
#define TEVS_FLICK_CTRL_MODE_50HZ				(TEVS_FLICK_CTRL_FREQ(50) | TEVS_FLICK_CTRL_MODE_MANUAL)
#define TEVS_FLICK_CTRL_MODE_60HZ				(TEVS_FLICK_CTRL_FREQ(60) | TEVS_FLICK_CTRL_MODE_MANUAL)
#define TEVS_AWB_MANUAL_TEMP 					HOST_COMMAND_ISP_CTRL_AWB_TEMP
#define TEVS_AWB_MANUAL_TEMP_MAX 				HOST_COMMAND_ISP_CTRL_AWB_TEMP_MAX
#define TEVS_AWB_MANUAL_TEMP_MIN 				HOST_COMMAND_ISP_CTRL_AWB_TEMP_MIN
#define TEVS_AWB_MANUAL_TEMP_MASK 				(0xFFFF)
#define TEVS_SHARPEN 							HOST_COMMAND_ISP_CTRL_SHARPEN
#define TEVS_SHARPEN_MAX 						HOST_COMMAND_ISP_CTRL_SHARPEN_MAX
#define TEVS_SHARPEN_MIN 						HOST_COMMAND_ISP_CTRL_SHARPEN_MIN
#define TEVS_SHARPEN_MASK 						(0xFFFF)
#define TEVS_BACKLIGHT_COMPENSATION 			HOST_COMMAND_ISP_CTRL_BACKLIGHT_COMPENSATION
#define TEVS_BACKLIGHT_COMPENSATION_MAX 		HOST_COMMAND_ISP_CTRL_BACKLIGHT_COMPENSATION_MAX
#define TEVS_BACKLIGHT_COMPENSATION_MIN 		HOST_COMMAND_ISP_CTRL_BACKLIGHT_COMPENSATION_MIN
#define TEVS_BACKLIGHT_COMPENSATION_MASK 		(0xFFFF)
#define TEVS_DZ_TGT_FCT 						HOST_COMMAND_ISP_CTRL_ZOOM_TIMES
#define TEVS_DZ_TGT_FCT_MAX 					HOST_COMMAND_ISP_CTRL_ZOOM_TIMES_MAX
#define TEVS_DZ_TGT_FCT_MIN 					HOST_COMMAND_ISP_CTRL_ZOOM_TIMES_MIN
#define TEVS_DZ_TGT_FCT_MASK 					(0xFFFF)
#define TEVS_SFX_MODE 							HOST_COMMAND_ISP_CTRL_EFFECT
#define TEVS_SFX_MODE_SFX_MASK 					(0x00FF)
#define TEVS_SFX_MODE_SFX_NORMAL 				(0U << 0)
#define TEVS_SFX_MODE_SFX_BW 					(3U << 0)
#define TEVS_SFX_MODE_SFX_GRAYSCALE 			(6U << 0)
#define TEVS_SFX_MODE_SFX_NEGATIVE 				(7U << 0)
#define TEVS_SFX_MODE_SFX_SKETCH 				(15U << 0)
#define TEVS_SFX_MODE_SFX_NORMAL_IDX 			(0U << 0)
#define TEVS_SFX_MODE_SFX_BW_IDX 				(1U << 0)
#define TEVS_SFX_MODE_SFX_GRAYSCALE_IDX 		(2U << 0)
#define TEVS_SFX_MODE_SFX_NEGATIVE_IDX 			(3U << 0)
#define TEVS_SFX_MODE_SFX_SKETCH_IDX 			(4U << 0)
#define TEVS_AE_CTRL_MODE 						HOST_COMMAND_ISP_CTRL_AE_MODE
#define TEVS_AE_CTRL_MODE_MASK 					(0x00FF)
#define TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN 		(0U << 0)
#define TEVS_AE_CTRL_AUTO_GAIN 					(9U << 0)
#define TEVS_AE_CTRL_FULL_AUTO 					(12U << 0)
#define TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN_IDX 	(0U << 0)
#define TEVS_AE_CTRL_FULL_AUTO_IDX 				(1U << 0)
#define TEVS_AE_CTRL_AUTO_GAIN_IDX				(2U << 0)
#define TEVS_DZ_CT_X 							HOST_COMMAND_ISP_CTRL_CT_X
#define TEVS_DZ_CT_Y 							HOST_COMMAND_ISP_CTRL_CT_Y
#define TEVS_DZ_CT_MASK 						(0xFFFF)
#define TEVS_DZ_CT_MAX 							HOST_COMMAND_ISP_CTRL_CT_MAX
#define TEVS_DZ_CT_MIN 							HOST_COMMAND_ISP_CTRL_CT_MIN
#define TEVS_BSL_MODE_NORMAL_IDX				(0U << 0)
#define TEVS_BSL_MODE_FLASH_IDX 				(1U << 0)
#define TEVS_MAX_FPS							HOST_COMMAND_ISP_CTRL_PREVIEW_MAX_FPS
#define TEVS_MAX_FPS_MASK 						(0x00FF)
#define TEVS_DENOISE							HOST_COMMAND_ISP_CTRL_DENOISE
#define TEVS_DENOISE_MAX 						HOST_COMMAND_ISP_CTRL_DENOISE_MAX
#define TEVS_DENOISE_MIN 						HOST_COMMAND_ISP_CTRL_DENOISE_MIN
#define TEVS_DENOISE_MASK 						(0xFFFF)
#define TEVS_TRIGGER_MODE						HOST_COMMAND_ISP_CTRL_TRIGGER_MODE
#define TEVS_TRIGGER_MODE_MASK		 			(0x0003)
#define TEVS_TRIGGER_MODE_DISABLE				(0U << 0)
#define TEVS_TRIGGER_MODE_SYNC					(1U << 0)
#define TEVS_TRIGGER_MODE_PERIODIC				(2U << 0)
#define TEVS_TRIGGER_MODE_NON_PERIODIC			(3U << 0)
#define TEVS_TRIGGER_MODE_DISABLE_IDX			(0U << 0)
#define TEVS_TRIGGER_MODE_SYNC_IDX				(1U << 0)
#define TEVS_TRIGGER_MODE_PERIODIC_IDX			(2U << 0)
#define TEVS_TRIGGER_MODE_NON_PERIODIC_IDX		(3U << 0)

#define V4L2_CID_USER_TEVS_BASE				(V4L2_CID_USER_BASE + 0x2000)
#define V4L2_CID_TEVS_BSL_MODE				(V4L2_CID_USER_TEVS_BASE + 0)
#define V4L2_CID_TEVS_MAX_FPS				(V4L2_CID_USER_TEVS_BASE + 1)
#define V4L2_CID_TEVS_DENOISE				(V4L2_CID_USER_TEVS_BASE + 2)
#define V4L2_CID_TEVS_AE_EXP_TIME_UPPER		(V4L2_CID_USER_TEVS_BASE + 3)
#define V4L2_CID_TEVS_AE_EXP_TIME_MAX		(V4L2_CID_USER_TEVS_BASE + 4)
#define V4L2_CID_TEVS_TRIGGER_MODE			(V4L2_CID_USER_TEVS_BASE + 5)

#define DEFAULT_HEADER_VERSION 3
#define TEVS_BOOT_TIME						(250)
#define TOTAL_MICROSEC_PERSEC               (1000000)

#define TEVS_IMG_FORMAT_UYVY				(0x50)

#define TEVS_LINK_FREQUENCY_DEFAULT			400000000ull
#define TEVS_PIXEL_RATE_DEFAULT				200000000ull

int vlsgm2_data_freq = 800;
module_param(vlsgm2_data_freq, int, S_IRUSR | S_IWUSR | S_IRGRP | S_IROTH);
MODULE_PARM_DESC(vlsgm2_data_freq, "VLS-GM2 Data Frequency");

struct header_info {
	u8 header_version;
	u16 content_offset;
	u16 sensor_type;
	u8 sensor_fuseid[16];
	u8 product_name[64];
	u8 lens_id[16];
	u16 fix_checksum;
	u8 tn_fw_version[2];
	u16 vendor_fw_version;
	u16 custom_number;
	u8 build_year;
	u8 build_month;
	u8 build_day;
	u8 build_hour;
	u8 build_minute;
	u8 build_second;
	u16 mipi_datarate;
	u32 content_len;
	u16 content_checksum;
	u16 total_checksum;
} __attribute__((packed));

struct vlsgm2 {
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev v4l2_subdev;
	struct media_pad pad;
	struct v4l2_mbus_framefmt fmt;
	struct regmap *regmap;
	struct header_info *header_info;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *standby_gpio;

	int data_lanes;
	int continuous_clock;
	int data_frequency;
	u8 selected_mode;
	u8 selected_sensor;
	bool hw_reset_mode;
	int trigger_mode;
	char *sensor_name;
	int vc_id;

	struct mutex lock; /* Protects formats */
	/* V4L2 Controls */
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *brightness;
	struct v4l2_ctrl *contrast;
	struct v4l2_ctrl *saturation;
	struct v4l2_ctrl *awb;
	struct v4l2_ctrl *gamma;
	struct v4l2_ctrl *exp_time;
	struct v4l2_ctrl *exp_gain;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *flick;
	struct v4l2_ctrl *wb_temp;
	struct v4l2_ctrl *sharpness;
	struct v4l2_ctrl *backlight_comp;
	struct v4l2_ctrl *colorfx;
	struct v4l2_ctrl *ae;
	struct v4l2_ctrl *pan;
	struct v4l2_ctrl *tilt;
	struct v4l2_ctrl *zoom;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *bsl;
	struct v4l2_ctrl *max_fps;
	struct v4l2_ctrl *denoise;
	struct v4l2_ctrl *ae_exp_upper;
	struct v4l2_ctrl *ae_exp_max;
	struct v4l2_ctrl *trigger;

	struct tevs_platform_data *platform_data;
};

static const struct regmap_config vlsgm2_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.cache_type = REGCACHE_NONE,
};

static int vlsgm2_pca953x_i2c_wr8(struct vlsgm2 *vlsgm2, u8 reg, u8 val)
{
	// struct device *dev = vlsgm2->dev;
	struct i2c_client *client = to_i2c_client(vlsgm2->dev);
	int ret;
	struct i2c_msg msg;
	u8 pca953x_addr = 0x25;
	u8 data[2];

	msg.addr = pca953x_addr;
	msg.buf = data;
	msg.len = 2;
	msg.flags = 0;

	data[0] = reg;
	data[1] = val;

	ret = i2c_transfer(client->adapter, &msg, 1);

	if (ret != 1) {
		dev_err(&client->dev, "%s: write register 0x%x from 0x%x failed\n",
			__func__, reg, pca953x_addr);
	}
	dev_dbg(&client->dev, "i2c: write register: 0x%04X = 0x%02X\n",
		reg, val);

	return ret;
}

static int vlsgm2_rpi22_trick_init(struct vlsgm2 *vlsgm2)
{
	struct device *dev = vlsgm2->dev;
	int ret = 0;

	dev_dbg(dev, "%s(): pca953 initial...\n", __func__);

	ret += vlsgm2_pca953x_i2c_wr8(vlsgm2, 0x01, 0xeb);
	// ret += vlsgm2_pca953x_i2c_wr8(vlsgm2, 0x02, 0x00);
	ret += vlsgm2_pca953x_i2c_wr8(vlsgm2, 0x03, 0xeb);

	if (ret < 2) {
		dev_err(dev, "%s(): pca953 initial fail\n", __func__);
		return -EINVAL;
	}

	return 0;
}

static int vlsgm2_pca953x_reset(struct vlsgm2 *vlsgm2, u8 reset)
{
	struct device *dev = vlsgm2->dev;
	u8 val = 0xeb;
	int ret = 0;

	dev_dbg(dev, "%s(): %d\n", __func__, reset);

	// Check the value to set bit 6
    if (reset == 0) {
		val &= ~(1 << 4); // Clear bit 6 to 0
    } else {
        val |= (1 << 4); // Set bit 6 to 1
    }
	dev_dbg(dev, "%s(): reset val=0x%02x\n", __func__, val);
	ret = vlsgm2_pca953x_i2c_wr8(vlsgm2, 0x01, val);
	if (ret < 1) {
		dev_err(dev, "%s(): set standby pin fail\n", __func__);
		return -ret;
	}

	return 0;
}

static int vlsgm2_pca953x_standby(struct vlsgm2 *vlsgm2, u8 standby)
{
	struct device *dev = vlsgm2->dev;
	u8 val = 0xeb;
	int ret = 0;

	dev_dbg(dev, "%s(): %d\n", __func__, standby);

	// Check the value to set bit 6
    if (standby == 0) {
		val &= ~(1 << 2); // Clear bit 6 to 0
    } else {
        val |= (1 << 2); // Set bit 6 to 1
    }
	dev_dbg(dev, "%s(): standby val=0x%02x\n", __func__, val);
	ret = vlsgm2_pca953x_i2c_wr8(vlsgm2, 0x01, val);
	if (ret < 1) {
		dev_err(dev, "%s(): set standby pin fail\n", __func__);
		return -ret;
	}

	return 0;
}

// static int vlsgm2_max9296_i2c_wr8(struct vlsgm2 *vlsgm2, u8 addr, u16 reg, u8 val)
// {
// 	// struct device *dev = vlsgm2->dev;
// 	struct i2c_client *client = to_i2c_client(vlsgm2->dev);
// 	int ret;
// 	struct i2c_msg msg;
// 	u8 max9296_addr = addr;
// 	u8 data[3];

// 	msg.addr = max9296_addr;
// 	msg.buf = data;
// 	msg.len = 3;
// 	msg.flags = 0;

// 	data[0] = reg >> 8;
// 	data[1] = reg & 0xff;
// 	data[2] = val;

// 	ret = i2c_transfer(client->adapter, &msg, 1);

// 	if (ret != 1) {
// 		dev_err(&client->dev, "%s: write register 0x%x from 0x%x failed\n",
// 			__func__, reg, max9296_addr);
// 	}
// 	dev_dbg(&client->dev, "i2c: write register: 0x%04X = 0x%02X\n",
// 		reg, val);

// 	return ret;
// }

// static int vlsgm2_max9296_i2c_rd8(struct vlsgm2 *vlsgm2, u8 addr, u16 reg, u8 *val)
// {
//     struct i2c_client *client = to_i2c_client(vlsgm2->dev);
//     int ret;
//     struct i2c_msg msgs[2];
//     u8 reg_buf[2];

//     /*
//      * This represents the first part of the transaction: writing the
//      * 16-bit register address we want to read from.
//      */
//     reg_buf[0] = reg >> 8; /* High byte of the register address */
//     reg_buf[1] = reg & 0xff;        /* Low byte of the register address */

//     msgs[0].addr = addr;
//     msgs[0].flags = 0; /* This is a write message */
//     msgs[0].len = 2;
//     msgs[0].buf = reg_buf;

//     /*
//      * This is the second part of the transaction: reading one byte of data
//      * from the previously specified register.
//      */
//     msgs[1].addr = addr;
//     msgs[1].flags = I2C_M_RD; /* This is a read message */
//     msgs[1].len = 1;
//     msgs[1].buf = val; /* The buffer to store the read data */

//     /* Execute the two-message transaction */
//     ret = i2c_transfer(client->adapter, msgs, 2);

//     if (ret != 2) {
//         dev_err(&client->dev, "%s: read register 0x%x from 0x%x failed\n",
//                 __func__, reg, addr);
//         /* If ret is positive but not 2, it's still an error. Return a standard error code. */
//         return ret < 0 ? ret : -EIO;
//     }

//     dev_dbg(&client->dev, "i2c: read register: 0x%04X = 0x%02X\n",
//             reg, *val);

//     return 0; /* Success */
// }

// static int vlsgm2_max9296_trick_init(struct vlsgm2 *vlsgm2)
// {
// 	struct device *dev = vlsgm2->dev;
// 	int ret = 0;
// 	u8 val = 0;

// 	dev_dbg(dev, "%s(): des max9296 initial...\n", __func__);

// 	ret += vlsgm2_max9296_i2c_wr8(vlsgm2, 0x48, 0x0000, 0xD4);
// 	usleep_range(90000, 100000);
// 	ret += vlsgm2_max9296_i2c_rd8(vlsgm2, 0x6A, 0x0000, &val);

// 	if (val != 0xD4) {
// 		dev_err(dev, "%s(): des max9296 remap dev id fail! val = %02x\n", __func__, val);
// 		return -EINVAL;
// 	}
// 	dev_info(dev, "%s(): des max9296 initial sucessfully! val = %02x\n", __func__, val);
// 	return 0;
// }

static int vlsgm2_i2c_read(struct vlsgm2 *vlsgm2, u16 reg, u8 *val, u16 size)
{
	int ret;

	ret = regmap_bulk_read(vlsgm2->regmap, reg, val, size);
	if (ret < 0) {
		dev_err(vlsgm2->dev,
			"Failed to read from register: ret=%d, reg=0x%x\n", ret,
			reg);
		return ret;
	}

	return 0;
}

static int vlsgm2_i2c_read_16b(struct vlsgm2 *vlsgm2, u16 reg, u16 *value)
{
	u8 v[2] = { 0 };
	int ret;

	ret = vlsgm2_i2c_read(vlsgm2, reg, v, 2);
	if (ret < 0) {
		dev_err(vlsgm2->dev,
			"Failed to read from register: ret=%d, reg=0x%x\n", ret,
			reg);
		return ret;
	}

	*value = (v[0] << 8) | v[1];
	dev_dbg(vlsgm2->dev, "%s() read reg 0x%x, value 0x%x\n", __func__, reg,
		*value);

	return 0;
}

static int vlsgm2_i2c_write(struct vlsgm2 *vlsgm2, u16 reg, u8 *val, u16 size)
{
	int ret;

	ret = regmap_bulk_write(vlsgm2->regmap, reg, val, size);
	if (ret < 0) {
		dev_err(vlsgm2->dev,
			"Failed to write to register: ret=%d reg=0x%x\n", ret,
			reg);
		return ret;
	}

	return 0;
}

static int vlsgm2_i2c_write_16b(struct vlsgm2 *vlsgm2, u16 reg, u16 val)
{
	int ret;
	u8 data[2];
	data[0] = val >> 8;
	data[1] = val & 0xFF;

	ret = regmap_bulk_write(vlsgm2->regmap, reg, data, 2);
	if (ret < 0) {
		dev_err(vlsgm2->dev,
			"Failed to write to register: ret=%d reg=0x%x\n", ret,
			reg);
		return ret;
	}
	dev_dbg(vlsgm2->dev, "%s() write reg 0x%x, value 0x%x\n", __func__, reg,
		val);

	return 0;
}

static int vlsgm2_check_trigger_mode(struct vlsgm2 *vlsgm2)
{
	u16 val;
	dev_dbg(vlsgm2->dev, "%s()\n", __func__);

	vlsgm2_i2c_read_16b(vlsgm2, TEVS_TRIGGER_MODE, &val);
	if ((val & TEVS_TRIGGER_MODE_MASK) == TEVS_TRIGGER_MODE_DISABLE)
		return 0;
	else
		return 1;
}

static int vlsgm2_check_version(struct vlsgm2 *vlsgm2)
{
	struct device *dev = vlsgm2->dev;
	u8 version[4] = { 0 };
	int ret = 0;

	ret = vlsgm2_i2c_read(vlsgm2, HOST_COMMAND_TEVS_INFO_VERSION_MSB,
			    &version[0], 4);
	if (ret < 0) {
		dev_err(dev, "can't check version\n");
		return ret;
	}
	dev_info(dev, "Version:%d.%d.%d.%d\n", version[0], version[1],
		 version[2], version[3]);

	return 0;
}

static int vlsgm2_load_header_info(struct vlsgm2 *vlsgm2)
{
	struct device *dev = vlsgm2->dev;
	struct header_info *header = vlsgm2->header_info;
	u8 header_ver;
	int ret = 0;

	ret = vlsgm2_i2c_read(vlsgm2, HOST_COMMAND_ISP_BOOTDATA_1, &header_ver, 1);

	if (ret < 0) {
		dev_err(dev, "can't recognize header info\n");
		return ret;
	}

	if (header_ver == DEFAULT_HEADER_VERSION) {
		vlsgm2_i2c_read(vlsgm2, HOST_COMMAND_ISP_BOOTDATA_1, (u8 *)header,
			      sizeof(struct header_info));

		dev_info(dev, "Product:%s, HeaderVer:%d, MIPI_Rate:%d\n",
			 header->product_name, header->header_version,
			 header->mipi_datarate);

		dev_dbg(dev, "content checksum: %x, content length: %d\n",
			header->content_checksum, header->content_len);

		return 0;
	} else {
		dev_err(dev, "can't recognize header version number '0x%X'\n",
			header_ver);
		return -EINVAL;
	}
}

static int vlsgm2_standby(struct vlsgm2 *vlsgm2, int enable)
{
	u16 v = 0xFFFF;
	int timeout = 0;
	dev_dbg(vlsgm2->dev, "%s():enable=%d\n", __func__, enable);

	if (enable == 1) {
		vlsgm2_i2c_write_16b(vlsgm2, HOST_COMMAND_ISP_CTRL_SYSTEM_START,
				   0x0000);
		while (timeout < 100) {
			vlsgm2_i2c_read_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_SYSTEM_START, &v);
			if ((v & 0xFF00) == 0x0000)
				break;
			if (++timeout >= 100) {
				dev_err(vlsgm2->dev, "timeout: line[%d]v=%x\n",
					__LINE__, v);
				return -EINVAL;
			}
			usleep_range(9000, 10000);
		}
		dev_dbg(vlsgm2->dev, "sensor standby\n");
	} else {
		vlsgm2_i2c_write_16b(vlsgm2, HOST_COMMAND_ISP_CTRL_SYSTEM_START,
				   0x0001);
		while (timeout < 100) {
			vlsgm2_i2c_read_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_SYSTEM_START, &v);
			if ((v & 0xFF00) == 0x0100)
				break;
			if (++timeout >= 100) {
				dev_err(vlsgm2->dev, "timeout: line[%d]v=%x\n",
					__LINE__, v);
				return -EINVAL;
			}
			usleep_range(9000, 10000);
		}
		dev_dbg(vlsgm2->dev, "sensor wakeup\n");
	}

	return 0;
}

static int vlsgm2_check_boot_state(struct vlsgm2 *vlsgm2)
{
	u16 boot_state;
	u8 timeout = 0;
	int ret = 0;

	while (timeout < 20) {
		vlsgm2_i2c_read_16b(vlsgm2, HOST_COMMAND_TEVS_BOOT_STATE,
				  &boot_state);
		if (boot_state == 0x08)
			break;
		dev_dbg(vlsgm2->dev, "tevs bootup state: %d\n", boot_state);
		if (++timeout >= 20) {
			dev_err(vlsgm2->dev,
				"tevs bootup timeout: state: 0x%02X\n",
				boot_state);
			ret = -EINVAL;
		}
		msleep(20);
	}

	return ret;
}

// static int vlsgm2_get_frame_interval(struct v4l2_subdev *sub_dev,
// 				   struct v4l2_subdev_frame_interval *fi)
// {
// 	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
// 	u32 max_fps;
// 	dev_dbg(sub_dev->dev, "%s()\n", __func__);

// 	if (fi->pad != 0)
// 		return -EINVAL;

// 	max_fps = tevs_sensor_table[vlsgm2->selected_sensor]
// 			  .res_list[vlsgm2->selected_mode]
// 			  .framerates;

// 	fi->interval.numerator = 1;
// 	fi->interval.denominator = max_fps;

// 	return 0;
// }

// static int vlsgm2_set_frame_interval(struct v4l2_subdev *sub_dev,
// 				   struct v4l2_subdev_frame_interval *fi)
// {
// 	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
// 	u32 max_fps;
// 	dev_dbg(sub_dev->dev, "%s()\n", __func__);

// 	if (fi->pad != 0)
// 		return -EINVAL;

// 	max_fps = tevs_sensor_table[vlsgm2->selected_sensor]
// 			  .res_list[vlsgm2->selected_mode]
// 			  .framerates;

// 	fi->interval.numerator = 1;
// 	fi->interval.denominator = max_fps;

// 	return 0;
// }

static int vlsgm2_set_stream(struct v4l2_subdev *sub_dev, int enable)
{
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
	int ret = 0;
	u8 exp[4] = { 0 };
	dev_dbg(sub_dev->dev, "%s() enable [%x]\n", __func__, enable);

	if (vlsgm2->selected_mode >=
	    tevs_sensor_table[vlsgm2->selected_sensor].res_list_size)
		return -EINVAL;

	if (enable == 0) {
		if (!(vlsgm2->hw_reset_mode | vlsgm2_check_trigger_mode(vlsgm2)))
			ret = vlsgm2_standby(vlsgm2, 1);
	} else {
		if (!(vlsgm2->hw_reset_mode | vlsgm2_check_trigger_mode(vlsgm2)))
			ret = vlsgm2_standby(vlsgm2, 0);

		if (ret == 0) {
			int fps = tevs_sensor_table[vlsgm2->selected_sensor]
					  .res_list[vlsgm2->selected_mode]
					  .framerates;
			dev_dbg(sub_dev->dev, "%s() width=%d, height=%d\n",
				__func__,
				tevs_sensor_table[vlsgm2->selected_sensor]
					.res_list[vlsgm2->selected_mode]
					.width,
				tevs_sensor_table[vlsgm2->selected_sensor]
					.res_list[vlsgm2->selected_mode]
					.height);
			vlsgm2_i2c_write_16b(vlsgm2,
					   HOST_COMMAND_ISP_CTRL_PREVIEW_FORMAT,
					   0x50);
			vlsgm2_i2c_write_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_HINF_CTRL,
				0x10 | (vlsgm2->continuous_clock << 5) |
					(vlsgm2->data_lanes));
			vlsgm2_i2c_write_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_MIPI_CTRL,
				vlsgm2->vc_id);
			vlsgm2_i2c_write_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_SENSOR_MODE,
				tevs_sensor_table[vlsgm2->selected_sensor]
					.res_list[vlsgm2->selected_mode]
					.mode);
			vlsgm2_i2c_write_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_WIDTH,
				tevs_sensor_table[vlsgm2->selected_sensor]
					.res_list[vlsgm2->selected_mode]
					.width);
			vlsgm2_i2c_write_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_HEIGHT,
				tevs_sensor_table[vlsgm2->selected_sensor]
					.res_list[vlsgm2->selected_mode]
					.height);
			// vlsgm2_i2c_write_16b(
			// 	vlsgm2, HOST_COMMAND_ISP_CTRL_EXP_TIME_MSB,
			// 	vlsgm2->exp_time->cur.val >> 16);
			// vlsgm2_i2c_write_16b(
			// 	vlsgm2, HOST_COMMAND_ISP_CTRL_EXP_TIME_LSB,
			// 	vlsgm2->exp_time->cur.val & 0xFFFF);
			vlsgm2_i2c_write_16b(
				vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_MAX_FPS,
				fps);
			if (vlsgm2->max_fps)
				vlsgm2->max_fps->cur.val = fps;
			vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME, exp, 4);
			vlsgm2->exp_time->cur.val = be32_to_cpup((__be32 *)exp) &
				  TEVS_AE_MANUAL_EXP_TIME_MASK;
		}
	}

	return ret;
}

static int vlsgm2_enum_mbus_code(struct v4l2_subdev *sub_dev,
			       struct v4l2_subdev_state *sd_state,
			       struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_UYVY8_1X16;

	return 0;
}

static int vlsgm2_get_fmt(struct v4l2_subdev *sub_dev,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_mbus_framefmt *mbus_fmt = &format->format;
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);

	if (format->pad != 0)
		return -EINVAL;

	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 8, 0)
		format->format = *v4l2_subdev_get_try_format(sub_dev, sd_state,
							  format->pad);
#else
		format->format = *v4l2_subdev_state_get_format(sd_state,
							  format->pad);
#endif
	else
		fmt = &vlsgm2->fmt;

	memmove(mbus_fmt, fmt, sizeof(struct v4l2_mbus_framefmt));

	return 0;
}

static int vlsgm2_set_fmt(struct v4l2_subdev *sub_dev,
			struct v4l2_subdev_state *sd_state,
			struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_mbus_framefmt *mbus_fmt = &format->format;
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
	int i;

	if (format->pad != 0)
		return -EINVAL;

	for (i = 0; i < tevs_sensor_table[vlsgm2->selected_sensor].res_list_size;
	     i++) {
		if (mbus_fmt->width == tevs_sensor_table[vlsgm2->selected_sensor]
					       .res_list[i]
					       .width &&
		    mbus_fmt->height == tevs_sensor_table[vlsgm2->selected_sensor]
						.res_list[i]
						.height)
			break;
	}

	if (i >= tevs_sensor_table[vlsgm2->selected_sensor].res_list_size) {
		return -EINVAL;
	}
	vlsgm2->selected_mode = i;
	dev_dbg(sub_dev->dev, "%s() selected mode index [%d]\n", __func__,
		vlsgm2->selected_mode);

	mbus_fmt->width =
		tevs_sensor_table[vlsgm2->selected_sensor].res_list[i].width;
	mbus_fmt->height =
		tevs_sensor_table[vlsgm2->selected_sensor].res_list[i].height;
	mbus_fmt->code = MEDIA_BUS_FMT_UYVY8_1X16;
	mbus_fmt->colorspace = V4L2_COLORSPACE_SRGB;
	mbus_fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(mbus_fmt->colorspace);
	mbus_fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	mbus_fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(mbus_fmt->colorspace);
	memset(mbus_fmt->reserved, 0, sizeof(mbus_fmt->reserved));

	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 8, 0)
		*v4l2_subdev_get_try_format(sd, sd_state, format->pad) = format->format;
#else
		*v4l2_subdev_state_get_format(sd_state, format->pad) = format->format;
#endif
	else
		fmt = &vlsgm2->fmt;

	memmove(fmt, mbus_fmt, sizeof(struct v4l2_mbus_framefmt));

	return 0;
}

static int vlsgm2_get_frame_desc(struct v4l2_subdev *sd,
	unsigned int pad, struct v4l2_mbus_frame_desc *desc)
{
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 10, 0)
	struct vlsgm2 *vlsgm2 = container_of(sd, struct vlsgm2, v4l2_subdev);
#endif
	unsigned int i;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 10, 0)
	desc->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
#endif
	desc->num_entries = V4L2_FRAME_DESC_ENTRY_MAX;

	for (i = 0; i < desc->num_entries; i++) {
		desc->entry[i].flags = 0;
		desc->entry[i].pixelcode = MEDIA_BUS_FMT_FIXED;
		desc->entry[i].length = 0;
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 10, 0)
		desc->entry[i].stream = i;
		desc->entry[i].bus.csi2.vc = i;
		desc->entry[i].bus.csi2.dt =
		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG8_1X8 ? MIPI_CSI2_DT_RAW8 :
		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG10_1X10 ? MIPI_CSI2_DT_RAW10 :
		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG12_1X12 ? MIPI_CSI2_DT_RAW12 :
		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG16_1X16 ? MIPI_CSI2_DT_RAW16 :
		MIPI_CSI2_DT_YUV422_8B;
#endif
	}

	return 0;
}

// static int vlsgm2_get_frame_desc(struct v4l2_subdev *sub_dev, unsigned int pad,
//                                 struct v4l2_mbus_frame_desc *fd)
// {
// 	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);

// 	dev_dbg(sub_dev->dev, "%s(): pad:%d fd: %s\n", __func__, pad, !fd ? "NULL" : "FD!!");

// 	if (pad != 0 || !fd)
// 		return -EINVAL;

// 	memset(fd, 0x0, sizeof(*fd));

// 	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
// 	fd->entry[0].flags = 0;
// 	fd->entry[0].pixelcode = vlsgm2->fmt.code;
// 	fd->entry[0].bus.csi2.vc = 0;
// 	fd->entry[0].bus.csi2.dt =
// 		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG8_1X8 ? MIPI_CSI2_DT_RAW8 :
// 		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG10_1X10 ? MIPI_CSI2_DT_RAW10 :
// 		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG12_1X12 ? MIPI_CSI2_DT_RAW12 :
// 		vlsgm2->fmt.code == MEDIA_BUS_FMT_SGRBG16_1X16 ? MIPI_CSI2_DT_RAW16 :
// 		MIPI_CSI2_DT_YUV422_8B;
// 	fd->num_entries = 1;

// 	return 0;
// }

static int vlsgm2_get_selection(struct v4l2_subdev *sub_dev,
			      struct v4l2_subdev_state *sub_state,
			      struct v4l2_subdev_selection *sel)
{
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = vlsgm2->fmt.width;
		sel->r.height = vlsgm2->fmt.height;

		dev_dbg(sub_dev->dev, "%s() selection [%d, %d, %d, %d]\n",
			__func__, sel->r.top, sel->r.left, sel->r.width,
			sel->r.height);
		return 0;
	}

	return -EINVAL;
}

static int vlsgm2_enum_frame_size(struct v4l2_subdev *sub_dev,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_frame_size_enum *fse)
{
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);

	dev_dbg(sub_dev->dev, "%s()\n", __func__);
	if ((fse->pad != 0) ||
	    (fse->index >=
	     tevs_sensor_table[vlsgm2->selected_sensor].res_list_size))
		return -EINVAL;

	fse->min_width = fse->max_width =
		tevs_sensor_table[vlsgm2->selected_sensor]
			.res_list[fse->index]
			.width;
	fse->min_height = fse->max_height =
		tevs_sensor_table[vlsgm2->selected_sensor]
			.res_list[fse->index]
			.height;

	return 0;
}

static int vlsgm2_enum_frame_interval(struct v4l2_subdev *sub_dev,
				    struct v4l2_subdev_state *sd_state,
				    struct v4l2_subdev_frame_interval_enum *fie)
{
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
	int i;

	if ((fie->pad != 0) || (fie->index != 0))
		return -EINVAL;

	dev_dbg(sub_dev->dev, "%s() index [%u]\n", __func__, fie->index);

	fie->interval.numerator = 1;

	for (i = 0; i < tevs_sensor_table[vlsgm2->selected_sensor].res_list_size;
	     i++) {
		if (fie->width == tevs_sensor_table[vlsgm2->selected_sensor]
					  .res_list[i]
					  .width &&
		    fie->height == tevs_sensor_table[vlsgm2->selected_sensor]
					   .res_list[i]
					   .height) {
			fie->interval.denominator =
				tevs_sensor_table[vlsgm2->selected_sensor]
					.res_list[i]
					.framerates;
			break;
		}
	}

	dev_dbg(sub_dev->dev, "%s() frame rate [%u]\n", __func__,
		fie->interval.denominator);

	return 0;
}

/*
 * V4L2 Controls
 */

static s64 vlsgm2_link_freqs[] = {
	TEVS_LINK_FREQUENCY_DEFAULT
};

static const u32 vlsgm2_pixel_rates[] = {
	200000000
};

static const char *const awb_mode_strings[] = {
	"Manual Temp Mode", // TEVS_AWB_CTRL_MODE_MANUAL_TEMP
	"Auto Mode", // TEVS_AWB_CTRL_MODE_AUTO
	NULL
};

static const char *const flick_mode_strings[] = {
	"Disabled",
	"50 Hz",
	"60 Hz",
	"Auto",
	NULL
};

static const char *const sfx_mode_strings[] = {
	"Normal Mode", // TEVS_SFX_MODE_SFX_NORMAL
	"Black and White Mode", // TEVS_SFX_MODE_SFX_BW
	"Grayscale Mode", // TEVS_SFX_MODE_SFX_GRAYSCALE
	"Negative Mode", // TEVS_SFX_MODE_SFX_NEGATIVE
	"Sketch Mode", // TEVS_SFX_MODE_SFX_SKETCH
	NULL
};

static const char *const ae_mode_strings[] = {
	"Manual Mode", // TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN
	"Auto Mode", // TEVS_AE_CTRL_FULL_AUTO
	"AGC Mode", // TEVS_AE_CTRL_AUTO_GAIN
	NULL
};

static const char *const bsl_mode_strings[] = {
	"Normal Mode",
	"Bootstrap Mode",
	NULL
};

static const char *const trigger_mode_strings[] = {
	"Disabled",
	"Sync to Trigger Mode",
	"Periodic Trigger Mode",
	"Non Periodic Trigger Mode",
	NULL
};

static int vlsgm2_set_brightness(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_BRIGHTNESS,
				  value & TEVS_BRIGHTNESS_MASK);
}

static int vlsgm2_set_contrast(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_CONTRAST,
				  value & TEVS_CONTRAST_MASK);
}

static int vlsgm2_set_saturation(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_SATURATION,
				  value & TEVS_SATURATION_MASK);
}

static int vlsgm2_set_awb_mode(struct vlsgm2 *vlsgm2, s32 mode)
{
	u16 val = mode & TEVS_AWB_CTRL_MODE_MASK;

	switch (val) {
	case TEVS_AWB_CTRL_MODE_MANUAL_TEMP_IDX:
		val = TEVS_AWB_CTRL_MODE_MANUAL_TEMP;
		break;
	case TEVS_AWB_CTRL_MODE_AUTO_IDX:
		val = TEVS_AWB_CTRL_MODE_AUTO;
		break;
	default:
		val = TEVS_AWB_CTRL_MODE_AUTO;
		break;
	}

	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_AWB_CTRL_MODE, val);
}

static int vlsgm2_set_gamma(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_GAMMA, value & TEVS_GAMMA_MASK);
}

static int vlsgm2_set_exposure(struct vlsgm2 *vlsgm2, s32 value)
{
	u8 val[4];
	__be32 temp;
	int ret;

	temp = cpu_to_be32(value);
	memcpy(val, &temp, 4);

	ret = vlsgm2_i2c_write(vlsgm2, TEVS_AE_MANUAL_EXP_TIME, val, 4);
	if (ret)
		return ret;

	return 0;
}

static int vlsgm2_set_gain(struct vlsgm2 *vlsgm2, s32 value)
{
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_AE_MANUAL_GAIN,
				  value & TEVS_AE_MANUAL_GAIN_MASK);
}

static int vlsgm2_set_hflip(struct vlsgm2 *vlsgm2, s32 flip)
{
	u16 val;
	int ret;

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_ORIENTATION, &val);
	if (ret)
		return ret;

	val &= ~TEVS_ORIENTATION_HFLIP;
	val |= flip ? TEVS_ORIENTATION_HFLIP : 0;

	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_ORIENTATION, val);
}

static int vlsgm2_set_vflip(struct vlsgm2 *vlsgm2, s32 flip)
{
	u16 val;
	int ret;

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_ORIENTATION, &val);
	if (ret)
		return ret;

	val &= ~TEVS_ORIENTATION_VFLIP;
	val |= flip ? TEVS_ORIENTATION_VFLIP : 0;

	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_ORIENTATION, val);
}

static int vlsgm2_set_flick_mode(struct vlsgm2 *vlsgm2, s32 mode)
{
	u16 val = 0;
	switch (mode) {
	case V4L2_CID_POWER_LINE_FREQUENCY_DISABLED:
		val = TEVS_FLICK_CTRL_MODE_DISABLED;
		break;
	case V4L2_CID_POWER_LINE_FREQUENCY_50HZ:
		val = TEVS_FLICK_CTRL_MODE_50HZ;
		break;
	case V4L2_CID_POWER_LINE_FREQUENCY_60HZ:
		val = TEVS_FLICK_CTRL_MODE_60HZ;
		break;
	case V4L2_CID_POWER_LINE_FREQUENCY_AUTO:
		val = TEVS_FLICK_CTRL_MODE_AUTO |
		      TEVS_FLICK_CTRL_FRC_OVERRIDE_UPPER_ET |
		      TEVS_FLICK_CTRL_FRC_EN;
		break;
	default:
		val = TEVS_FLICK_CTRL_MODE_DISABLED;
		break;
	}

	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_FLICK_CTRL, val);
}

static int vlsgm2_set_awb_temp(struct vlsgm2 *vlsgm2, s32 value)
{
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_AWB_MANUAL_TEMP,
				  value & TEVS_AWB_MANUAL_TEMP_MASK);
}

static int vlsgm2_set_sharpen(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_SHARPEN,
				  value & TEVS_SHARPEN_MASK);
}

static int vlsgm2_set_backlight_compensation(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_BACKLIGHT_COMPENSATION,
				  value & TEVS_BACKLIGHT_COMPENSATION_MASK);
}

static int vlsgm2_set_special_effect(struct vlsgm2 *vlsgm2, s32 mode)
{
	u16 val = mode & TEVS_SFX_MODE_SFX_MASK;

	switch (val) {
	case TEVS_SFX_MODE_SFX_NORMAL_IDX:
		val = TEVS_SFX_MODE_SFX_NORMAL;
		break;
	case TEVS_SFX_MODE_SFX_BW_IDX:
		val = TEVS_SFX_MODE_SFX_BW;
		break;
	case TEVS_SFX_MODE_SFX_GRAYSCALE_IDX:
		val = TEVS_SFX_MODE_SFX_GRAYSCALE;
		break;
	case TEVS_SFX_MODE_SFX_NEGATIVE_IDX:
		val = TEVS_SFX_MODE_SFX_NEGATIVE;
		break;
	case TEVS_SFX_MODE_SFX_SKETCH_IDX:
		val = TEVS_SFX_MODE_SFX_SKETCH;
		break;
	default:
		val = TEVS_SFX_MODE_SFX_NORMAL;
		break;
	}

	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_SFX_MODE, val);
}

static int vlsgm2_set_ae_mode(struct vlsgm2 *vlsgm2, s32 mode)
{
	u16 val = mode & TEVS_AE_CTRL_MODE_MASK;
	u8 exp[4] = { 0 };
	int ret = 0;

	switch (val) {
	case TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN_IDX:
		val = TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN;
		break;
	case TEVS_AE_CTRL_FULL_AUTO_IDX:
		val = TEVS_AE_CTRL_FULL_AUTO;
		break;
	case TEVS_AE_CTRL_AUTO_GAIN_IDX:
		val = TEVS_AE_CTRL_AUTO_GAIN;
		break;
	default:
		val = TEVS_AE_CTRL_FULL_AUTO;
		break;
	}

	ret += vlsgm2_i2c_write_16b(vlsgm2, TEVS_AE_CTRL_MODE, val);
	ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME, exp, 4);
	vlsgm2->exp_time->cur.val = be32_to_cpup((__be32 *)exp) &
				  TEVS_AE_MANUAL_EXP_TIME_MASK;
	return ret;
}

static int vlsgm2_set_pan_target(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format u7.8
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_DZ_CT_X, value & TEVS_DZ_CT_MASK);
}

static int vlsgm2_set_tilt_target(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format u7.8
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_DZ_CT_Y, value & TEVS_DZ_CT_MASK);
}

static int vlsgm2_set_zoom_target(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format u7.8
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_DZ_TGT_FCT,
				  value & TEVS_DZ_TGT_FCT_MASK);
}

static int vlsgm2_set_bsl_mode(struct vlsgm2 *vlsgm2, s32 mode)
{
	u16 val;
	u8 bootcmd[6] = { 0x00, 0x12, 0x3A, 0x61, 0x44, 0xDE };
	u8 startup[6] = { 0x00, 0x40, 0xE2, 0x51, 0x21, 0x5B };
	u16 data_freq_tmp;
	dev_dbg(vlsgm2->dev, "%s(): set bls mode: %d", __func__, mode);

	switch (mode) {
	case TEVS_BSL_MODE_NORMAL_IDX:
		vlsgm2_i2c_write(vlsgm2, 0x8001, startup, 6);
		vlsgm2_i2c_read(vlsgm2, 0x8001, (u8 *)&val, 1);

		msleep(TEVS_BOOT_TIME);

		if (vlsgm2_check_boot_state(vlsgm2) != 0) {
			dev_err(vlsgm2->dev, "check tevs bootup status failed\n");
			return -EINVAL;
		}

		if (vlsgm2->data_frequency != 0) {
			vlsgm2_i2c_read_16b(vlsgm2, HOST_COMMAND_ISP_CTRL_MIPI_FREQ,
					  &data_freq_tmp);
			if (vlsgm2->data_frequency != data_freq_tmp) {
				vlsgm2_i2c_write_16b(
					vlsgm2, HOST_COMMAND_ISP_CTRL_MIPI_FREQ,
					vlsgm2->data_frequency);
				msleep(TEVS_BOOT_TIME);
				if (vlsgm2_check_boot_state(vlsgm2) != 0) {
					dev_err(vlsgm2->dev,
						"check vlsgm2 bootup status failed\n");
					return -EINVAL;
				}
			}
		}

		if (vlsgm2->trigger_mode) {
			switch (vlsgm2->trigger_mode) {
			case TEVS_TRIGGER_MODE_DISABLE_IDX:
				val = TEVS_TRIGGER_MODE_DISABLE;
				break;
			case TEVS_TRIGGER_MODE_SYNC_IDX:
				val = TEVS_TRIGGER_MODE_SYNC;
				break;
			case TEVS_TRIGGER_MODE_PERIODIC_IDX:
				val = TEVS_TRIGGER_MODE_PERIODIC;
				break;
			case TEVS_TRIGGER_MODE_NON_PERIODIC_IDX:
				val = TEVS_TRIGGER_MODE_NON_PERIODIC;
				break;
			default:
				val = TEVS_TRIGGER_MODE_DISABLE;
				break;
			}
			val |= 0x380;
			if (vlsgm2_i2c_write_16b(vlsgm2, TEVS_TRIGGER_MODE, val) !=
			    0) {
				dev_err(vlsgm2->dev, "set trigger mode failed\n");
				return -EINVAL;
			}
		}

		vlsgm2_i2c_write_16b(vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_FORMAT,
				   0x50);
		vlsgm2_i2c_write_16b(vlsgm2,
				   HOST_COMMAND_ISP_CTRL_PREVIEW_HINF_CTRL,
				   0x10 | (vlsgm2->continuous_clock << 5) |
					   (vlsgm2->data_lanes));
		vlsgm2_i2c_write_16b(vlsgm2,
				   HOST_COMMAND_ISP_CTRL_PREVIEW_MIPI_CTRL,
				   vlsgm2->vc_id);

		break;
	case TEVS_BSL_MODE_FLASH_IDX:
		// if (vlsgm2->platform_data == NULL)
			vlsgm2_pca953x_reset(vlsgm2, 0);
		// else
			// gpio_set_value(vlsgm2->platform_data->reset_pin, 0);
		usleep_range(9000, 10000);
		vlsgm2_pca953x_standby(vlsgm2, 1);
		msleep(100);
		// if (vlsgm2->platform_data == NULL)
			vlsgm2_pca953x_reset(vlsgm2, 1);
		// else
			// gpio_set_value(vlsgm2->platform_data->reset_pin, 1);
		usleep_range(9000, 10000);
		vlsgm2_pca953x_standby(vlsgm2, 0);
		msleep(100);
		vlsgm2_i2c_write(vlsgm2, 0x8001, bootcmd, 6);
		vlsgm2_i2c_read(vlsgm2, 0x8001, (u8 *)&val, 1);
		break;
	default:
		dev_err(vlsgm2->dev, "%s(): set err bls mode: %d", __func__,
			mode);
		break;
	}

	return 0;
}

static int vlsgm2_set_max_fps(struct vlsgm2 *vlsgm2, s32 value)
{
	u8 exp[4] = { 0 };
	int ret = 0;
	ret += vlsgm2_i2c_write_16b(vlsgm2, TEVS_MAX_FPS,
				  value & TEVS_MAX_FPS_MASK);
	ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME, exp, 4);
	vlsgm2->exp_time->cur.val = be32_to_cpup((__be32 *)exp) &
				       TEVS_AE_MANUAL_EXP_TIME_MASK;
	return ret;
}

static int vlsgm2_set_denoise(struct vlsgm2 *vlsgm2, s32 value)
{
	// Format is u3.12
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_DENOISE,
				  value & TEVS_DENOISE_MASK);
}

static int vlsgm2_set_ae_auto_exp_upper(struct vlsgm2 *vlsgm2, s32 value)
{
	u8 val[4];
	__be32 temp;

	temp = cpu_to_be32(value);
	memcpy(val, &temp, 4);

	return vlsgm2_i2c_write(vlsgm2, TEVS_AE_AUTO_EXP_TIME_UPPER, val, 4);
}

static int vlsgm2_set_ae_auto_exp_max(struct vlsgm2 *vlsgm2, s32 value)
{
	u8 val[4];
	__be32 temp;

	temp = cpu_to_be32(value);
	memcpy(val, &temp, 4);

	return vlsgm2_i2c_write(vlsgm2, TEVS_AE_AUTO_EXP_TIME_MAX, val, 4);
}

static int vlsgm2_set_trigger_mode(struct vlsgm2 *vlsgm2, s32 value)
{
	u16 val = value & TEVS_TRIGGER_MODE_MASK;

	switch (val) {
	case TEVS_TRIGGER_MODE_DISABLE_IDX:
		val = TEVS_TRIGGER_MODE_DISABLE;
		break;
	case TEVS_TRIGGER_MODE_SYNC_IDX:
		val = TEVS_TRIGGER_MODE_SYNC;
		break;
	case TEVS_TRIGGER_MODE_PERIODIC_IDX:
		val = TEVS_TRIGGER_MODE_PERIODIC;
		break;
	case TEVS_TRIGGER_MODE_NON_PERIODIC_IDX:
		val = TEVS_TRIGGER_MODE_NON_PERIODIC;
		break;
	default:
		val = TEVS_TRIGGER_MODE_DISABLE;
		break;
	}

	val |= 0x380;
	return vlsgm2_i2c_write_16b(vlsgm2, TEVS_TRIGGER_MODE, val);
}

static int vlsgm2_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vlsgm2 *vlsgm2 = container_of(ctrl->handler, struct vlsgm2, ctrls);

	switch (ctrl->id) {
	case V4L2_CID_BRIGHTNESS:
		return vlsgm2_set_brightness(vlsgm2, ctrl->val);

	case V4L2_CID_CONTRAST:
		return vlsgm2_set_contrast(vlsgm2, ctrl->val);

	case V4L2_CID_SATURATION:
		return vlsgm2_set_saturation(vlsgm2, ctrl->val);

	case V4L2_CID_AUTO_WHITE_BALANCE:
		return vlsgm2_set_awb_mode(vlsgm2, ctrl->val);

	case V4L2_CID_GAMMA:
		return vlsgm2_set_gamma(vlsgm2, ctrl->val);

	case V4L2_CID_EXPOSURE:
		return vlsgm2_set_exposure(vlsgm2, ctrl->val);

	case V4L2_CID_GAIN:
		return vlsgm2_set_gain(vlsgm2, ctrl->val);

	case V4L2_CID_HFLIP:
		return vlsgm2_set_hflip(vlsgm2, ctrl->val);

	case V4L2_CID_VFLIP:
		return vlsgm2_set_vflip(vlsgm2, ctrl->val);

	case V4L2_CID_POWER_LINE_FREQUENCY:
		return vlsgm2_set_flick_mode(vlsgm2, ctrl->val);

	case V4L2_CID_WHITE_BALANCE_TEMPERATURE:
		return vlsgm2_set_awb_temp(vlsgm2, ctrl->val);

	case V4L2_CID_SHARPNESS:
		return vlsgm2_set_sharpen(vlsgm2, ctrl->val);

	case V4L2_CID_BACKLIGHT_COMPENSATION:
		return vlsgm2_set_backlight_compensation(vlsgm2, ctrl->val);

	case V4L2_CID_COLORFX:
		return vlsgm2_set_special_effect(vlsgm2, ctrl->val);

	case V4L2_CID_EXPOSURE_AUTO:
		return vlsgm2_set_ae_mode(vlsgm2, ctrl->val);

	case V4L2_CID_PAN_ABSOLUTE:
		return vlsgm2_set_pan_target(vlsgm2, ctrl->val);

	case V4L2_CID_TILT_ABSOLUTE:
		return vlsgm2_set_tilt_target(vlsgm2, ctrl->val);

	case V4L2_CID_ZOOM_ABSOLUTE:
		return vlsgm2_set_zoom_target(vlsgm2, ctrl->val);

	case V4L2_CID_TEVS_BSL_MODE:
		return vlsgm2_set_bsl_mode(vlsgm2, ctrl->val);

	case V4L2_CID_TEVS_MAX_FPS:
		return vlsgm2_set_max_fps(vlsgm2, ctrl->val);

	case V4L2_CID_TEVS_DENOISE:
		return vlsgm2_set_denoise(vlsgm2, ctrl->val);

	case V4L2_CID_TEVS_AE_EXP_TIME_UPPER:
		return vlsgm2_set_ae_auto_exp_upper(vlsgm2, ctrl->val);

	case V4L2_CID_TEVS_AE_EXP_TIME_MAX:
		return vlsgm2_set_ae_auto_exp_max(vlsgm2, ctrl->val);

	case V4L2_CID_TEVS_TRIGGER_MODE:
		return vlsgm2_set_trigger_mode(vlsgm2, ctrl->val);

	default:
		dev_dbg(vlsgm2->dev, "Unknown control 0x%x\n", ctrl->id);
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops vlsgm2_ctrl_ops = {
	.s_ctrl = vlsgm2_s_ctrl,
};

static const struct v4l2_ctrl_config vlsgm2_awb_mode = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_AUTO_WHITE_BALANCE,
	.name = "White_Balance_Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = TEVS_AWB_CTRL_MODE_AUTO_IDX,
	.def = TEVS_AWB_CTRL_MODE_AUTO_IDX,
	.qmenu = awb_mode_strings,
};

static const struct v4l2_ctrl_config vlsgm2_sfx_mode = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_COLORFX,
	.name = "Special_Effect",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = TEVS_SFX_MODE_SFX_SKETCH_IDX,
	.def = TEVS_SFX_MODE_SFX_NORMAL_IDX,
	.qmenu = sfx_mode_strings,
};

static const struct v4l2_ctrl_config vlsgm2_ae_mode = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_EXPOSURE_AUTO,
	.name = "Exposure_Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = TEVS_AE_CTRL_AUTO_GAIN_IDX,
	.def = TEVS_AE_CTRL_FULL_AUTO_IDX,
	.qmenu = ae_mode_strings,
};

static const struct v4l2_ctrl_config vlsgm2_bsl_mode = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_TEVS_BSL_MODE,
	.name = "BSL_Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = TEVS_BSL_MODE_FLASH_IDX,
	.def = TEVS_BSL_MODE_NORMAL_IDX,
	.qmenu = bsl_mode_strings,
};

static const struct v4l2_ctrl_config vlsgm2_max_fps = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_TEVS_MAX_FPS,
	.name = "Max_FPS",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0x01,
	.max = 0xFF,
	.step = 1,
	.def = 30,
};

static const struct v4l2_ctrl_config vlsgm2_denoise = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_TEVS_DENOISE,
	.name = "Denoise",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0x0000,
	.max = 0x4000,
	.step = 1,
	.def = 0x2000,
};

static const struct v4l2_ctrl_config vlsgm2_ae_exp_upper = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_TEVS_AE_EXP_TIME_UPPER,
	.name = "AE_Exposure_Upper",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0x0000,
	.max = 0xFFFFFFFFF,
	.step = 1,
	.def = 0x411A,
};

static const struct v4l2_ctrl_config vlsgm2_ae_exp_max = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_TEVS_AE_EXP_TIME_MAX,
	.name = "AE_Exposure_Max",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0x0000,
	.max = 0xFFFFFFFFF,
	.step = 1,
	.def = 0x1046A,
};

static const struct v4l2_ctrl_config vlsgm2_trigger_mode = {
	.ops = &vlsgm2_ctrl_ops,
	.id = V4L2_CID_TEVS_TRIGGER_MODE,
	.name = "Trigger_Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = TEVS_TRIGGER_MODE_NON_PERIODIC_IDX,
	.def = TEVS_TRIGGER_MODE_DISABLE_IDX,
	.qmenu = trigger_mode_strings,
};

static int vlsgm2_ctrls_init(struct vlsgm2 *vlsgm2)
{
	struct i2c_client *client = v4l2_get_subdevdata(&vlsgm2->v4l2_subdev);
	struct v4l2_ctrl_handler *ctrl_hdlr;
	struct v4l2_fwnode_device_properties props;
	int ret;
	u16 val;
	s64 ctrl_def, ctrl_max, ctrl_min;
	u8 exp[4] = { 0 };
	// static s64 link_freq[] = {
	// 	TEVS_LINK_FREQUENCY_DEFAULT,
	// };
	// static s64 pixel_rate[] = {
	// 	TEVS_PIXEL_RATE_DEFAULT,
	// };

	ctrl_hdlr = &vlsgm2->ctrls;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 26);
	if (ret)
		return ret;

	ctrl_hdlr->lock = &vlsgm2->lock;

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_BRIGHTNESS, &val);
	ctrl_def = val & TEVS_BRIGHTNESS_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_BRIGHTNESS_MAX, &val);
	ctrl_max = val & TEVS_BRIGHTNESS_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_BRIGHTNESS_MIN, &val);
	ctrl_min = val & TEVS_BRIGHTNESS_MASK;
	if (ret)
		goto error;
	vlsgm2->brightness = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					     V4L2_CID_BRIGHTNESS, ctrl_min,
					     ctrl_max, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_CONTRAST, &val);
	ctrl_def = val & TEVS_CONTRAST_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_CONTRAST_MAX, &val);
	ctrl_max = val & TEVS_CONTRAST_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_CONTRAST_MIN, &val);
	ctrl_min = val & TEVS_CONTRAST_MASK;
	if (ret)
		goto error;
	vlsgm2->contrast = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					   V4L2_CID_CONTRAST, ctrl_min,
					   ctrl_max, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_SATURATION, &val);
	ctrl_def = val & TEVS_SATURATION_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_SATURATION_MAX, &val);
	ctrl_max = val & TEVS_SATURATION_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_SATURATION_MIN, &val);
	ctrl_min = val & TEVS_SATURATION_MASK;
	if (ret)
		goto error;
	vlsgm2->saturation = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					     V4L2_CID_SATURATION, ctrl_min,
					     ctrl_max, 1, ctrl_def);

	vlsgm2->awb = v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_awb_mode, NULL);
	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_AWB_CTRL_MODE, &val);
	if (ret)
		goto error;
	switch (val & TEVS_AWB_CTRL_MODE_MASK) {
	case TEVS_AWB_CTRL_MODE_MANUAL_TEMP:
		vlsgm2->awb->default_value = vlsgm2->awb->cur.val =
			TEVS_AWB_CTRL_MODE_MANUAL_TEMP_IDX;
		break;
	case TEVS_AWB_CTRL_MODE_AUTO:
		vlsgm2->awb->default_value = vlsgm2->awb->cur.val =
			TEVS_AWB_CTRL_MODE_AUTO_IDX;
		break;
	default:
		vlsgm2->awb->default_value = vlsgm2->awb->cur.val =
			TEVS_AWB_CTRL_MODE_AUTO_IDX;
		break;
	}

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_GAMMA, &val);
	ctrl_def = val & TEVS_GAMMA_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_GAMMA_MAX, &val);
	ctrl_max = val & TEVS_GAMMA_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_GAMMA_MIN, &val);
	ctrl_min = val & TEVS_GAMMA_MASK;
	if (ret)
		goto error;
	vlsgm2->gamma = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					V4L2_CID_GAMMA, ctrl_min, ctrl_max, 1,
					ctrl_def);

	ret = vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME, exp, 4);
	ctrl_def = be32_to_cpup((__be32 *)exp) & TEVS_AE_MANUAL_EXP_TIME_MASK;
	ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME_MAX, exp, 4);
	ctrl_max = be32_to_cpup((__be32 *)exp) & TEVS_AE_MANUAL_EXP_TIME_MASK;
	ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME_MIN, exp, 4);
	ctrl_min = be32_to_cpup((__be32 *)exp) & TEVS_AE_MANUAL_EXP_TIME_MASK;
	if (ret)
		goto error;
	vlsgm2->exp_time = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					   V4L2_CID_EXPOSURE, ctrl_min,
					   ctrl_max, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_AE_MANUAL_GAIN, &val);
	ctrl_def = val & TEVS_AE_MANUAL_GAIN_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_AE_MANUAL_GAIN_MAX, &val);
	ctrl_max = val & TEVS_AE_MANUAL_GAIN_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_AE_MANUAL_GAIN_MIN, &val);
	ctrl_min = val & TEVS_AE_MANUAL_GAIN_MASK;
	if (ret)
		goto error;
	vlsgm2->exp_gain = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					   V4L2_CID_GAIN, ctrl_min, ctrl_max, 1,
					   ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_ORIENTATION, &val);
	ctrl_def = val & TEVS_ORIENTATION_HFLIP;
	if (ret)
		goto error;
	vlsgm2->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					V4L2_CID_HFLIP, 0x0, 0x1, 1, ctrl_def);

	ctrl_def = (val & TEVS_ORIENTATION_VFLIP) >> TEVS_ORIENTATION_VFLIP_BIT;
	vlsgm2->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					V4L2_CID_VFLIP, 0x0, 0x1, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_FLICK_CTRL, &val);
	if (ret)
		goto error;
	switch (val & TEVS_FLICK_CTRL_MODE_MASK) {
	case TEVS_FLICK_CTRL_MODE_DISABLED:
		ctrl_def = V4L2_CID_POWER_LINE_FREQUENCY_DISABLED;
		break;
	case TEVS_FLICK_CTRL_MODE_MANUAL:
		if ((val & TEVS_FLICK_CTRL_FREQ_MASK) ==
		    TEVS_FLICK_CTRL_FREQ(50))
			ctrl_def = V4L2_CID_POWER_LINE_FREQUENCY_50HZ;
		else if ((val & TEVS_FLICK_CTRL_FREQ_MASK) ==
			 TEVS_FLICK_CTRL_FREQ(60))
			ctrl_def = V4L2_CID_POWER_LINE_FREQUENCY_60HZ;
		break;
	case TEVS_FLICK_CTRL_MODE_AUTO:
		ctrl_def = V4L2_CID_POWER_LINE_FREQUENCY_AUTO;
		break;
	default:
		ctrl_def = V4L2_CID_POWER_LINE_FREQUENCY_DISABLED;
		break;
	}
	vlsgm2->flick = v4l2_ctrl_new_std_menu(ctrl_hdlr, &vlsgm2_ctrl_ops,
					     V4L2_CID_POWER_LINE_FREQUENCY,
					     V4L2_CID_POWER_LINE_FREQUENCY_AUTO,
					     0, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_AWB_MANUAL_TEMP, &val);
	ctrl_def = val & TEVS_AWB_MANUAL_TEMP_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_AWB_MANUAL_TEMP_MAX, &val);
	ctrl_max = val & TEVS_AWB_MANUAL_TEMP_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_AWB_MANUAL_TEMP_MIN, &val);
	ctrl_min = val & TEVS_AWB_MANUAL_TEMP_MASK;
	if (ret)
		goto error;
	vlsgm2->wb_temp = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					  V4L2_CID_WHITE_BALANCE_TEMPERATURE,
					  ctrl_min, ctrl_max, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_SHARPEN, &val);
	ctrl_def = val & TEVS_SHARPEN_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_SHARPEN_MAX, &val);
	ctrl_max = val & TEVS_SHARPEN_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_SHARPEN_MIN, &val);
	ctrl_min = val & TEVS_SHARPEN_MASK;
	if (ret)
		goto error;
	vlsgm2->sharpness = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
					    V4L2_CID_SHARPNESS, ctrl_min,
					    ctrl_max, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_BACKLIGHT_COMPENSATION, &val);
	ctrl_def = val & TEVS_BACKLIGHT_COMPENSATION_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_BACKLIGHT_COMPENSATION_MAX, &val);
	ctrl_max = val & TEVS_BACKLIGHT_COMPENSATION_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_BACKLIGHT_COMPENSATION_MIN, &val);
	ctrl_min = val & TEVS_BACKLIGHT_COMPENSATION_MASK;
	if (ret)
		goto error;
	vlsgm2->backlight_comp = v4l2_ctrl_new_std(
		ctrl_hdlr, &vlsgm2_ctrl_ops, V4L2_CID_BACKLIGHT_COMPENSATION,
		ctrl_min, ctrl_max, 1, ctrl_def);

	vlsgm2->colorfx = v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_sfx_mode, NULL);
	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_SFX_MODE, &val);
	if (ret)
		goto error;
	switch (val & TEVS_SFX_MODE_SFX_MASK) {
	case TEVS_SFX_MODE_SFX_NORMAL:
		vlsgm2->colorfx->default_value = vlsgm2->colorfx->cur.val =
			TEVS_SFX_MODE_SFX_NORMAL_IDX;
		break;
	case TEVS_SFX_MODE_SFX_BW:
		vlsgm2->colorfx->default_value = vlsgm2->colorfx->cur.val =
			TEVS_SFX_MODE_SFX_BW_IDX;
		break;
	case TEVS_SFX_MODE_SFX_GRAYSCALE:
		vlsgm2->colorfx->default_value = vlsgm2->colorfx->cur.val =
			TEVS_SFX_MODE_SFX_GRAYSCALE_IDX;
		break;
	case TEVS_SFX_MODE_SFX_NEGATIVE:
		vlsgm2->colorfx->default_value = vlsgm2->colorfx->cur.val =
			TEVS_SFX_MODE_SFX_NEGATIVE_IDX;
		break;
	case TEVS_SFX_MODE_SFX_SKETCH:
		vlsgm2->colorfx->default_value = vlsgm2->colorfx->cur.val =
			TEVS_SFX_MODE_SFX_SKETCH_IDX;
		break;
	default:
		vlsgm2->colorfx->default_value = vlsgm2->colorfx->cur.val =
			TEVS_SFX_MODE_SFX_NORMAL_IDX;
		break;
	}

	vlsgm2->ae = v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_ae_mode, NULL);
	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_AE_CTRL_MODE, &val);
	if (ret)
		goto error;
	switch (val & TEVS_AE_CTRL_MODE_MASK) {
	case TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN:
		vlsgm2->ae->default_value = vlsgm2->ae->cur.val =
			TEVS_AE_CTRL_MANUAL_EXP_TIME_GAIN_IDX;
		break;
	case TEVS_AE_CTRL_FULL_AUTO:
		vlsgm2->ae->default_value = vlsgm2->ae->cur.val =
			TEVS_AE_CTRL_FULL_AUTO_IDX;
		break;
	case TEVS_AE_CTRL_AUTO_GAIN: {
		u8 exp[4] = { 0 };
		ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME, exp, 4);
		vlsgm2->exp_time->cur.val = be32_to_cpup((__be32 *)exp) &
					  TEVS_AE_MANUAL_EXP_TIME_MASK;
		vlsgm2->ae->default_value = vlsgm2->ae->cur.val =
			TEVS_AE_CTRL_AUTO_GAIN_IDX;
	} break;
	default:
		vlsgm2->ae->default_value = vlsgm2->ae->cur.val =
			TEVS_AE_CTRL_FULL_AUTO_IDX;
		break;
	}

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_CT_X, &val);
	ctrl_def = val & TEVS_DZ_CT_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_CT_MAX, &val);
	ctrl_max = val & TEVS_DZ_CT_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_CT_MIN, &val);
	ctrl_min = val & TEVS_DZ_CT_MASK;
	if (ret)
		goto error;
	vlsgm2->pan = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
				      V4L2_CID_PAN_ABSOLUTE, ctrl_min, ctrl_max,
				      1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_CT_Y, &val);
	ctrl_def = val & TEVS_DZ_CT_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_CT_MAX, &val);
	ctrl_max = val & TEVS_DZ_CT_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_CT_MIN, &val);
	ctrl_min = val & TEVS_DZ_CT_MASK;
	if (ret)
		goto error;
	vlsgm2->tilt = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
				       V4L2_CID_TILT_ABSOLUTE, ctrl_min,
				       ctrl_max, 1, ctrl_def);

	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_TGT_FCT, &val);
	ctrl_def = val & TEVS_DZ_TGT_FCT_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_TGT_FCT_MAX, &val);
	ctrl_max = val & TEVS_DZ_TGT_FCT_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DZ_TGT_FCT_MIN, &val);
	ctrl_min = val & TEVS_DZ_TGT_FCT_MASK;
	if (ret)
		goto error;
	vlsgm2->zoom = v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
				       V4L2_CID_ZOOM_ABSOLUTE, ctrl_min,
				       ctrl_max, 1, ctrl_def);

	/* By default, link_freq and pixel_rate is read only */
	vlsgm2->link_freq = v4l2_ctrl_new_int_menu(
		ctrl_hdlr, &vlsgm2_ctrl_ops, V4L2_CID_LINK_FREQ,
		ARRAY_SIZE(vlsgm2_link_freqs) - 1, 0, vlsgm2_link_freqs);
	vlsgm2->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vlsgm2->pixel_rate =
		v4l2_ctrl_new_std(ctrl_hdlr, &vlsgm2_ctrl_ops,
				  V4L2_CID_PIXEL_RATE, vlsgm2_pixel_rates[0],
				  vlsgm2_pixel_rates[0], 1, vlsgm2_pixel_rates[0]);
	vlsgm2->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vlsgm2->bsl = v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_bsl_mode, NULL);

	vlsgm2->max_fps = v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_max_fps, NULL);
	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_MAX_FPS, &val);
	if (ret)
		goto error;
	vlsgm2->max_fps->default_value = vlsgm2->max_fps->cur.val =
		val & TEVS_MAX_FPS_MASK;

	vlsgm2->denoise = v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_denoise, NULL);
	ret = vlsgm2_i2c_read_16b(vlsgm2, TEVS_DENOISE, &val);
	ctrl_def = val & TEVS_DENOISE_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DENOISE_MAX, &val);
	ctrl_max = val & TEVS_DENOISE_MASK;
	ret += vlsgm2_i2c_read_16b(vlsgm2, TEVS_DENOISE_MIN, &val);
	ctrl_min = val & TEVS_DENOISE_MASK;
	if (ret)
		goto error;
	vlsgm2->denoise->default_value = vlsgm2->denoise->cur.val = ctrl_def;
	vlsgm2->denoise->maximum = ctrl_max;
	vlsgm2->denoise->minimum = ctrl_min;

	vlsgm2->ae_exp_upper =
		v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_ae_exp_upper, NULL);
	ret = vlsgm2_i2c_read(vlsgm2, TEVS_AE_AUTO_EXP_TIME_UPPER, exp, 4);
	ctrl_def = be32_to_cpup((__be32 *)exp) & TEVS_AE_AUTO_EXP_TIME_MASK;
	ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME_MAX, exp, 4);
	ctrl_max = be32_to_cpup((__be32 *)exp) & TEVS_AE_MANUAL_EXP_TIME_MASK;
	ret += vlsgm2_i2c_read(vlsgm2, TEVS_AE_MANUAL_EXP_TIME_MIN, exp, 4);
	ctrl_min = be32_to_cpup((__be32 *)exp) & TEVS_AE_MANUAL_EXP_TIME_MASK;
	if (ret)
		goto error;
	vlsgm2->ae_exp_upper->default_value = vlsgm2->ae_exp_upper->cur.val =
		ctrl_def;
	vlsgm2->ae_exp_upper->maximum = ctrl_max;
	vlsgm2->ae_exp_upper->minimum = ctrl_min;

	vlsgm2->ae_exp_max =
		v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_ae_exp_max, NULL);
	ret = vlsgm2_i2c_read(vlsgm2, TEVS_AE_AUTO_EXP_TIME_MAX, exp, 4);
	ctrl_def = be32_to_cpup((__be32 *)exp) & TEVS_AE_AUTO_EXP_TIME_MASK;
	if (ret)
		goto error;
	vlsgm2->ae_exp_max->default_value = vlsgm2->ae_exp_max->cur.val = ctrl_def;
	vlsgm2->ae_exp_max->maximum = ctrl_max;
	vlsgm2->ae_exp_max->minimum = ctrl_min;

	vlsgm2->trigger =
		v4l2_ctrl_new_custom(ctrl_hdlr, &vlsgm2_trigger_mode, NULL);
	vlsgm2->trigger->default_value = vlsgm2->trigger->cur.val =
		vlsgm2->trigger_mode;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(vlsgm2->dev, "ctrls init error (%d)\n", ret);
		goto error;
	}

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		goto error;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &vlsgm2_ctrl_ops,
					      &props);
	if (ret)
		goto error;

	vlsgm2->v4l2_subdev.ctrl_handler = ctrl_hdlr;

	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	mutex_destroy(&vlsgm2->lock);

	return ret;
}

static void vlsgm2_ctrls_free(struct vlsgm2 *vlsgm2)
{
	v4l2_ctrl_handler_free(&vlsgm2->ctrls);
	mutex_destroy(&vlsgm2->lock);
}

static int vlsgm2_media_link_setup(struct media_entity *entity,
				 const struct media_pad *local,
				 const struct media_pad *remote, u32 flags)
{
	return 0;
}

static int vlsgm2_power_on(struct vlsgm2 *vlsgm2)
{
	int ret = 0;
	dev_dbg(vlsgm2->dev, "%s()\n", __func__);

	// if (vlsgm2->platform_data == NULL)
		vlsgm2_pca953x_reset(vlsgm2, 1);
	// else
		// gpio_set_value(vlsgm2->platform_data->reset_pin, 1);


	msleep(TEVS_BOOT_TIME);

	ret = vlsgm2_check_boot_state(vlsgm2);
	if (ret != 0) {
		goto error;
	}

	if (vlsgm2->trigger_mode | vlsgm2->hw_reset_mode) {
		ret = vlsgm2_set_trigger_mode(vlsgm2, vlsgm2->trigger_mode);
		if (ret != 0) {
			dev_err(vlsgm2->dev, "set trigger mode failed\n");
			return ret;
		}

		ret += vlsgm2_i2c_write_16b(
			vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_FORMAT, 0x50);
		ret += vlsgm2_i2c_write_16b(
			vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_HINF_CTRL,
			0x10 | (vlsgm2->continuous_clock << 5) |
				(vlsgm2->data_lanes));
		ret += vlsgm2_i2c_write_16b(
			vlsgm2, HOST_COMMAND_ISP_CTRL_PREVIEW_MIPI_CTRL,
			vlsgm2->vc_id);
	}

	return ret;

error:
	// if (vlsgm2->platform_data == NULL)
		vlsgm2_pca953x_reset(vlsgm2, 0);
	// else
		// gpio_set_value(vlsgm2->platform_data->reset_pin, 0);
	return ret;
}

static int vlsgm2_power_off(struct vlsgm2 *vlsgm2)
{
	dev_dbg(vlsgm2->dev, "%s()\n", __func__);

	if (vlsgm2->hw_reset_mode)
		gpiod_set_value_cansleep(vlsgm2->reset_gpio, 0);

	return 0;
}

static int vlsgm2_power(struct v4l2_subdev *sub_dev, int on)
{
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
	dev_dbg(sub_dev->dev, "%s() [%d]\n", __func__, on);
	if (on)
		return vlsgm2_power_on(vlsgm2);
	else
		return vlsgm2_power_off(vlsgm2);
}

static int vlsgm2_open(struct v4l2_subdev *sub_dev, struct v4l2_subdev_fh *fh)
{
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);
	dev_info(vlsgm2->dev, "%s()\n", __func__);
	return 0;
}

static const struct v4l2_subdev_internal_ops vlsgm2_internal_ops = {
	.open = vlsgm2_open,
};

static const struct v4l2_subdev_core_ops vlsgm2_v4l2_subdev_core_ops = {
	.s_power = vlsgm2_power,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops vlsgm2_v4l2_subdev_video_ops = {
	// .g_frame_interval = vlsgm2_get_frame_interval,
	// .s_frame_interval = vlsgm2_set_frame_interval,
	.s_stream = vlsgm2_set_stream,
};

static const struct v4l2_subdev_pad_ops vlsgm2_subdev_pad_ops = {
	.enum_mbus_code = vlsgm2_enum_mbus_code,
	.get_fmt = vlsgm2_get_fmt,
	.set_fmt = vlsgm2_set_fmt,
	.get_frame_desc = vlsgm2_get_frame_desc,
	.get_selection = vlsgm2_get_selection,
	.enum_frame_size = vlsgm2_enum_frame_size,
	.enum_frame_interval = vlsgm2_enum_frame_interval,
};

static const struct v4l2_subdev_ops vlsgm2_subdev_ops = {
	.core = &vlsgm2_v4l2_subdev_core_ops,
	.video = &vlsgm2_v4l2_subdev_video_ops,
	.pad = &vlsgm2_subdev_pad_ops,
};

static const struct media_entity_operations vlsgm2_media_entity_ops = {
	.link_setup = vlsgm2_media_link_setup,
	.link_validate = v4l2_subdev_link_validate
};

static int vlsgm2_try_on(struct vlsgm2 *vlsgm2)
{
	vlsgm2_power_off(vlsgm2);
	return vlsgm2_power_on(vlsgm2);
}

static int vlsgm2_probe(struct i2c_client *client)
{
	struct vlsgm2 *vlsgm2 = NULL;
	struct device *dev = &client->dev;
	struct v4l2_mbus_framefmt *fmt;
	int i = ARRAY_SIZE(tevs_sensor_table);
	int ret;

	dev_info(dev, "Probing VLS-GM2: addr=0x%02x", client->addr);

	vlsgm2 = devm_kzalloc(dev, sizeof(struct vlsgm2), GFP_KERNEL);
	if (vlsgm2 == NULL) {
		dev_err(dev, "vlsgm2 allocate memory failed\n");
		return -ENOMEM;
	}

	vlsgm2->platform_data = client->dev.platform_data;
	// if (vlsgm2->platform_data == NULL) {
	// 	dev_err(&client->dev, "no platform data provided\n");
	// 	return -EINVAL;
	// }
	if (vlsgm2->platform_data == NULL)
		dev_warn(&client->dev, "no platform data provided\n");

	vlsgm2->dev = &client->dev;

	// ret = vlsgm2_max9296_trick_init(vlsgm2);
	// if (ret != 0) {
	// 	dev_warn(dev, "tevs max9296 trick control failed\n");
	// 	// return -EINVAL;
	// }

	ret = vlsgm2_rpi22_trick_init(vlsgm2);
	if (ret != 0) {
		dev_err(dev, "tevs rpi22 trick control failed\n");
		return -EINVAL;
	}

	msleep(50);

	v4l2_i2c_subdev_init(&vlsgm2->v4l2_subdev, client, &vlsgm2_subdev_ops);

	if (vlsgm2->platform_data && vlsgm2->platform_data->suffix)
		snprintf(vlsgm2->v4l2_subdev.name,
				sizeof(vlsgm2->v4l2_subdev.name), "vlsgm2 %c",
				vlsgm2->platform_data->suffix);

	// if (vlsgm2->platform_data == NULL)
		vlsgm2_pca953x_reset(vlsgm2, 0);
	// else
		// gpio_set_value(vlsgm2->platform_data->reset_pin, 0);
	msleep(TEVS_BOOT_TIME);
	// if (vlsgm2->platform_data == NULL)
		vlsgm2_pca953x_reset(vlsgm2, 1);
	// else
		// gpio_set_value(vlsgm2->platform_data->reset_pin, 1);
	msleep(TEVS_BOOT_TIME);

	vlsgm2->regmap = devm_regmap_init_i2c(client, &vlsgm2_regmap_config);
	if (IS_ERR(vlsgm2->regmap)) {
		dev_err(dev, "Unable to initialize I2C\n");
		return -ENODEV;
	}

	// if (vlsgm2->platform_data == NULL)
	// 	vlsgm2->data_lanes = 4;
	// else
	// 	vlsgm2->data_lanes = vlsgm2->platform_data->lanes;
	vlsgm2->data_lanes = 4;
	vlsgm2->continuous_clock = 0;
	vlsgm2->data_frequency = vlsgm2_data_freq;
	vlsgm2->trigger_mode = 0;
	dev_dbg(dev,
		"data-lanes [%d], data-frequency [%d], continuous-clock [%d],"
		" hw-reset [%d], trigger-mode [%d]\n",
		vlsgm2->data_lanes, vlsgm2->data_frequency, vlsgm2->continuous_clock,
		vlsgm2->hw_reset_mode, vlsgm2->trigger_mode);

	if (vlsgm2_try_on(vlsgm2) != 0) {
		dev_err(dev, "cannot find tevs camera\n");
		return -EINVAL;
	}

	if (vlsgm2->data_frequency != 0) {
		ret = vlsgm2_i2c_write_16b(vlsgm2, HOST_COMMAND_ISP_CTRL_MIPI_FREQ,
					 vlsgm2->data_frequency);
		msleep(TEVS_BOOT_TIME);
		if (vlsgm2_check_boot_state(vlsgm2) != 0) {
			dev_err(vlsgm2->dev, "check tevs bootup status failed\n");
			ret = -EINVAL;
			goto error_power_off;
		}
		if (ret < 0) {
			dev_err(vlsgm2->dev, "set mipi frequency failed\n");
			ret = -EINVAL;
			goto error_power_off;
		}
	}

	ret = vlsgm2_check_version(vlsgm2);
	if (ret < 0) {
		dev_err(dev, "check device version failed\n");
		ret = -EINVAL;
		goto error_power_off;
	}

	vlsgm2->header_info =
		devm_kzalloc(dev, sizeof(struct header_info), GFP_KERNEL);
	if (vlsgm2->header_info == NULL) {
		dev_err(dev, "allocate header_info failed\n");
		ret = -ENOMEM;
		goto error_power_off;
	}

	ret = vlsgm2_load_header_info(vlsgm2);
	if (ret < 0) {
		dev_err(dev, "load header information failed\n");
		ret = -EINVAL;
		goto error_power_off;
	} else {
		for (i = 0; i < ARRAY_SIZE(tevs_sensor_table); i++) {
			if (strcmp((const char *)vlsgm2->header_info->product_name,
				   tevs_sensor_table[i].sensor_name) == 0)
				break;
		}
	}

	if (i >= ARRAY_SIZE(tevs_sensor_table)) {
		dev_err(dev, "cannot not support the product: %s\n",
			(const char *)vlsgm2->header_info->product_name);
		ret = -EINVAL;
		goto error_power_off;
	}

	vlsgm2->selected_sensor = i;
	dev_info(dev, "selected_sensor:%d, sensor_name:%s\n", i,
		vlsgm2->header_info->product_name);

	/* Initialize default format */
	fmt = &vlsgm2->fmt;
	fmt->width = tevs_sensor_table[vlsgm2->selected_sensor].res_list[0].width;
	fmt->height =
		tevs_sensor_table[vlsgm2->selected_sensor].res_list[0].height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->code = MEDIA_BUS_FMT_UYVY8_1X16;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(fmt->colorspace);
	memset(fmt->reserved, 0, sizeof(fmt->reserved));

	/* link_freq = (pixel_rate * bpp) / (2 * data_lanes) */
	vlsgm2_link_freqs[0] =
		(vlsgm2_pixel_rates[0] * 16) / (2 * vlsgm2->data_lanes);

	ret = vlsgm2_ctrls_init(vlsgm2);
	if (ret) {
		dev_err(&client->dev, "failed to init controls: %d", ret);
		goto error_power_off;
	}

	/* Initialize subdev */
	vlsgm2->v4l2_subdev.internal_ops = &vlsgm2_internal_ops;
	vlsgm2->v4l2_subdev.flags |=
		(V4L2_SUBDEV_FL_HAS_EVENTS | V4L2_SUBDEV_FL_HAS_DEVNODE);
	vlsgm2->v4l2_subdev.entity.ops = &vlsgm2_media_entity_ops;
	vlsgm2->v4l2_subdev.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	/* Initialize source pads */
	vlsgm2->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&vlsgm2->v4l2_subdev.entity, 1, &vlsgm2->pad);
	if (ret) {
		dev_err(vlsgm2->dev, "failed to init entity pads: %d\n", ret);
		goto error_handler_free;
	}

	ret = v4l2_async_register_subdev(&vlsgm2->v4l2_subdev);
	if (ret != 0) {
		dev_err(vlsgm2->dev, "v4l2 register failed\n");
		goto error_media_entity;
	}

	if (vlsgm2->trigger_mode) {
		ret = vlsgm2_set_trigger_mode(vlsgm2, vlsgm2->trigger_mode);
		if (ret != 0) {
			dev_err(vlsgm2->dev, "set trigger mode failed\n");
			goto error_media_entity;
		}
	}

	if (!(vlsgm2->hw_reset_mode | vlsgm2->trigger_mode)) {
		ret = vlsgm2_standby(vlsgm2, 1);
		if (ret != 0) {
			dev_err(vlsgm2->dev, "set standby mode failed\n");
			goto error_media_entity;
		}
	} else
		ret = vlsgm2_power_off(vlsgm2);
	if (ret == 0)
		dev_info(dev, "%s probe success\n", vlsgm2->v4l2_subdev.name);
	else
		dev_err(dev, "%s probe failed\n", vlsgm2->v4l2_subdev.name);

    /*
	 * Device is already turned on by i2c-core with ACPI domain PM.
	 * Enable runtime PM and turn off the device.
	 */
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	return 0;

error_media_entity:
	media_entity_cleanup(&vlsgm2->v4l2_subdev.entity);

error_handler_free:
	vlsgm2_ctrls_free(vlsgm2);

error_power_off:
	vlsgm2_power_off(vlsgm2);
	dev_err(dev, "%s Probe Failed", vlsgm2->v4l2_subdev.name);

	return ret;
}

static void vlsgm2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sub_dev = i2c_get_clientdata(client);
	struct vlsgm2 *vlsgm2 = container_of(sub_dev, struct vlsgm2, v4l2_subdev);

	v4l2_async_unregister_subdev(sub_dev);
	media_entity_cleanup(&sub_dev->entity);
	vlsgm2_ctrls_free(vlsgm2);
	pm_runtime_disable(&client->dev);
}

static const struct i2c_device_id sensor_id[] = { { DRIVER_NAME, 0 }, {} };
MODULE_DEVICE_TABLE(i2c, sensor_id);

static const struct of_device_id sensor_of[] = { { .compatible =
							   "tn," DRIVER_NAME },
						 { /* sentinel */ } };
MODULE_DEVICE_TABLE(of, sensor_of);

static struct i2c_driver sensor_i2c_driver = {
	.driver = {
		.of_match_table = of_match_ptr(sensor_of),
		.name  = DRIVER_NAME,
	},
	.probe = vlsgm2_probe,
	.remove = vlsgm2_remove,
	.id_table = sensor_id,
};

module_i2c_driver(sensor_i2c_driver);

MODULE_AUTHOR("TECHNEXION Inc.");
MODULE_DESCRIPTION("TechNexion TEVS camera driver for Intel Platforms");
MODULE_LICENSE("GPL");
MODULE_VERSION("1.0");
MODULE_ALIAS("Camera");
