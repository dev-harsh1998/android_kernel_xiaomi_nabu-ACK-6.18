/*
 * Copyright (C) 2010 - 2018 Novatek, Inc.
 * Copyright (C) 2021 XiaoMi, Inc.
 *
 * $Revision: 69262 $
 * $Date: 2020-09-23 15:07:14 +0800 (週三, 23 九月 2020) $
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 */
#ifndef _LINUX_NVT_TOUCH_H
#define _LINUX_NVT_TOUCH_H

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/kobject.h>
#include <linux/mutex.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#include "nt36xxx_mem_map.h"

//---SPI driver info.---
#define NVT_SPI_NAME "NVT-ts-spi"

#define NVT_LOG(fmt, args...) \
	pr_info("[%s] %s %d: " fmt, NVT_SPI_NAME, __func__, __LINE__, ##args)
#define NVT_ERR(fmt, args...) \
	pr_err("[%s] %s %d: " fmt, NVT_SPI_NAME, __func__, __LINE__, ##args)
#define NVT_ERR_RL(fmt, args...) \
	pr_err_ratelimited("[%s] %s %d: " fmt, NVT_SPI_NAME, __func__, __LINE__, ##args)

//---Input device info.---
#define NVT_TS_NAME "NVTCapacitiveTouchScreen"
#define NVT_PEN_NAME "NVTCapacitivePen"

//---Touch info.---
#define TOUCH_DEFAULT_MAX_WIDTH 1600
#define TOUCH_DEFAULT_MAX_HEIGHT 2560
#define TOUCH_MAX_FINGER_NUM 10
#define TOUCH_FORCE_NUM 1000

//---for Pen---
#define PEN_PRESSURE_MAX (4095)
#define PEN_DISTANCE_MAX (1)
#define PEN_TILT_MIN (-60)
#define PEN_TILT_MAX (60)

//---for pen resolution---
#define PANEL_DEFAULT_WIDTH_MM 148 // 148mm
#define PANEL_DEFAULT_HEIGHT_MM 237 // 237mm

//---Firmware path---
#define DEFAULT_BOOT_UPDATE_FIRMWARE_NAME "novatek/nt36523.bin"

struct nvt_ts_data {
	struct spi_device *client;
	struct input_dev *input_dev;
	struct input_dev *pen_input_dev;
	/* Serializes the controller, SPI buffers and reporting state. */
	struct mutex lock;
	struct kobject *tp_kobj;
	struct kobj_attribute pen_attr;
	struct workqueue_struct *event_wq;
	struct delayed_work resume_work;
	struct delayed_work pen_work;
	struct delayed_work release_work;
#if IS_REACHABLE(CONFIG_DRM)
	struct notifier_block drm_notif;
#endif
	/* Close the gate before waiting for an in-flight SPI transaction. */
	atomic_t panel_awake;
	bool dev_pm_suspend;
	bool stopping;
	const struct nvt_ts_mem_map *mmap;
	const char *fw_name;
	struct nvt_image *image;
	u32 swrst_addr;
	u32 fast_read_addr;
	/* Firmware reached REK on the event page; IRQs may still be masked. */
	bool awake;
	bool irq_enabled;
	bool pm_irq_disabled;
	bool first_report;
	bool init_failed;
	bool lost_fingers;
	bool lost_pen;
	bool trace_recovery;
	u8 init_retries;
	u8 pen_retries;
	u8 read_errors;
	u8 watchdog_count;
	u8 watchdog_reason;
	u8 recovery_backoff;
	unsigned long watchdog_deadline;
	unsigned long next_recovery;
	unsigned long release_at;
	bool pen_support;
	bool pen_input_dev_enable;
	bool pen_applied;
	bool wgp_stylus;
	uint8_t max_touch_num;
	uint8_t hw_crc;
	uint8_t *rbuf;
	uint8_t *xbuf;
	uint16_t abs_x_max;
	uint16_t abs_y_max;
};

typedef enum {
	RESET_STATE_INIT = 0xA0, // IC reset
	RESET_STATE_REK, // ReK baseline
	RESET_STATE_REK_FINISH, // baseline is ready
	RESET_STATE_NORMAL_RUN, // normal run
	RESET_STATE_MAX = 0xAF
} RST_COMPLETE_STATE;

//---Event map---
#define EVENT_MAP_HOST_CMD 0x50
#define EVENT_MAP_HANDSHAKING_or_SUB_CMD_BYTE 0x51
#define EVENT_MAP_RESET_COMPLETE 0x60
#define EVENT_MAP_FWINFO 0x78

//---SPI READ/WRITE---
#define SPI_WRITE_MASK(a) (a | 0x80)
#define SPI_READ_MASK(a) (a & 0x7F)

#define DUMMY_BYTES (1)
#define NVT_TRANSFER_LEN (63 * 1024)
#define NVT_READ_LEN (2 * 1024)

static inline bool nvt_should_abort_spi(struct nvt_ts_data *ts_data)
{
	return atomic_read(&ts_data->panel_awake) != 1 ||
	       READ_ONCE(ts_data->dev_pm_suspend) || READ_ONCE(ts_data->stopping);
}

int nvt_read(struct nvt_ts_data *ts, u8 offset, u8 *data, size_t len);
int nvt_write(struct nvt_ts_data *ts, u8 offset, const u8 *data, size_t len);
int nvt_set_page(struct nvt_ts_data *ts, u32 addr);
int nvt_load_image(struct nvt_ts_data *ts);
int nvt_update_firmware(struct nvt_ts_data *ts, bool last_attempt);

#endif /* _LINUX_NVT_TOUCH_H */
