/*
 * Copyright (C) 2010 - 2018 Novatek, Inc.
 * Copyright (C) 2021 XiaoMi, Inc.
 *
 * $Revision: 73033 $
 * $Date: 2020-11-26 10:09:14 +0800 (週四, 26 十一月 2020) $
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
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/input/touchpanel-sysfs.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#include <drm/drm_notifier.h>

#include "nt36xxx.h"

#define PEN_DATA_LEN	14
#define NVT_WDT_REPORTS	11
#define NVT_BAD_REPORTS	11
#define NVT_MIXED_REPORTS	(NVT_WDT_REPORTS + NVT_BAD_REPORTS)
#define NVT_READ_ERRORS	3
#define NVT_RELEASE_MS	100

/*
 * IRQF_NO_AUTOEN supplies the initial display mask. Only this function
 * changes that reference. System sleep has a separate, nested reference.
 * Never wait for the IRQ thread under its mutex or from the thread itself.
 */
void nvt_irq_enable(struct nvt_ts_data *ts, bool enable)
{
	lockdep_assert_held(&ts->lock);
	if (ts->irq_enabled == enable)
		return;
	ts->irq_enabled = enable;
	if (enable)
		enable_irq(ts->client->irq);
	else
		disable_irq_nosync(ts->client->irq);
}

int nvt_transfer(struct nvt_ts_data *ts, size_t len, bool read, bool off_cmd)
{
	struct spi_controller *ctlr = ts->client->controller;
	int i, ret;

	lockdep_assert_held(&ts->lock);
	for (i = 0; i < 5; i++) {
		struct spi_transfer xfer = {
			.len = len,
			.tx_buf = ts->xbuf,
			.rx_buf = read ? ts->rbuf : NULL,
		};
		struct spi_message message;

		/* Never retry an off-screen SPI transaction here. */
		if (nvt_spi_blocked(ts, off_cmd))
			return -ECANCELED;
		if (READ_ONCE(ctlr->flags) & SPI_CONTROLLER_SUSPENDED)
			return -ESHUTDOWN;

		/* A failed runtime get must not reach the noqueue idle put. */
		if (ctlr->auto_runtime_pm) {
			ret = pm_runtime_resume_and_get(ctlr->dev.parent);
			if (ret < 0) {
				if (off_cmd || (ret != -EBUSY && ret != -EAGAIN))
					return ret;
				usleep_range(1000, 2000);
				continue;
			}
			/* A slow resume may have raced a display or PM transition. */
			if (nvt_spi_blocked(ts, off_cmd)) {
				pm_runtime_put_autosuspend(ctlr->dev.parent);
				return -ECANCELED;
			}
		}

		if (read)
			memset(ts->rbuf, 0, len);
		spi_message_init_with_transfers(&message, &xfer, 1);
		ret = spi_sync(ts->client, &message);
		if (ctlr->auto_runtime_pm)
			pm_runtime_put_autosuspend(ctlr->dev.parent);
		if (!ret && message.actual_length == len)
			return 0;
		/* A timeout already includes controller cancellation and abort. */
		if (off_cmd || ret == -ESHUTDOWN || ret == -ETIMEDOUT)
			break;
	}
	NVT_ERR_RL("SPI %s failed at %02x (%zu bytes): %d\n",
		   read ? "read" : "write", ts->xbuf[0], len, ret ?: -EIO);
	return ret ?: -EIO;
}

int nvt_read(struct nvt_ts_data *ts, u8 offset, u8 *data, size_t len)
{
	int ret;

	if (!len || len > NVT_READ_LEN - 1 - DUMMY_BYTES)
		return -EINVAL;
	ts->xbuf[0] = SPI_READ_MASK(offset);
	memset(ts->xbuf + 1, 0, len + DUMMY_BYTES);
	ret = nvt_transfer(ts, len + 1 + DUMMY_BYTES, true, false);
	if (!ret)
		memcpy(data, ts->rbuf + 1 + DUMMY_BYTES, len);
	return ret;
}

int nvt_write(struct nvt_ts_data *ts, u8 offset, const u8 *data, size_t len)
{
	if (!len || len > NVT_TRANSFER_LEN)
		return -EINVAL;
	ts->xbuf[0] = SPI_WRITE_MASK(offset);
	memcpy(ts->xbuf + 1, data, len);
	return nvt_transfer(ts, len + 1, false, false);
}

int nvt_set_page(struct nvt_ts_data *ts, u32 addr)
{
	u8 page[] = { addr >> 15, addr >> 7 };

	return nvt_write(ts, 0xff, page, sizeof(page));
}

static void nvt_release_pen(struct nvt_ts_data *ts)
{
	struct input_dev *pen = ts->pen_input_dev;

	if (!pen)
		return;
	input_report_abs(pen, ABS_X, 0);
	input_report_abs(pen, ABS_Y, 0);
	input_report_abs(pen, ABS_PRESSURE, 0);
	input_report_abs(pen, ABS_TILT_X, 0);
	input_report_abs(pen, ABS_TILT_Y, 0);
	input_report_abs(pen, ABS_DISTANCE, 0);
	input_report_key(pen, BTN_TOUCH, 0);
	input_report_key(pen, BTN_TOOL_PEN, 0);
	input_report_key(pen, BTN_STYLUS, 0);
	input_report_key(pen, BTN_STYLUS2, 0);
	input_sync(pen);
}

static void nvt_release_slot(struct input_dev *input, int slot)
{
	input_mt_slot(input, slot);
	input_report_abs(input, ABS_MT_TOUCH_MAJOR, 0);
	input_report_abs(input, ABS_MT_PRESSURE, 0);
	input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
}

static void nvt_release_fingers(struct nvt_ts_data *ts)
{
	int i;

	for (i = 0; i < ts->max_touch_num; i++)
		nvt_release_slot(ts->input_dev, i);
	input_report_key(ts->input_dev, BTN_TOUCH, 0);
	input_sync(ts->input_dev);
}

static void nvt_invalidate(struct nvt_ts_data *ts, bool drain_edges)
{
	if (!drain_edges)
		nvt_irq_enable(ts, false);
	cancel_delayed_work(&ts->pen_work);
	cancel_delayed_work(&ts->release_work);
	ts->watchdog_count = 0;
	ts->bad_reports = 0;
	ts->unusable_reports = 0;
	ts->read_errors = 0;
	ts->first_report = false;
	ts->lost_fingers = false;
	ts->lost_pen = false;
	ts->pen_applied = false;
	ts->pen_retry_pending = false;
	ts->pen_retries = 0;
	ts->init_retries = 0;
	ts->init_failed = false;
	if (ts->awake) {
		nvt_release_fingers(ts);
		nvt_release_pen(ts);
	}
	ts->awake = false;
	ts->gesture_fw = false;
}

/*
 * Don't strand a held button on a lost up report, or break a stroke on
 * one bad sample. Any valid replacement supersedes this one-shot release.
 */
static void nvt_schedule_release(struct nvt_ts_data *ts)
{
	unsigned long now = jiffies, next;

	if (!ts->lost_fingers && !ts->lost_pen)
		return;
	next = ts->finger_release_at;
	if (ts->lost_pen && (!ts->lost_fingers || time_before(ts->pen_release_at, next)))
		next = ts->pen_release_at;
	queue_delayed_work(ts->event_wq, &ts->release_work, time_after(next, now) ? next - now : 0);
}

static void nvt_report_lost(struct nvt_ts_data *ts)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(NVT_RELEASE_MS);

	/* A pen identification packet can replace just the finger sample. */
	if (!ts->lost_fingers) {
		ts->finger_release_at = deadline;
		ts->lost_fingers = true;
	}
	if (ts->pen_input_dev_enable && !ts->lost_pen) {
		ts->pen_release_at = deadline;
		ts->lost_pen = true;
	}
	nvt_schedule_release(ts);
}

static void nvt_release_work(struct work_struct *work)
{
	struct nvt_ts_data *ts = container_of(to_delayed_work(work),
					      struct nvt_ts_data, release_work);

	guard(mutex)(&ts->lock);
	if (!ts->awake || nvt_should_abort_spi(ts))
		return;
	if (ts->lost_fingers && time_after_eq(jiffies, ts->finger_release_at)) {
		nvt_release_fingers(ts);
		ts->lost_fingers = false;
	}
	if (ts->lost_pen && time_after_eq(jiffies, ts->pen_release_at)) {
		nvt_release_pen(ts);
		ts->lost_pen = false;
	}
	nvt_schedule_release(ts);
}

u8 nvt_point_checksum(const u8 *data)
{
	u8 sum = 0;
	int i;

	for (i = 1; i < POINT_DATA_LEN; i++)
		sum += data[i];

	return -sum;
}

/*
 * Before publishing the first report, firmware initializes just the ten
 * slot markers and two status bytes. Never mistake a contact, a supported
 * pen format or a checksummed report for this incomplete event page.
 */
static bool nvt_is_startup_page(const u8 *data)
{
	int i;

	if (data[61] != 0xff || data[62] != 0xff ||
	    data[66] == 0xff || data[66] == 0x01 || data[66] == 0xf0)
		return false;

	for (i = 0; i < TOUCH_MAX_FINGER_NUM; i++)
		if (data[1 + 6 * i] != 0xff)
			return false;

	return nvt_point_checksum(data) != data[POINT_DATA_LEN];
}

/* Return one report, zero for an incomplete startup page, or an SPI error. */
static int nvt_read_report(struct nvt_ts_data *ts, u8 *data)
{
	u8 retry[POINT_DATA_LEN + PEN_DATA_LEN + 1] = {};
	u16 len = ts->pen_support ? POINT_DATA_LEN + PEN_DATA_LEN : POINT_DATA_LEN;
	int ret;

	/* Keep the vendor report numbering: the first data byte is at [1]. */
	ret = nvt_read(ts, 0, data + 1, len);
	if (ret)
		return ret;
	if (ts->first_report && ts->pen_support && nvt_is_startup_page(data)) {
		/* A real report may have arrived while the IRQ was masked. */
		ret = nvt_read(ts, 0, retry + 1, len);
		if (ret)
			return ret;
		ts->first_report = false;
		if (!memcmp(data + 1, retry + 1, len))
			return 0;
		memcpy(data + 1, retry + 1, len);
	}
	ts->first_report = false;
	return 1;
}

static void nvt_report_fingers(struct nvt_ts_data *ts, const u8 *data)
{
	struct input_dev *input = ts->input_dev;
	unsigned long active = 0;
	int i;

	for (i = 0; i < ts->max_touch_num; i++) {
		const u8 *p = data + 1 + 6 * i;
		u8 id = p[0] >> 3;
		u8 state = p[0] & 7;
		int x, y, pressure;

		if (!id || id > ts->max_touch_num || (state != 1 && state != 2))
			continue;
		x = (p[1] << 4) | (p[3] >> 4);
		y = (p[2] << 4) | (p[3] & 15);
		if (x > ts->abs_x_max || y > ts->abs_y_max)
			continue;
		pressure = p[5];
		if (i < 2)
			pressure |= data[i + 63] << 8;

		active |= BIT(id - 1);
		input_mt_slot(input, id - 1);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		input_report_abs(input, ABS_MT_POSITION_X, min(x, ts->abs_x_max - 1));
		input_report_abs(input, ABS_MT_POSITION_Y, min(y, ts->abs_y_max - 1));
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, p[4] ?: 1);
		input_report_abs(input, ABS_MT_PRESSURE, clamp(pressure, 1, TOUCH_FORCE_NUM));
	}
	for (i = 0; i < ts->max_touch_num; i++)
		if (!(active & BIT(i)))
			nvt_release_slot(input, i);
	input_report_key(input, BTN_TOUCH, !!active);
	input_sync(input);
}

static void nvt_report_pen(struct nvt_ts_data *ts, const u8 *data)
{
	struct input_dev *pen = ts->pen_input_dev;
	int x, y, pressure, distance;

	if (!pen || !ts->pen_input_dev_enable || data[66] == 0xf0)
		return;
	if (data[66] != 1) {
		if (data[66] != 0xff)
			NVT_ERR_RL("Unknown pen format %02x\n", data[66]);
		nvt_release_pen(ts);
		return;
	}
	x = get_unaligned_be16(data + 67);
	y = get_unaligned_be16(data + 69);
	pressure = get_unaligned_be16(data + 71);
	distance = get_unaligned_be16(data + 75);
	input_report_abs(pen, ABS_X, min(x, input_abs_get_max(pen, ABS_X)));
	input_report_abs(pen, ABS_Y, min(y, input_abs_get_max(pen, ABS_Y)));
	/* The point checksum ends before the pen payload. Bound all axes. */
	input_report_abs(pen, ABS_PRESSURE, min(pressure, PEN_PRESSURE_MAX));
	input_report_key(pen, BTN_TOUCH, !!pressure);
	input_report_abs(pen, ABS_TILT_X, clamp_t(int, (s8)data[73], PEN_TILT_MIN, PEN_TILT_MAX));
	input_report_abs(pen, ABS_TILT_Y, clamp_t(int, (s8)data[74], PEN_TILT_MIN, PEN_TILT_MAX));
	input_report_abs(pen, ABS_DISTANCE, min(distance, PEN_DISTANCE_MAX));
	input_report_key(pen, BTN_TOOL_PEN, distance || pressure);
	input_report_key(pen, BTN_STYLUS, data[77] & 1);
	input_report_key(pen, BTN_STYLUS2, (data[77] >> 1) & 1);
	input_sync(pen);
}

/*
 * A work item may already be waiting for ts->lock when another caller
 * postpones it. Recheck the current deadline before touching the bus.
 */
static bool nvt_retry_due(struct nvt_ts_data *ts, struct delayed_work *work,
			  unsigned long deadline)
{
	unsigned long now = jiffies;

	lockdep_assert_held(&ts->lock);
	if (time_after_eq(now, deadline))
		return true;
	mod_delayed_work(ts->event_wq, work, deadline - now);
	return false;
}

static void nvt_recover(struct nvt_ts_data *ts, const char *reason)
{
	unsigned long now = jiffies, delay = 0;

	nvt_invalidate(ts, false);
	ts->recovering = true;
	/*
	 * Only fresh controller faults can trigger another recovery. Space
	 * out immediate recurrences, up to eight seconds between uploads.
	 */
	if (time_before(now, ts->next_recovery)) {
		delay = ts->next_recovery - now;
		if (ts->recovery_backoff < 3)
			ts->recovery_backoff++;
	} else {
		ts->recovery_backoff = 0;
	}
	ts->resume_at = now + delay;
	NVT_ERR_RL("Recovering from %s\n", reason);
	mod_delayed_work(ts->event_wq, &ts->resume_work, delay);
}

static bool nvt_watchdog_report(const u8 *data)
{
	int i;

	for (i = 1; i <= 6; i++)
		if (data[i] != 0xfd && data[i] != 0xfe)
			return false;

	return true;
}

/*
 * Drain normal edges through the entire entry sequence with reporting
 * closed. Masking the line here would let the IRQ core resend a pre-blank
 * edge as a gesture when the descriptor is enabled again.
 */
static irqreturn_t nvt_irq(int irq, void *data)
{
	struct nvt_ts_data *ts = data;

	if (atomic_read(&ts->panel_awake) != 1) {
		/* Pair with the release after draining pre-blank edges. */
		if (!smp_load_acquire(&ts->gesture.armed))
			return IRQ_HANDLED;
		atomic64_set(&ts->gesture.irq_time, ktime_get_boottime());
	}
	return IRQ_WAKE_THREAD;
}

static irqreturn_t nvt_ts_work_func(int irq, void *data)
{
	struct nvt_ts_data *ts = data;
	u8 report[POINT_DATA_LEN + PEN_DATA_LEN + 1] = {};
	unsigned long now;
	int ret;

	mutex_lock(&ts->lock);
	if (ts->gesture.armed) {
		nvt_gesture_irq(ts, atomic64_read(&ts->gesture.irq_time));
		goto out;
	}
	if (!ts->awake || nvt_should_abort_spi(ts))
		goto out;
	if (ts->watchdog_count && time_after(jiffies, ts->watchdog_deadline))
		ts->watchdog_count = 0;
	ret = nvt_read_report(ts, report);
	if (nvt_should_abort_spi(ts))
		goto out;
	now = jiffies;
	if (ts->unusable_reports && time_after(now, ts->report_deadline)) {
		ts->unusable_reports = 0;
		ts->bad_reports = 0;
	}
	if (ret < 0) {
		ts->bad_reports = 0;
		/* A missed read does not contradict a run of FD/FE packets. */
		ts->watchdog_deadline = now + HZ;
		if (++ts->read_errors >= NVT_READ_ERRORS) {
			nvt_recover(ts, "SPI read failures");
			goto out;
		}
		goto lost;
	}
	ts->read_errors = 0;
	if (!ret)
		goto out;
	if (nvt_watchdog_report(report)) {
		ts->bad_reports = 0;
		ts->watchdog_deadline = now + HZ;
		if (++ts->watchdog_count >= NVT_WDT_REPORTS) {
			nvt_recover(ts, "firmware watchdog");
			goto out;
		}
		goto lost;
	}
	ts->watchdog_count = 0;
	/*
	 * A silent bus also passes the point checksum. Check the entire
	 * response: a pen-only sample can have an empty finger region.
	 */
	if (!memchr_inv(report + 1, 0x77, 6) ||
	    nvt_point_checksum(report) != report[POINT_DATA_LEN] ||
	    !memchr_inv(report + 1, 0, sizeof(report) - 1)) {
		if (++ts->bad_reports >= NVT_BAD_REPORTS) {
			nvt_recover(ts, "invalid reports");
			goto out;
		}
		goto lost;
	}
	ts->bad_reports = 0;
	ts->unusable_reports = 0;
	ts->lost_fingers = false;
	/* A pen identification packet carries no button or tool state. */
	if (report[66] != 0xf0)
		ts->lost_pen = false;
	nvt_report_fingers(ts, report);
	nvt_report_pen(ts, report);
	goto out;

lost:
	/* Alternating failures can otherwise evade every individual limit. */
	ts->report_deadline = now + HZ;
	if (++ts->unusable_reports >= NVT_MIXED_REPORTS) {
		nvt_recover(ts, "mixed report failures");
	} else if (ret == -ETIMEDOUT) {
		/* Already beyond the normal grace period. */
		nvt_release_fingers(ts);
		nvt_release_pen(ts);
	} else {
		nvt_report_lost(ts);
	}
out:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

/* pen_applied tracks a completed SPI command in this firmware lifetime. */
static int nvt_apply_pen(struct nvt_ts_data *ts, bool retry)
{
	static const unsigned int retry_ms[] = { 250, 1000 };
	u8 cmd[] = { 0x7b, !ts->pen_input_dev_enable };
	int ret;

	if (!ts->pen_support || ts->pen_applied)
		return 0;
	ts->pen_retry_pending = false;
	if (!retry)
		msleep(35);
	ret = nvt_set_page(ts, ts->mmap->EVENT_BUF_ADDR);
	if (!ret) {
		ret = nvt_write(ts, EVENT_MAP_HOST_CMD, cmd, sizeof(cmd));
		/* A failed transfer may still have reached the host command byte. */
		ts->pen_command = ktime_get();
	}
	if (!ret) {
		ts->pen_applied = true;
		ts->pen_retries = 0;
		cancel_delayed_work(&ts->pen_work);
	} else if (!nvt_should_abort_spi(ts)) {
		NVT_ERR_RL("Pen command failed: %d\n", ret);
		if (ret != -ESHUTDOWN && ts->pen_retries < ARRAY_SIZE(retry_ms)) {
			unsigned long delay = msecs_to_jiffies(retry_ms[ts->pen_retries++]);

			ts->pen_retry_at = jiffies + delay;
			ts->pen_retry_pending = true;
			mod_delayed_work(ts->event_wq, &ts->pen_work, delay);
		}
	}
	return ret;
}

static void nvt_pen_work(struct work_struct *work)
{
	struct nvt_ts_data *ts = container_of(to_delayed_work(work),
					      struct nvt_ts_data, pen_work);

	mutex_lock(&ts->lock);
	if (ts->awake && !nvt_should_abort_spi(ts) && ts->pen_retry_pending &&
	    nvt_retry_due(ts, &ts->pen_work, ts->pen_retry_at))
		nvt_apply_pen(ts, true);
	mutex_unlock(&ts->lock);
}

static ssize_t pen_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct nvt_ts_data *ts = container_of(attr, struct nvt_ts_data, pen_attr);
	bool enabled;

	mutex_lock(&ts->lock);
	enabled = ts->pen_input_dev_enable;
	mutex_unlock(&ts->lock);
	return sysfs_emit(buf, "%d\n", enabled);
}

static ssize_t pen_store(struct kobject *kobj, struct kobj_attribute *attr,
			 const char *buf, size_t count)
{
	struct nvt_ts_data *ts = container_of(attr, struct nvt_ts_data, pen_attr);
	bool enable;
	int ret = 0;

	if (kstrtobool(buf, &enable))
		return -EINVAL;
	mutex_lock(&ts->lock);
	if (READ_ONCE(ts->stopping)) {
		ret = -ENODEV;
		goto out;
	}
	if (enable != ts->pen_input_dev_enable) {
		ts->pen_input_dev_enable = enable;
		ts->pen_applied = false;
		ts->pen_retries = 0;
		if (!enable) {
			ts->lost_pen = false;
			nvt_release_pen(ts);
		}
	}
	if (!nvt_should_abort_spi(ts)) {
		if (ts->awake)
			ret = nvt_apply_pen(ts, false);
		else if (ts->init_failed)
			ret = -EIO;
	}
	/* A concurrent blank defers the request until the next initialization. */
	if (ret == -ECANCELED && nvt_should_abort_spi(ts))
		ret = 0;
out:
	mutex_unlock(&ts->lock);
	if (ret)
		return ret;
	return count;
}

static void nvt_unblank(struct nvt_ts_data *ts, bool probe)
{
	guard(mutex)(&ts->gesture.policy_lock);
	/* A concurrent DRM notification always wins over the probe snapshot. */
	if (probe && atomic_cmpxchg(&ts->panel_awake, -1, 1) != -1)
		return;
	if (probe || atomic_xchg(&ts->panel_awake, 1) != 1)
		ts->gesture.startup = NVT_STARTUP_PENDING;
	if (!nvt_should_abort_spi(ts))
		queue_delayed_work(ts->event_wq, &ts->resume_work, 0);
}

static void nvt_resume_work(struct work_struct *work)
{
	static const unsigned int retry_ms[] = { 20, 500, 2000 };
	struct nvt_ts_data *ts = container_of(to_delayed_work(work),
					      struct nvt_ts_data, resume_work);
	int ret;

	mutex_lock(&ts->lock);
	if (ts->awake || ts->init_failed || nvt_should_abort_spi(ts))
		goto out;
	if ((ts->recovering || ts->init_retries) &&
	    !nvt_retry_due(ts, &ts->resume_work, ts->resume_at)) {
		mutex_unlock(&ts->lock);
		return;
	}
	if (!ts->image) {
		ret = nvt_load_image(ts);
		if (ret)
			goto failed;
		/* Firmware lookup and controller startup have separate budgets. */
		ts->init_retries = 0;
	}
	if (!ts->init_retries) {
		ts->next_recovery = jiffies;
		if (ts->recovering)
			ts->next_recovery += HZ << ts->recovery_backoff;
		ts->recovering = false;
	}
	ret = nvt_update_firmware(ts);
	if (ret)
		goto failed;

	/* Even if blank races pen setup, REK means we can send sleep. */
	ts->awake = true;
	if (nvt_should_abort_spi(ts))
		goto out;
	/* A failed pen command is retried separately; keep fingers working. */
	nvt_apply_pen(ts, false);
	if (nvt_should_abort_spi(ts))
		goto out;
	ts->first_report = true;
	nvt_irq_enable(ts, true);
	goto out;

failed:
	if (nvt_should_abort_spi(ts))
		goto out;
	NVT_ERR("%s attempt %u failed: %d\n", ts->image ? "Controller init" : "Firmware load",
		ts->init_retries + 1, ret);
	if (ret != -EINVAL && ret != -ENOEXEC && ret != -ESHUTDOWN &&
	    ts->init_retries < ARRAY_SIZE(retry_ms)) {
		unsigned long delay = msecs_to_jiffies(retry_ms[ts->init_retries++]);

		ts->resume_at = jiffies + delay;
		mod_delayed_work(ts->event_wq, &ts->resume_work, delay);
	} else {
		ts->init_failed = true;
	}
out:
	/* Close normal reporting before a queued IRQ or retry can take lock. */
	scoped_guard(mutex, &ts->gesture.policy_lock)
		nvt_finish_startup(ts);
	mutex_unlock(&ts->lock);
}

/*
 * The caller closes its gate first. Drain all producers under the mutex
 * before cancelling their work. The IRQ thread never waits for this work.
 */
static bool nvt_quiesce(struct nvt_ts_data *ts, bool powerdown, u64 generation)
{
	bool sleep, gesture;
	int ret;

	/* A cancelled, queued first attempt will never signal from its worker. */
	scoped_guard(mutex, &ts->gesture.policy_lock)
		nvt_finish_startup(ts);
	mutex_lock(&ts->lock);
	nvt_gesture_disarm(ts);
	sleep = powerdown && ts->awake;
	gesture = generation && nvt_gesture_begin(ts, generation);
	nvt_invalidate(ts, gesture);
	ts->recovering = false;
	ts->recovery_backoff = 0;
	mutex_unlock(&ts->lock);
	synchronize_irq(ts->client->irq);
	cancel_delayed_work_sync(&ts->gesture.report_work);
	cancel_delayed_work_sync(&ts->resume_work);
	cancel_delayed_work_sync(&ts->pen_work);
	cancel_delayed_work_sync(&ts->release_work);

	mutex_lock(&ts->lock);
	if (gesture) {
		/* The MCU needs display timing to accept the wake command. */
		gesture = nvt_gesture_enter(ts);
		if (!gesture)
			nvt_gesture_disarm(ts);
	} else if (sleep) {
		/* While awake the controller is always on the event page. */
		ts->xbuf[0] = SPI_WRITE_MASK(EVENT_MAP_HOST_CMD);
		ts->xbuf[1] = 0x11;
		ret = nvt_transfer(ts, 2, false, true);
		if (ret && ret != -ECANCELED)
			NVT_ERR("Sleep command failed: %d\n", ret);
	}
	mutex_unlock(&ts->lock);
	return gesture;
}

#if IS_REACHABLE(CONFIG_DRM)
static int nvt_drm_notifier_callback(struct notifier_block *self,
				     unsigned long event, void *data)
{
	struct nvt_ts_data *ts = container_of(self, struct nvt_ts_data, drm_notif);
	enum drm_notifier_data blank;
	u64 generation;

	if (!data)
		return NOTIFY_DONE;
	switch (event) {
	case NABU_TOUCH_QUIESCE:
		generation = nvt_gesture_prepare(ts);
		atomic_set(&ts->panel_awake, 0);
		*(bool *)data = nvt_quiesce(ts, true, generation);
		return NOTIFY_OK;
	case NABU_TOUCH_ARM:
		*(bool *)data = nvt_gesture_arm(ts);
		return NOTIFY_OK;
	case NABU_TOUCH_CHECK:
		mutex_lock(&ts->lock);
		*(bool *)data = nvt_gesture_valid(ts);
		mutex_unlock(&ts->lock);
		return NOTIFY_OK;
	case NABU_TOUCH_RESTORE:
		nvt_gesture_restore(ts);
		return NOTIFY_OK;
	case NABU_TOUCH_DISARM:
		/* A reader holding the bus must not deliver a key after this point. */
		scoped_guard(mutex, &ts->gesture.policy_lock)
			ts->gesture.generation++;
		mutex_lock(&ts->lock);
		nvt_gesture_disarm(ts);
		mutex_unlock(&ts->lock);
		synchronize_irq(ts->client->irq);
		cancel_delayed_work_sync(&ts->gesture.report_work);
		return NOTIFY_OK;
	}
	blank = *(enum drm_notifier_data *)data;
	if (event == MI_DRM_EARLY_EVENT_BLANK && blank == MI_DRM_BLANK_POWERDOWN) {
		atomic_set(&ts->panel_awake, 0);
		nvt_quiesce(ts, true, 0);
	} else if (event == MI_DRM_EVENT_BLANK && blank == MI_DRM_BLANK_UNBLANK) {
		nvt_unblank(ts, false);
	}
	return NOTIFY_OK;
}
#endif

static int nvt_pm_suspend(struct device *dev)
{
	struct nvt_ts_data *ts = dev_get_drvdata(dev);

	atomic64_set(&ts->gesture.hint_time, 0);
	scoped_guard(mutex, &ts->gesture.policy_lock) {
		WRITE_ONCE(ts->dev_pm_suspend, true);
		nvt_finish_startup(ts);
	}
	if (nvt_gesture_suspend(ts))
		return 0;
	if (!ts->pm_irq_disabled) {
		disable_irq(ts->client->irq);
		ts->pm_irq_disabled = true;
	}
	nvt_quiesce(ts, false, 0);
	return 0;
}

static int nvt_pm_resume_hint(struct device *dev)
{
#ifdef CONFIG_PM_SLEEP
	struct nvt_ts_data *ts = dev_get_drvdata(dev);

	/*
	 * Timestamp before IRQ replay or a slow SPI parent resume. Recheck
	 * in early resume in case the wake arrived after our noirq callback.
	 */
	if (!atomic64_read(&ts->gesture.hint_time) && pm_wakeup_irq() == ts->client->irq)
		atomic64_set(&ts->gesture.hint_time, ktime_get_boottime());
#endif
	return 0;
}

static int nvt_pm_resume(struct device *dev)
{
	struct nvt_ts_data *ts = dev_get_drvdata(dev);

	if (ts->pm_irq_disabled) {
		/* A cold PM restart need not receive another DRM unblank. */
		scoped_guard(mutex, &ts->gesture.policy_lock) {
			if (atomic_read(&ts->panel_awake) == 1 && !ts->stopping)
				ts->gesture.startup = NVT_STARTUP_PENDING;
		}
		enable_irq(ts->client->irq);
		ts->pm_irq_disabled = false;
	}
	nvt_gesture_resume(ts);
	return 0;
}

static void nvt_pm_complete(struct device *dev)
{
	struct nvt_ts_data *ts = dev_get_drvdata(dev);

	/*
	 * A suspend abort can leave the panel on without another unblank.
	 * Never wait on a worker or firmware I/O before PM thaws workqueues.
	 * A queued unblank coalesces here and the worker checks awake itself.
	 */
	if (!nvt_should_abort_spi(ts))
		queue_delayed_work(ts->event_wq, &ts->resume_work, 0);
}

static const struct dev_pm_ops nvt_dev_pm_ops = {
	.suspend = nvt_pm_suspend,
	.resume_noirq = nvt_pm_resume_hint,
	.resume_early = nvt_pm_resume_hint,
	.resume = nvt_pm_resume,
	.complete = nvt_pm_complete,
};

static int nvt_parse_properties(struct nvt_ts_data *ts)
{
	struct device *dev = &ts->client->dev;
	struct gpio_desc *irq;
	int ret;

	irq = devm_gpiod_get(dev, "novatek,irq", GPIOD_IN);
	if (IS_ERR(irq))
		return dev_err_probe(dev, PTR_ERR(irq), "Missing interrupt GPIO\n");
	ret = gpiod_to_irq(irq);
	if (ret <= 0)
		return dev_err_probe(dev, ret ?: -EINVAL, "Invalid interrupt\n");
	ts->client->irq = ret;
	ts->pen_support = device_property_read_bool(dev, "novatek,pen-support");
	ts->wgp_stylus = device_property_read_bool(dev, "novatek,wgp-stylus");
	ret = device_property_read_u32(dev, "novatek,swrst-n8-addr", &ts->swrst_addr);
	if (ret)
		return dev_err_probe(dev, ret, "Missing reset register\n");
	device_property_read_u32(dev, "novatek,spi-rd-fast-addr", &ts->fast_read_addr);
	if (device_property_read_string(dev, "firmware-name", &ts->fw_name))
		ts->fw_name = DEFAULT_BOOT_UPDATE_FIRMWARE_NAME;
	return 0;
}

static void nvt_unregister_input(void *data)
{
	input_unregister_device(data);
}

static int nvt_register_input(struct nvt_ts_data *ts, struct input_dev *input)
{
	int ret;

	/* Keep the existing virtual input paths and Android device identities. */
	input->id.bustype = BUS_SPI;
	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	input_set_capability(input, EV_KEY, BTN_TOUCH);
	ret = input_register_device(input);
	if (ret) {
		input_free_device(input);
		return ret;
	}
	return devm_add_action_or_reset(&ts->client->dev, nvt_unregister_input, input);
}

static int nvt_init_input(struct nvt_ts_data *ts)
{
	struct input_dev *input, *pen;
	int ret, x_max, y_max;
	int scale = ts->wgp_stylus ? 8 : 1;

	input = input_allocate_device();
	if (!input)
		return -ENOMEM;
	input->name = NVT_TS_NAME;
	input->phys = "input/ts";
	ret = input_mt_init_slots(input, ts->max_touch_num, 0);
	if (ret) {
		input_free_device(input);
		return ret;
	}
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, TOUCH_FORCE_NUM, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->abs_x_max - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->abs_y_max - 1, 0, 0);
	if (of_machine_is_compatible("xiaomi,nabu"))
		input_set_capability(input, EV_KEY, KEY_WAKEUP);
	ret = nvt_register_input(ts, input);
	if (ret)
		return ret;
	ts->input_dev = input;
	if (!ts->pen_support)
		return 0;

	pen = input_allocate_device();
	if (!pen)
		return -ENOMEM;
	pen->name = NVT_PEN_NAME;
	pen->phys = "input/pen";
	input_set_capability(pen, EV_KEY, BTN_TOOL_PEN);
	input_set_capability(pen, EV_KEY, BTN_STYLUS);
	input_set_capability(pen, EV_KEY, BTN_STYLUS2);
	x_max = ts->abs_x_max * scale - 1;
	y_max = ts->abs_y_max * scale - 1;
	input_set_abs_params(pen, ABS_X, 0, x_max, 0, 0);
	input_set_abs_params(pen, ABS_Y, 0, y_max, 0, 0);
	input_abs_set_res(pen, ABS_X, x_max / PANEL_DEFAULT_WIDTH_MM);
	input_abs_set_res(pen, ABS_Y, y_max / PANEL_DEFAULT_HEIGHT_MM);
	input_set_abs_params(pen, ABS_PRESSURE, 0, PEN_PRESSURE_MAX, 0, 0);
	input_set_abs_params(pen, ABS_DISTANCE, 0, PEN_DISTANCE_MAX, 0, 0);
	input_set_abs_params(pen, ABS_TILT_X, PEN_TILT_MIN, PEN_TILT_MAX, 0, 0);
	input_set_abs_params(pen, ABS_TILT_Y, PEN_TILT_MIN, PEN_TILT_MAX, 0, 0);
	ret = nvt_register_input(ts, pen);
	if (!ret)
		ts->pen_input_dev = pen;
	return ret;
}

static void nvt_init_pen_attr(struct nvt_ts_data *ts)
{
	int ret;

	ts->tp_kobj = touchpanel_sysfs_get();
	if (!ts->tp_kobj) {
		NVT_ERR("Missing /sys/touchpanel\n");
		return;
	}
	ts->pen_attr = (struct kobj_attribute)__ATTR_RW(pen);
	sysfs_attr_init(&ts->pen_attr.attr);
	ret = sysfs_create_file(ts->tp_kobj, &ts->pen_attr.attr);
	if (ret) {
		NVT_ERR("Failed to create pen attribute: %d\n", ret);
		touchpanel_sysfs_put(ts->tp_kobj);
		ts->tp_kobj = NULL;
	}
}

static int nvt_ts_probe(struct spi_device *client)
{
	struct device *dev = &client->dev;
	struct nvt_ts_data *ts;
	enum drm_notifier_data blank = MI_DRM_BLANK_UNBLANK;
	int ret;

	if (client->controller->flags & SPI_CONTROLLER_HALF_DUPLEX)
		return -EIO;
	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->xbuf = devm_kmalloc(dev, NVT_TRANSFER_LEN + 1, GFP_KERNEL);
	ts->rbuf = devm_kmalloc(dev, NVT_READ_LEN, GFP_KERNEL);
	if (!ts->xbuf || !ts->rbuf)
		return -ENOMEM;
	ts->client = client;
	spi_set_drvdata(client, ts);
	client->bits_per_word = 8;
	client->mode = SPI_MODE_0;
	ret = spi_setup(client);
	if (ret)
		return dev_err_probe(dev, ret, "SPI setup failed\n");
	ret = nvt_parse_properties(ts);
	if (ret)
		return ret;

	mutex_init(&ts->lock);
	atomic_set(&ts->panel_awake, -1);
	ts->mmap = &NT36523_memory_map;
	ts->hw_crc = NT36523_hw_info.hw_crc;
	ts->max_touch_num = TOUCH_MAX_FINGER_NUM;
	ts->abs_x_max = TOUCH_DEFAULT_MAX_WIDTH;
	ts->abs_y_max = TOUCH_DEFAULT_MAX_HEIGHT;
	ts->pen_input_dev_enable = ts->pen_support;
	ret = nvt_init_input(ts);
	if (ret)
		return dev_err_probe(dev, ret, "Input setup failed\n");
	ret = devm_request_threaded_irq(dev, client->irq, nvt_irq, nvt_ts_work_func,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					NVT_SPI_NAME, ts);
	if (ret)
		return dev_err_probe(dev, ret, "Interrupt setup failed\n");

	ts->event_wq = alloc_ordered_workqueue("nvt-event-queue", WQ_HIGHPRI | WQ_FREEZABLE);
	if (!ts->event_wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&ts->resume_work, nvt_resume_work);
	INIT_DELAYED_WORK(&ts->pen_work, nvt_pen_work);
	INIT_DELAYED_WORK(&ts->release_work, nvt_release_work);
	nvt_gesture_init(ts);
#if IS_REACHABLE(CONFIG_DRM)
	ts->drm_notif.notifier_call = nvt_drm_notifier_callback;
	ret = mi_drm_register_client_get_state(&ts->drm_notif, &blank);
	if (ret) {
		nvt_gesture_destroy(ts);
		destroy_workqueue(ts->event_wq);
		return dev_err_probe(dev, ret, "DRM notification setup failed\n");
	}
#endif
	if (ts->pen_support)
		nvt_init_pen_attr(ts);
	if (blank == MI_DRM_BLANK_UNBLANK)
		nvt_unblank(ts, true);
	else
		atomic_cmpxchg(&ts->panel_awake, -1, 0);
	return 0;
}

static void nvt_ts_stop(struct spi_device *client)
{
	struct nvt_ts_data *ts = spi_get_drvdata(client);

	if (!ts->event_wq)
		return;
	/* Serialize teardown with final gesture admission and key delivery. */
	scoped_guard(mutex, &ts->gesture.policy_lock) {
		WRITE_ONCE(ts->stopping, true);
		nvt_finish_startup(ts);
	}
	/* Keep the panel barrier registered until all existing SPI has drained. */
	nvt_quiesce(ts, false, 0);
	nvt_gesture_destroy(ts);
#if IS_REACHABLE(CONFIG_DRM)
	mi_drm_unregister_client(&ts->drm_notif);
#endif
	if (ts->tp_kobj) {
		sysfs_remove_file(ts->tp_kobj, &ts->pen_attr.attr);
		touchpanel_sysfs_put(ts->tp_kobj);
		ts->tp_kobj = NULL;
	}
	destroy_workqueue(ts->event_wq);
	ts->event_wq = NULL;
}

static const struct spi_device_id nvt_ts_id[] = { { NVT_SPI_NAME, 0 }, {} };
MODULE_DEVICE_TABLE(spi, nvt_ts_id);

static const struct of_device_id nvt_match_table[] = {
	{
		.compatible = "novatek,NVT-ts-spi",
	},
	{},
};
MODULE_DEVICE_TABLE(of, nvt_match_table);

static struct spi_driver nvt_spi_driver = {
	.probe		= nvt_ts_probe,
	.remove		= nvt_ts_stop,
	.shutdown	= nvt_ts_stop,
	.id_table	= nvt_ts_id,
	.driver = {
		.name	= NVT_SPI_NAME,
		.pm	= pm_ptr(&nvt_dev_pm_ops),
		.of_match_table = nvt_match_table,
	},
};

module_spi_driver(nvt_spi_driver);

MODULE_DESCRIPTION("Novatek Touchscreen Driver");
MODULE_LICENSE("GPL");
