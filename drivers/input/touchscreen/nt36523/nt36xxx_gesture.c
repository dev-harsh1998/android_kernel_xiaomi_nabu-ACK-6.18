// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nabu NT36523 double tap to wake. Gesture mode spans a display blank;
 * IRQ wake is owned separately for each system suspend attempt.
 */
#include <linux/gpio_keys.h>
#include <linux/input/touchpanel-sysfs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/suspend.h>

#include <drm/drm_notifier.h>

#include "nt36xxx.h"

#define NVT_GESTURE_DOUBLE_TAP	15
#define NVT_GESTURE_PEN		25
#define NVT_GESTURE_WRAPPER	30
#define NVT_WAKE_HOLD_MS	2000
#define NVT_LID_SETTLE_MS	20
#define NVT_REPEAT_MS		400
#define NVT_STORM_MS		4000
#define NVT_STORM_EDGES		8
#define NVT_BUDGET_MS		60000
#define NVT_BUDGET_EDGES	24
#define NVT_STARTUP_WAIT_MS	500
#define NVT_PEN_SETTLE_US	35000

static bool nvt_lid_open(void)
{
	return IS_REACHABLE(CONFIG_KEYBOARD_GPIO) && gpio_keys_lid_is_open();
}

static void nvt_revoke_panel(void)
{
	if (IS_REACHABLE(CONFIG_DRM))
		nabu_drm_panel_notify(NABU_PANEL_RECHECK);
}

static bool nvt_bus_ready(struct nvt_ts_data *ts)
{
	return !(READ_ONCE(ts->client->controller->flags) & SPI_CONTROLLER_SUSPENDED);
}

static bool nvt_requested(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	lockdep_assert_held(&g->policy_lock);
	return g->requested && g->lid_open && device_may_wakeup(&ts->client->dev) &&
	       !READ_ONCE(ts->stopping);
}

static bool nvt_interval_current_locked(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	lockdep_assert_held(&ts->lock);
	lockdep_assert_held(&g->policy_lock);
	return g->interval && g->generation == g->interval && nvt_requested(ts);
}

static bool nvt_interval_current(struct nvt_ts_data *ts)
{
	guard(mutex)(&ts->gesture.policy_lock);
	return nvt_interval_current_locked(ts);
}

bool nvt_gesture_valid(struct nvt_ts_data *ts)
{
	return ts->gesture.armed && nvt_interval_current(ts);
}

/* Failed disable leaves the reference owned. Never stack another on it. */
static void nvt_drop_wake(struct nvt_ts_data *ts)
{
	int ret;

	lockdep_assert_held(&ts->lock);
	if (!ts->gesture.irq_wake)
		return;
	ret = disable_irq_wake(ts->client->irq);
	if (ret)
		NVT_ERR_RL("Cannot disarm gesture IRQ wake: %d\n", ret);
	else
		ts->gesture.irq_wake = false;
}

static void nvt_relax_report(struct nvt_ts_data *ts)
{
	/* A rejected or cancelled edge must not shorten a delivered key's hold. */
	if (!ktime_before(ktime_get_boottime(), ts->gesture.hold_until))
		pm_relax(&ts->client->dev);
}

void nvt_gesture_disarm(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	lockdep_assert_held(&ts->lock);
	if (g->interval)
		nvt_irq_enable(ts, false);
	WRITE_ONCE(g->armed, false);
	scoped_guard(mutex, &g->policy_lock)
		g->suspending = false;
	if (g->pending)
		nvt_relax_report(ts);
	g->pending = 0;
	g->interval = 0;
	cancel_delayed_work(&g->report_work);
	nvt_drop_wake(ts);
}

/* Panel rechecks take the lifecycle lock. Never queue them ahead of startup. */
static void nvt_policy_work(struct work_struct *work)
{
	struct nvt_ts_data *ts = container_of(work, struct nvt_ts_data, gesture.policy_work);
	struct nvt_gesture *g = &ts->gesture;

	scoped_guard(mutex, &ts->lock) {
		if (g->interval && !nvt_interval_current(ts))
			nvt_gesture_disarm(ts);
		guard(mutex)(&g->policy_lock);
		if (!g->requested && !g->irq_wake)
			device_set_wakeup_enable(&ts->client->dev, false);
	}
	/* Also rechecks the interval if a new display cycle won the race. */
	nvt_revoke_panel();
}

void nvt_finish_startup(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	lockdep_assert_held(&g->policy_lock);
	if (g->startup == NVT_STARTUP_WAITING) {
		atomic_set(&ts->panel_awake, 0);
		complete(&g->startup_done);
	}
	g->startup = NVT_STARTUP_IDLE;
}

static void nvt_revoke_gesture(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	lockdep_assert_held(&g->policy_lock);
	g->generation++;
	if (g->startup == NVT_STARTUP_WAITING)
		nvt_finish_startup(ts);
	if (g->suspending)
		pm_system_wakeup();
	queue_work(system_freezable_wq, &g->policy_work);
}

static int nvt_preference(struct notifier_block *nb, unsigned long enable, void *unused)
{
	struct nvt_ts_data *ts = container_of(nb, struct nvt_ts_data, gesture.preference);
	struct nvt_gesture *g = &ts->gesture;
	struct device *dev = &ts->client->dev;
	int ret;

	guard(mutex)(&g->policy_lock);
	if (g->requested == enable && !g->wakeup_failed)
		return NOTIFY_OK;
	g->requested = enable;
	g->wakeup_failed = false;
	if (enable) {
		if (!device_may_wakeup(dev)) {
			ret = device_set_wakeup_enable(dev, true);
			if (ret) {
				g->wakeup_failed = true;
				dev_err(dev, "cannot enable gesture wakeup: %d\n", ret);
				return notifier_from_errno(ret);
			}
		}
	} else {
		nvt_revoke_gesture(ts);
	}
	return NOTIFY_OK;
}

static int nvt_lid(struct notifier_block *nb, unsigned long code, void *state)
{
	struct nvt_ts_data *ts = container_of(nb, struct nvt_ts_data, gesture.lid);
	struct nvt_gesture *g = &ts->gesture;

	if (code != SW_LID)
		return NOTIFY_DONE;
	guard(mutex)(&g->policy_lock);
	if (g->lid_open && (!state || *(int *)state) && g->requested)
		nvt_revoke_gesture(ts);
	g->lid_open = state && !*(int *)state;
	return NOTIFY_OK;
}

/*
 * A rapid reblank can arrive during the firmware upload. Let the first
 * ordinary attempt finish while the panel still supplies video timing.
 * Never flush retries or wait for a frozen queue during DRM PM prepare.
 * DRM serializes the sole waiter with the next unblank.
 */
u64 nvt_gesture_prepare(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;
	u64 generation;

	scoped_guard(mutex, &g->policy_lock) {
		if (!g->registered || !nvt_requested(ts) || nvt_should_abort_spi(ts) ||
		    !nvt_bus_ready(ts))
			return 0;
		generation = ++g->generation;
		if (g->startup != NVT_STARTUP_PENDING)
			return generation;
		if (pm_suspend_in_progress())
			return 0;
		reinit_completion(&g->startup_done);
		g->startup = NVT_STARTUP_WAITING;
	}

	/* The caller closes the gate immediately, even on timeout. */
	if (!wait_for_completion_timeout(&g->startup_done, msecs_to_jiffies(NVT_STARTUP_WAIT_MS)))
		return 0;
	return generation;
}

bool nvt_gesture_begin(struct nvt_ts_data *ts, u64 generation)
{
	struct nvt_gesture *g = &ts->gesture;
	unsigned long now = jiffies;

	lockdep_assert_held(&ts->lock);
	if (!g->registered || !ts->gesture_fw || !ts->awake || !ts->irq_enabled ||
	    ts->watchdog_count || ts->read_errors || ts->init_failed || g->irq_wake ||
	    !nvt_bus_ready(ts))
		return false;
	/* Quiesce releases both devices even if the release worker is frozen. */
	if ((ts->lost_fingers && time_before(now, ts->finger_release_at)) ||
	    (ts->lost_pen && time_before(now, ts->pen_release_at)))
		return false;
	/*
	 * A lost-contact release doesn't prove that corrupt reports stopped.
	 * Allow one isolated sample, a valid replacement, or a quiet second.
	 */
	if (ts->unusable_reports > 1 && time_before_eq(now, ts->report_deadline))
		return false;
	guard(mutex)(&g->policy_lock);
	if (READ_ONCE(ts->dev_pm_suspend) || ts->pm_irq_disabled ||
	    g->generation != generation || !nvt_requested(ts))
		return false;
	g->interval = generation;
	return true;
}

/* Only gesture entry, scan verification and gesture reports may use this path. */
static int nvt_gesture_transfer(struct nvt_ts_data *ts, size_t len, bool read)
{
	if (!nvt_interval_current(ts) || !nvt_bus_ready(ts) ||
	    READ_ONCE(ts->dev_pm_suspend) || atomic_read(&ts->panel_awake))
		return -ECANCELED;
	return nvt_transfer(ts, len, read, true);
}

static int nvt_gesture_page(struct nvt_ts_data *ts, u32 page)
{
	ts->xbuf[0] = 0xff;
	ts->xbuf[1] = page >> 15;
	ts->xbuf[2] = page >> 7;
	return nvt_gesture_transfer(ts, 3, false);
}

bool nvt_gesture_enter(struct nvt_ts_data *ts)
{
	s64 delay;
	int ret;

	lockdep_assert_held(&ts->lock);
	/* A reblank can follow the pen write on the same host command byte. */
	delay = NVT_PEN_SETTLE_US - ktime_us_delta(ktime_get(), ts->pen_command);
	if (delay > 0)
		usleep_range(delay, delay + 1000);
	if (!ts->irq_enabled || ts->gesture.armed || !nvt_lid_open() ||
	    nvt_gesture_page(ts, ts->mmap->EVENT_BUF_ADDR))
		return false;
	ts->xbuf[0] = SPI_WRITE_MASK(EVENT_MAP_HOST_CMD);
	ts->xbuf[1] = 0x13;
	ret = nvt_gesture_transfer(ts, 2, false);
	if (ret)
		return false;
	/* Keep display timing active beyond the 20 ms command interval. */
	usleep_range(25000, 26000);
	return nvt_interval_current(ts) && !READ_ONCE(ts->dev_pm_suspend);
}

/*
 * Firmware 35/01 clears 0x13 before waiting for display sleep in 02 08.
 * It can feed its watchdog there indefinitely. Require two observations
 * of 02 0a with a moving scan interrupt counter, allowing the intervening
 * 02 09 phase of a normal scan. Never accept 02 09 by itself.
 */
#define NVT_SCAN_STATE		0x38d32
#define NVT_SCAN_COUNT_OFFSET	(0x38d43 - NVT_SCAN_STATE)

static bool nvt_gesture_scanning(struct nvt_ts_data *ts)
{
	const u8 *data = ts->rbuf + 1 + DUMMY_BYTES;
	const size_t len = 1 + DUMMY_BYTES + NVT_SCAN_COUNT_OFFSET + 1;
	int i, limit = 8, first = -1;
	bool running = false;

	lockdep_assert_held(&ts->lock);
	if (nvt_gesture_page(ts, NVT_SCAN_STATE))
		return false;
	for (i = 0; i < limit; i++) {
		/* Avoid sampling at a multiple of the roughly 10 ms scan period. */
		if (i)
			usleep_range(15000, 16000);
		memset(ts->xbuf, 0, len);
		ts->xbuf[0] = SPI_READ_MASK(NVT_SCAN_STATE);
		if (nvt_gesture_transfer(ts, len, true))
			return false;
		if (data[0] == 2 && data[1] == 0x09) {
			/* After HS sleep-in, 02 09 can occupy most of the first eight samples. */
			limit = 16;
			continue;
		}
		if (data[0] != 2 || data[1] != 0x0a) {
			first = -1;
			continue;
		}
		if (first >= 0 && first != data[NVT_SCAN_COUNT_OFFSET]) {
			running = true;
			break;
		}
		first = data[NVT_SCAN_COUNT_OFFSET];
	}
	/* The next SPI transfer after admission can be a wake report. */
	return !nvt_gesture_page(ts, ts->mmap->EVENT_BUF_ADDR) && running;
}

bool nvt_gesture_arm(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	/*
	 * DRM has completed DCS sleep and stopped both hosts. Keep the primary
	 * gate closed until all interrupts from the transition have drained,
	 * including any already acknowledged on another CPU.
	 */
	scoped_guard(mutex, &ts->lock) {
		if (!nvt_interval_current(ts) || !ts->irq_enabled || g->armed ||
		    READ_ONCE(ts->dev_pm_suspend) || !nvt_bus_ready(ts) ||
		    atomic_read(&ts->panel_awake) || !nvt_gesture_scanning(ts) ||
		    irq_set_irqchip_state(ts->client->irq, IRQCHIP_STATE_PENDING, false))
			return false;
	}
	synchronize_irq(ts->client->irq);
	guard(mutex)(&ts->lock);
	if (!nvt_lid_open() || !nvt_bus_ready(ts) || !ts->irq_enabled || g->armed ||
	    atomic_read(&ts->panel_awake))
		return false;

	/* Serialize admission with suspend and revocation after the live lid read. */
	guard(mutex)(&g->policy_lock);
	if (READ_ONCE(ts->dev_pm_suspend) || !nvt_interval_current_locked(ts))
		return false;

	g->last_key = 0;
	g->replay_until = 0;
	g->window = ktime_get_boottime();
	g->budget_start = g->window;
	g->budget_used = 0;
	g->edges = 0;
	g->errors = 0;
	/* Publish the new interval to the primary handler after the IRQ drain. */
	smp_store_release(&g->armed, true);
	return true;
}

static void nvt_gesture_fault(struct nvt_ts_data *ts)
{
	NVT_ERR_RL("Disabling gesture wake for this blank\n");
	if (READ_ONCE(ts->dev_pm_suspend))
		pm_system_wakeup();
	nvt_gesture_disarm(ts);
	queue_work(system_freezable_wq, &ts->gesture.policy_work);
}

/* A wake IRQ is evidence of an edge only. Do not synthesize a key here. */
void nvt_gesture_irq(struct nvt_ts_data *ts, ktime_t edge)
{
	struct nvt_gesture *g = &ts->gesture;
	bool suspended = READ_ONCE(ts->dev_pm_suspend);
	ktime_t report_time = edge;

	lockdep_assert_held(&ts->lock);
	if (ktime_ms_delta(edge, g->window) >= NVT_STORM_MS) {
		g->edges = 0;
		g->window = edge;
	}
	if (ktime_ms_delta(edge, g->budget_start) >= NVT_BUDGET_MS) {
		g->budget_start = edge;
		g->budget_used = 0;
	}
	if (!nvt_gesture_valid(ts) || ++g->edges > NVT_STORM_EDGES ||
	    ++g->budget_used > NVT_BUDGET_EDGES) {
		nvt_gesture_fault(ts);
		return;
	}
	/* Count a retrigger against the IRQ budget, without rereading it. */
	if (ktime_before(edge, g->replay_until)) {
		g->replay_until = 0;
		return;
	}
	/*
	 * The IRQ thread and resume fallback compete for the same first
	 * report. A delayed IRQ replay cannot make the PM hint fresh again.
	 * Subsequent edges can represent a new report on the event page.
	 */
	if (suspended && !g->irq_seen) {
		ktime_t hint = atomic64_read(&g->hint_time);

		g->irq_seen = true;
		if (hint)
			report_time = min(edge, hint);
	}
	if (ktime_ms_delta(ktime_get_boottime(), report_time) >= NVT_WAKE_HOLD_MS)
		return;
	/* The hint limits freshness, not the gap between two primary IRQs. */
	g->edge_time = report_time;
	if (g->pending)
		return;
	g->pending = g->interval;
	g->first_edge = edge;
	pm_wakeup_dev_event(&ts->client->dev, NVT_WAKE_HOLD_MS, suspended);
	if (!suspended)
		mod_delayed_work(ts->event_wq, &g->report_work,
				 msecs_to_jiffies(NVT_LID_SETTLE_MS));
}

/* Return the validated gesture ID, or zero if no report was accepted. */
static u8 nvt_read_gesture(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;
	u8 data[POINT_DATA_LEN + 1] = {};
	u8 id = 0;
	int ret;

	lockdep_assert_held(&ts->lock);
	if (!g->pending || g->pending != g->interval || READ_ONCE(ts->dev_pm_suspend))
		return 0;
	if (!nvt_gesture_valid(ts) || !nvt_lid_open() || !nvt_bus_ready(ts)) {
		nvt_gesture_fault(ts);
		return 0;
	}
	g->pending = 0;
	/* A delayed parent resume says nothing about the controller's health. */
	if (ktime_ms_delta(ktime_get_boottime(), g->edge_time) >= NVT_WAKE_HOLD_MS)
		goto reject;
	if (ktime_ms_delta(g->edge_time, g->first_edge) >= NVT_STORM_MS)
		goto invalid;

	memset(ts->xbuf, 0, sizeof(data) + DUMMY_BYTES);
	ret = nvt_gesture_transfer(ts, sizeof(data) + DUMMY_BYTES, true);
	if (!ret)
		memcpy(data + 1, ts->rbuf + 1 + DUMMY_BYTES, POINT_DATA_LEN);
	if (!nvt_lid_open()) {
		nvt_gesture_fault(ts);
		goto reject;
	}
	if (ret || nvt_point_checksum(data) != data[POINT_DATA_LEN] ||
	    !memchr_inv(data + 1, 0, POINT_DATA_LEN) || !memchr_inv(data + 1, 0x77, 6) ||
	    data[1] == 0xfd || data[1] == 0xfe ||
	    ktime_ms_delta(ktime_get_boottime(), g->edge_time) >= NVT_WAKE_HOLD_MS)
		goto invalid;
	g->errors = 0;
	id = data[1] >> 3;
	if (id == NVT_GESTURE_WRAPPER && data[2] == 1)
		id = data[3];
	if (id != NVT_GESTURE_DOUBLE_TAP ||
	    (g->last_key && ktime_ms_delta(g->edge_time, g->last_key) < NVT_REPEAT_MS))
		goto reject;

	scoped_guard(mutex, &g->policy_lock) {
		if (g->generation != g->interval || !nvt_requested(ts) ||
		    ktime_ms_delta(ktime_get_boottime(), g->edge_time) >= NVT_WAKE_HOLD_MS)
			goto reject;
		/* A second edge may have arrived while the first SPI read stalled. */
		g->last_key = ktime_get_boottime();
		g->hold_until = ktime_add_ms(g->last_key, NVT_WAKE_HOLD_MS);
		pm_wakeup_event(&ts->client->dev, NVT_WAKE_HOLD_MS);
		input_report_key(ts->input_dev, KEY_WAKEUP, 1);
		input_sync(ts->input_dev);
		input_report_key(ts->input_dev, KEY_WAKEUP, 0);
		input_sync(ts->input_dev);
	}
	return id;

invalid:
	if (++g->errors >= 3)
		nvt_gesture_fault(ts);
reject:
	nvt_relax_report(ts);
	return id;
}

static void nvt_gesture_report(struct work_struct *work)
{
	struct nvt_ts_data *ts = container_of(to_delayed_work(work), struct nvt_ts_data,
					      gesture.report_work);

	guard(mutex)(&ts->lock);
	nvt_read_gesture(ts);
}

/*
 * Only the PM restore of a previously active display may consume a late
 * edge. Suspend can abort before our .suspend, or a new IRQ can arrive
 * after .resume while the report queue is still frozen. Close admission,
 * let already dispatched threads finish, then read before shared reset.
 */
void nvt_gesture_restore(struct nvt_ts_data *ts)
{
	scoped_guard(mutex, &ts->lock) {
		if (ts->gesture.armed)
			nvt_irq_enable(ts, false);
	}
	synchronize_irq(ts->client->irq);
	cancel_delayed_work_sync(&ts->gesture.report_work);
	guard(mutex)(&ts->lock);
	if (ts->gesture.armed && ts->gesture.pending && !ts->gesture.irq_wake) {
		msleep(NVT_LID_SETTLE_MS);
		nvt_read_gesture(ts);
	}
	nvt_gesture_disarm(ts);
}

bool nvt_gesture_suspend(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;
	int ret;

	scoped_guard(mutex, &ts->lock) {
		if (!g->armed) {
			nvt_drop_wake(ts);
			/* A fault may have disarmed locally after workqueues froze. */
			if (!work_pending(&g->policy_work))
				return false;
		} else if (nvt_gesture_valid(ts) && nvt_lid_open() && nvt_bus_ready(ts)) {
			ret = g->irq_wake ? 0 : enable_irq_wake(ts->client->irq);
			if (!ret) {
				g->irq_wake = true;
				guard(mutex)(&g->policy_lock);
				if (g->generation == g->interval && nvt_requested(ts)) {
					g->replay_until = 0;
					g->irq_seen = false;
					g->suspending = true;
					if (g->pending)
						pm_system_wakeup();
					return true;
				}
			} else {
				NVT_ERR_RL("Cannot arm gesture IRQ wake: %d\n", ret);
			}
		}
		nvt_gesture_disarm(ts);
	}
	/* Drop retained power synchronously before allowing cold suspend. */
	nvt_revoke_panel();
	return false;
}

void nvt_gesture_resume(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;
	bool replay = false;
	u8 id = 0;

	if (READ_ONCE(g->armed))
		synchronize_irq(ts->client->irq);
	guard(mutex)(&ts->lock);
	scoped_guard(mutex, &g->policy_lock)
		g->suspending = false;
	nvt_drop_wake(ts);
#ifdef CONFIG_PM_SLEEP
	if (g->armed && !g->pending && !g->irq_seen &&
	    pm_wakeup_irq() == ts->client->irq) {
		replay = true;
		nvt_gesture_irq(ts, ktime_get_boottime());
	}
#endif
	WRITE_ONCE(ts->dev_pm_suspend, false);
	if (g->armed) {
		if (g->irq_wake || !nvt_bus_ready(ts) || !nvt_gesture_valid(ts)) {
			nvt_gesture_fault(ts);
		} else if (g->pending) {
			/*
			 * The SPI parent has resumed. MSM .complete can reset the
			 * controller before freezable work thaws, so read here.
			 */
			cancel_delayed_work(&g->report_work);
			msleep(NVT_LID_SETTLE_MS);
			id = nvt_read_gesture(ts);
		}
	}
	/*
	 * Suppress one retrigger even if the hint expired or SPI stalled.
	 * A validated pen report cannot wake the display. Recheck the next
	 * edge in that case: a finger tap may have overlapped the pen read.
	 */
	if (replay && g->armed && id != NVT_GESTURE_PEN)
		g->replay_until = ktime_add_ms(ktime_get_boottime(), NVT_REPEAT_MS);
}

static void nvt_remove_wakeup(struct device *dev)
{
	static const struct attribute wakeup = { .name = "wakeup" };

	/* Drain generic power/wakeup stores before the final wakeup detach. */
	sysfs_remove_file_from_group(&dev->kobj, &wakeup, power_group_name);
	device_init_wakeup(dev, false);
}

void nvt_gesture_init(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;
	struct device *dev = &ts->client->dev;
	int ret;

	mutex_init(&g->policy_lock);
	init_completion(&g->startup_done);
	INIT_WORK(&g->policy_work, nvt_policy_work);
	INIT_DELAYED_WORK(&g->report_work, nvt_gesture_report);
	if (!IS_REACHABLE(CONFIG_KEYBOARD_GPIO) || !IS_REACHABLE(CONFIG_DRM) ||
	    !IS_ENABLED(CONFIG_PM_SLEEP) || !of_machine_is_compatible("xiaomi,nabu"))
		return;

	g->lid.notifier_call = nvt_lid;
	g->preference.notifier_call = nvt_preference;
	ret = gpio_keys_lid_notifier_register(&g->lid);
	if (ret)
		goto failed;
	device_set_wakeup_capable(dev, true);
	ret = touchpanel_register_double_tap(&g->preference);
	if (ret) {
		gpio_keys_lid_notifier_unregister(&g->lid);
		nvt_remove_wakeup(dev);
		goto failed;
	}
	g->registered = true;
	return;
failed:
	dev_warn(dev, "gesture control unavailable: %d\n", ret);
}

void nvt_gesture_destroy(struct nvt_ts_data *ts)
{
	struct nvt_gesture *g = &ts->gesture;

	if (!g->registered)
		return;
	touchpanel_unregister_double_tap(&g->preference);
	if (IS_REACHABLE(CONFIG_KEYBOARD_GPIO))
		gpio_keys_lid_notifier_unregister(&g->lid);
	cancel_work_sync(&g->policy_work);
	cancel_delayed_work_sync(&g->report_work);
	nvt_revoke_panel();
	scoped_guard(mutex, &ts->lock) {
		nvt_drop_wake(ts);
		if (g->irq_wake)
			dev_err(&ts->client->dev, "IRQ wake still set on teardown\n");
	}
	nvt_remove_wakeup(&ts->client->dev);
}
