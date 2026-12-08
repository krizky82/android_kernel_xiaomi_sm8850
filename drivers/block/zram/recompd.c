// SPDX-License-Identifier: GPL-2.0-only
/*
 * Arunika: zram_recompd, a low-priority kernel thread that moves cold zram
 * objects to the secondary (denser, slower) compression algorithm:
 *
 *  - frozen apps: Android freezes cached apps with the cgroup v2 freezer.
 *    Every recomp_frozen_interval seconds each memcg holding zram objects
 *    is checked; when all of its tasks are frozen and their context
 *    switch counts (nvcsw + nivcsw) have not moved for recomp_frozen_ticks
 *    checks in a row, it has really been frozen the whole time - a thaw,
 *    however short, makes the tasks run - and its objects are recompressed
 *    once (zgroup_memcg_recompress()). A thaw, a new or an exiting task
 *    starts the count again.
 *
 *  - idle pages: every recomp_idle_interval seconds the zram slots not
 *    touched since the previous pass are recompressed, then all slots are
 *    marked idle again (zram's own idle marking).
 *
 * Both are module parameters (zram.recomp_*, writable at runtime); 0 turns
 * a pass off. The thread runs at nice 19 and is freezable.
 */
#include <linux/cgroup.h>
#include <linux/freezer.h>
#include <linux/kthread.h>
#include <linux/memcontrol.h>
#include <linux/moduleparam.h>
#include <linux/sched.h>
#include <linux/sysfs.h>
#include <linux/wait.h>

#include "internal.h"
#include "mctrl.h"
#include "zgroup.h"

static struct task_struct *recompd_task;
static DECLARE_WAIT_QUEUE_HEAD(recompd_wait);
static bool recompd_kick;

/* a changed parameter takes effect now, not after the current sleep */
static int recompd_param_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);

	if (!ret) {
		/* orders the new value before the kick (xchg in recompd_fn) */
		smp_store_release(&recompd_kick, true);
		wake_up(&recompd_wait);
	}
	return ret;
}

static const struct kernel_param_ops recompd_param_ops = {
	.set = recompd_param_set,
	.get = param_get_uint,
};

static unsigned int recomp_frozen_interval = 60;	/* seconds, 0 = off */
module_param_cb(recomp_frozen_interval, &recompd_param_ops, &recomp_frozen_interval, 0644);
MODULE_PARM_DESC(recomp_frozen_interval, "Seconds between frozen-app checks (0 = off)");

static unsigned int recomp_frozen_ticks = 10;
module_param_cb(recomp_frozen_ticks, &recompd_param_ops, &recomp_frozen_ticks, 0644);
MODULE_PARM_DESC(recomp_frozen_ticks, "Checks an app must stay frozen before its zram objects are recompressed");

static unsigned int recomp_idle_interval = 3600;	/* seconds, 0 = off */
module_param_cb(recomp_idle_interval, &recompd_param_ops, &recomp_idle_interval, 0644);
MODULE_PARM_DESC(recomp_idle_interval, "Seconds between idle-page recompression passes (0 = off)");

/* a non-zero value also discards any recompressed result of this size or more */
static unsigned int recomp_threshold;			/* bytes, 0 = no limit */
module_param_cb(recomp_threshold, &recompd_param_ops, &recomp_threshold, 0644);
MODULE_PARM_DESC(recomp_threshold, "Recompress only objects of at least this many bytes and keep only results below it (0 = no limit)");

/*
 * Counters, read through /sys/module/zram/parameters/recomp_stats. Only the
 * thread writes them; a reader may see them mid-update.
 */
static struct {
	unsigned long f_attempts, f_objs, f_eagain, f_eintr, f_enomem, f_err;
	unsigned long i_passes, i_busy, i_intr;
	long f_last;
} recompd_stats;

static int recompd_stats_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf,
		"frozen: attempts %lu objects %lu eagain %lu eintr %lu enomem %lu other %lu last %ld\n"
		"idle: passes %lu busy %lu interrupted %lu\n",
		READ_ONCE(recompd_stats.f_attempts), READ_ONCE(recompd_stats.f_objs),
		READ_ONCE(recompd_stats.f_eagain), READ_ONCE(recompd_stats.f_eintr),
		READ_ONCE(recompd_stats.f_enomem), READ_ONCE(recompd_stats.f_err),
		READ_ONCE(recompd_stats.f_last),
		READ_ONCE(recompd_stats.i_passes), READ_ONCE(recompd_stats.i_busy),
		READ_ONCE(recompd_stats.i_intr));
}

static const struct kernel_param_ops recompd_stats_ops = {
	.get = recompd_stats_get,
};
module_param_cb(recomp_stats, &recompd_stats_ops, NULL, 0444);
MODULE_PARM_DESC(recomp_stats, "zram_recompd counters (read only)");

/* with no pass on, sleep this long (a parameter change wakes it anyway) */
#define RECOMPD_IDLE_WAKE	600

/*
 * All tasks of @memcg frozen? Sums their context switches into @csw; a
 * frozen task does not run, so the sum stays put until something thaws.
 */
static bool recompd_memcg_frozen(struct mem_cgroup *memcg, u64 *csw)
{
	struct css_task_iter it;
	struct task_struct *task;
	unsigned int nr = 0;
	bool frozen = true;
	u64 sum = 0;

	css_task_iter_start(&memcg->css, 0, &it);
	while ((task = css_task_iter_next(&it))) {
		nr++;
		if (!cgroup_task_frozen(task)) {
			frozen = false;
			break;
		}
		sum += READ_ONCE(task->nvcsw) + READ_ONCE(task->nivcsw);
	}
	css_task_iter_end(&it);

	*csw = sum + nr;	/* a task joining or leaving also moves it */
	return frozen && nr;
}

static void recompd_frozen_pass(unsigned int ticks)
{
	struct mem_cgroup *memcg = NULL;

	/* as a module, always walk to the end: mem_cgroup_iter_break() is not exported */
	while ((memcg = mem_cgroup_iter(NULL, memcg, NULL))) {
		struct memcg_ctrl *mctrl = MEMCG_OEM_DATA(memcg);
		u64 csw;
		long ret;

		/* the iterator's reference keeps memcg and mctrl alive */
		if (!mctrl || mem_cgroup_is_root(memcg) ||
		    !mem_cgroup_online(memcg))
			continue;
		/* stopping or suspending: stop early when built-in, else finish walk */
		if (kthread_should_stop() || freezing(current)) {
#ifndef MODULE
			mem_cgroup_iter_break(NULL, memcg);
			break;
#else
			continue;
#endif
		}

		if (!zgroup_get_memcg_stat(memcg, ZGROUP_OBJ_PAGES) ||
		    !recompd_memcg_frozen(memcg, &csw)) {
			mctrl->recomp_frozen_ticks = 0;
			mctrl->recomp_done = false;
			continue;
		}

		if (mctrl->recomp_frozen_ticks && csw == mctrl->recomp_csw) {
			if (mctrl->recomp_frozen_ticks < UINT_MAX)
				mctrl->recomp_frozen_ticks++;
		} else {
			/* first seen frozen, or it ran since the last check */
			mctrl->recomp_frozen_ticks = 1;
			mctrl->recomp_csw = csw;
			mctrl->recomp_done = false;
		}

		/* @ticks full intervals without running: recompress once */
		if (mctrl->recomp_frozen_ticks > ticks && !mctrl->recomp_done) {
			ret = zgroup_memcg_recompress(memcg, READ_ONCE(recomp_threshold));
			WRITE_ONCE(recompd_stats.f_attempts, recompd_stats.f_attempts + 1);
			WRITE_ONCE(recompd_stats.f_last, ret);
			if (ret >= 0)
				WRITE_ONCE(recompd_stats.f_objs, recompd_stats.f_objs + ret);
			else if (ret == -EAGAIN)
				WRITE_ONCE(recompd_stats.f_eagain, recompd_stats.f_eagain + 1);
			else if (ret == -EINTR)
				WRITE_ONCE(recompd_stats.f_eintr, recompd_stats.f_eintr + 1);
			else if (ret == -ENOMEM)
				WRITE_ONCE(recompd_stats.f_enomem, recompd_stats.f_enomem + 1);
			else
				WRITE_ONCE(recompd_stats.f_err, recompd_stats.f_err + 1);
			/* done, or nothing to do it with; else retry next check */
			if (ret >= 0 || ret == -EINVAL || ret == -EOPNOTSUPP)
				mctrl->recomp_done = true;
			pr_debug("recompd: memcg %u frozen: %ld objects recompressed\n",
				 mem_cgroup_id(memcg), ret);
		}
	}
}

/* retry a busy idle pass after this long */
#define RECOMPD_BUSY_RETRY	60

static int recompd_fn(void *unused)
{
	unsigned long next_frozen = 0, next_idle = 0;
	unsigned int cur_fi = 0, cur_ii = 0;
	bool idle_armed = false;

	set_freezable();
	set_user_nice(current, MAX_NICE);

	while (!kthread_should_stop()) {
		unsigned int fi;
		unsigned int ii;
		unsigned long now;
		long tmo = (long)RECOMPD_IDLE_WAKE * HZ;

		try_to_freeze();	/* no locks held here */
		fi = READ_ONCE(recomp_frozen_interval);
		ii = READ_ONCE(recomp_idle_interval);
		now = jiffies;

		/* an interval that changed restarts its own schedule only */
		if (fi != cur_fi) {
			cur_fi = fi;
			next_frozen = now + (unsigned long)fi * HZ;
		}
		if (ii != cur_ii) {
			cur_ii = ii;
			idle_armed = false;
		}
		if (ii && !idle_armed) {
			/* first pass: mark everything, recompress one interval on */
			if (zram_recompd_idle_pass(false, 0) == -EINTR)
				continue;	/* suspend/stop: arm again after it */
			next_idle = jiffies + (unsigned long)ii * HZ;
			idle_armed = true;
		}

		now = jiffies;
		if (fi)
			tmo = min(tmo, time_after(next_frozen, now) ?
				       (long)(next_frozen - now) : 0L);
		if (ii)
			tmo = min(tmo, time_after(next_idle, now) ?
				       (long)(next_idle - now) : 0L);
		if (tmo > 0)
			wait_event_freezable_timeout(recompd_wait,
						     kthread_should_stop() ||
						     READ_ONCE(recompd_kick),
						     tmo);
		if (kthread_should_stop())
			break;
		if (xchg(&recompd_kick, false))
			continue;	/* new parameters: plan again */

		now = jiffies;
		if (fi && time_after_eq(now, next_frozen)) {
			recompd_frozen_pass(max(READ_ONCE(recomp_frozen_ticks), 1U));
			next_frozen = jiffies + (unsigned long)fi * HZ;
		}
		if (kthread_should_stop())
			break;
		try_to_freeze();	/* between the passes, no locks held */
		if (ii && idle_armed && time_after_eq(jiffies, next_idle)) {
			int ret = zram_recompd_idle_pass(true,
						 READ_ONCE(recomp_threshold));

			WRITE_ONCE(recompd_stats.i_passes, recompd_stats.i_passes + 1);
			if (ret == -EAGAIN || ret == -ENOMEM)
				WRITE_ONCE(recompd_stats.i_busy, recompd_stats.i_busy + 1);
			else if (ret == -EINTR)
				WRITE_ONCE(recompd_stats.i_intr, recompd_stats.i_intr + 1);

			/* busy, or cut short by suspend/stop: retry soon */
			next_idle = jiffies + (unsigned long)
				((ret == -EAGAIN || ret == -EINTR || ret == -ENOMEM) ?
				 min(ii, (unsigned int)RECOMPD_BUSY_RETRY) : ii) * HZ;
		}
	}
	return 0;
}

int zram_recompd_init(void)
{
	struct task_struct *task;

	task = kthread_run(recompd_fn, NULL, "zram_recompd");
	if (IS_ERR(task))
		return PTR_ERR(task);
	recompd_task = task;
	return 0;
}

void zram_recompd_exit(void)
{
	if (recompd_task) {
		kthread_stop(recompd_task);
		recompd_task = NULL;
	}
}
