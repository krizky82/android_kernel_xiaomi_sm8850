// SPDX-License-Identifier: GPL-2.0
/*
 * Adaptive Deadline I/O Scheduler (ADIOS)
 * Copyright (C) 2025 Masahito Suzuki
 */
#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/compiler.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/rbtree.h>
#include <linux/sbitmap.h>
#include <linux/mempool.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/percpu.h>
#include <linux/string.h>
#include <linux/ctype.h>
#include <linux/list_sort.h>
#include <linux/rcupdate.h>
#include <linux/cgroup.h>
#include <linux/ioprio.h>
#include <linux/kernfs.h>
#include <linux/overflow.h>
#include <linux/sched/mm.h>

#include "elevator.h"
#include "blk.h"
#include "blk-mq.h"
#include "blk-mq-sched.h"

#define ADIOS_VERSION "3.3.0+fg10"

/* Android / HyperOS I/O levels (Arunika, "+fg"):
 *
 * Plain ADIOS ignores I/O priority: every synchronous request gets
 * deadline = start time (FIFO), so the app on screen waits behind a
 * background app's I/O that arrived a moment earlier.
 *
 * Like Xiaomi's cpq scheduler (block/cpq/cpq.c in MiCode piano-w-oss,
 * GPL-2.0), every request gets one of five levels (0 = most urgent),
 * decided in the submitting task's context (->limit_depth() and
 * ->prepare_request()):
 * - IOPRIO_CLASS_RT -> 0, IOPRIO_CLASS_IDLE -> 4;
 * - kernel threads (writeback, kworkers) -> 2 (neutral), except reads
 *   (not readahead) from workqueue workers -> 1: dm-verity hash reads and
 *   loop workers serve a reader that is waiting;
 * - otherwise the task's cpuset name and then its blkio cgroup name are
 *   looked up in level_map (blkio wins: that is where HyperOS puts its
 *   explicit I/O decisions - vip/hipri/lowpri/limit, cf. blkio.cpq.level);
 *   unmapped names -> 2;
 * - binder passes the caller's scheduler priority to the thread serving
 *   it, so an otherwise unclassified (level 2) task at nice <=
 *   inherit_nice is raised to level 1; levels 3-4 stay.
 *
 * Per level:
 * - level_shift_us moves the deadline earlier (negative) or later
 *   (positive). Bounded shifts: no level can starve another.
 * - level_depth_pct caps the share of scheduler tags a level may hold,
 *   so low levels cannot fill the device queue (cpq: 100,100,100,75,50).
 *
 * fg3 fixes:
 * - latency model: service time is measured from the last completion on
 *   the device, not per CPU (multi-queue UFS spreads completion IRQs over
 *   several CPUs, which made upstream's per-CPU gaps ~5x too long);
 * - merges refresh the grown request's size and predicted latency;
 * - bio merging takes the lock instead of giving up when it is busy;
 * - level 0-1 synchronous reads skip the batch queues (fg_bypass), at
 *   most fg_bypass_burst in a row before one batch request is dispatched.
 *
 * fg5 fixes:
 * - bypassed reads queue per level, and the one due first (start time
 *   plus its level's shift) goes: level 0 no longer waits behind level 1;
 * - deadline groups live in the requests (no GFP_ATOMIC allocation that
 *   could fail and lose a request);
 * - the elevator's sync/async tiers use a flag, not the (level-shifted)
 *   deadline;
 * - the I/O priority class is read on insert: at ->prepare_request()
 *   6.6 has not yet copied the bio's priority into the request.
 *
 * fg6 fixes:
 * - each latency model aggregates its own samples (upstream shared one
 *   set of buckets between read, write and discard, under per-model locks);
 * - the slope subtracts the base once per sample, not once per update,
 *   and is measured over the bytes above 4 KiB, as it is predicted; the
 *   outlier buckets are continuous (4.3-5x the prediction landed above 5x);
 * - xr_qi=0 takes effect after xr_qi was found;
 * - the request data pool covers every scheduler tag, also after
 *   nr_requests grows, so its GFP_ATOMIC allocation cannot fail;
 * - cheaper dispatch: no locks for empty queues, and a deadline group is
 *   handed to its last member (draining a group moved it every time);
 * - a merged request keeps the more urgent level, and merges only resort
 *   the deadline tree when the request's key changes.
 */

/* Request Types:
 *
 * Tier 0 (Highest Priority): Emergency & System Integrity Requests
 * -----------------------------------------------------------------
 * - Target: Requests with the BLK_MQ_INSERT_AT_HEAD flag.
 * - Purpose: For critical, non-negotiable operations such as device error
 *   recovery or flush sequences that must bypass all other scheduling logic.
 * - Implementation: Placed in a dedicated, high-priority FIFO queue
 *   (`prio_queue[0]`) for immediate dispatch.
 *
 * Tier 1 (Medium Priority): Application Responsiveness
 * ----------------------------------------------------
 * - Target: Normal synchronous requests (e.g., from standard file reads).
 * - Purpose: To ensure correct application behavior for operations that
 *   depend on sequential I/O completion (e.g., file system mounts) and to
 *   provide low latency for interactive applications.
 * - Implementation: The deadline for these requests is set to their start
 *   time (`rq->start_time_ns`). This effectively enforces FIFO-like behavior
 *   within the deadline-sorted red-black tree, preventing out-of-order
 *   execution of dependent synchronous operations.
 *
 * Tier 2 (Normal Priority): Background Throughput
 * -----------------------------------------------
 * - Target: Asynchronous requests.
 * - Purpose: To maximize disk throughput for background tasks where latency
 *   is not critical.
 * - Implementation: These are the only requests where ADIOS's adaptive
 *   latency prediction model is used. A dynamic deadline is calculated based
 *   on the predicted I/O latency, allowing for aggressive reordering to
 *   optimize I/O efficiency.
 *
 * I/O barrier guarantees (REQ_PREFLUSH / REQ_FUA) are provided entirely by
 * the block layer's flush state machine (block/blk-flush.c), which is the
 * mechanism that replaced whole-queue barriers upstream in 2.6.37. No
 * queue-wide barrier is implemented or needed here:
 * - blk_insert_flush() always strips REQ_PREFLUSH (and REQ_FUA unless the
 *   device supports it in hardware) before any request ever reaches this
 *   elevator's ->insert_requests(), and always sets REQ_SYNC on it, so such
 *   a request lands in Tier 1 (immediate deadline) like any other
 *   synchronous request -- never delayed behind Tier 2 reordering.
 * - The data portion of a request that needed an actual PREFLUSH is
 *   resubmitted via BLK_MQ_INSERT_AT_HEAD once the flush completes, which
 *   lands in Tier 0 here, ahead of everything else.
 * - REQ_PREFLUSH/REQ_FUA and RQF_FLUSH_SEQ requests are already excluded
 *   from bio/request merging by the generic block layer (rq_mergeable(),
 *   blk_rq_merge_ok()) before this elevator's merge callbacks ever run.
 * - The synthesized pure REQ_OP_FLUSH command itself always bypasses this
 *   elevator entirely (blk_mq_insert_request() routes it straight to
 *   hctx->dispatch), so it never needs to be recognized or handled here.
 *
 * Dispatch Logic:
 * The scheduler always dispatches requests in strict priority order:
 * 1. prio_queue[0] (Tier 0)
 * 2. The deadline-sorted batch queue (which naturally prioritizes Tier 1
 *    over Tier 2 due to their calculated deadlines).
 */

// Global variable to control the latency
static u64 default_global_latency_window            = 16000000ULL;
static u64 default_global_latency_window_rotational = 22000000ULL;
// Ratio below which batch queues should be refilled
static u8  default_bq_refill_below_ratio = 20;
// Maximum latency sample to input
static u64 default_lat_model_latency_limit = 500 * NSEC_PER_MSEC;
// Batch ordering strategy
static u64 default_batch_order = 0;
// Android / HyperOS I/O levels (see "+fg" above)
#define ADIOS_LEVELS            5
#define ADIOS_LEVEL_DEFAULT     2
#define ADIOS_LEVEL_SHIFT_MAX_US 100000
#define ADIOS_MAP_MAX           24
#define ADIOS_MAP_NAME_LEN      24
#define ADIOS_INHERIT_NICE_OFF  (-21)
static const s32 default_level_shift_us[ADIOS_LEVELS] =
	{ -4000, -2000, 0, 2000, 6000 };
static const u8 default_level_depth_pct[ADIOS_LEVELS] =
	{ 100, 100, 100, 12, 6 };
static const int default_inherit_nice = -4;
// fg3: urgent (level 0-1) sync reads skip the batch queues ...
static const u8  default_fg_bypass = 1;
// ... but at most this many in a row before one batch request goes
static const u32 default_fg_bypass_burst = 8;
#define ADIOS_FG_BYPASS_BURST_MAX 1024
// fg7: only throttle background/write depth while foreground sync reads are
// active within this window (ms); 0 = always throttle (legacy static caps)
static const u32 default_fg_active_window_ms = 50;
#define ADIOS_FG_ACTIVE_WINDOW_MAX_MS 5000
// fg3.3: writes and async I/O may hold at most this share of the
// scheduler tags, so reads always find a free one (upstream: 100%)
static const u8  default_async_depth_pct = 75;
// cpuset (Android) and blkio (HyperOS) group names -> level
static const char default_level_map[] =
	"top-app:0 foreground_window:0 audio-app:0 camera-daemon:0 vip:0 "
	"hipri:1 foreground:1 "
	"background:3 l-background:3 system-background:3 lowpri:3 "
	"restricted:4 limit:4";

/* Compliance Flags:
 * 0x1: Async requests will not be reordered based on the predicted latency
 */
enum adios_compliance_flags {
	ADIOS_CF_FIXORDER  = 1U << 0,
};

// Flags to control compliance with block layer constraints
static u64 default_compliance_flags = 0x0;

// Dynamic thresholds for shrinkage
static u32 default_lm_shrink_at_kreqs  =  5000;
static u32 default_lm_shrink_at_gbytes =    50;
static u32 default_lm_shrink_resist    =     2;

enum adios_optype {
	ADIOS_READ    = 0,
	ADIOS_WRITE   = 1,
	ADIOS_DISCARD = 2,
	ADIOS_OTHER   = 3,
	ADIOS_OPTYPES = 4,
};
#define ADIOS_LM_OPTYPES ADIOS_OTHER	/* READ, WRITE, DISCARD only */

// Latency targets for each operation type
static u64 default_latency_target[ADIOS_OPTYPES] = {
	[ADIOS_READ]    =     2ULL * NSEC_PER_MSEC,
	[ADIOS_WRITE]   =  2000ULL * NSEC_PER_MSEC,
	[ADIOS_DISCARD] =  8000ULL * NSEC_PER_MSEC,
	[ADIOS_OTHER]   =     0ULL * NSEC_PER_MSEC,
};

// Maximum batch size limits for each operation type
static u32 default_batch_limit[ADIOS_OPTYPES] = {
	[ADIOS_READ]    = 36,
	[ADIOS_WRITE]   = 72,
	[ADIOS_DISCARD] =  1,
	[ADIOS_OTHER]   =  1,
};

enum adios_batch_order {
	ADIOS_BO_OPTYPE   = 0,
	ADIOS_BO_ELEVATOR = 1,
};

// Thresholds for latency model control
#define LM_BLOCK_SIZE_THRESHOLD 4096
#define LM_SAMPLES_THRESHOLD    1024
#define LM_INTERVAL_THRESHOLD   1500
#define LM_OUTLIER_PERCENTILE     99
#define LM_LAT_BUCKET_COUNT       64

#define ADIOS_PQ_LEVELS 2
#define ADIOS_DL_TYPES  2
#define ADIOS_BQ_PAGES  2

static u32 default_dl_prio[ADIOS_DL_TYPES] = {8, 0};

// Bit flags for the atomic state variable, indicating which queues have requests.
enum adios_state_flags {
	ADIOS_STATE_PQ_0      = 1U << 0,
	ADIOS_STATE_PQ_1      = 1U << 1,
	ADIOS_STATE_DL_0      = 1U << 2,
	ADIOS_STATE_DL_1      = 1U << 3,
	ADIOS_STATE_BQ_PAGE_0 = 1U << 4,
	ADIOS_STATE_BQ_PAGE_1 = 1U << 5,
	ADIOS_STATE_FG_0      = 1U << 6,
	ADIOS_STATE_FG_1      = 1U << 7,
};
#define ADIOS_STATE_PQ 0
#define ADIOS_STATE_DL 2
#define ADIOS_STATE_BQ 4
#define ADIOS_STATE_FG 6

// Temporal granularity of the deadline tree node (dl_group)
#define ADIOS_QUANTUM_SHIFT 20

#define ADIOS_MAX_INSERTS_PER_LOCK 72
#define ADIOS_MAX_DELETES_PER_LOCK 24

// Structure to hold latency bucket data for small requests
struct latency_bucket_small {
	u64 weighted_sum_latency;
	u64 sum_of_weights;
};

// Structure to hold latency bucket data for large requests
struct latency_bucket_large {
	u64 weighted_sum_latency;
	u64 weighted_sum_block_size;
	u64 sum_of_weights;
};

// Structure to hold per-cpu buckets, improving data locality and code clarity.
struct lm_buckets {
	struct latency_bucket_small small_bucket[LM_LAT_BUCKET_COUNT];
	struct latency_bucket_large large_bucket[LM_LAT_BUCKET_COUNT];
};

// Structure to hold RCU-protected latency model parameters
struct latency_model_params {
	u64 base;
	u64 slope;
	u64 small_sum_delay;
	u64 small_count;
	u64 large_sum_delay;
	u64 large_sum_bsize;
	struct rcu_head rcu;
};

// Structure to hold the latency model context data
struct latency_model {
	spinlock_t update_lock;
	struct latency_model_params __rcu *params;

	// Per-CPU buckets to avoid lock contention on the completion path
	struct lm_buckets __percpu *pcpu_buckets;
	// Per-CPU snapshots for delta-based aggregation (accessed under update_lock)
	struct lm_buckets __percpu *pcpu_snapshot;
	/* fg6: this model's aggregated deltas (under update_lock); upstream
	 * shared one set between all models */
	struct lm_buckets *aggr;

	u32 lm_shrink_at_kreqs;
	u32 lm_shrink_at_gbytes;
	u8  lm_shrink_resist;
	bool dirty;		/* new per-CPU samples since last update */
	bool has_aggr;		/* unconsumed samples in aggr (under update_lock) */
	unsigned long last_update_jiffies;
};

struct adios_pcpu_completion {
	/* fg3: last completion time moved to adios_data->last_completed_ns */
	sector_t last_completed_pos;
};

union adios_in_flight_rqs {
	atomic64_t	atomic;
	u64			scalar;
	struct {
		u64 	count:          16;
		u64 	total_pred_lat: 48;
	};
};

// Adios scheduler data
struct adios_data {
	spinlock_t pq_lock;
	struct list_head prio_queue[2];

	// fg3: urgent synchronous reads bypassing the batch queues
	struct list_head fg_queue[2];		// by level (0, 1); pq_lock
	u32 fg_streak;		// bypasses in a row; approximate under races
	u8  fg_bypass;
	u32 fg_bypass_burst;
	atomic64_t fg_bypassed;
	unsigned long fg_last_jiffies;		// fg7: last level 0-1 sync read
	unsigned long fg_active_window_jiffies;	// precomputed from ms (0 = always)
	u32 fg_active_window_ms;		// fg7: hysteresis window (0 = always limit)

	// fg3: last completion on the device (any CPU), 0 = queue went idle
	atomic64_t last_completed_ns;

	// fg4: HyperOS xr_qi QoS (incl. binder/lock inheritance)
	u32 (*xr_get_qos)(struct task_struct *task);
	spinlock_t xr_lock;
	u8  xr_qi;			// sysfs switch
	u32 xr_tries;
	unsigned long xr_next_try;
	atomic64_t xr_promoted;

	struct rb_root_cached dl_tree[2];
	spinlock_t lock;
	s64 dl_bias;
	s32 dl_prio[2];

	atomic_t state;
	u8  bq_state[ADIOS_BQ_PAGES];

	bool models_stable;

	u64 global_latency_window;
	u64 bq_refill_threshold;	/* precomputed window * ratio / 100 */
	u64 compliance_flags;
	u64 latency_target[ADIOS_OPTYPES];
	u32 batch_limit[ADIOS_OPTYPES];
	u32 batch_actual_max_size[ADIOS_OPTYPES];
	u32 batch_actual_max_total;
	u32 async_depth;		/* precomputed tag cap for writes/async */
	u32 idle_write_depth;		/* precomputed tag cap when fg is idle */
	u8  async_depth_pct;		// fg3.3: share of tags writes/async may hold
	u32 lat_model_latency_limit;
	u8  bq_refill_below_ratio;
	u8  is_rotational;
	u8  batch_order;
	u8  elv_direction;
	sector_t head_pos;

	bool bq_page;
	struct list_head batch_queue[ADIOS_BQ_PAGES][ADIOS_OPTYPES];
	u32 batch_count[ADIOS_BQ_PAGES][ADIOS_OPTYPES];
	u8  bq_batch_order[ADIOS_BQ_PAGES];
	spinlock_t bq_lock;

	struct latency_model latency_model[ADIOS_LM_OPTYPES];
	struct timer_list update_timer;

	union adios_in_flight_rqs in_flight_rqs;

	struct adios_pcpu_completion __percpu *pcpu_completion; /* rotational only */

	struct kmem_cache *rq_data_cache;
	mempool_t *rq_data_pool;

	// Android / HyperOS I/O levels
	struct adios_level_map __rcu *level_map;
	s64 level_shift[ADIOS_LEVELS];		// ns, < 0 = earlier deadline
	u32 level_depth[ADIOS_LEVELS];		// precomputed tag cap per level
	u8  level_depth_pct[ADIOS_LEVELS];
	int inherit_nice;
	atomic64_t level_rqs[ADIOS_LEVELS];

	struct request_queue *queue;

	/* fg9: queued requests by start sector, one tree per data direction,
	 * so that two of them can be merged with each other */
	struct rb_root sort_tree[2];
	u8 merge_level;		// level of the bio being merged, under lock
};

// Group name -> level table (cpuset and blkio cgroup names)
struct adios_level_map {
	struct rcu_head rcu;
	int nr;
	struct {
		char name[ADIOS_MAP_NAME_LEN];
		u8 level;
	} e[ADIOS_MAP_MAX];
};

// List of requests with the same deadline in the deadline-sorted tree
struct dl_group {
	struct rb_node node;
	struct list_head rqs;
	u64 deadline;
};

// Structure to hold scheduler-specific data for each request
struct adios_rq_data {
	/* Hot fields fit in cache line 0 (49 bytes); fg/prio requests never
	 * touch grp in cache line 1. */
	struct request *rq;
	u64 deadline;
	u64 pred_lat;
	struct list_head dl_node;
	u32 block_size;
	u8  level;	// Android / HyperOS I/O level (see "+fg" above)
	bool managed;
	bool on_dl_tree;
	bool async_tier;	// fg5: Tier-3 (asynchronous), set on insert
	bool sync;	// fg9: REQ_SYNC, own or from a merged request

	/* fg5: storage for the deadline group this request created; see
	 * add_to_dl_tree(). Never allocated, so inserting cannot fail. */
	struct dl_group grp ____cacheline_aligned;
} __attribute__((aligned(64)));

static const int adios_prio_to_wmult[40] = {
 /* -20 */     88761,     71755,     56483,     46273,     36291,
 /* -15 */     29154,     23254,     18705,     14949,     11916,
 /* -10 */      9548,      7620,      6100,      4904,      3906,
 /*  -5 */      3121,      2501,      1991,      1586,      1277,
 /*   0 */      1024,       820,       655,       526,       423,
 /*   5 */       335,       272,       215,       172,       137,
 /*  10 */       110,        87,        70,        56,        45,
 /*  15 */        36,        29,        23,        18,        15,
};

static inline bool compliant(struct adios_data *ad, u32 flag) {
	return ad->compliance_flags & flag;
}

// Update the small buckets in the latency model from aggregated data
static bool lm_update_small_buckets(struct latency_model *model,
		struct latency_model_params *params,
		struct latency_bucket_small *buckets,
		u64 total_weight, bool count_all) {
	u64 sum_latency = 0;
	u64 sum_weight = 0;
	u64 cumulative_weight = 0, threshold_weight = 0;
	u8  outlier_threshold_bucket = 0;
	u8  outlier_percentile = LM_OUTLIER_PERCENTILE;
	u8  reduction;

	if (count_all)
		outlier_percentile = 100;

	// Calculate the threshold weight for outlier detection
	/* round up: rounding down dropped a lone sample (99% of 1 is 0) */
	threshold_weight = div_u64(total_weight * outlier_percentile + 99, 100);

	// Identify the bucket that corresponds to the outlier threshold
	for (u8 i = 0; i < LM_LAT_BUCKET_COUNT; i++) {
		cumulative_weight += buckets[i].sum_of_weights;
		if (cumulative_weight >= threshold_weight) {
			outlier_threshold_bucket = i;
			break;
		}
	}

	// Calculate the average latency, excluding outliers
	for (u8 i = 0; i <= outlier_threshold_bucket; i++) {
		struct latency_bucket_small *bucket = &buckets[i];
		if (i < outlier_threshold_bucket) {
			sum_latency += bucket->weighted_sum_latency;
			sum_weight += bucket->sum_of_weights;
		} else {
			// The threshold bucket's contribution is proportional
			u64 remaining_weight =
				threshold_weight - (cumulative_weight - bucket->sum_of_weights);
			if (bucket->sum_of_weights > 0) {
				sum_latency += div_u64(bucket->weighted_sum_latency *
					remaining_weight, bucket->sum_of_weights);
				sum_weight += remaining_weight;
			}
		}
	}

	// Shrink the model if it reaches at the readjustment threshold
	if (params->small_count >= 1000ULL * model->lm_shrink_at_kreqs) {
		reduction = model->lm_shrink_resist;
		if (params->small_count >> reduction) {
			params->small_sum_delay -= params->small_sum_delay >> reduction;
			params->small_count     -= params->small_count     >> reduction;
		}
	}

	if (!sum_weight)
		return false;

	// Accumulate the average latency into the statistics
	params->small_sum_delay += sum_latency;
	params->small_count     += sum_weight;

	return true;
}

// Update the large buckets in the latency model from aggregated data
static bool lm_update_large_buckets(struct latency_model *model,
		struct latency_model_params *params,
		struct latency_bucket_large *buckets,
		u64 total_weight, bool count_all) {
	s64 sum_latency = 0;
	u64 sum_block_size = 0, intercept;
	u64 cumulative_weight = 0, threshold_weight = 0;
	u64 sum_weight = 0;
	u8  outlier_threshold_bucket = 0;
	u8  outlier_percentile = LM_OUTLIER_PERCENTILE;
	u8  reduction;

	if (count_all)
		outlier_percentile = 100;

	// Calculate the threshold weight for outlier detection
	/* round up: rounding down dropped a lone sample (99% of 1 is 0) */
	threshold_weight = div_u64(total_weight * outlier_percentile + 99, 100);

	// Identify the bucket that corresponds to the outlier threshold
	for (u8 i = 0; i < LM_LAT_BUCKET_COUNT; i++) {
		cumulative_weight += buckets[i].sum_of_weights;
		if (cumulative_weight >= threshold_weight) {
			outlier_threshold_bucket = i;
			break;
		}
	}

	// Calculate the average latency and block size, excluding outliers
	for (u8 i = 0; i <= outlier_threshold_bucket; i++) {
		struct latency_bucket_large *bucket = &buckets[i];
		if (i < outlier_threshold_bucket) {
			sum_latency += bucket->weighted_sum_latency;
			sum_block_size += bucket->weighted_sum_block_size;
			sum_weight += bucket->sum_of_weights;
		} else {
			// The threshold bucket's contribution is proportional
			u64 remaining_weight =
				threshold_weight - (cumulative_weight - bucket->sum_of_weights);
			if (bucket->sum_of_weights > 0) {
				sum_latency += div_u64(bucket->weighted_sum_latency *
					remaining_weight, bucket->sum_of_weights);
				sum_block_size += div_u64(bucket->weighted_sum_block_size *
					remaining_weight, bucket->sum_of_weights);
				sum_weight += remaining_weight;
			}
		}
	}

	if (!sum_weight)
		return false;

	// Shrink the model if it reaches at the readjustment threshold
	if (params->large_sum_bsize >= 0x40000000ULL * model->lm_shrink_at_gbytes) {
		reduction = model->lm_shrink_resist;
		if (params->large_sum_bsize >> reduction) {
			params->large_sum_delay -= params->large_sum_delay >> reduction;
			params->large_sum_bsize -= params->large_sum_bsize >> reduction;
		}
	}

	/*
	 * fg6: what the slope explains is the latency above the base, which
	 * every request in the sum has: subtract it once per request
	 * (sum_weight), not once per update as upstream did - that left
	 * (n - 1) bases in, so large requests were predicted slower than
	 * they are. Below the base the sample says nothing about the slope.
	 */
	if (sum_latency <= 0 ||
	    check_mul_overflow(params->base, sum_weight, &intercept) ||
	    (u64)sum_latency <= intercept)
		sum_latency = 0;	/* also a base written huge via sysfs */
	else
		sum_latency -= intercept;

	params->large_sum_delay += sum_latency;
	params->large_sum_bsize += sum_block_size;

	return true;
}

static void reset_buckets(struct lm_buckets *buckets)
{ memset(buckets, 0, sizeof(*buckets)); }

static void lm_reset_pcpu_buckets(struct latency_model *model) {
	int cpu;
	for_each_possible_cpu(cpu) {
		reset_buckets(per_cpu_ptr(model->pcpu_buckets, cpu));
		reset_buckets(per_cpu_ptr(model->pcpu_snapshot, cpu));
	}
	reset_buckets(model->aggr);	/* fg6 */
	WRITE_ONCE(model->dirty, false);
	WRITE_ONCE(model->has_aggr, false);
}

// Update the latency model parameters and statistics
static void latency_model_update(
		struct adios_data *ad, struct latency_model *model) {
	u64 now;
	u64 small_weight = 0, large_weight = 0;
	bool time_elapsed, do_small, do_large;
	bool small_processed = false, large_processed = false;
	struct lm_buckets *aggr = model->aggr;
	struct latency_bucket_small *asb;
	struct latency_bucket_large *alb;
	struct lm_buckets *pcpu_b, *snap;
	unsigned long flags;
	int cpu;
	struct latency_model_params *old_params, *new_params;

	/* Fast path: nothing new on any CPU and nothing pending in aggr */
	if (!READ_ONCE(model->dirty) && !READ_ONCE(model->has_aggr)) {
		/* an idle interval still counts: without this the next few
		 * samples would be applied at once after a quiet spell */
		if (time_after_eq(jiffies,
				  READ_ONCE(model->last_update_jiffies) +
				  msecs_to_jiffies(LM_INTERVAL_THRESHOLD)))
			WRITE_ONCE(model->last_update_jiffies, jiffies);
		return;
	}

	spin_lock_irqsave(&model->update_lock, flags);

	old_params = rcu_dereference_protected(model->params,
				lockdep_is_held(&model->update_lock));

	if (READ_ONCE(model->dirty)) {
		WRITE_ONCE(model->dirty, false);
		smp_mb();

		// Aggregate deltas from all CPUs using snapshot-delta method.
		// Per-CPU counters increase monotonically; delta = current - snapshot.
		for_each_possible_cpu(cpu) {
			pcpu_b = per_cpu_ptr(model->pcpu_buckets, cpu);
			snap   = per_cpu_ptr(model->pcpu_snapshot, cpu);

			for (u8 i = 0; i < LM_LAT_BUCKET_COUNT; i++) {
				/* fg6: the other CPU's counters are read without a lock and
				 * can be seen at different times; add every delta, so what
				 * a torn read misses now is counted on the next update
				 * (upstream dropped a latency delta seen without weight) */
				u64 sw  = READ_ONCE(pcpu_b->small_bucket[i].sum_of_weights);
				u64 sl  = READ_ONCE(pcpu_b->small_bucket[i].weighted_sum_latency);
				u64 dsw = sw - snap->small_bucket[i].sum_of_weights;
				u64 dsl = sl - snap->small_bucket[i].weighted_sum_latency;
				snap->small_bucket[i].sum_of_weights = sw;
				snap->small_bucket[i].weighted_sum_latency = sl;
				asb = &aggr->small_bucket[i];
				asb->sum_of_weights += dsw;
				asb->weighted_sum_latency += dsl;

				u64 lw  = READ_ONCE(pcpu_b->large_bucket[i].sum_of_weights);
				u64 ll  = READ_ONCE(pcpu_b->large_bucket[i].weighted_sum_latency);
				u64 lb  = READ_ONCE(pcpu_b->large_bucket[i].weighted_sum_block_size);
				u64 dlw = lw - snap->large_bucket[i].sum_of_weights;
				u64 dll = ll - snap->large_bucket[i].weighted_sum_latency;
				u64 dlb = lb - snap->large_bucket[i].weighted_sum_block_size;
				snap->large_bucket[i].sum_of_weights = lw;
				snap->large_bucket[i].weighted_sum_latency = ll;
				snap->large_bucket[i].weighted_sum_block_size = lb;
				alb = &aggr->large_bucket[i];
				alb->sum_of_weights += dlw;
				alb->weighted_sum_latency += dll;
				alb->weighted_sum_block_size += dlb;
			}
		}
	}

	// Count the number of entries in aggregated buckets in a single pass
	for (u8 i = 0; i < LM_LAT_BUCKET_COUNT; i++) {
		small_weight += aggr->small_bucket[i].sum_of_weights;
		large_weight += aggr->large_bucket[i].sum_of_weights;
	}

	// Whether enough time has elapsed since the last update
	now = jiffies;
	time_elapsed = unlikely(!old_params->base) ||
		time_after_eq((unsigned long)now,
			      READ_ONCE(model->last_update_jiffies) +
			      msecs_to_jiffies(LM_INTERVAL_THRESHOLD));

	do_small = small_weight && (time_elapsed ||
		LM_SAMPLES_THRESHOLD <= small_weight || !old_params->base);
	do_large = large_weight && (time_elapsed ||
		LM_SAMPLES_THRESHOLD <= large_weight || !old_params->slope);

	if (!do_small && !do_large && !time_elapsed) {
		WRITE_ONCE(model->has_aggr, small_weight || large_weight);
		spin_unlock_irqrestore(&model->update_lock, flags);
		return;
	}

	new_params = kmemdup(old_params, sizeof(*new_params), GFP_ATOMIC);
	if (!new_params) {
		WRITE_ONCE(model->has_aggr, small_weight || large_weight);
		spin_unlock_irqrestore(&model->update_lock, flags);
		return;
	}

	// Update small buckets
	if (do_small) {
		small_processed = lm_update_small_buckets(model, new_params,
			aggr->small_bucket, small_weight, !new_params->base);
		memset(&aggr->small_bucket[0], 0, sizeof(aggr->small_bucket));
		small_weight = 0;
	}
	// Update large buckets
	if (do_large) {
		large_processed = lm_update_large_buckets(model, new_params,
			aggr->large_bucket, large_weight, !new_params->slope);
		memset(&aggr->large_bucket[0], 0, sizeof(aggr->large_bucket));
		large_weight = 0;
	}
	WRITE_ONCE(model->has_aggr, small_weight || large_weight);

	// Update the base parameter if small bucket was processed
	if (small_processed && likely(new_params->small_count))
		new_params->base = div_u64(new_params->small_sum_delay,
			new_params->small_count);

	// Update the slope parameter if large bucket was processed
	if (large_processed && likely(new_params->large_sum_bsize))
		new_params->slope = div_u64(new_params->large_sum_delay,
			DIV_ROUND_UP_ULL(new_params->large_sum_bsize, 1024));

	// Update last updated jiffies if update happened or time has elapsed
	if (small_processed || large_processed || time_elapsed)
		WRITE_ONCE(model->last_update_jiffies, now);

	rcu_assign_pointer(model->params, new_params);
	spin_unlock_irqrestore(&model->update_lock, flags);

	kfree_rcu(old_params, rcu);
}

// Determine the bucket index for a given measured and predicted latency
static u8 lm_input_bucket_index(u64 measured, u64 predicted) {
	u32 bucket_index;

	/*
	 * fg6: continuous and increasing: 0-2x -> 0-39, 2-5x -> 40-54,
	 * 5x and more -> 55-63. Upstream's middle range ran to 70 (clamped
	 * to 63) while 5x restarted at 55, so 4.3-5x sorted above 5x+.
	 */
	if (measured < predicted * 2)
		bucket_index = div_u64(measured * 20, predicted);
	else if (measured < predicted * 5)
		bucket_index = div_u64((measured - predicted * 2) * 5,
				       predicted) + 40;
	else if (measured >= predicted * 14)
		return LM_LAT_BUCKET_COUNT - 1;
	else
		bucket_index = div_u64(measured - predicted * 5, predicted) + 55;

	return (u8)min_t(u32, bucket_index, LM_LAT_BUCKET_COUNT - 1);
}

/*
 * Call after adding a sample to a per-CPU bucket. The barrier pairs with the
 * one in latency_model_update(): either the updater sees the sample, or we see
 * ->dirty cleared and set it again.
 */
static inline void lm_mark_dirty(struct latency_model *model) {
	smp_mb();
	if (!READ_ONCE(model->dirty))
		WRITE_ONCE(model->dirty, true);
}

// Input latency data into the latency model
static void latency_model_input(struct adios_data *ad,
		struct latency_model *model,
		u32 block_size, u64 latency, u64 pred_lat, u32 weight) {
	unsigned long flags;
	u8 bucket_index;
	struct lm_buckets *buckets;
	u64 current_base;

	rcu_read_lock();
	current_base = rcu_dereference(model->params)->base;
	rcu_read_unlock();

	if (block_size <= LM_BLOCK_SIZE_THRESHOLD) {
		bucket_index = lm_input_bucket_index(latency, current_base ?: 1);

		local_irq_save(flags);
		buckets = this_cpu_ptr(model->pcpu_buckets);
		buckets->small_bucket[bucket_index].sum_of_weights += weight;
		buckets->small_bucket[bucket_index].weighted_sum_latency +=
			latency * weight;
		local_irq_restore(flags);

		lm_mark_dirty(model);

		if (unlikely(!current_base))
			latency_model_update(ad, model);
	} else {
		if (!current_base || !pred_lat)
			return;

		bucket_index = lm_input_bucket_index(latency, pred_lat);

		local_irq_save(flags);
		buckets = this_cpu_ptr(model->pcpu_buckets);
		buckets->large_bucket[bucket_index].sum_of_weights += weight;
		buckets->large_bucket[bucket_index].weighted_sum_latency +=
			latency * weight;
		/* fg6: the slope is per KiB above LM_BLOCK_SIZE_THRESHOLD,
		 * which is what latency_model_predict() multiplies it by */
		buckets->large_bucket[bucket_index].weighted_sum_block_size +=
			(u64)(block_size - LM_BLOCK_SIZE_THRESHOLD) * weight;
		local_irq_restore(flags);

		lm_mark_dirty(model);
	}
}

// Predict the latency for a given block size using the latency model
static u64 latency_model_predict(struct latency_model *model, u32 block_size) {
	u64 result;
	struct latency_model_params *params;

	rcu_read_lock();
	params = rcu_dereference(model->params);

	result = params->base;
	if (block_size > LM_BLOCK_SIZE_THRESHOLD)
		result += params->slope *
			DIV_ROUND_UP_ULL(block_size - LM_BLOCK_SIZE_THRESHOLD, 1024);

	rcu_read_unlock();

	return result;
}

// Determine the type of operation based on request flags
static u8 adios_optype(struct request *rq) {
	switch (rq->cmd_flags & REQ_OP_MASK) {
	case REQ_OP_READ:
		return ADIOS_READ;
	case REQ_OP_WRITE:
		return ADIOS_WRITE;
	case REQ_OP_DISCARD:
		return ADIOS_DISCARD;
	default:
		return ADIOS_OTHER;
	}
}

static inline u8 adios_optype_not_read(struct request *rq) {
	return (rq->cmd_flags & REQ_OP_MASK) != REQ_OP_READ;
}

// Helper function to retrieve adios_rq_data from a request
static inline struct adios_rq_data *get_rq_data(struct request *rq) {
	return rq->elv.priv[0];
}

static inline
void set_adios_state(struct adios_data *ad, u32 shift, u32 idx, bool flag) {
	if (flag)
		atomic_or(1U << (idx + shift), &ad->state);
	else
		atomic_andnot(1U << (idx + shift), &ad->state);
}

static inline u32 get_adios_state(struct adios_data *ad)
{ return atomic_read(&ad->state); }

static inline u32 eval_this_adios_state(u32 state, u32 shift)
{ return (state >> shift) & 0x3; }

static inline u32 eval_adios_state(struct adios_data *ad, u32 shift)
{ return eval_this_adios_state(get_adios_state(ad), shift); }

// Deadline tree key of a request in the tree: its quantized deadline
static inline u64 adios_quantize_dl(u64 deadline) {
	return deadline & ~((1ULL << ADIOS_QUANTUM_SHIFT) - 1);
}

static inline u64 adios_dl_key(struct adios_rq_data *rd) {
	return adios_quantize_dl(rd->deadline);
}

// The group with tree key @key, or NULL
static struct dl_group *adios_find_dl_group(
		struct rb_root_cached *root, u64 key) {
	struct rb_node *n = root->rb_root.rb_node;

	while (n) {
		struct dl_group *dlg = rb_entry(n, struct dl_group, node);
		s64 diff = key - dlg->deadline;

		if (diff < 0)
			n = n->rb_left;
		else if (diff > 0)
			n = n->rb_right;
		else
			return dlg;
	}
	return NULL;
}

/*
 * fg6: the (unquantized) deadline @rq would get in the tree now; does not
 * change @rq. Sets *@async to its tier.
 */
static u64 adios_rq_deadline(struct adios_data *ad, struct request *rq,
			     bool *async) {
	struct adios_rq_data *rd = get_rq_data(rq);
	u64 deadline;
	s64 shift;

	/* fg5: remember the tier; the level shift below moves synchronous
	 * deadlines too, so "deadline != start time" no longer tells it */
	*async = !rd->sync;

	/* Tier-2: Synchronous Requests
	 * - Needs to be FIFO within a same optype
	 * - Relaxed order between different optypes
	 * - basically needs to be processed in early time */
	deadline = rq->start_time_ns;

	/* Tier-3: Aynchronous Requests
	 * - Can be reordered and delayed freely */
	if (*async) {
		deadline += ad->latency_target[adios_optype(rq)];
		if (!compliant(ad, ADIOS_CF_FIXORDER))
			deadline += rd->pred_lat;
	}

	/* Level shift: urgent levels move earlier, background later; the
	 * shifts are bounded, so no level can starve another. */
	shift = READ_ONCE(ad->level_shift[rd->level]);
	if (shift < 0)
		deadline -= min((u64)-shift, deadline);
	else
		deadline += shift;
	return deadline;
}

// Add a request to the deadline-sorted red-black tree
static void add_to_dl_tree(
		struct adios_data *ad, bool dl_idx, struct request *rq) {
	struct rb_root_cached *root = &ad->dl_tree[dl_idx];
	struct rb_node **link = &(root->rb_root.rb_node), *parent = NULL;
	bool leftmost = true;
	struct adios_rq_data *rd = get_rq_data(rq);
	struct dl_group *dlg;
	u64 deadline;
	bool was_empty = RB_EMPTY_ROOT(&root->rb_root);

	rd->deadline = adios_rq_deadline(ad, rq, &rd->async_tier);

	// Now quantize the deadline (-> dlg->deadline == RB-Tree key)
	deadline = adios_dl_key(rd);

	while (*link) {
		dlg = rb_entry(*link, struct dl_group, node);
		s64 diff = deadline - dlg->deadline;

		parent = *link;
		if (diff < 0) {
			link = &((*link)->rb_left);
		} else if (diff > 0) {
			link = &((*link)->rb_right);
			leftmost = false;
		} else { // diff == 0
			goto found;
		}
	}

	/*
	 * fg5: a new group lives in this request's own adios_rq_data, so no
	 * allocation can fail here (upstream's GFP_ATOMIC kmem_cache_zalloc()
	 * dropped the request on failure: never dispatched, its I/O hung).
	 * The storage is free: a request's grp only ever holds the group the
	 * request itself is in, and del_from_dl_tree() moves it to another
	 * member before the request leaves.
	 */
	dlg = &rd->grp;
	dlg->deadline = deadline;
	INIT_LIST_HEAD(&dlg->rqs);
	rb_link_node(&dlg->node, parent, link);
	rb_insert_color_cached(&dlg->node, root, leftmost);
found:
	list_add_tail(&rd->dl_node, &dlg->rqs);
	rd->on_dl_tree = true;

	if (was_empty)
		set_adios_state(ad, ADIOS_STATE_DL, dl_idx, true);
}

// Remove a request from the deadline-sorted red-black tree
static void del_from_dl_tree(
		struct adios_data *ad, bool dl_idx, struct request *rq) {
	struct rb_root_cached *root = &ad->dl_tree[dl_idx];
	struct adios_rq_data *rd = get_rq_data(rq);
	struct dl_group *dlg = adios_find_dl_group(root, adios_dl_key(rd));

	if (WARN_ON_ONCE(!dlg))
		return;
	list_del_init(&rd->dl_node);
	if (list_empty(&dlg->rqs)) {
		rb_erase_cached(&dlg->node, root);
	} else if (dlg == &rd->grp) {
		/* fg5: the group lives in this request: move it to a member.
		 * fg6: the last one - groups drain from the front, so the
		 * first would get it back on the very next removal */
		struct adios_rq_data *nrd = list_last_entry(&dlg->rqs,
				struct adios_rq_data, dl_node);
		struct dl_group *ng = &nrd->grp;

		ng->deadline = dlg->deadline;
		rb_replace_node_cached(&dlg->node, &ng->node, root);
		list_replace_init(&dlg->rqs, &ng->rqs);
	}
	rd->on_dl_tree = false;

	if (RB_EMPTY_ROOT(&ad->dl_tree[dl_idx].rb_root))
		set_adios_state(ad, ADIOS_STATE_DL, dl_idx, false);
}

// Remove a request from the scheduler
static void remove_request(struct adios_data *ad, struct request *rq) {
	bool dl_idx = adios_optype_not_read(rq);
	struct request_queue *q = rq->q;
	struct adios_rq_data *rd = get_rq_data(rq);

	list_del_init(&rq->queuelist);

	// We might not be on the rbtree, if we are doing an insert merge
	if (rd->on_dl_tree)
		del_from_dl_tree(ad, dl_idx, rq);

	if (!RB_EMPTY_NODE(&rq->rb_node))
		elv_rb_del(&ad->sort_tree[rq_data_dir(rq)], rq);

	elv_rqhash_del(q, rq);
	if (q->last_merge == rq)
		q->last_merge = NULL;
}

// Level of a group name in @m, or -1 if not mapped
static int adios_map_lookup(const struct adios_level_map *m, const char *name) {
	int i;

	if (!m || !name || !*name)
		return -1;
	for (i = 0; i < m->nr; i++)
		if (m->e[i].name[0] == name[0] && !strcmp(m->e[i].name, name))
			return m->e[i].level;
	return -1;
}

/*
 * Parse "name:level name:level ..." (whitespace separated, level 0..4,
 * at most ADIOS_MAP_MAX entries) into a newly allocated map.
 */
static struct adios_level_map *adios_parse_level_map(const char *text) {
	struct adios_level_map *m;
	const char *p = text;

	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return ERR_PTR(-ENOMEM);

	for (;;) {
		const char *tok, *colon;
		size_t len, nlen;
		unsigned int level;
		char lvl[4];

		p = skip_spaces(p);
		if (!*p)
			break;
		tok = p;
		while (*p && !isspace(*p))
			p++;
		len = p - tok;
		colon = memchr(tok, ':', len);
		if (!colon || m->nr >= ADIOS_MAP_MAX)
			goto invalid;
		nlen = colon - tok;
		if (!nlen || nlen >= ADIOS_MAP_NAME_LEN ||
		    len - nlen - 1 == 0 || len - nlen - 1 >= sizeof(lvl))
			goto invalid;
		memcpy(lvl, colon + 1, len - nlen - 1);
		lvl[len - nlen - 1] = '\0';
		if (kstrtouint(lvl, 10, &level) || level >= ADIOS_LEVELS)
			goto invalid;
		memcpy(m->e[m->nr].name, tok, nlen);
		m->e[m->nr].name[nlen] = '\0';
		m->e[m->nr].level = level;
		m->nr++;
	}
	return m;

invalid:
	kfree(m);
	return ERR_PTR(-EINVAL);
}

static inline const char *adios_css_name(struct cgroup_subsys_state *css) {
	/* Android creates its cpuset/blkio groups at boot, never renames them */
	if (css && css->cgroup && css->cgroup->kn)
		return css->cgroup->kn->name;
	return NULL;
}

/*
 * fg4: HyperOS QoS from Xiaomi's xr_qi vendor module. Interface from
 * Xiaomi's GPL-2.0-or-later qos_inherit.h (MiCode Xiaomi_Kernel_OpenSource,
 * darwin-w-oss, drivers/mihw/include/qos_inherit.h):
 *
 *   u32 get_qos_lvl(struct task_struct *task);
 *
 * returns a qos_union whose low 4 bits are QOS_LOW(0) .. QOS_CRITICAL(3),
 * including levels a task inherits through binder, mutex, rwsem,
 * percpu-rwsem and futex. xr_qi is a module, so it is looked up at
 * runtime; on 6.6 symbol_get() only finds EXPORT_SYMBOL_GPL exports.
 *
 * Verified against the device's xr_qi.ko (piano, scmversion
 * g34b7c5063ce7, from vendor_boot; "GPL v2"; exports in __ksymtab_gpl):
 * its modversions CRCs match this prototype built with the include order
 * of Xiaomi's drivers/mihw/include/sched.h (kernel/sched/sched.h first):
 * get_qos_lvl 0x955d2d52, is_qos_task 0xb62c1536,
 * get_proc_static_qos_lvl 0xaef42add. Re-check when xr_qi changes.
 */
u32 get_qos_lvl(struct task_struct *task);	/* for symbol_get()'s typeof */
#define ADIOS_XR_QOS_MASK	0xf
#define ADIOS_XR_QOS_HIGH	2
#define ADIOS_XR_QOS_CRITICAL	3
#define ADIOS_XR_TRIES_MAX	30
#define ADIOS_XR_RETRY		(10 * HZ)

static u32 (*adios_xr_get_qos(struct adios_data *ad))(struct task_struct *) {
	u32 (*fn)(struct task_struct *);
	unsigned long flags;

	/* fg6: the switch first; with the lookup done, xr_qi=0 was ignored */
	if (!READ_ONCE(ad->xr_qi))
		return NULL;
	fn = READ_ONCE(ad->xr_get_qos);
	if (likely(fn))
		return fn;
	if (READ_ONCE(ad->xr_tries) >= ADIOS_XR_TRIES_MAX ||
	    time_before(jiffies, READ_ONCE(ad->xr_next_try)))
		return NULL;
	if (!spin_trylock_irqsave(&ad->xr_lock, flags))
		return NULL;
	fn = ad->xr_get_qos;
	if (!fn && ad->xr_qi && ad->xr_tries < ADIOS_XR_TRIES_MAX &&
	    !time_before(jiffies, ad->xr_next_try)) {
		fn = symbol_get(get_qos_lvl);	/* holds a ref on xr_qi */
		if (fn) {
			WRITE_ONCE(ad->xr_get_qos, fn);
			pr_info("adios: using xr_qi QoS (HyperOS QoS inheritance)\n");
		} else {
			WRITE_ONCE(ad->xr_tries, ad->xr_tries + 1);
			WRITE_ONCE(ad->xr_next_try, jiffies + ADIOS_XR_RETRY);
		}
	}
	spin_unlock_irqrestore(&ad->xr_lock, flags);
	return fn;
}

/*
 * I/O level (0 = most urgent) of the current task, see "+fg" above.
 * Called in the submitting task's context. @stats: count promotions.
 */
static u8 adios_current_level(struct adios_data *ad, unsigned short ioprio,
			      blk_opf_t opf, bool stats) {
	const struct adios_level_map *m;
	u16 class = IOPRIO_PRIO_CLASS(ioprio);
	int level = ADIOS_LEVEL_DEFAULT, l;

	if (class == IOPRIO_CLASS_RT)
		return 0;
	if (class == IOPRIO_CLASS_IDLE)
		return ADIOS_LEVELS - 1;
	/*
	 * Kernel threads act on behalf of everyone: neutral. fg5: except
	 * reads from workqueue workers, which someone is waiting for -
	 * dm-verity's hash reads (kverityd, the busiest reader on piano)
	 * hold up every read from a verified partition that misses the hash
	 * cache, loop workers serve reads from loop-mounted images. At 2
	 * they waited behind the batch while the read they gate was urgent.
	 */
	if (current->flags & PF_KTHREAD) {
		if ((current->flags & PF_WQ_WORKER) &&
		    (opf & REQ_OP_MASK) == REQ_OP_READ && !(opf & REQ_RAHEAD))
			return 1;
		return ADIOS_LEVEL_DEFAULT;
	}

	rcu_read_lock();
	m = rcu_dereference(ad->level_map);
	l = -1;
#ifdef CONFIG_BLK_CGROUP
	/* HyperOS' explicit I/O decisions (blkio groups) win over the cpuset */
	l = adios_map_lookup(m, adios_css_name(task_css(current, io_cgrp_id)));
#endif
#ifdef CONFIG_CPUSETS
	if (l < 0)
		l = adios_map_lookup(m, adios_css_name(task_css(current, cpuset_cgrp_id)));
#endif
	if (l >= 0)
		level = l;
	rcu_read_unlock();

	/* fg4: HyperOS QoS, including what xr_qi inherited through binder,
	 * mutex, rwsem and futex waits. Only ever raises the level. */
	if (level > 0) {
		u32 (*qos_fn)(struct task_struct *) = adios_xr_get_qos(ad);

		if (qos_fn) {
			u32 q = qos_fn(current) & ADIOS_XR_QOS_MASK;
			int want = q >= ADIOS_XR_QOS_CRITICAL ? 0 :
				   q == ADIOS_XR_QOS_HIGH ? 1 : level;

			if (want < level) {
				level = want;
				if (stats)
					atomic64_inc(&ad->xr_promoted);
			}
		}
	}

	/* binder hands the caller's scheduler priority to the serving thread.
	 * fg5: only for unclassified tasks (level 2); levels 3-4 are an
	 * explicit HyperOS background decision, which a high-priority
	 * thread in a background app (114 on piano) must not undo. */
	if (level == ADIOS_LEVEL_DEFAULT &&
	    task_nice(current) <= READ_ONCE(ad->inherit_nice))
		level = 1;

	return level;
}

static inline bool adios_fg_active(struct adios_data *ad) {
	unsigned long win = READ_ONCE(ad->fg_active_window_jiffies);

	if (!win)
		return true;
	return time_before(jiffies, READ_ONCE(ad->fg_last_jiffies) + win);
}

static void adios_update_depths(struct adios_data *ad, unsigned int nrr) {
	WRITE_ONCE(ad->idle_write_depth, max(1U, nrr - nrr / 8));
	WRITE_ONCE(ad->async_depth,
		   max(1U, nrr * READ_ONCE(ad->async_depth_pct) / 100));
	for (int i = 0; i < ADIOS_LEVELS; i++) {
		u8 pct = READ_ONCE(ad->level_depth_pct[i]);

		WRITE_ONCE(ad->level_depth[i],
			   pct < 100 ? max(1U, nrr * pct / 100) : nrr);
	}
}

static inline void adios_update_bq_refill_threshold(struct adios_data *ad) {
	WRITE_ONCE(ad->bq_refill_threshold,
		   div_u64(ad->global_latency_window *
			   ad->bq_refill_below_ratio, 100));
}

/*
 * Limit request allocation: when foreground (level 0-1) sync reads are active,
 * cap asynchronous/write requests to async_depth and low levels to their
 * level_depth_pct share. Sync reads and idle background writes return
 * immediately without paying for cgroup/QoS lookup (adios_settle_level()
 * records fg_last_jiffies when the request is inserted).
 * On Linux 6.12+, data->shallow_depth is queue-wide (scaled in lib/sbitmap.c).
 */
static void adios_limit_depth(blk_opf_t opf, struct blk_mq_alloc_data *data) {
	struct adios_data *ad = data->q->elevator->elevator_data;
	unsigned int depth;
	u8 level;

	if (op_is_sync(opf) && !op_is_write(opf)) {
		/*
		 * Open the window before this read waits for a tag: until it
		 * is inserted, writers could go on taking every free one. Only
		 * the first read after a pause pays for the level lookup.
		 */
		if (!adios_fg_active(ad) &&
		    adios_current_level(ad, get_current_ioprio(), opf, false) <= 1)
			WRITE_ONCE(ad->fg_last_jiffies, jiffies);
		return;
	}
	if (!adios_fg_active(ad)) {
		/*
		 * No foreground I/O: no caps, except for an eighth of the tags
		 * kept free. Without it the next foreground read queues behind
		 * every writer already waiting for a tag (those keep the depth
		 * they came with).
		 */
		data->shallow_depth = READ_ONCE(ad->idle_write_depth);
		return;
	}

	level = adios_current_level(ad, get_current_ioprio(), opf, false);
	depth = min(READ_ONCE(ad->level_depth[level]),
		    READ_ONCE(ad->async_depth));
	if (depth < data->q->nr_requests)
		data->shallow_depth = depth;
}

// The number of requests in the queue was notified from the block layer
static void adios_depth_updated(struct blk_mq_hw_ctx *hctx) {
	struct request_queue *q = hctx->queue;
	struct adios_data *ad = q->elevator->elevator_data;
	struct blk_mq_tags *tags = hctx->sched_tags;

	/*
	 * fg3.3: keep a share of the scheduler tags free for reads. ADIOS
	 * deliberately keeps the device queue short, so under heavy writes
	 * the writes wait inside the scheduler holding tags; with all tags
	 * held, a foreground read waited 100-300 ms just to get one.
	 */
	adios_update_depths(ad, q->nr_requests);

	/* per-level depths can go down to one tag per word, so tell sbitmap
	 * the minimum (as 6.6's mq-deadline does) to keep wakeups correct */
	sbitmap_queue_min_shallow_depth(&tags->bitmap_tags, 1);

	/*
	 * fg6: adios_prepare_request() allocates with GFP_ATOMIC and cannot
	 * handle failure, so keep one reserved element per scheduler tag that
	 * exists: then the pool can never run dry. Use the allocated tags, not
	 * the current depth: for shared tags 6.6 resizes the depth only after
	 * this call, so a raised nr_requests is not visible here yet (shared
	 * tags are allocated at MAX_SCHED_RQ: 2048 x 128 B). Per-hctx tags
	 * need one set per hardware queue. Grow only; this context may sleep,
	 * but runs with this queue frozen (elevator switch, nr_requests), so
	 * allocate without I/O: reclaim writing back to this device would
	 * wait for the freeze (as the block layer's own GFP_NOIO here).
	 */
	{
		unsigned int need = tags->nr_tags;

		if (!blk_mq_is_shared_tags(q->tag_set->flags))
			need *= q->nr_hw_queues;
		if (need > ad->rq_data_pool->min_nr) {
			unsigned int noio = memalloc_noio_save();
			int err = mempool_resize(ad->rq_data_pool, need);

			memalloc_noio_restore(noio);
			if (err)
				pr_warn("adios: cannot grow the request data pool to %u\n",
					need);
		}
	}
}

/*
 * fg3: a merge grows @rq, so refresh its size and predicted latency.
 * Upstream kept the insert-time values, feeding the latency model wrong
 * sizes and under-predicting merged requests. Safe here: merges only hit
 * requests still in the deadline tree, before they count as in flight.
 */
static void adios_refresh_rq_size(struct adios_data *ad, struct request *rq) {
	struct adios_rq_data *rd = get_rq_data(rq);
	u8 optype = adios_optype(rq);

	rd->block_size = blk_rq_bytes(rq);
	if (unlikely(optype >= ADIOS_LM_OPTYPES)) {
		rd->pred_lat = 0;
		return;
	}
	rd->pred_lat =
		latency_model_predict(&ad->latency_model[optype], rd->block_size);
	if (unlikely(rd->pred_lat > ad->lat_model_latency_limit))
		rd->pred_lat = ad->lat_model_latency_limit;
}

/*
 * fg6: @rq in the deadline tree grew by a merge: refresh its size and
 * prediction, and move it in the tree only if its key changes. Upstream
 * removed and re-added it on every merge, which also sent it to the back
 * of its deadline group.
 */
static void adios_reposition_merged(struct adios_data *ad, struct request *rq) {
	struct adios_rq_data *rd = get_rq_data(rq);
	bool dl_idx = adios_optype_not_read(rq);
	u64 old_key = adios_dl_key(rd);
	u64 deadline;
	bool async;

	adios_refresh_rq_size(ad, rq);
	deadline = adios_rq_deadline(ad, rq, &async);
	if (adios_quantize_dl(deadline) == old_key) {
		rd->deadline = deadline;	/* same key, same place */
		rd->async_tier = async;
		return;
	}
	del_from_dl_tree(ad, dl_idx, rq);	/* found by the old key */
	add_to_dl_tree(ad, dl_idx, rq);
}

// Handle request merging after a merge operation
static void adios_request_merged(struct request_queue *q, struct request *req,
				  enum elv_merge type) {
	struct adios_data *ad = q->elevator->elevator_data;

	if (WARN_ON_ONCE(!get_rq_data(req)->on_dl_tree))
		return;
	/* a front merge moved the start sector */
	if (type == ELEVATOR_FRONT_MERGE && !RB_EMPTY_NODE(&req->rb_node)) {
		elv_rb_del(&ad->sort_tree[rq_data_dir(req)], req);
		elv_rb_add(&ad->sort_tree[rq_data_dir(req)], req);
	}
	adios_reposition_merged(ad, req);
}

// Handle merging of requests after one has been merged into another
static void adios_merged_requests(struct request_queue *q, struct request *req,
				   struct request *next) {
	struct adios_data *ad = q->elevator->elevator_data;
	struct adios_rq_data *rd = get_rq_data(req);
	u8 next_level = get_rq_data(next)->level;
	bool next_sync = get_rq_data(next)->sync;

	lockdep_assert_held(&ad->lock);

	// kill knowledge of next, this one is a goner
	remove_request(ad, next);

	/* @req absorbed @next: refresh its size and deadline position. Only
	 * while it is in the deadline tree; once batched it counts as in
	 * flight and completion must subtract the pred_lat it was added with. */
	if (rd->on_dl_tree) {
		/* fg6: the merged request serves both submitters: keep the
		 * more urgent level. The key still holds the old level's
		 * deadline, so the tree lookup in the resort finds it.
		 * fg9: likewise a synchronous @next makes @req synchronous. */
		bool more_urgent = next_level < rd->level ||
				   (next_sync && !rd->sync);
		bool dl_idx = adios_optype_not_read(req);

		if (more_urgent) {
			del_from_dl_tree(ad, dl_idx, req);
			rd->level = min(rd->level, next_level);
			rd->sync |= next_sync;
			adios_refresh_rq_size(ad, req);
			add_to_dl_tree(ad, dl_idx, req);
		} else {
			adios_reposition_merged(ad, req);
		}
	}
}

/*
 * fg9: do not let a bio somebody waits for join a request that will be
 * dispatched later than a request of its own would: it is better off alone.
 * Asynchronous writes merge regardless.
 */
static bool adios_allow_merge(struct request_queue *q, struct request *rq,
		struct bio *bio) {
	struct adios_data *ad = q->elevator->elevator_data;
	struct adios_rq_data *rd = get_rq_data(rq);

	lockdep_assert_held(&ad->lock);

	if ((bio->bi_opf & REQ_SYNC) && !rd->sync)
		return false;
	return !op_is_sync(bio->bi_opf) || ad->merge_level >= rd->level;
}

// Try to merge a bio into an existing rq before associating it with an rq
static bool adios_bio_merge(struct request_queue *q, struct bio *bio,
		unsigned int nr_segs) {
	unsigned long flags;
	struct adios_data *ad = q->elevator->elevator_data;
	struct request *free = NULL;
	bool ret;
	u8 level;

	/* nothing is queued that a bio could join */
	if (!(atomic_read(&ad->state) &
	      (ADIOS_STATE_DL_0 | ADIOS_STATE_DL_1)))
		return false;

	/* only sync bios check merge_level in adios_allow_merge(); skip
	 * cgroup + QoS lookup for async writes */
	level = op_is_sync(bio->bi_opf) ?
		adios_current_level(ad, bio->bi_ioprio, bio->bi_opf, false) :
		ADIOS_LEVEL_DEFAULT;

	/* fg3: wait for the lock like mq-deadline; a trylock dropped merges
	 * under contention and turned them into extra small requests */
	spin_lock_irqsave(&ad->lock, flags);

	ad->merge_level = level;
	ret = blk_mq_sched_try_merge(q, bio, nr_segs, &free);
	spin_unlock_irqrestore(&ad->lock, flags);

	if (free)
		blk_mq_free_request(free);

	return ret;
}

static bool merge_or_insert_to_dl_tree(struct adios_data *ad,
		struct request *rq, struct request_queue *q, struct list_head *free) {
	if (blk_mq_sched_try_insert_merge(q, rq, free))
		return true;

	bool dl_idx = adios_optype_not_read(rq);
	add_to_dl_tree(ad, dl_idx, rq);

	if (rq_mergeable(rq)) {
		elv_rb_add(&ad->sort_tree[rq_data_dir(rq)], rq);
		elv_rqhash_add(q, rq);
		if (!q->last_merge)
			q->last_merge = rq;
	}

	return false;
}

static void insert_to_prio_queue(struct adios_data *ad,
		struct request *rq, bool pq_idx) {
	struct adios_rq_data *rd = get_rq_data(rq);

	/* We're sure that rd->managed == true */
	union adios_in_flight_rqs ifr = {
		.count          = 1,
		.total_pred_lat = rd->pred_lat,
	};
	atomic64_add(ifr.scalar, &ad->in_flight_rqs.atomic);

	scoped_guard(spinlock_irqsave, &ad->pq_lock) {
		bool was_empty = list_empty(&ad->prio_queue[pq_idx]);
		list_add_tail(&rq->queuelist, &ad->prio_queue[pq_idx]);
		if (was_empty)
			set_adios_state(ad, ADIOS_STATE_PQ, pq_idx, true);
	}
}

/*
 * fg3: queue an urgent synchronous read (level 0-1) for immediate dispatch,
 * skipping the batch queues. The cap in adios_dispatch_request() keeps
 * background I/O moving.
 */
static void insert_to_fg_queue(struct adios_data *ad, struct request *rq) {
	struct adios_rq_data *rd = get_rq_data(rq);
	u8 fg_idx = !!rd->level;
	union adios_in_flight_rqs ifr = {
		.count          = 1,
		.total_pred_lat = rd->pred_lat,
	};

	atomic64_add(ifr.scalar, &ad->in_flight_rqs.atomic);
	scoped_guard(spinlock_irqsave, &ad->pq_lock) {
		/* fg5: one queue per level, see dispatch_from_fg() */
		bool was_empty = list_empty(&ad->fg_queue[fg_idx]);

		list_add_tail(&rq->queuelist, &ad->fg_queue[fg_idx]);
		if (was_empty)
			set_adios_state(ad, ADIOS_STATE_FG, fg_idx, true);
	}
	atomic64_inc(&ad->fg_bypassed);
}

/*
 * fg5: apply the request's I/O priority class, valid from insert on (see
 * adios_prepare_request()), and count the request in level_stats.
 */
static void adios_settle_level(struct adios_data *ad,
			       struct adios_rq_data *rd, struct request *rq) {
	u16 class = IOPRIO_PRIO_CLASS(req_get_ioprio(rq));

	if (class == IOPRIO_CLASS_RT)
		rd->level = 0;
	else if (class == IOPRIO_CLASS_IDLE)
		rd->level = ADIOS_LEVELS - 1;
	atomic64_inc(&ad->level_rqs[rd->level]);

	/*
	 * fg7: mark foreground active from the FINAL level, i.e. with the I/O
	 * priority class applied. Doing this in adios_prepare_request(), before
	 * the class is known, let an RT read from a level-2 cgroup go unnoticed
	 * and an IDLE read from a level-0 cgroup throttle background writes.
	 */
	if (rd->level <= 1 && op_is_sync(rq->cmd_flags) &&
	    !op_is_write(rq->cmd_flags))
		WRITE_ONCE(ad->fg_last_jiffies, jiffies);
}

static void adios_check_models_stable(struct adios_data *ad) {
	bool stable;

	rcu_read_lock();
	stable = rcu_dereference(ad->latency_model[ADIOS_READ].params)->base > 0 &&
		 rcu_dereference(ad->latency_model[ADIOS_WRITE].params)->base > 0;
	rcu_read_unlock();

	if (stable)
		WRITE_ONCE(ad->models_stable, true);
}

/*
 * fg3.4: a request requeued before the driver prepared it (no
 * RQF_DONTPREP) comes back through ->insert_requests(). It is still
 * accounted as in flight from its first insert and its completion will
 * subtract that once, so do not account it again (upstream did, leaking
 * in-flight count and predicted latency). Retry it first, as tier 0.
 */
static void reinsert_requeued(struct adios_data *ad, struct request *rq) {
	scoped_guard(spinlock_irqsave, &ad->pq_lock) {
		bool was_empty = list_empty(&ad->prio_queue[0]);

		list_add(&rq->queuelist, &ad->prio_queue[0]);
		if (was_empty)
			set_adios_state(ad, ADIOS_STATE_PQ, 0, true);
	}
}

// Insert multiple requests into the scheduler
static void adios_insert_requests(struct blk_mq_hw_ctx *hctx,
				   struct list_head *list,
				   blk_insert_t insert_flags) {
	struct request_queue *q = hctx->queue;
	struct adios_data *ad = q->elevator->elevator_data;
	struct request *rq, *next;
	LIST_HEAD(dl_list);
	LIST_HEAD(free);

	/*
	 * Handle requeued, AT_HEAD, fg_bypass, and pre-stability requests
	 * without taking ad->lock (they only need ad->pq_lock), and compute
	 * level/size/pred_lat outside ad->lock. Keeps urgent foreground reads
	 * off the background merge/batch lock.
	 */
	list_for_each_entry_safe(rq, next, list, queuelist) {
		struct adios_rq_data *rd = get_rq_data(rq);

		list_del_init(&rq->queuelist);
		if (unlikely(rd->managed)) {
			reinsert_requeued(ad, rq);
			continue;
		}

		rd->managed = true;
		rd->sync = rq->cmd_flags & REQ_SYNC;
		adios_settle_level(ad, rd, rq);
		adios_refresh_rq_size(ad, rq);

		if (unlikely(!READ_ONCE(ad->models_stable))) {
			insert_to_prio_queue(ad, rq,
					     !(insert_flags & BLK_MQ_INSERT_AT_HEAD));
			adios_check_models_stable(ad);
			continue;
		}

		/* Tier-0: BLK_MQ_INSERT_AT_HEAD Requests */
		if (insert_flags & BLK_MQ_INSERT_AT_HEAD) {
			insert_to_prio_queue(ad, rq, 0);
			continue;
		}

		/*
		 * fg3: the app on screen should not wait behind a filled batch.
		 * Reads are synchronous by nature (op_is_sync() is true for
		 * every read) and usually do not carry REQ_SYNC, so test the
		 * op only.
		 */
		if (READ_ONCE(ad->fg_bypass) && rd->level <= 1 &&
		    adios_optype(rq) == ADIOS_READ) {
			insert_to_fg_queue(ad, rq);
			continue;
		}

		list_add_tail(&rq->queuelist, &dl_list);
	}

	while (!list_empty(&dl_list)) {
		scoped_guard(spinlock_irqsave, &ad->lock) {
			for (int i = 0; i < ADIOS_MAX_INSERTS_PER_LOCK &&
					!list_empty(&dl_list); i++) {
				rq = list_first_entry(&dl_list,
						      struct request, queuelist);
				list_del_init(&rq->queuelist);
				merge_or_insert_to_dl_tree(ad, rq, q, &free);
			}
		}
	}

	blk_mq_free_requests(&free);
}

// Prepare a request before it is inserted into the scheduler
static void adios_prepare_request(struct request *rq) {
	struct adios_data *ad = rq->q->elevator->elevator_data;
	struct adios_rq_data *rd;

	rd = mempool_alloc(ad->rq_data_pool, GFP_ATOMIC);
	/* Only zero hot fields in cache line 0; grp is initialized on tree insert */
	memset(rd, 0, offsetof(struct adios_rq_data, grp));
	rd->rq = rq;
	/* runs in the submitting task's context */
	/*
	 * fg5: 6.6 calls ->prepare_request() before blk_rq_bio_prep() sets
	 * rq->ioprio, so it still holds the priority of whatever used this
	 * request struct before: a normal read could inherit a stale RT
	 * class (level 0), an RT read the previous user's level. Decide the
	 * task and cgroup part here and the I/O priority class on insert,
	 * see adios_settle_level(). (rq->cmd_flags is already the bio's.)
	 */
	rd->level = adios_current_level(ad,
			IOPRIO_PRIO_VALUE(IOPRIO_CLASS_NONE, 0), rq->cmd_flags, true);
	rq->elv.priv[0] = rd;
}

static struct adios_rq_data *get_dl_first_rd(struct adios_data *ad, bool idx) {
	struct rb_root_cached *root = &ad->dl_tree[idx];
	struct rb_node *first = rb_first_cached(root);
	struct dl_group *dl_group = rb_entry(first, struct dl_group, node);

	return list_first_entry(&dl_group->rqs, struct adios_rq_data, dl_node);
}

// Comparison function for sorting requests by block address
static int cmp_rq_pos(void *priv,
		const struct list_head *a, const struct list_head *b) {
	struct request *rq_a = list_entry(a, struct request, queuelist);
	struct request *rq_b = list_entry(b, struct request, queuelist);
	u64 pos_a = blk_rq_pos(rq_a);
	u64 pos_b = blk_rq_pos(rq_b);

	return (int)(pos_a > pos_b) - (int)(pos_a < pos_b);
}

#ifndef list_last_entry_or_null
#define list_last_entry_or_null(ptr, type, member) \
	(!list_empty(ptr) ? list_last_entry(ptr, type, member) : NULL)
#endif

// Update the elevator direction
static void update_elv_direction(struct adios_data *ad) {
	if (!ad->is_rotational)
		return;

	bool page = ad->bq_page;
	struct list_head *q = &ad->batch_queue[page][1];
	if (ad->bq_batch_order[page] < ADIOS_BO_ELEVATOR || list_empty(q)) {
		ad->elv_direction = 0;
		return;
	}

	// Get first and last request positions in the queue
	struct request *rq_a = list_first_entry(q, struct request, queuelist);
	struct request *rq_b = list_last_entry (q, struct request, queuelist);
	u64 pos_a = blk_rq_pos(rq_a);
	u64 pos_b = blk_rq_pos(rq_b);
	u64 avg_rq_pos = (pos_a + pos_b) >> 1;

	ad->elv_direction = !!(ad->head_pos > avg_rq_pos);
}

// Fill the batch queues with requests from the deadline-sorted red-black tree
static bool fill_batch_queues(struct adios_data *ad, u64 tpl) {
	struct adios_rq_data *rd;
	struct request *rq;
	struct list_head *dest_q;
	u8  dest_idx;
	u64 added_lat = 0;
	u32 count = 0;
	u8 optype;
	bool page = !ad->bq_page, dl_idx, bias_idx, update_bias;
	u32 dl_queued;
	u8 bq_batch_order;
	bool stop = false;
	bool has_base[ADIOS_OPTYPES] = {false};
	u32 write_blim = ad->batch_limit[ADIOS_WRITE];

	// Reset batch queue counts for the back page
	memset(&ad->batch_count[page], 0, sizeof(ad->batch_count[page]));

	ad->bq_batch_order[page] =
		bq_batch_order = ad->batch_order;

	rcu_read_lock();
	for (optype = 0; optype < ADIOS_LM_OPTYPES; optype++)
		has_base[optype] =
			!!rcu_dereference(ad->latency_model[optype].params)->base;
	rcu_read_unlock();

	if (READ_ONCE(ad->fg_active_window_jiffies) && adios_fg_active(ad))
		write_blim = min(write_blim, 4U);

	do {
	scoped_guard(spinlock_irqsave, &ad->lock)
	for (int i = 0; i < ADIOS_MAX_DELETES_PER_LOCK; i++) {
		u32 blim;

		dl_queued = eval_adios_state(ad, ADIOS_STATE_DL);
		// Check if there are any requests queued in the deadline tree
		if (!dl_queued) {
			stop = true;
			break;
		}

		// Reads if both queues have requests, otherwise pick the non-empty.
		dl_idx = dl_queued >> 1;

		// Get the first request from the deadline-sorted tree
		rd = get_dl_first_rd(ad, dl_idx);

		bias_idx = ad->dl_bias < 0;
		// If read and write requests are queued, choose one based on bias
		if (dl_queued == 0x3) {
			struct adios_rq_data *trd[2] = {get_dl_first_rd(ad, 0), rd};
			rd = trd[bias_idx];

			update_bias = (trd[bias_idx]->deadline > trd[!bias_idx]->deadline);
		} else
			update_bias = (bias_idx == dl_idx);

		rq = rd->rq;
		optype = adios_optype(rq);

		// Check batch size and total predicted latency
		blim = (optype == ADIOS_WRITE) ? write_blim : ad->batch_limit[optype];
		if (count && (!has_base[optype] ||
				ad->batch_count[page][optype] >= blim ||
				(tpl + added_lat + rd->pred_lat) > ad->global_latency_window)) {
			stop = true;
			break;
		}

		if (update_bias) {
			s64 sign = ((s64)bias_idx << 1) - 1;
			if (unlikely(!rd->pred_lat))
				ad->dl_bias = sign;
			else
				// Adjust the bias based on the predicted latency
				ad->dl_bias += sign * (s64)((rd->pred_lat *
					adios_prio_to_wmult[ad->dl_prio[bias_idx] + 20]) >> 10);
		}

		remove_request(ad, rq);

		// Add request to the corresponding batch queue
		dest_idx = (bq_batch_order == ADIOS_BO_OPTYPE || optype == ADIOS_OTHER)?
			optype : rd->async_tier;
		dest_q = &ad->batch_queue[page][dest_idx];
		list_add_tail(&rq->queuelist, dest_q);
		ad->bq_state[page] |= 1U << dest_idx;
		ad->batch_count[page][optype]++;
		added_lat += rd->pred_lat;
		count++;
	}} while (!stop);

	if (bq_batch_order == ADIOS_BO_ELEVATOR && ad->batch_count[page][1] > 1)
			list_sort(NULL, &ad->batch_queue[page][1], cmp_rq_pos);

	if (count) {
		/* We're sure that every request's rd->managed == true */
		union adios_in_flight_rqs ifr = {
			.count          = count,
			.total_pred_lat = added_lat,
		};
		atomic64_add(ifr.scalar, &ad->in_flight_rqs.atomic);

		set_adios_state(ad, ADIOS_STATE_BQ, page, true);

		for (optype = 0; optype < ADIOS_OPTYPES; optype++)
			if (ad->batch_actual_max_size[optype] < ad->batch_count[page][optype])
				ad->batch_actual_max_size[optype] = ad->batch_count[page][optype];
		if (ad->batch_actual_max_total < count)
			ad->batch_actual_max_total = count;
	}
	return count;
}

// Flip to the next batch queue page
static void flip_bq_page(struct adios_data *ad) {
	ad->bq_page = !ad->bq_page;
	update_elv_direction(ad);
}

// Pop a request from the specified index (optype or elevator tier)
static inline struct request *pop_bq_request(
		struct adios_data *ad, u8 idx, bool direction) {
	bool page = ad->bq_page;
	struct list_head *q = &ad->batch_queue[page][idx];
	struct request *rq = direction ?
		list_last_entry_or_null (q, struct request, queuelist):
		list_first_entry_or_null(q, struct request, queuelist);
	if (rq) {
		list_del_init(&rq->queuelist);
		if (list_empty(q))
			ad->bq_state[page] &= ~(1U << idx);
	}
	return rq;
}

static struct request *pop_next_bq_request_optype(struct adios_data *ad) {
	u32 bq_state = ad->bq_state[ad->bq_page];
	if (!bq_state) return NULL;

	struct request *rq;
	u32 bq_idx = __builtin_ctz(bq_state);

	// Dispatch based on optype (FIFO within each) or single-queue elevator
	rq = pop_bq_request(ad, bq_idx, false);
	return rq;
}

static struct request *pop_next_bq_request_elevator(struct adios_data *ad) {
	u32 bq_state = ad->bq_state[ad->bq_page];
	if (!bq_state) return NULL;

	struct request *rq;
	u32 bq_idx = __builtin_ctz(bq_state);
	bool direction = (bq_idx == 1) & ad->elv_direction;

	// Tier-2 (sync) is always high priority
	// Tier-3 (async) uses the pre-calculated elevator direction
	rq = pop_bq_request(ad, bq_idx, direction);

	/* If batch queue for the sync requests just became empty */
	if (bq_idx == 0 && rq && !(ad->bq_state[ad->bq_page] & 0x1))
		update_elv_direction(ad);

	return rq;
}

// Returns the state of the batch queue page
static inline bool bq_page_has_rq(u32 bq_state, bool page) {
	return bq_state & (1U << page);
}

// Dispatch a request from the batch queues
static struct request *dispatch_from_bq(struct adios_data *ad) {
	struct request *rq;

	/* fg6: nothing batched and nothing to batch: skip the lock */
	if (!(get_adios_state(ad) &
	      ((0x3U << ADIOS_STATE_DL) | (0x3U << ADIOS_STATE_BQ))))
		return NULL;

	guard(spinlock_irqsave)(&ad->bq_lock);

	u32 state = get_adios_state(ad);
	u32 bq_state = eval_this_adios_state(state, ADIOS_STATE_BQ);
	u32 bq_curr_page_has_rq = bq_page_has_rq(bq_state, ad->bq_page);
	union adios_in_flight_rqs ifr;
	ifr.scalar = atomic64_read(&ad->in_flight_rqs.atomic);
	u64 tpl = ifr.total_pred_lat;

	// Refill the batch queues if the back page is empty, dl_tree has work, and
	// current page is empty or the total ongoing latency is below the threshold
	if (!bq_page_has_rq(bq_state, !ad->bq_page) &&
			(!bq_curr_page_has_rq ||
			 (!tpl || tpl < READ_ONCE(ad->bq_refill_threshold))) &&
			eval_this_adios_state(state, ADIOS_STATE_DL))
		fill_batch_queues(ad, tpl);

	// If current batch queue page is empty, and the other page has work, flip
	if (!bq_curr_page_has_rq &&
			bq_page_has_rq(eval_adios_state(ad, ADIOS_STATE_BQ), !ad->bq_page))
		flip_bq_page(ad);

	// Use the per-page state to decide the dispatch logic, ensuring correctness
	rq = (ad->bq_batch_order[ad->bq_page] == ADIOS_BO_ELEVATOR) ?
		pop_next_bq_request_elevator(ad):
		pop_next_bq_request_optype(ad);

	if (rq) {
		bool page = ad->bq_page;
		bool is_empty = !ad->bq_state[page];
		if (is_empty)
			set_adios_state(ad, ADIOS_STATE_BQ, page, false);
		return rq;
	}

	return NULL;
}

// Dispatch a request from the priority queue
static struct request *dispatch_from_pq(struct adios_data *ad) {
	struct request *rq = NULL;

	/* fg6: usually empty; check without the lock (an insert that races
	 * this runs the hardware queue again) */
	if (!eval_adios_state(ad, ADIOS_STATE_PQ))
		return NULL;

	guard(spinlock_irqsave)(&ad->pq_lock);
	u32 pq_state = eval_adios_state(ad, ADIOS_STATE_PQ);
	/* fg3.4: tier 0 (queue 0) first; upstream's "pq_state >> 1" picked
	 * queue 1 whenever both had requests */
	u8  pq_idx = !(pq_state & 0x1);
	struct list_head *q = &ad->prio_queue[pq_idx];

	if (unlikely(list_empty(q))) return NULL;

	rq = list_first_entry(q, struct request, queuelist);
	list_del_init(&rq->queuelist);
	if (list_empty(q)) {
		set_adios_state(ad, ADIOS_STATE_PQ, pq_idx, false);
		update_elv_direction(ad);
	}
	return rq;
}


// fg5: the time an fg read is due: its start moved by its level's shift
static inline s64 adios_fg_due(struct adios_data *ad, struct request *rq) {
	return (s64)rq->start_time_ns +
		READ_ONCE(ad->level_shift[get_rq_data(rq)->level]);
}

/*
 * fg3: take the most urgent read, if any. fg5: level 0 and 1 reads are in
 * separate FIFOs; the head that is due first goes, with the same level
 * shifts as the deadline tree (defaults: level 0 is 2 ms ahead of level
 * 1). One FIFO for both had the app on screen (0.5% of requests on piano)
 * wait behind every level 1 read (94%).
 */
static struct request *dispatch_from_fg(struct adios_data *ad) {
	struct request *rq = NULL;

	if (!eval_adios_state(ad, ADIOS_STATE_FG))
		return NULL;

	scoped_guard(spinlock_irqsave, &ad->pq_lock) {
		struct request *r0 = list_first_entry_or_null(&ad->fg_queue[0],
					struct request, queuelist);
		struct request *r1 = list_first_entry_or_null(&ad->fg_queue[1],
					struct request, queuelist);
		u8 fg_idx = 0;

		rq = r0;
		if (!r0 || (r1 && adios_fg_due(ad, r1) < adios_fg_due(ad, r0))) {
			rq = r1;
			fg_idx = 1;
		}
		if (rq) {
			list_del_init(&rq->queuelist);
			if (list_empty(&ad->fg_queue[fg_idx]))
				set_adios_state(ad, ADIOS_STATE_FG, fg_idx, false);
		}
	}
	return rq;
}

// Dispatch a request to the hardware queue
static struct request *adios_dispatch_request(struct blk_mq_hw_ctx *hctx) {
	struct adios_data *ad = hctx->queue->elevator->elevator_data;
	struct request *rq;

	rq = dispatch_from_pq(ad);
	if (rq)
		goto found;

	/*
	 * fg3: urgent reads go first, but after fg_bypass_burst of them in a
	 * row one batch request is dispatched, so background I/O cannot
	 * starve. (fg_streak is updated without a lock: concurrent dispatch
	 * can make the cap approximate, never unbounded.)
	 */
	if (READ_ONCE(ad->fg_streak) < READ_ONCE(ad->fg_bypass_burst)) {
		rq = dispatch_from_fg(ad);
		if (rq) {
			WRITE_ONCE(ad->fg_streak, READ_ONCE(ad->fg_streak) + 1);
			goto found;
		}
	}

	rq = dispatch_from_bq(ad);
	if (rq) {
		WRITE_ONCE(ad->fg_streak, 0);
		goto found;
	}

	// Nothing batched: urgent reads need no cap
	rq = dispatch_from_fg(ad);
	if (rq) {
		/* fg6: nothing was waiting, so start a new streak; a streak
		 * left at the cap sent every read through the batch lock */
		WRITE_ONCE(ad->fg_streak, 1);
		goto found;
	}

	return NULL;
found:
	if (ad->is_rotational)
		ad->head_pos = blk_rq_pos(rq) + blk_rq_sectors(rq);

	rq->rq_flags |= RQF_STARTED;
	return rq;
}

// Timer callback function to periodically update latency models
static void update_timer_callback(struct timer_list *t) {
	struct adios_data *ad = from_timer(ad, t, update_timer);

	for (u8 optype = 0; optype < ADIOS_LM_OPTYPES; optype++)
		latency_model_update(ad, &ad->latency_model[optype]);
}

// Handle the completion of a request
static void adios_completed_request(struct request *rq, u64 now) {
	struct adios_data *ad = rq->q->elevator->elevator_data;
	struct adios_rq_data *rd = get_rq_data(rq);
	union adios_in_flight_rqs ifr;
	u8 optype;
	u64 prev, lct, latency;
	u32 weight = 1;

	/*
	 * fg9: never queued here (an empty flush, which arrives as a write):
	 * it moved no data and must not reset last_completed_ns, which made
	 * the next latency sample include time spent behind other requests.
	 */
	if (!rd->managed)
		return;

	union adios_in_flight_rqs ifr_to_sub = {
		.count          = 1,
		.total_pred_lat = rd->pred_lat,
	};
	ifr.scalar = atomic64_sub_return(
		ifr_to_sub.scalar, &ad->in_flight_rqs.atomic);
	optype = adios_optype(rq);

	if (unlikely(optype >= ADIOS_LM_OPTYPES)) {
		// Non-positional commands make the head position unpredictable.
		if (unlikely(ad->is_rotational)) {
			unsigned long flags;

			local_irq_save(flags);
			this_cpu_ptr(ad->pcpu_completion)->last_completed_pos = 0;
			local_irq_restore(flags);
		}
		return;
	}

	/*
	 * fg3: service time = now - max(start, last completion on the device).
	 * Upstream tracks the last completion per CPU, which assumes one CPU
	 * sees all completions of the in-flight requests. Multi-queue UFS
	 * spreads completion IRQs over several CPUs (4 on SM8750), so per-CPU
	 * gaps overestimated latency ~5x (517 us modeled vs 91 us measured).
	 */
	prev = atomic64_xchg(&ad->last_completed_ns, ifr.count ? now : 0);
	lct = max(rq->io_start_time_ns, prev);

	if (!rq->io_start_time_ns || !rd->block_size || unlikely(now < lct))
		return;

	latency = now - lct;

	if (unlikely(ad->is_rotational)) {
		unsigned long flags;
		struct adios_pcpu_completion *pc;
		sector_t current_pos = blk_rq_pos(rq);

		local_irq_save(flags);
		pc = this_cpu_ptr(ad->pcpu_completion);
		if (pc->last_completed_pos > 0) {
			u64 seek_distance = abs(
				(s64)current_pos - (s64)pc->last_completed_pos);
			if (seek_distance)
				weight = 65 - __builtin_clzll(seek_distance);
		}
		pc->last_completed_pos = current_pos + blk_rq_sectors(rq);
		local_irq_restore(flags);
	}

	if (latency > ad->lat_model_latency_limit)
		return;

	latency_model_input(ad, &ad->latency_model[optype],
		rd->block_size, latency, rd->pred_lat, weight);
	timer_reduce(&ad->update_timer, jiffies + msecs_to_jiffies(100));
}

// Clean up after a request is finished
static void adios_finish_request(struct request *rq) {
	struct adios_data *ad = rq->q->elevator->elevator_data;

	if (rq->elv.priv[0]) {
		// Free adios_rq_data back to the memory pool
		mempool_free(get_rq_data(rq), ad->rq_data_pool);
		rq->elv.priv[0] = NULL;
	}
}

// Check if there are any requests available for dispatch
static bool adios_has_work(struct blk_mq_hw_ctx *hctx) {
	struct adios_data *ad = hctx->queue->elevator->elevator_data;

	return atomic_read(&ad->state) != 0;
}

// Initialize the scheduler-specific data for a hardware queue
static int adios_init_hctx(struct blk_mq_hw_ctx *hctx, unsigned int hctx_idx) {
	adios_depth_updated(hctx);
	return 0;
}

static void sideload_latency_model(
		struct latency_model *model, u64 base, u64 slope);

/*
 * fg3.2: starting latency models for non-rotational devices, from this
 * tablet's UFS 4.0 as learned by ADIOS (ns, ns/KiB). Loaded as a single
 * sample each, so real measurements replace them within the first update.
 */
static const u64 default_seed_base[ADIOS_OPTYPES] = {
	[ADIOS_READ]    = 100000,
	[ADIOS_WRITE]   =  50000,
	[ADIOS_DISCARD] = 400000,
};
static const u64 default_seed_slope[ADIOS_OPTYPES] = {
	[ADIOS_READ]    =   2600,
	[ADIOS_WRITE]   =   2500,
	[ADIOS_DISCARD] =   1800,
};

// Initialize the scheduler-specific data when initializing the request queue
static int adios_init_sched(struct request_queue *q, struct elevator_type *e) {
	struct adios_data *ad;
	struct elevator_queue *eq;
	int ret = -ENOMEM;
	u8 optype = 0;

	eq = elevator_alloc(q, e);
	if (!eq) {
		pr_err("adios: Failed to allocate the elevator\n");
		return ret;
	}

	ad = kzalloc_node(sizeof(*ad), GFP_KERNEL, q->node);
	if (!ad) {
		pr_err("adios: Failed to create adios_data\n");
		goto put_eq;
	}

	// Create a memory pool for adios_rq_data
	ad->rq_data_cache = kmem_cache_create("adios_rq_data",
						sizeof(struct adios_rq_data),
						0, SLAB_HWCACHE_ALIGN, NULL);
	if (!ad->rq_data_cache) {
		pr_err("adios: Failed to create rq_data_cache\n");
		goto free_ad;
	}

	ad->rq_data_pool = mempool_create_slab_pool(
						q->nr_requests, ad->rq_data_cache);
	if (!ad->rq_data_pool) {
		pr_err("adios: Failed to create rq_data_pool\n");
		goto destroy_rq_data_cache;
	}


	for (int i = 0; i < ADIOS_PQ_LEVELS; i++)
		INIT_LIST_HEAD(&ad->prio_queue[i]);
	INIT_LIST_HEAD(&ad->fg_queue[0]);
	INIT_LIST_HEAD(&ad->fg_queue[1]);
	atomic64_set(&ad->fg_bypassed, 0);
	atomic64_set(&ad->last_completed_ns, 0);

	for (u8 i = 0; i < ADIOS_DL_TYPES; i++) {
		ad->dl_tree[i] = RB_ROOT_CACHED;
		ad->dl_prio[i] = default_dl_prio[i];
	}
	ad->dl_bias = 0;

	for (u8 page = 0; page < ADIOS_BQ_PAGES; page++)
		for (optype = 0; optype < ADIOS_OPTYPES; optype++)
			INIT_LIST_HEAD(&ad->batch_queue[page][optype]);

	ad->is_rotational = !blk_queue_nonrot(q);
	if (ad->is_rotational) {
		ad->pcpu_completion = alloc_percpu(struct adios_pcpu_completion);
		if (!ad->pcpu_completion) {
			pr_err("adios: Failed to allocate per-CPU completion data\n");
			goto destroy_rq_data_pool;
		}
	}

	for (optype = 0; optype < ADIOS_LM_OPTYPES; optype++) {
		struct latency_model *model = &ad->latency_model[optype];
		struct latency_model_params *params;

		spin_lock_init(&model->update_lock);
		params = kzalloc(sizeof(*params), GFP_KERNEL);
		if (!params) {
			pr_err("adios: Failed to allocate latency_model_params\n");
			goto free_buckets;
		}
		model->last_update_jiffies = jiffies;
		RCU_INIT_POINTER(model->params, params);

		model->pcpu_buckets = alloc_percpu(struct lm_buckets);
		if (!model->pcpu_buckets) {
			pr_err("adios: Failed to allocate per-CPU buckets\n");
			kfree(params);
			goto free_buckets;
		}

		model->pcpu_snapshot = alloc_percpu(struct lm_buckets);
		if (!model->pcpu_snapshot) {
			pr_err("adios: Failed to allocate per-CPU snapshot\n");
			free_percpu(model->pcpu_buckets);
			kfree(params);
			goto free_buckets;
		}

		model->aggr = kzalloc(sizeof(*model->aggr), GFP_KERNEL);
		if (!model->aggr) {
			pr_err("adios: Failed to allocate aggregation buckets\n");
			free_percpu(model->pcpu_snapshot);
			free_percpu(model->pcpu_buckets);
			kfree(params);
			goto free_buckets;
		}

		model->lm_shrink_at_kreqs  = default_lm_shrink_at_kreqs;
		model->lm_shrink_at_gbytes = default_lm_shrink_at_gbytes;
		model->lm_shrink_resist    = default_lm_shrink_resist;
	}

	for (optype = 0; optype < ADIOS_OPTYPES; optype++) {
		ad->latency_target[optype] = default_latency_target[optype];
		ad->batch_limit[optype] = default_batch_limit[optype];
	}

	eq->elevator_data = ad;

	ad->global_latency_window = (ad->is_rotational)?
		default_global_latency_window_rotational:
		default_global_latency_window;
	ad->bq_refill_below_ratio = default_bq_refill_below_ratio;
	adios_update_bq_refill_threshold(ad);
	for (int i = 0; i < ADIOS_LEVELS; i++) {
		ad->level_shift[i] = (s64)default_level_shift_us[i] * NSEC_PER_USEC;
		ad->level_depth_pct[i] = default_level_depth_pct[i];
		atomic64_set(&ad->level_rqs[i], 0);
	}
	ad->inherit_nice = default_inherit_nice;
	ad->fg_bypass = default_fg_bypass;
	ad->fg_bypass_burst = default_fg_bypass_burst;
	ad->fg_streak = 0;
	ad->fg_active_window_ms = default_fg_active_window_ms;
	ad->fg_active_window_jiffies = default_fg_active_window_ms ?
		msecs_to_jiffies(default_fg_active_window_ms) : 0;
	ad->fg_last_jiffies = jiffies - msecs_to_jiffies(1000);
	ad->async_depth_pct = default_async_depth_pct;	/* before init_hctx */
	adios_update_depths(ad, q->nr_requests);
	ad->xr_get_qos = NULL;		/* looked up on first use */
	spin_lock_init(&ad->xr_lock);
	ad->xr_qi = 1;
	ad->xr_tries = 0;
	ad->xr_next_try = jiffies;
	atomic64_set(&ad->xr_promoted, 0);
	{
		struct adios_level_map *m = adios_parse_level_map(default_level_map);

		/* without a map every task simply lands on the default level */
		RCU_INIT_POINTER(ad->level_map, IS_ERR(m) ? NULL : m);
	}
	ad->lat_model_latency_limit = default_lat_model_latency_limit;
	ad->batch_order = default_batch_order;
	ad->compliance_flags = default_compliance_flags;

	/*
	 * fg3.2: until both the read and write models have a base, ADIOS puts
	 * everything into one FIFO (pre-stability). A model's base is only
	 * learned from requests <= 4 KiB, so right after switching to ADIOS
	 * under large writes (1 MiB dd) it could stay in that FIFO for long:
	 * reads waited behind the writes, 100-500 ms on this tablet. Seed the
	 * models on non-rotational devices and start in the normal mode.
	 */
	if (!ad->is_rotational) {
		for (optype = 0; optype < ADIOS_LM_OPTYPES; optype++)
			if (default_seed_base[optype])
				sideload_latency_model(&ad->latency_model[optype],
						       default_seed_base[optype],
						       default_seed_slope[optype]);
		ad->models_stable = true;
	} else {
		ad->models_stable = false;
	}

	atomic_set(&ad->state, 0);

	spin_lock_init(&ad->lock);
	spin_lock_init(&ad->pq_lock);
	spin_lock_init(&ad->bq_lock);

	timer_setup(&ad->update_timer, update_timer_callback, 0);

	/* We dispatch from request queue wide instead of hw queue */
	blk_queue_flag_set(QUEUE_FLAG_SQ_SCHED, q);

	ad->queue = q;
	blk_stat_enable_accounting(q);

	q->elevator = eq;
	return 0;

free_buckets:
	pr_err("adios: Failed to allocate per-cpu buckets\n");
	while (optype-- > 0) {
		struct latency_model *prev_model = &ad->latency_model[optype];
		kfree(rcu_access_pointer(prev_model->params));
		kfree(prev_model->aggr);
		free_percpu(prev_model->pcpu_snapshot);
		free_percpu(prev_model->pcpu_buckets);
	}
	free_percpu(ad->pcpu_completion);
destroy_rq_data_pool:
	mempool_destroy(ad->rq_data_pool);
destroy_rq_data_cache:
	kmem_cache_destroy(ad->rq_data_cache);
free_ad:
	kfree(ad);
put_eq:
	kobject_put(&eq->kobj);
	return ret;
}

// Clean up and free resources when exiting the scheduler
static void adios_exit_sched(struct elevator_queue *e) {
	struct adios_data *ad = e->elevator_data;

	timer_shutdown_sync(&ad->update_timer);

	for (int i = 0; i < 2; i++)
		WARN_ON_ONCE(!list_empty(&ad->prio_queue[i]));
	WARN_ON_ONCE(!list_empty(&ad->fg_queue[0]));
	WARN_ON_ONCE(!list_empty(&ad->fg_queue[1]));

	for (u8 i = 0; i < ADIOS_LM_OPTYPES; i++) {
		struct latency_model *model = &ad->latency_model[i];
		struct latency_model_params *params = rcu_access_pointer(model->params);

		RCU_INIT_POINTER(model->params, NULL);
		kfree_rcu(params, rcu);

		kfree(model->aggr);
		free_percpu(model->pcpu_snapshot);
		free_percpu(model->pcpu_buckets);
	}

	synchronize_rcu();

	kfree(rcu_access_pointer(ad->level_map));
	if (ad->xr_get_qos)
		symbol_put(get_qos_lvl);	/* drop our ref on xr_qi */
	free_percpu(ad->pcpu_completion);

	mempool_destroy(ad->rq_data_pool);
	kmem_cache_destroy(ad->rq_data_cache);

	blk_stat_disable_accounting(ad->queue);

	kfree(ad);
}

static void sideload_latency_model(
		struct latency_model *model, u64 base, u64 slope) {
	struct latency_model_params *old_params, *new_params;
	unsigned long flags;

	new_params = kzalloc(sizeof(*new_params), GFP_KERNEL);
	if (!new_params)
		return;

	spin_lock_irqsave(&model->update_lock, flags);

	old_params = rcu_dereference_protected(model->params,
			lockdep_is_held(&model->update_lock));

	WRITE_ONCE(model->last_update_jiffies, jiffies);

	// Initialize base and its statistics as a single sample.
	new_params->base = base;
	new_params->small_sum_delay = base;
	new_params->small_count = 1;

	// Initialize slope and its statistics as a single sample.
	new_params->slope = slope;
	new_params->large_sum_delay = slope;
	new_params->large_sum_bsize = 1024; /* Corresponds to 1 KiB */

	lm_reset_pcpu_buckets(model);

	rcu_assign_pointer(model->params, new_params);
	spin_unlock_irqrestore(&model->update_lock, flags);

	kfree_rcu(old_params, rcu);
}

// Define sysfs attributes for operation types
#define SYSFS_OPTYPE_DECL(name, optype) \
static ssize_t adios_lat_model_##name##_show( \
		struct elevator_queue *e, char *page) { \
	struct adios_data *ad = e->elevator_data; \
	struct latency_model *model = &ad->latency_model[optype]; \
	struct latency_model_params *params; \
	ssize_t len = 0; \
	u64 base, slope; \
	rcu_read_lock(); \
	params = rcu_dereference(model->params); \
	base = params->base; \
	slope = params->slope; \
	rcu_read_unlock(); \
	len += sprintf(page,       "base : %llu ns\n", base); \
	len += sprintf(page + len, "slope: %llu ns/KiB\n", slope); \
	return len; \
} \
static ssize_t adios_lat_model_##name##_store( \
		struct elevator_queue *e, const char *page, size_t count) { \
	struct adios_data *ad = e->elevator_data; \
	struct latency_model *model = &ad->latency_model[optype]; \
	u64 base, slope; \
	int ret; \
	ret = sscanf(page, "%llu %llu", &base, &slope); \
	if (ret != 2) \
		return -EINVAL; \
	sideload_latency_model(model, base, slope); \
	return count; \
} \
static ssize_t adios_lat_target_##name##_show( \
		struct elevator_queue *e, char *page) { \
	struct adios_data *ad = e->elevator_data; \
	return sprintf(page, "%llu\n", ad->latency_target[optype]); \
} \
static ssize_t adios_lat_target_##name##_store( \
		struct elevator_queue *e, const char *page, size_t count) { \
	struct adios_data *ad = e->elevator_data; \
	unsigned long nsec; \
	int ret; \
	ret = kstrtoul(page, 10, &nsec); \
	if (ret) \
		return ret; \
	sideload_latency_model(&ad->latency_model[optype], 0, 0); \
	ad->latency_target[optype] = nsec; \
	return count; \
} \
static ssize_t adios_batch_limit_##name##_show( \
		struct elevator_queue *e, char *page) { \
	struct adios_data *ad = e->elevator_data; \
	return sprintf(page, "%u\n", ad->batch_limit[optype]); \
} \
static ssize_t adios_batch_limit_##name##_store( \
		struct elevator_queue *e, const char *page, size_t count) { \
	unsigned long max_batch; \
	int ret; \
	ret = kstrtoul(page, 10, &max_batch); \
	if (ret || max_batch == 0) \
		return -EINVAL; \
	struct adios_data *ad = e->elevator_data; \
	ad->batch_limit[optype] = max_batch; \
	return count; \
}

SYSFS_OPTYPE_DECL(read, ADIOS_READ);
SYSFS_OPTYPE_DECL(write, ADIOS_WRITE);
SYSFS_OPTYPE_DECL(discard, ADIOS_DISCARD);

// Show the maximum batch size actually achieved for each operation type
static ssize_t adios_batch_actual_max_show(
		struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	u32 total_count, read_count, write_count, discard_count;

	total_count = ad->batch_actual_max_total;
	read_count = ad->batch_actual_max_size[ADIOS_READ];
	write_count = ad->batch_actual_max_size[ADIOS_WRITE];
	discard_count = ad->batch_actual_max_size[ADIOS_DISCARD];

	return sprintf(page,
		"Total  : %u\nDiscard: %u\nRead   : %u\nWrite  : %u\n",
		total_count, discard_count, read_count, write_count);
}

#define SYSFS_ULL_DECL(field, min_val, max_val) \
static ssize_t adios_##field##_show( \
		struct elevator_queue *e, char *page) { \
	struct adios_data *ad = e->elevator_data; \
	return sprintf(page, "%llu\n", ad->field); \
} \
static ssize_t adios_##field##_store( \
		struct elevator_queue *e, const char *page, size_t count) { \
	struct adios_data *ad = e->elevator_data; \
	unsigned long val; \
	int ret; \
	ret = kstrtoul(page, 10, &val); \
	if (ret || val < (min_val) || val > (max_val)) \
		return -EINVAL; \
	ad->field = val; \
	return count; \
}

static ssize_t adios_global_latency_window_show(
		struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%llu\n", ad->global_latency_window);
}

static ssize_t adios_global_latency_window_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned long val;

	if (kstrtoul(page, 10, &val))
		return -EINVAL;
	ad->global_latency_window = val;
	adios_update_bq_refill_threshold(ad);
	return count;
}

SYSFS_ULL_DECL(compliance_flags, 0, ULLONG_MAX)

static ssize_t adios_bq_refill_below_ratio_show(
		struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%d\n", ad->bq_refill_below_ratio);
}

static ssize_t adios_bq_refill_below_ratio_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	int val;

	if (kstrtoint(page, 10, &val) || val < 0 || val > 100)
		return -EINVAL;
	ad->bq_refill_below_ratio = val;
	adios_update_bq_refill_threshold(ad);
	return count;
}

#define SYSFS_INT_DECL(field, min_val, max_val) \
static ssize_t adios_##field##_show( \
		struct elevator_queue *e, char *page) { \
	struct adios_data *ad = e->elevator_data; \
	return sprintf(page, "%d\n", ad->field); \
} \
static ssize_t adios_##field##_store( \
		struct elevator_queue *e, const char *page, size_t count) { \
	struct adios_data *ad = e->elevator_data; \
	int val; \
	int ret; \
	ret = kstrtoint(page, 10, &val); \
	if (ret || val < (min_val) || val > (max_val)) \
		return -EINVAL; \
	ad->field = val; \
	return count; \
}

SYSFS_INT_DECL(lat_model_latency_limit, 0, 2*NSEC_PER_SEC)
SYSFS_INT_DECL(batch_order, ADIOS_BO_OPTYPE, !!ad->is_rotational)

// Show the read priority
static ssize_t adios_read_priority_show(
		struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%d\n", ad->dl_prio[0]);
}

// Set the read priority
static ssize_t adios_read_priority_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	int prio;
	int ret;

	ret = kstrtoint(page, 10, &prio);
	if (ret || prio < -20 || prio > 19)
		return -EINVAL;

	guard(spinlock_irqsave)(&ad->lock);
	ad->dl_prio[0] = prio;
	ad->dl_bias = 0;

	return count;
}

// Reset batch queue statistics
static ssize_t adios_reset_bq_stats_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned long val;
	int ret;

	ret = kstrtoul(page, 10, &val);
	if (ret || val != 1)
		return -EINVAL;

	for (u8 i = 0; i < ADIOS_OPTYPES; i++)
		ad->batch_actual_max_size[i] = 0;

	ad->batch_actual_max_total = 0;

	return count;
}

// Reset the latency model parameters or load them from user input
static ssize_t adios_reset_lat_model_store(
		struct elevator_queue *e, const char *page, size_t count)
{
	struct adios_data *ad = e->elevator_data;
	struct latency_model *model;
	int ret;

	/*
	 * Differentiate between two modes based on input format:
	 * 1. "1": Fully reset the model (backward compatibility).
	 * 2. "R_base R_slope W_base W_slope D_base D_slope": Load values.
	 */
	if (!strchr(page, ' ')) {
		// Mode 1: Full reset.
		unsigned long val;

		ret = kstrtoul(page, 10, &val);
		if (ret || val != 1)
			return -EINVAL;

		for (u8 i = 0; i < ADIOS_LM_OPTYPES; i++) {
			model = &ad->latency_model[i];
			sideload_latency_model(model, 0, 0);
		}
	} else {
		// Mode 2: Load initial values for all latency models.
		u64 params[3][2]; /* 0:base, 1:slope for R, W, D */

		ret = sscanf(page, "%llu %llu %llu %llu %llu %llu",
			&params[ADIOS_READ   ][0], &params[ADIOS_READ   ][1],
			&params[ADIOS_WRITE  ][0], &params[ADIOS_WRITE  ][1],
			&params[ADIOS_DISCARD][0], &params[ADIOS_DISCARD][1]);

		if (ret != 6)
			return -EINVAL;

		for (u8 i = ADIOS_READ; i <= ADIOS_DISCARD; i++) {
			model = &ad->latency_model[i];
			sideload_latency_model(model, params[i][0], params[i][1]);
		}
	}
	return count;
}

// Show the ADIOS version
static ssize_t adios_version_show(struct elevator_queue *e, char *page) {
	return sprintf(page, "%s\n", ADIOS_VERSION);
}

// Group name -> level map, "name:level ..." (cpuset and blkio names)
static ssize_t adios_level_map_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	const struct adios_level_map *m;
	ssize_t len = 0;

	rcu_read_lock();
	m = rcu_dereference(ad->level_map);
	for (int i = 0; m && i < m->nr; i++)
		len += scnprintf(page + len, PAGE_SIZE - len, "%s%s:%u",
				 i ? " " : "", m->e[i].name, m->e[i].level);
	rcu_read_unlock();
	len += scnprintf(page + len, PAGE_SIZE - len, "\n");
	return len;
}

static ssize_t adios_level_map_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	struct adios_level_map *new, *old;

	new = adios_parse_level_map(page);
	if (IS_ERR(new))
		return PTR_ERR(new);
	/* elevator sysfs stores are serialized by the elevator's sysfs_lock */
	old = rcu_dereference_protected(ad->level_map, 1);
	rcu_assign_pointer(ad->level_map, new);
	if (old)
		kfree_rcu(old, rcu);
	return count;
}

// Deadline shift per level in microseconds, "l0,l1,l2,l3,l4"
static ssize_t adios_level_shift_us_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	ssize_t len = 0;

	for (int i = 0; i < ADIOS_LEVELS; i++)
		len += sprintf(page + len, "%s%lld", i ? "," : "",
			       READ_ONCE(ad->level_shift[i]) / (s64)NSEC_PER_USEC);
	return len + sprintf(page + len, "\n");
}

static ssize_t adios_level_shift_us_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	int v[ADIOS_LEVELS];

	if (sscanf(page, "%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4])
			!= ADIOS_LEVELS)
		return -EINVAL;
	/* fg3.4: compare the range directly; abs(INT_MIN) is undefined */
	for (int i = 0; i < ADIOS_LEVELS; i++)
		if (v[i] < -ADIOS_LEVEL_SHIFT_MAX_US ||
		    v[i] > ADIOS_LEVEL_SHIFT_MAX_US)
			return -EINVAL;
	for (int i = 0; i < ADIOS_LEVELS; i++)
		WRITE_ONCE(ad->level_shift[i], (s64)v[i] * NSEC_PER_USEC);
	return count;
}

// Share of scheduler tags a level may hold, "l0,l1,l2,l3,l4" (1..100)
static ssize_t adios_level_depth_pct_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	ssize_t len = 0;

	for (int i = 0; i < ADIOS_LEVELS; i++)
		len += sprintf(page + len, "%s%u", i ? "," : "",
			       READ_ONCE(ad->level_depth_pct[i]));
	return len + sprintf(page + len, "\n");
}

static ssize_t adios_level_depth_pct_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned int v[ADIOS_LEVELS];

	if (sscanf(page, "%u,%u,%u,%u,%u", &v[0], &v[1], &v[2], &v[3], &v[4])
			!= ADIOS_LEVELS)
		return -EINVAL;
	for (int i = 0; i < ADIOS_LEVELS; i++)
		if (v[i] < 1 || v[i] > 100)
			return -EINVAL;
	for (int i = 0; i < ADIOS_LEVELS; i++)
		WRITE_ONCE(ad->level_depth_pct[i], v[i]);
	adios_update_depths(ad, ad->queue->nr_requests);
	return count;
}

// Tasks at nice <= inherit_nice count as at least level 1 (-21 = off)
static ssize_t adios_inherit_nice_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%d\n", READ_ONCE(ad->inherit_nice));
}

static ssize_t adios_inherit_nice_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	int nice;

	if (kstrtoint(page, 10, &nice) ||
	    nice < ADIOS_INHERIT_NICE_OFF || nice > MAX_NICE)
		return -EINVAL;
	WRITE_ONCE(ad->inherit_nice, nice);
	return count;
}

// Requests per level since boot or last reset (write anything: reset)
static ssize_t adios_level_stats_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	ssize_t len = 0;

	for (int i = 0; i < ADIOS_LEVELS; i++)
		len += sprintf(page + len, "level %d: %lld\n", i,
			       atomic64_read(&ad->level_rqs[i]));
	len += sprintf(page + len, "bypassed: %lld\n",
		       atomic64_read(&ad->fg_bypassed));
	len += sprintf(page + len, "xr_qi promoted: %lld\n",
		       atomic64_read(&ad->xr_promoted));
	return len;
}

static ssize_t adios_level_stats_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;

	for (int i = 0; i < ADIOS_LEVELS; i++)
		atomic64_set(&ad->level_rqs[i], 0);
	atomic64_set(&ad->fg_bypassed, 0);
	atomic64_set(&ad->xr_promoted, 0);
	return count;
}

// fg3: let level 0-1 sync reads skip the batch queues (0/1)
static ssize_t adios_fg_bypass_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%u\n", READ_ONCE(ad->fg_bypass));
}

static ssize_t adios_fg_bypass_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned int v;

	if (kstrtouint(page, 10, &v) || v > 1)
		return -EINVAL;
	WRITE_ONCE(ad->fg_bypass, v);
	return count;
}

// fg3: bypassed reads in a row before one batch request must go (1..1024)
static ssize_t adios_fg_bypass_burst_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%u\n", READ_ONCE(ad->fg_bypass_burst));
}

static ssize_t adios_fg_bypass_burst_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned int v;

	if (kstrtouint(page, 10, &v) || v < 1 || v > ADIOS_FG_BYPASS_BURST_MAX)
		return -EINVAL;
	WRITE_ONCE(ad->fg_bypass_burst, v);
	return count;
}

static ssize_t adios_fg_active_window_ms_show(
		struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%u\n", READ_ONCE(ad->fg_active_window_ms));
}

static ssize_t adios_fg_active_window_ms_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned int v;

	if (kstrtouint(page, 10, &v) || v > ADIOS_FG_ACTIVE_WINDOW_MAX_MS)
		return -EINVAL;
	WRITE_ONCE(ad->fg_active_window_ms, v);
	WRITE_ONCE(ad->fg_active_window_jiffies, v ? msecs_to_jiffies(v) : 0);
	return count;
}

// fg3.3: share of scheduler tags writes/async may hold (1..100)
static ssize_t adios_async_depth_pct_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%u\n", READ_ONCE(ad->async_depth_pct));
}

static ssize_t adios_async_depth_pct_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned int v;

	if (kstrtouint(page, 10, &v) || v < 1 || v > 100)
		return -EINVAL;
	WRITE_ONCE(ad->async_depth_pct, v);
	adios_update_depths(ad, ad->queue->nr_requests);
	return count;
}

// fg4: use HyperOS xr_qi QoS (0/1). Turning it on retries the lookup.
static ssize_t adios_xr_qi_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;
	return sprintf(page, "%u\n", READ_ONCE(ad->xr_qi));
}

static ssize_t adios_xr_qi_store(
		struct elevator_queue *e, const char *page, size_t count) {
	struct adios_data *ad = e->elevator_data;
	unsigned long flags;
	unsigned int v;

	if (kstrtouint(page, 10, &v) || v > 1)
		return -EINVAL;
	spin_lock_irqsave(&ad->xr_lock, flags);
	if (v && !ad->xr_get_qos) {
		ad->xr_tries = 0;
		ad->xr_next_try = jiffies;
	}
	WRITE_ONCE(ad->xr_qi, v);
	spin_unlock_irqrestore(&ad->xr_lock, flags);
	return count;
}

// fg4: state of the xr_qi link (read-only)
static ssize_t adios_xr_qi_status_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;

	if (!READ_ONCE(ad->xr_qi))
		return sprintf(page, "disabled\n");
	if (READ_ONCE(ad->xr_get_qos))
		return sprintf(page, "active\n");
	if (READ_ONCE(ad->xr_tries) >= ADIOS_XR_TRIES_MAX)
		return sprintf(page, "unavailable (xr_qi not loaded, or get_qos_lvl is not an EXPORT_SYMBOL_GPL)\n");
	return sprintf(page, "searching (%u/%u)\n",
		       READ_ONCE(ad->xr_tries), ADIOS_XR_TRIES_MAX);
}

// fg3.3: resulting tag limit for writes/async (read-only)
static ssize_t adios_async_depth_show(struct elevator_queue *e, char *page) {
	struct adios_data *ad = e->elevator_data;

	return sprintf(page, "%u of %lu\n",
		       READ_ONCE(ad->async_depth), ad->queue->nr_requests);
}

// Define sysfs attributes for dynamic thresholds
#define SHRINK_THRESHOLD_ATTR_RW(name, model_field, min_value, max_value) \
static ssize_t adios_shrink_##name##_store( \
		struct elevator_queue *e, const char *page, size_t count) { \
	struct adios_data *ad = e->elevator_data; \
	unsigned long val; \
	int ret; \
	ret = kstrtoul(page, 10, &val); \
	if (ret || val < min_value || val > max_value) \
		return -EINVAL; \
	for (u8 i = 0; i < ADIOS_LM_OPTYPES; i++) { \
		struct latency_model *model = &ad->latency_model[i]; \
		unsigned long flags; \
		spin_lock_irqsave(&model->update_lock, flags); \
		model->model_field = val; \
		spin_unlock_irqrestore(&model->update_lock, flags); \
	} \
	return count; \
} \
static ssize_t adios_shrink_##name##_show( \
		struct elevator_queue *e, char *page) { \
	struct adios_data *ad = e->elevator_data; \
	u32 val = 0; \
	unsigned long flags; \
	struct latency_model *model = &ad->latency_model[0]; \
	spin_lock_irqsave(&model->update_lock, flags); \
	val = model->model_field; \
	spin_unlock_irqrestore(&model->update_lock, flags); \
	return sprintf(page, "%u\n", val); \
}

SHRINK_THRESHOLD_ATTR_RW(at_kreqs,  lm_shrink_at_kreqs,  1, 100000)
SHRINK_THRESHOLD_ATTR_RW(at_gbytes, lm_shrink_at_gbytes, 1,   1000)
SHRINK_THRESHOLD_ATTR_RW(resist,    lm_shrink_resist,    1,      3)

// Define sysfs attributes
#define AD_ATTR(name, show_func, store_func) \
	__ATTR(name, 0644, show_func, store_func)
#define AD_ATTR_RW(name) \
	__ATTR(name, 0644, adios_##name##_show, adios_##name##_store)
#define AD_ATTR_RO(name) \
	__ATTR(name, 0444, adios_##name##_show, NULL)
#define AD_ATTR_WO(name) \
	__ATTR(name, 0200, NULL, adios_##name##_store)

// Define sysfs attributes for ADIOS scheduler
static struct elv_fs_entry adios_sched_attrs[] = {
	AD_ATTR_RO(batch_actual_max),
	AD_ATTR_RW(bq_refill_below_ratio),
	AD_ATTR_RW(global_latency_window),
	AD_ATTR_RW(lat_model_latency_limit),
	AD_ATTR_RW(batch_order),
	AD_ATTR_RW(compliance_flags),

	AD_ATTR_RW(batch_limit_read),
	AD_ATTR_RW(batch_limit_write),
	AD_ATTR_RW(batch_limit_discard),

	AD_ATTR_RW(lat_model_read),
	AD_ATTR_RW(lat_model_write),
	AD_ATTR_RW(lat_model_discard),

	AD_ATTR_RW(lat_target_read),
	AD_ATTR_RW(lat_target_write),
	AD_ATTR_RW(lat_target_discard),

	AD_ATTR_RW(shrink_at_kreqs),
	AD_ATTR_RW(shrink_at_gbytes),
	AD_ATTR_RW(shrink_resist),

	AD_ATTR_RW(read_priority),

	AD_ATTR_RW(level_map),
	AD_ATTR_RW(level_shift_us),
	AD_ATTR_RW(level_depth_pct),
	AD_ATTR_RW(inherit_nice),
	AD_ATTR_RW(level_stats),
	AD_ATTR_RW(fg_bypass),
	AD_ATTR_RW(fg_bypass_burst),
	AD_ATTR_RW(fg_active_window_ms),
	AD_ATTR_RW(async_depth_pct),
	AD_ATTR_RO(async_depth),
	AD_ATTR_RW(xr_qi),
	AD_ATTR_RO(xr_qi_status),

	AD_ATTR_WO(reset_bq_stats),
	AD_ATTR_WO(reset_lat_model),
	AD_ATTR(adios_version, adios_version_show, NULL),

	__ATTR_NULL
};

// Define the ADIOS scheduler type
static struct elevator_type mq_adios = {
	.ops = {
		.next_request		= elv_rb_latter_request,
		.former_request		= elv_rb_former_request,
		.limit_depth		= adios_limit_depth,
		.depth_updated		= adios_depth_updated,
		.request_merged		= adios_request_merged,
		.requests_merged	= adios_merged_requests,
		.allow_merge		= adios_allow_merge,
		.bio_merge			= adios_bio_merge,
		.insert_requests	= adios_insert_requests,
		.prepare_request	= adios_prepare_request,
		.dispatch_request	= adios_dispatch_request,
		.completed_request	= adios_completed_request,
		.finish_request		= adios_finish_request,
		.has_work			= adios_has_work,
		.init_hctx			= adios_init_hctx,
		.init_sched			= adios_init_sched,
		.exit_sched			= adios_exit_sched,
	},
	.elevator_attrs = adios_sched_attrs,
	.elevator_name = "adios",
	.elevator_owner = THIS_MODULE,
};
MODULE_ALIAS("mq-adios-iosched");

#define ADIOS_PROGNAME "Adaptive Deadline I/O Scheduler"
#define ADIOS_AUTHOR   "Masahito Suzuki"

// Initialize the ADIOS scheduler module
static int __init adios_init(void) {
	printk(KERN_INFO "%s %s by %s\n",
		ADIOS_PROGNAME, ADIOS_VERSION, ADIOS_AUTHOR);
	return elv_register(&mq_adios);
}

// Exit the ADIOS scheduler module
static void __exit adios_exit(void) {
	elv_unregister(&mq_adios);
}

module_init(adios_init);
module_exit(adios_exit);

MODULE_AUTHOR(ADIOS_AUTHOR);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION(ADIOS_PROGNAME);
