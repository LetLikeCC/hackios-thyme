/*
 * The clock speed of the processor cores the kernel runs on, on the Xiaomi Mi 10S (thyme).
 * Boot-arg cpufreq=1 enables the EPSS controller. cpufreq_dvfs=1 enables load-based requests.
 *
 * The boot loader leaves each group of cores at a modest frequency and expects the operating
 * system to ask for more. On this SoC that is one register write: the hardware ("EPSS") has
 * a table of frequencies per group and switches the clock source and the supply voltage by
 * itself when told which row is wanted. Startup probes the available rows, and the runtime
 * governor requests rows based on CPU load within the limit set by the thermal service.
 *
 * Register layout: Linux drivers/cpufreq/qcom-cpufreq-hw.c ("epss" variant).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <os/atomic_private.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/atomic.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <sys/hakios.input.h>
#include <sys/hakios.board.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>

/* EPSS DVFS and startup cap from printlndarling/hakios-thyme c5617f8, APSL 2.0. */
SYSCTL_DECL(_kern_hakios);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void loader_log_putc(char c);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern bool ml_cpu_idle_time(int cpu_id, uint64_t *idle);
extern lck_mtx_t hakios_rsc_lock;
void hakios_cpufreq_touch_boost(void);

/*
 * The loader's log as well: this runs early, and the kernel's own log of a run keeps only its end. With
 * interrupts off -- on the way back to the loader (hakios_ddr_quiesce()) -- the loader's log only: the
 * kernel's console may not be written there, and printf was a panic ("Console I/O from interrupt-disabled
 * context") at the end of every run once the memory vote was taken away on the way back.
 */
static void
tell(const char *format, ...) __printflike(1, 2);

static void
tell(const char *format, ...)
{
	char line[256];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	if (ml_get_interrupts_enabled()) {
		printf("%s", line);
	}
}

#define EPSS_PHYS               hakios_board_addr("epss", 0x18591000UL)    /* three groups ("domains") of 0x1000: small cores, big, biggest */
#define EPSS_DOMAIN_SIZE        0x1000UL
#define EPSS_DOMAINS            3
#define EPSS_FREQ_TABLE         0x100           /* a word per row: [31:30] clock source, [7:0] multiple of 19.2 MHz */
#define EPSS_TABLE_ROWS         40
#define EPSS_CYCLE_COUNTER      0x3c4
#define EPSS_PERF_STATE         0x320           /* the row that is wanted */
#define XO_KHZ                  19200
/*
 * source 0 is the alternate clock (300 MHz in the stock thyme LUT, row 0).
 * On local RAM boots, independent EPSS cycle measurements show hardware holds
 * Silver at row 1 (403.2 MHz) when row 0 is requested; keep ALTERNATE_KHZ at
 * 300000 so raise_domain() matches the stock 17-row policy0 table.
 */
#define ALTERNATE_KHZ           300000          /* source 0: a fixed 300 MHz */

/* How fast a simple loop runs, in thousands of iterations per millisecond. */
static uint32_t
loop_speed(void)
{
	volatile uint64_t sink = 0;
	uint64_t start = mach_absolute_time(), nanos;

	for (uint32_t i = 0; i < 2000000; i++) {
		sink += i;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	return nanos ? (uint32_t)(2000000ULL * 1000 / nanos) : 0;
}

/* The group of the core with that number in its MPIDR (the device tree's "reg": the number is the second field). */
static uint32_t
domain_of(uint32_t phys_id)
{
	uint32_t core = (phys_id >> 8) & 0xff;

	return core < 4 ? 0 : core < 7 ? 1 : 2;
}

/* each group's registers and the highest row of its table, once raised: for the thermal service's caps */
static vm_offset_t epss_base[EPSS_DOMAINS];
static int epss_top[EPSS_DOMAINS] = { -1, -1, -1 };
static int epss_thermal_cap[EPSS_DOMAINS] = { -1, -1, -1 };
static int epss_cur_row[EPSS_DOMAINS] = { -1, -1, -1 };
static uint32_t epss_khz[EPSS_DOMAINS][EPSS_TABLE_ROWS];
#define STARTUP_MIN_KHZ 600000u
#define STARTUP_MAX_KHZ 1200000u
#define STARTUP_DURATION_S 60u
#define STARTUP_RELEASE_MS 500u

static uint32_t epss_startup_max_khz = STARTUP_MAX_KHZ;
static int epss_startup_cap[EPSS_DOMAINS];
static uint64_t epss_startup_deadline;
static uint64_t epss_touch_boost_until;
static bool epss_touch_boosted;
static bool cpufreq_dvfs_active;
static int cpu_dvfs_switches;
static int cpu_touch_boosts;
static bool epss_cycles_ready;

#define TOUCH_BOOST_MS 1500u

static void ddr_update_dynamic(bool want_idle);

/* The DVFS decision and its EPSS write share the thermal cap's lock. */
static LCK_GRP_DECLARE(epss_group, "thyme-epss");
static LCK_MTX_DECLARE(epss_lock, &epss_group);

SYSCTL_INT(_kern_hakios, OID_AUTO, cpu_dvfs_switches,
    CTLFLAG_RD | CTLFLAG_ANYBODY, &cpu_dvfs_switches, 0,
    "Number of runtime SM8250 EPSS CPU DVFS transitions");
SYSCTL_INT(_kern_hakios, OID_AUTO, cpu_touch_boosts,
    CTLFLAG_RD | CTLFLAG_ANYBODY, &cpu_touch_boosts, 0,
    "Number of immediate touch-boost wakeups");

static int
startup_row(uint32_t domain, int top)
{
	while (top > 0 && epss_khz[domain][top] > epss_startup_max_khz) {
		top--;
	}
	return top;
}

static int
startup_released_rows(uint64_t now)
{
	uint64_t elapsed_ns;

	if (now < epss_startup_deadline) {
		return 0;
	}
	absolutetime_to_nanoseconds(now - epss_startup_deadline, &elapsed_ns);
	return (int)MIN(EPSS_TABLE_ROWS, elapsed_ns / (STARTUP_RELEASE_MS * (uint64_t)NSEC_PER_MSEC));
}

/* Keep the thermal cap in force while the startup cap opens one row at a time. */
static int
effective_cap(uint32_t domain, uint64_t now)
{
	const int thermal_cap = epss_thermal_cap[domain];

	if (epss_startup_deadline == 0) {
		return thermal_cap;
	}
	return MIN(thermal_cap, epss_startup_cap[domain] + startup_released_rows(now));
}

static void
raise_domain(uint32_t domain, uint32_t cores)
{
	uint32_t top = 0, top_khz = 0, was;
	vm_offset_t base;

	base = ml_io_map(EPSS_PHYS + domain * EPSS_DOMAIN_SIZE, EPSS_DOMAIN_SIZE);
	for (uint32_t row = 0; row < EPSS_TABLE_ROWS; row++) {
		uint32_t entry = *(volatile uint32_t *)(base + EPSS_FREQ_TABLE + 4 * row);
		uint32_t khz = (entry >> 30) ? XO_KHZ * (entry & 0xff) : ALTERNATE_KHZ;

		if (row > 0 && khz <= top_khz) {
			break;                  /* the table ends by repeating its last row */
		}
		top = row;
		top_khz = khz;
		epss_khz[domain][row] = khz;
	}
	epss_base[domain] = base;
	epss_top[domain] = (int)top;
	if (epss_startup_deadline != 0 && epss_khz[domain][0] > epss_startup_max_khz) {
		tell("cpufreq: group %u has a %u kHz hardware floor above the %u kHz startup ceiling\n",
		    domain, epss_khz[domain][0], epss_startup_max_khz);
	}
	epss_thermal_cap[domain] = (int)top;
	epss_startup_cap[domain] = startup_row(domain, (int)top);
	int target = effective_cap(domain, mach_absolute_time());
	epss_cur_row[domain] = target;
	was = *(volatile uint32_t *)(base + EPSS_PERF_STATE);
	*(volatile uint32_t *)(base + EPSS_PERF_STATE) = (uint32_t)target;
	delay_for_interval(20, NSEC_PER_MSEC);
	tell("cpufreq: group %u (%u of our cores): row %u -> %d of the frequency table, %u MHz\n", domain, cores, was, target,
	    epss_khz[domain][target] / 1000);
}

/*
 * For the thermal service (bsd/dev/hakios.thermal.c): the highest row of a group's table (-1 when the
 * group was not raised -- none of our cores in it, or cpufreq=0), how fast a row is, and a cap: the
 * row the group is to run at, never above its top. One register write, as raising it was; EPSS moves
 * the clock and the voltage by itself.
 */
int
hakios_cpufreq_top(uint32_t domain)
{
	return domain < EPSS_DOMAINS ? epss_top[domain] : -1;
}

uint32_t
hakios_cpufreq_khz(uint32_t domain, int row)
{
	if (domain >= EPSS_DOMAINS || row < 0 || row > epss_top[domain]) {
		return 0;
	}
	return epss_khz[domain][row];
}

static void
epss_set_row_locked(uint32_t domain, int row)
{
	epss_cur_row[domain] = row;
	*(volatile uint32_t *)(epss_base[domain] + EPSS_PERF_STATE) = (uint32_t)row;
	/* Order this device write before a different CPU can request a row. */
	__builtin_arm_dsb(DSB_SY);
}

void
hakios_cpufreq_cap(uint32_t domain, int row)
{
	if (domain >= EPSS_DOMAINS || epss_top[domain] < 0) {
		return;
	}
	if (row < 0) {
		row = 0;
	}
	if (row > epss_top[domain]) {
		row = epss_top[domain];
	}
	lck_mtx_lock(&epss_lock);
	epss_thermal_cap[domain] = row;
	int target = effective_cap(domain, mach_absolute_time());
	if (!cpufreq_dvfs_active || epss_cur_row[domain] > target) {
		epss_set_row_locked(domain, target);
	}
	lck_mtx_unlock(&epss_lock);
}

static int
cpu_dvfs_requested_khz(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	uint32_t khz[EPSS_DOMAINS] = { 0 };

	lck_mtx_lock(&epss_lock);
	for (uint32_t d = 0; d < EPSS_DOMAINS; d++) {
		if (epss_top[d] >= 0) {
			int row = (int)*(volatile uint32_t *)(epss_base[d] + EPSS_PERF_STATE);
			khz[d] = hakios_cpufreq_khz(d, row);
		}
	}
	lck_mtx_unlock(&epss_lock);
	return SYSCTL_OUT(req, khz, sizeof(khz));
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, cpu_dvfs_requested_khz,
    CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, cpu_dvfs_requested_khz,
    "S,epss_khz", "EPSS requested frequency in kHz for the silver, gold and prime domains");

static int
sysctl_cpu_freq_mhz(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	char buf[64];
	uint32_t mhz[EPSS_DOMAINS] = { 0 };

	lck_mtx_lock(&epss_lock);
	for (uint32_t d = 0; d < EPSS_DOMAINS; d++) {
		if (epss_top[d] >= 0 && epss_base[d] != 0) {
			int row = (int)*(volatile uint32_t *)(epss_base[d] + EPSS_PERF_STATE);
			mhz[d] = hakios_cpufreq_khz(d, row) / 1000u;
		}
	}
	lck_mtx_unlock(&epss_lock);
	snprintf(buf, sizeof(buf), "%u/%u/%u", mhz[0], mhz[1], mhz[2]);
	return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, cpu_freq_mhz,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, 0, 0,
    sysctl_cpu_freq_mhz, "A", "Current EPSS frequency in MHz (silver/gold/prime)");

/* Physical core numbering follows the stock thyme DTB, even with a CPU mask. */
struct epss_cycle_sample {
	uint64_t timestamp_ns, idle_ns;
	uint32_t cycles, requested_khz;
};

static int
cpu_epss_cycles(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	static const uint32_t first_core[EPSS_DOMAINS] = { 0, 4, 7 };
	struct epss_cycle_sample samples[8] = { 0 };
	const ml_topology_info_t *topology = ml_get_topology_info();

	if (!os_atomic_load(&epss_cycles_ready, acquire)) {
		return ENXIO;
	}
	lck_mtx_lock(&epss_lock);
	for (unsigned i = 0; i < topology->num_cpus; i++) {
		uint32_t phys_id = topology->cpus[i].phys_id;
		uint32_t core = (phys_id >> 8) & 0xff;
		uint32_t domain = domain_of(phys_id);
		uint64_t idle;

		if (core >= 8 || !epss_base[domain] || !ml_cpu_idle_time(i, &idle)) {
			continue;
		}
		vm_offset_t base = epss_base[domain];
		unsigned offset = EPSS_CYCLE_COUNTER + 4 * (core - first_core[domain] + 1);
		int row = (int)*(volatile uint32_t *)(base + EPSS_PERF_STATE);

		samples[core].cycles = *(volatile uint32_t *)(base + offset);
		absolutetime_to_nanoseconds(mach_absolute_time(), &samples[core].timestamp_ns);
		absolutetime_to_nanoseconds(idle, &samples[core].idle_ns);
		samples[core].requested_khz = hakios_cpufreq_khz(domain, row);
	}
	lck_mtx_unlock(&epss_lock);
	return SYSCTL_OUT(req, samples, sizeof(samples));
}
/* Cycle register and accumulation layout from Xiaomi alioth-r-oss 2fdca387. */
SYSCTL_PROC(_kern_hakios, OID_AUTO, cpu_epss_cycles,
    CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, cpu_epss_cycles,
    "S,epss_cycle_samples", "Physical CPU cycle counters, idle time and requested frequency");

static int
cpufreq_idle_row(__unused uint32_t domain, __unused int cap)
{
	return 0;
}

void
hakios_cpufreq_touch_boost(void)
{
	uint64_t deadline;

	if (!cpufreq_dvfs_active) {
		return;
	}
	clock_interval_to_deadline(TOUCH_BOOST_MS, NSEC_PER_MSEC, &deadline);
	os_atomic_store(&epss_touch_boost_until, deadline, release);
	if (!os_atomic_load(&epss_touch_boosted, acquire)) {
		os_atomic_inc(&cpu_touch_boosts, relaxed);
		thread_wakeup((event_t)&epss_touch_boost_until);
	}
}

struct cpu_idle_sample {
	uint64_t idle;
	bool valid;
};

static bool
sample_cpu_busy(unsigned cpu, struct cpu_idle_sample *previous, uint64_t elapsed, uint32_t *busy_pct)
{
	uint64_t idle = 0;
	bool valid = ml_cpu_idle_time((int)cpu, &idle);
	bool have_delta = valid && previous->valid && idle >= previous->idle && elapsed > 0;
	uint64_t last_idle = previous->idle;

	previous->idle = idle;
	previous->valid = valid;
	if (!have_delta) {
		return false;
	}
	*busy_pct = (uint32_t)(100 * (elapsed - MIN(elapsed, idle - last_idle)) / elapsed);
	return true;
}

static void
cpufreq_dvfs_thread(void *arg __unused, wait_result_t wr __unused)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	struct cpu_idle_sample idle_before[MAX_CPUS] = { 0 };
	uint64_t then = mach_absolute_time();
	uint32_t quiet_ticks[EPSS_DOMAINS] = { 0 };
	uint32_t busy_ticks[EPSS_DOMAINS] = { 0 };
	bool startup_pending = epss_startup_deadline != 0;
	bool startup_releasing = false;
	bool first_released_row[EPSS_DOMAINS] = { false };
	int release_rows = 0;

	for (uint32_t d = 0; d < EPSS_DOMAINS; d++) {
		release_rows = MAX(release_rows, epss_top[d] - epss_startup_cap[d]);
	}
	for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CPUS; i++) {
		idle_before[i].valid = ml_cpu_idle_time((int)i, &idle_before[i].idle);
	}

	for (;;) {
		uint32_t max_busy[EPSS_DOMAINS] = { 0 };
		uint64_t wait_deadline, now, dt, dt_ns = 0;

		clock_interval_to_deadline(200, NSEC_PER_MSEC, &wait_deadline);
		(void)assert_wait_deadline((event_t)&epss_touch_boost_until, THREAD_UNINT, wait_deadline);
		if (!os_atomic_load(&epss_touch_boosted, relaxed) &&
		    mach_absolute_time() < os_atomic_load(&epss_touch_boost_until, acquire)) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}

		now = mach_absolute_time();
		bool touch_boost = now < os_atomic_load(&epss_touch_boost_until, acquire);
		os_atomic_store(&epss_touch_boosted, touch_boost, release);
		dt = now > then ? now - then : 1;
		absolutetime_to_nanoseconds(dt, &dt_ns);
		bool full_tick = dt_ns >= 100ULL * NSEC_PER_MSEC;
		if (full_tick) {
			then = now;
		}
		if (startup_pending && now >= epss_startup_deadline) {
			startup_pending = false;
			startup_releasing = true;
			bzero(busy_ticks, sizeof(busy_ticks));
			bzero(quiet_ticks, sizeof(quiet_ticks));
			tell("cpufreq: startup ceiling releasing one row per %u ms\n", STARTUP_RELEASE_MS);
		}
		if (startup_releasing && startup_released_rows(now) >= release_rows) {
			startup_releasing = false;
			lck_mtx_lock(&epss_lock);
			epss_startup_deadline = 0;
			lck_mtx_unlock(&epss_lock);
			tell("cpufreq: startup ceiling released; ordinary DVFS with thermal limits\n");
		}

		if (full_tick) {
			for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CPUS; i++) {
				uint32_t pct, domain = domain_of(topology->cpus[i].phys_id);

				if (!sample_cpu_busy(i, &idle_before[i], dt, &pct)) {
					continue;
				}
				if (domain < EPSS_DOMAINS && pct > max_busy[domain]) {
					max_busy[domain] = pct;
				}
			}
		}

		bool all_quiet = !touch_boost && !startup_pending && !startup_releasing;
		for (uint32_t d = 0; d < EPSS_DOMAINS; d++) {
			if (epss_top[d] < 0) {
				continue;
			}

			lck_mtx_lock(&epss_lock);
			const int cap = effective_cap(d, now);
			const int idle_r = cpufreq_idle_row(d, cap);
			const int mid_r = idle_r + (cap - idle_r) / 3;
			const int boost_r = idle_r + (cap - idle_r) / 2;
			int target = epss_cur_row[d];

			if (full_tick) {
				/* Thresholds aligned with printlndarling/hakios-thyme 6f7bcfcc. */
				if (max_busy[d] >= 90) {
					quiet_ticks[d] = 0;
					busy_ticks[d]++;
					if (target < mid_r) {
						target = mid_r;
					} else if (busy_ticks[d] >= 6 && target < cap) {
						target = MIN(cap, target + 1);
					}
				} else if (max_busy[d] >= 50) {
					busy_ticks[d] = 0;
					quiet_ticks[d] = 0;
					if (target < mid_r) {
						target = mid_r;
					} else if (target > mid_r) {
						target = MAX(mid_r, target - 1);
					}
				} else if (max_busy[d] < 25) {
					busy_ticks[d] = 0;
					quiet_ticks[d]++;
					if (target > mid_r) {
						target = mid_r;
					} else if (quiet_ticks[d] >= 2) {
						target = idle_r;
					}
				} else {
					busy_ticks[d] = 0;
					quiet_ticks[d] = 0;
					if (target > mid_r) {
						target = mid_r;
					}
				}
			}
			if (touch_boost) {
				quiet_ticks[d] = 0;
				if (target < boost_r) {
					target = boost_r;
				}
			}
			if (quiet_ticks[d] < 2) {
				all_quiet = false;
			}
			if (target > cap) {
				target = cap;
			}
			bool log_transition = false;
			bool log_release = startup_releasing && !first_released_row[d] &&
			    target > epss_startup_cap[d];
			if (log_release) {
				first_released_row[d] = true;
			}
			if (target != epss_cur_row[d]) {
				epss_set_row_locked(d, target);
				log_transition = ++cpu_dvfs_switches <= 12;
			}
			lck_mtx_unlock(&epss_lock);
			if (log_transition || log_release) {
				tell("cpufreq: %s: group %u -> row %d (%u MHz)\n",
				    log_release ? "startup release" : "dvfs", d, target, epss_khz[d][target] / 1000);
			}
		}
		ddr_update_dynamic(all_quiet);
	}
}

/*
 * Boot-arg membench=1: how fast this processor reads, writes and copies memory, in MB a second
 * (32 MB at a time, far more than any cache): what the memory's clock allows a processor, which
 * nobody here asks to be raised.
 */
static void
memory_bench(void)
{
	const vm_size_t size = 32u << 20;
	vm_offset_t a = 0, b = 0;
	uint64_t began, ns[3] = { 0, 0, 0 };
	volatile uint64_t sum = 0;

	if (kmem_alloc(kernel_map, &a, size, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_DIAG) != KERN_SUCCESS ||
	    kmem_alloc(kernel_map, &b, size, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_DIAG) != KERN_SUCCESS) {
		printf("membench: no memory\n");
		return;
	}
	memset((void *)a, 1, size);
	memset((void *)b, 2, size);
	for (int round = 0; round < 4; round++) {
		uint64_t t;

		began = mach_absolute_time();
		memset((void *)a, round, size);
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
		ns[0] += t;
		began = mach_absolute_time();
		for (const uint64_t *p = (const uint64_t *)b, *end = (const uint64_t *)(b + size); p < end; p += 8) {
			sum += p[0] + p[1] + p[2] + p[3] + p[4] + p[5] + p[6] + p[7];
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
		ns[1] += t;
		began = mach_absolute_time();
		memcpy((void *)b, (const void *)a, size);
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
		ns[2] += t;
	}
	tell("membench: on core %llu: writing %llu MB/s, reading %llu MB/s, copying %llu MB/s\n",
	    (__builtin_arm_rsr64("MPIDR_EL1") >> 8) & 0xff, 4ull * (size >> 20) * 1000000000ull / ns[0],
	    4ull * (size >> 20) * 1000000000ull / ns[1], 4ull * (size >> 20) * 1000000000ull / ns[2]);
	kmem_free(kernel_map, a, size);
	kmem_free(kernel_map, b, size);
}

/*
 * Boot-arg membench=2: the same on every core of ours at once (a thread each, started together, 16 MB
 * at a time), 2 s after this starts, so that all the cores are up: the sum of what they get is what
 * the memory gives at the clock it has been left at.
 */
#define BENCH_THREADS   8
static struct {
	volatile uint32_t ready, go, done;
	uint64_t ns[BENCH_THREADS][3];
	uint32_t core[BENCH_THREADS];
} bench;

static void
bench_thread(void *arg, wait_result_t wr __unused)
{
	const vm_size_t size = 16u << 20;
	uintptr_t index = (uintptr_t)arg;
	vm_offset_t a = 0, b = 0;
	volatile uint64_t sum = 0;

	if (kmem_alloc(kernel_map, &a, size, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_DIAG) != KERN_SUCCESS ||
	    kmem_alloc(kernel_map, &b, size, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_DIAG) != KERN_SUCCESS) {
		os_atomic_inc(&bench.ready, relaxed);
		os_atomic_inc(&bench.done, relaxed);
		return;
	}
	memset((void *)a, 1, size);
	memset((void *)b, 2, size);
	os_atomic_inc(&bench.ready, relaxed);
	while (!os_atomic_load(&bench.go, acquire)) {
	}
	bench.core[index] = (uint32_t)(__builtin_arm_rsr64("MPIDR_EL1") >> 8) & 0xff;
	for (int round = 0; round < 4; round++) {
		uint64_t began, t;

		began = mach_absolute_time();
		memset((void *)a, round, size);
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
		bench.ns[index][0] += t;
		began = mach_absolute_time();
		for (const uint64_t *p = (const uint64_t *)b, *end = (const uint64_t *)(b + size); p < end; p += 8) {
			sum += p[0] + p[1] + p[2] + p[3] + p[4] + p[5] + p[6] + p[7];
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
		bench.ns[index][1] += t;
		began = mach_absolute_time();
		memcpy((void *)b, (const void *)a, size);
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
		bench.ns[index][2] += t;
	}
	os_atomic_inc(&bench.done, release);
	kmem_free(kernel_map, a, size);
	kmem_free(kernel_map, b, size);
}

static void
bench_all(void *arg __unused, wait_result_t wr __unused)
{
	const uint32_t threads = MIN(ml_get_topology_info()->num_cpus, BENCH_THREADS);
	const uint64_t mb = 4 * 16;                     /* per thread and test */
	uint64_t total[3] = { 0, 0, 0 };

	delay_for_interval(2000, NSEC_PER_MSEC);
	for (uintptr_t i = 0; i < threads; i++) {
		thread_t thread;

		if (kernel_thread_start(bench_thread, (void *)i, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		} else {
			os_atomic_inc(&bench.ready, relaxed);
			os_atomic_inc(&bench.done, relaxed);
		}
	}
	while (os_atomic_load(&bench.ready, relaxed) < threads) {
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	os_atomic_store(&bench.go, 1, release);
	while (os_atomic_load(&bench.done, acquire) < threads) {
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	for (uint32_t i = 0; i < threads; i++) {
		tell("membench: all at once: core %u: writing %llu MB/s, reading %llu MB/s, copying %llu MB/s\n", bench.core[i],
		    bench.ns[i][0] ? mb * 1000000000ull / bench.ns[i][0] : 0, bench.ns[i][1] ? mb * 1000000000ull / bench.ns[i][1] : 0,
		    bench.ns[i][2] ? mb * 1000000000ull / bench.ns[i][2] : 0);
		for (int k = 0; k < 3; k++) {
			total[k] += bench.ns[i][k] ? mb * 1000000000ull / bench.ns[i][k] : 0;
		}
	}
	tell("membench: all %u at once, together: writing %llu MB/s, reading %llu MB/s, copying %llu MB/s\n", threads, total[0],
	    total[1], total[2]);
}

/*
 * Boot-arg cpuload=MS: every MS milliseconds, how busy each of our cores was meanwhile, in
 * percent, to the loader's log (tools/frames.py shows it per gesture):
 *   tl: u at US 7:NN 6:NN ... 1:NN      the core's number (as in its MPIDR), then its share
 * of the time it was not idle (interrupts included).
 */
static uint32_t load_every_ms;

static void
load_thread(void *arg __unused, wait_result_t wr __unused)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	struct cpu_idle_sample idle_before[MAX_CPUS] = { 0 };
	uint64_t then = mach_absolute_time();

	for (;;) {
		char line[192];
		int at;
		uint64_t now, us;

		delay_for_interval(load_every_ms, NSEC_PER_MSEC);
		now = mach_absolute_time();
		absolutetime_to_nanoseconds(now, &us);
		at = snprintf(line, sizeof(line), "tl: u at %llu", us / 1000);
		for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CPUS; i++) {
			uint32_t pct;

			if (!sample_cpu_busy(i, &idle_before[i], now - then, &pct)) {
				continue;
			}
			if (at < (int)sizeof(line) - 12) {
				at += snprintf(line + at, sizeof(line) - at, " %u:%u", (topology->cpus[i].phys_id >> 8) & 0xff, pct);
			}
		}
		then = now;
		hakios_tl("%s\n", line);
	}
}

static void
load_start(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("cpuload", &load_every_ms, sizeof(load_every_ms)) || load_every_ms == 0) {
		return;
	}
	if (kernel_thread_start(load_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/*
 * Boot-arg ddr=1: the memory's bus clock managers ("BCM") in the command database the boot loader
 * left, with what is needed to vote for bandwidth on them -- only read. (membench=2 says the cores
 * together get no more from memory than one alone: 12 GB/s; nobody here votes for more.)
 */
#define CMD_DB_PHYS             hakios_board_addr("cmd_db", 0x80860000UL)
#define CMD_DB_SIZE             0x20000UL
#define CMD_DB_BCM              5               /* the kind of resource in a slave's id: bus clock managers */

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};
struct cmd_db_bcm {                             /* a BCM's auxiliary data (Linux: struct bcm_db) */
	uint32_t unit;
	uint16_t width;
	uint8_t vcd, reserved;
};

/* (the same condition as the cores' clocks: the addresses are this phone's) */
static bool
cpufreq_wanted(void)
{
	uint32_t on = 0;

	return PE_parse_boot_argn("cpufreq", &on, sizeof(on)) && on != 0;
}

static void
ddr_look(void)
{
	/* (memory, not registers: mapped so that reads of any size and alignment are allowed) */
	const struct cmd_db_header *db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);

	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		tell("ddr: no command database\n");
		return;
	}
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id != CMD_DB_BCM || slave->header_offset >= CMD_DB_SIZE - 0x1000 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			struct cmd_db_bcm aux = { 0 };
			char name[9] = { 0 };

			memcpy(name, entry[i].id, 8);
			if (entry[i].length >= sizeof(aux) && slave->data_offset + entry[i].offset + sizeof(aux) < CMD_DB_SIZE - 0x40) {
				memcpy(&aux, db->data + slave->data_offset + entry[i].offset, sizeof(aux));
			}
			tell("ddr: BCM %-8s at %#x: unit %u, width %u, vcd %u (aux %u bytes)\n", name, entry[i].address, aux.unit,
			    aux.width, aux.vcd, entry[i].length);
		}
	}
}

/*
 * ... and what the boot loader's firmware left in the application processor's RPMh command slots
 * ("DRV 2"; Linux: rpmh-rsc.c): 2 active, 3 sleep, 3 wake slot sets and a control one, of 16 commands
 * each (sc7280's qcom,tcs-config): every command with an address, and which of them go to the BCMs
 * above -- the bandwidth it asked for, and that is in force whenever the processors are awake.
 */
#define RSC_PHYS                hakios_board_addr("rsc", 0x18220000UL)
#define RSC_SIZE                0x10000UL
#define RSC_TCS(n, reg)         (0xd00 + 0x2a0 * (n) + (reg))
#define RSC_TCS_COUNT           9
#define RSC_CMDS                16

static void
ddr_slots(void)
{
	vm_offset_t rsc = ml_io_map(RSC_PHYS, RSC_SIZE);

	for (unsigned t = 0; t < RSC_TCS_COUNT; t++) {
		uint32_t enabled = *(volatile uint32_t *)(rsc + RSC_TCS(t, 0x1c));

		for (unsigned c = 0; c < RSC_CMDS; c++) {
			uint32_t msgid = *(volatile uint32_t *)(rsc + RSC_TCS(t, 0x30 + 20 * c));
			uint32_t address = *(volatile uint32_t *)(rsc + RSC_TCS(t, 0x34 + 20 * c));
			uint32_t data = *(volatile uint32_t *)(rsc + RSC_TCS(t, 0x38 + 20 * c));

			if (address == 0 && data == 0) {
				continue;
			}
			tell("ddr: slot set %u (%s) command %u%s: message %#x, address %#x, data %#x%s\n", t,
			    t < 2 ? "active" : t < 5 ? "sleep" : t < 8 ? "wake" : "control", c, enabled & (1u << c) ? " (on)" : "",
			    msgid, address, data, (address >> 16 & 0xf) == CMD_DB_BCM ? " <- a BCM" : "");
		}
	}
}

/*
 * The memory's bandwidth (on by default; boot-arg ddr=0: not): a vote through RPMh -- the most there
 * is -- on the bus clock managers of the memory controller (MC0: the memory's clock) and of the
 * shared hub in front of it with the system cache (SH0), as Linux's interconnect driver casts for
 * a busy GPU (icc-bcm-voter.c: a BCM command is commit, valid, the average and the peak, 14 bits each,
 * in the BCM's units; the BCM takes the highest of its levels the vote reaches), and the memory kept
 * on for this processor (ACV, bit 3, which the boot loader's firmware had set already, the same).
 * All cores together got 12.4 GB/s writing without it (membench=2: what one core gets alone), 14.8
 * with it; frames over 16.7 ms 28% instead of 34-36%. ddr_vote=N: N instead of the most (16383).
 * When the kernel goes back to the loader (hakios_ddr_quiesce(), on every way back, a panic's too)
 * the vote goes down to ddr_rest=N (default 1024). What the firmware had voted cannot be read back,
 * but what the cores get from memory can be measured (membench=2, writing): with any vote from 4
 * to 4096 12.0 to 12.4 GB/s, as before the first vote (12.4); with the most, 15.4; with none at all
 * ("no request", valid clear: what Linux sends for nothing) 0.2 -- the memory at its floor, and the
 * loader's USB transfers at 8 MB/s instead of 30. So the firmware had a vote of its own in our name,
 * of that middle range, and one from the middle of it is left.
 */
#define BCM_COMMIT              (1u << 30)
#define BCM_VALID               (1u << 29)
#define BCM_VOTE(x, y)          (BCM_COMMIT | BCM_VALID | ((uint32_t)(x) & 0x3fff) << 14 | ((uint32_t)(y) & 0x3fff))
#define TCS_REG(reg)            (ddr_rsc + 0xd00 + (reg))       /* command slot set 0, an "active" one */
#define BCM_ACV_APPS            8
#define DDR_REST                1024            /* the vote left for the loader (ddr_rest=N); see hakios_ddr_quiesce() */

static vm_offset_t ddr_rsc;
static uint32_t ddr_mc0, ddr_sh0, ddr_acv;
static uint32_t ddr_active_vote, ddr_idle_vote, ddr_cur_vote;
static int ddr_dvfs_switches;
static bool ddr_voted;

SYSCTL_UINT(_kern_hakios, OID_AUTO, ddr_vote,
    CTLFLAG_RD | CTLFLAG_ANYBODY, &ddr_cur_vote, 0,
    "Current RPMh LPDDR5 bandwidth vote");
SYSCTL_INT(_kern_hakios, OID_AUTO, ddr_dvfs_switches,
    CTLFLAG_RD | CTLFLAG_ANYBODY, &ddr_dvfs_switches, 0,
    "Number of runtime RPMh LPDDR5 bandwidth transitions");

static uint32_t
cmd_db_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	char id[8] = { 0 };

	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		return 0;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id != CMD_DB_BCM || slave->header_offset >= CMD_DB_SIZE - 0x1000 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
				return entry[i].address;
			}
		}
	}
	return 0;
}

/* Up to three writes through command slot set 0, and the wait until RPMh has done them (as bsd/dev/hakios.goodix.c) */
static bool
ddr_rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	const bool lock = ml_get_interrupts_enabled() != FALSE;
	uint32_t irq_enable;
	bool done = false;

	if (lock) {
		lck_mtx_lock(&hakios_rsc_lock);
	}
	irq_enable = *(volatile uint32_t *)TCS_REG(0x00);
	for (int i = 0; *(volatile uint32_t *)TCS_REG(0x18) == 0; i++) {
		if (i > 2000) {
			if (lock) {
				lck_mtx_unlock(&hakios_rsc_lock);
			}
			tell("ddr: RPMh: the command slots stay busy\n");
			return false;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	*(volatile uint32_t *)TCS_REG(0x14) &= ~(1u << 24);
	*(volatile uint32_t *)TCS_REG(0x14) &= ~(1u << 16);
	*(volatile uint32_t *)TCS_REG(0x08) = 1;
	for (unsigned i = 0; i < count; i++) {
		*(volatile uint32_t *)TCS_REG(0x30 + 20 * i) = 0x10008 | 0x100;        /* a 4-byte write, with a response */
		*(volatile uint32_t *)TCS_REG(0x34 + 20 * i) = address[i];
		*(volatile uint32_t *)TCS_REG(0x38 + 20 * i) = data[i];
	}
	*(volatile uint32_t *)TCS_REG(0x10) = (1u << count) - 1;
	*(volatile uint32_t *)TCS_REG(0x1c) = (1u << count) - 1;
	*(volatile uint32_t *)TCS_REG(0x00) = irq_enable | 1;
	*(volatile uint32_t *)TCS_REG(0x14) = 1u << 16;
	*(volatile uint32_t *)TCS_REG(0x14) = 1u << 16 | 1u << 24;
	for (int i = 0; i < 2000 && !done; i++) {
		done = (*(volatile uint32_t *)TCS_REG(0x04) & 1) != 0;
		if (!done) {
			delay_for_interval(100, NSEC_PER_USEC);
		}
	}
	*(volatile uint32_t *)TCS_REG(0x14) &= ~(1u << 24);
	*(volatile uint32_t *)TCS_REG(0x14) &= ~(1u << 16);
	*(volatile uint32_t *)TCS_REG(0x1c) = 0;
	*(volatile uint32_t *)TCS_REG(0x10) = 0;
	*(volatile uint32_t *)TCS_REG(0x08) = 1;
	*(volatile uint32_t *)TCS_REG(0x00) = irq_enable;
	if (lock) {
		lck_mtx_unlock(&hakios_rsc_lock);
	}
	if (!done) {
		tell("ddr: RPMh: no answer to the vote\n");
	}
	return done;
}

static bool
ddr_vote(uint32_t vote)
{
	uint32_t address[3] = { ddr_mc0, ddr_sh0, ddr_acv };
	uint32_t data[3] = { BCM_VOTE(vote, vote), BCM_VOTE(vote, vote), BCM_VOTE(0, BCM_ACV_APPS) };

	return ddr_rpmh_write(address, data, 3);
}

static void
ddr_update_dynamic(bool want_idle)
{
	uint32_t want;

	if (!ddr_voted || ddr_active_vote == 0 || ddr_idle_vote == 0) {
		return;
	}
	want = want_idle ? ddr_idle_vote : ddr_active_vote;
	if (want == ddr_cur_vote) {
		return;
	}
	if (ddr_vote(want)) {
		uint32_t prev = ddr_cur_vote;
		ddr_cur_vote = want;
		if (++ddr_dvfs_switches <= 16) {
			tell("ddr: dynamic bandwidth vote %u -> %u (%s)\n",
			    prev, want, want_idle ? "idle" : "active");
		}
	}
}

static void
ddr_raise(void)
{
	uint32_t vote = 0x3fff;
	uint32_t idle_vote = DDR_REST;

	PE_parse_boot_argn("ddr_vote", &vote, sizeof(vote));
	PE_parse_boot_argn("ddr_idle", &idle_vote, sizeof(idle_vote));
	ddr_mc0 = cmd_db_address("MC0");
	ddr_sh0 = cmd_db_address("SH0");
	ddr_acv = cmd_db_address("ACV");
	if (ddr_mc0 == 0 || ddr_sh0 == 0 || ddr_acv == 0 || vote == 0 || vote > 0x3fff) {
		tell("ddr: no vote (MC0 %#x, SH0 %#x, ACV %#x, vote %u)\n", ddr_mc0, ddr_sh0, ddr_acv, vote);
		return;
	}
	if (idle_vote == 0 || idle_vote > vote) {
		idle_vote = MIN((uint32_t)DDR_REST, vote);
	}
	ddr_rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	ddr_voted = ddr_vote(vote);
	if (ddr_voted) {
		ddr_active_vote = vote;
		ddr_idle_vote = idle_vote;
		ddr_cur_vote = vote;
	}
	tell("ddr: memory bandwidth vote %u (idle %u) on MC0 (%#x) and SH0 (%#x)%s\n",
	    vote, idle_vote, ddr_mc0, ddr_sh0, ddr_voted ? "" : ": FAILED");
}

/* On the way back to the loader (osfmk/arm64/loader_return.c: loader_return(), whatever the reason; the other processors are stopped) */
extern void hakios_display_quiesce(void);
void hakios_ddr_quiesce(void);

void
hakios_ddr_quiesce(void)
{
	uint32_t address[2] = { ddr_mc0, ddr_sh0 };
	uint32_t rest = DDR_REST, data[2];
	bool done;

	hakios_display_quiesce();
	if (!ddr_voted) {
		return;
	}
	ddr_voted = false;
	PE_parse_boot_argn("ddr_rest", &rest, sizeof(rest));
	rest = MIN(rest, 0x3fff);
	data[0] = data[1] = rest != 0 ? BCM_VOTE(rest, rest) : BCM_COMMIT;     /* 0: no request */
	done = ddr_rpmh_write(address, data, 2);
	tell("ddr: memory bandwidth vote %u for the loader: %s\n", rest, done ? "done" : "FAILED");
}

void
hakios_cpufreq_init(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t enabled = 0, membench = 0, cores[EPSS_DOMAINS] = { 0 }, before, here;
	uint32_t dvfs = 0, startup = 0;

	load_start();
	enabled = 2;
	PE_parse_boot_argn("ddr", &enabled, sizeof(enabled));
	if (enabled == 1) {
		ddr_look();
		ddr_slots();
	} else if (enabled == 2 && cpufreq_wanted()) {
		ddr_raise();
	}
	enabled = 0;
	if (!PE_parse_boot_argn("cpufreq", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	for (unsigned int i = 0; i < topology->num_cpus; i++) {
		cores[domain_of(topology->cpus[i].phys_id)]++;
	}
	PE_parse_boot_argn("cpufreq_dvfs", &dvfs, sizeof(dvfs));
	if (dvfs != 0 && PE_parse_boot_argn("cpufreq_startup", &startup, sizeof(startup)) && startup != 0 && startup <= 600) {
		uint32_t seconds = startup == 1 ? STARTUP_DURATION_S : startup;

		uint32_t khz;
		if (PE_parse_boot_argn("cpufreq_startup_khz", &khz, sizeof(khz)) &&
		    khz >= STARTUP_MIN_KHZ && khz <= STARTUP_MAX_KHZ) {
			epss_startup_max_khz = khz;
		}
		clock_interval_to_deadline(seconds, NSEC_PER_SEC, &epss_startup_deadline);
		tell("cpufreq: startup ceiling %u MHz for %u s\n", epss_startup_max_khz / 1000, seconds);
	}
	/* (whichever core this thread happens to be on, and stays on or not: it only goes to the log) */
	here = (uint32_t)(__builtin_arm_rsr64("MPIDR_EL1") >> 8) & 0xff;
	before = loop_speed();
	for (uint32_t domain = 0; domain < EPSS_DOMAINS; domain++) {
		if (cores[domain] != 0) {
			raise_domain(domain, cores[domain]);
		}
	}
	uint32_t cycles = 0;
	DTEntry chosen;
	const void *board;
	unsigned size;
	if (PE_parse_boot_argn("cpufreq_cycles", &cycles, sizeof(cycles)) && cycles == 1 &&
	    SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess &&
	    SecureDTGetProperty(chosen, "hakios-board", &board, &size) == kSuccess &&
	    size == sizeof("thyme") && memcmp(board, "thyme", size) == 0) {
		os_atomic_store(&epss_cycles_ready, true, release);
	}
	printf("cpufreq: on core %u a loop ran at %u, now at %u\n", here, before, loop_speed());
	if (dvfs != 0) {
		thread_t dvfs_thread;

		cpufreq_dvfs_active = true;
		if (kernel_thread_start(cpufreq_dvfs_thread, NULL, &dvfs_thread) == KERN_SUCCESS) {
			thread_deallocate(dvfs_thread);
		} else {
			cpufreq_dvfs_active = false;
			if (epss_startup_deadline != 0) {
				epss_startup_deadline = UINT64_MAX;
			}
			tell("cpufreq: DVFS worker unavailable; retaining the startup ceiling if set\n");
		}
	}
	/* membench has its own variable: when the boot-arg is absent, the cpufreq value (2 means on) must not start the benchmark */
	/* membench=1: run the memory benchmark after CPU probing (2 runs it on a background thread) */
	PE_parse_boot_argn("membench", &membench, sizeof(membench));
	if (membench == 1) {
		memory_bench();
	} else if (membench == 2) {
		thread_t thread;

		if (kernel_thread_start(bench_all, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
	}
}
