/*
 * The sensor DSP (SLPI) of the Xiaomi Mi 10S (thyme, SM8250), started, and the link with it:
 * the first step of the sensors.
 *
 * The accelerometer, gyroscope, ambient-light and proximity sensors are not on the application
 * processor's I2C buses. They are behind the SLPI -- Qualcomm's Sensor Low Power Island, a
 * Hexagon of its own -- which stays in reset until somebody loads it. The phone's signed image,
 * slpi.mdt and slpi.b00 to slpi.b20 from /vendor/firmware_mnt/image of its Android (~7.8 MB),
 * goes into the 0x2f00000-byte carveout at 0x8e800000, TrustZone authenticates and starts it,
 * and from there everything is conversation through the shared memory: SMP2P for "up", "given
 * up", "stopped"; GLINK for channels; QRTR on the channel "IPCRTR" for the services the DSP
 * offers, among them the SNS client the sensor protocol uses.
 *
 * This file is a copy of the audio DSP's bring-up (devices/thyme/drivers/audio/
 * hakios.thyme_adsp.c) with the SLPI's numbers:
 *   - processor 3 in the shared memory (dt: qcom,smp2p-dsps, qcom,glink/dsps); its SMP2P items
 *     481 (its) and 430 (ours), its last words in item 424; GLINK's three items in our partition
 *     with it (descriptor 478, our queue 479, its 480)
 *   - its doorbells are IPCC client 4: signal 0 GLINK, signal 2 SMP2P
 *   - TrustZone knows it as image 12 (dt: qcom,pas-id = 0x0c); its memory is 0x8e800000, 47 MB
 *     (dt: pil_slpi_region@8e800000)
 *   - the always-on processor is told of it as "slpi"
 *
 * Boot-arg slpi_step=N performs steps 1 to N and stops; slpi=1 is all of them, on a thread beside
 * the system's start, and leaves the DSP up. slpi_keep=1 keeps it up when the steps end;
 * slpi_wait=S, slpi_listen=S, slpi_pause=MS and slpi_new=K are the audio DSP's knobs with the
 * same meanings. What is started is stopped on the way back to the loader.
 *
 * Steps 1-8 are the boot; step 9 takes up GLINK (the IPCRTR channel); step 10 listens to QRTR
 * and writes down the services the DSP tells of. The sensor protocol (SNS over QMI) is the next
 * layer, above QRTR.
 */

#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <os/atomic_private.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <vm/memory_types.h>
#include <pexpert/pexpert.h>
#include <sys/dirent.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/uio_internal.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/vm_kern.h>
#include <sys/hakios.audio.h>
#include <sys/hakios.input.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern uint64_t kvtophys(vm_offset_t va);
extern void loader_return(void);
extern kern_return_t thread_terminate(thread_t thread);
extern vm_offset_t pe_arm_get_soc_base_phys(void);
extern dev_t mdevlookup(int devid);
extern int mdevgetkernelrange(dev_t dev, vm_offset_t *base, uint64_t *size);

/* What the Wi-Fi's DSP and this one both use (hakios.wifi.c). */
extern lck_mtx_t hakios_aop_mailbox_lock;
extern lck_mtx_t hakios_smem_alloc_lock;
extern lck_mtx_t hakios_rsc_lock;            /* RPMh's sequencer, shared with the other DSP's driver */
extern lck_mtx_t hakios_smmu_lock;           /* the apps SMMU's match registers (hakios.wifi.c) */
extern void *hakios_slpi_dma_alloc(size_t size, uint64_t *physical);
extern void hakios_slpi_dma_free(void *address, size_t size);
extern void *hakios_slpi_heap_alloc(size_t size, uint64_t *physical);
extern void hakios_slpi_heap_free(void *address, size_t size);

static LCK_GRP_DECLARE(slpi_lock_group, "hakios-slpi");

#define STEPS                   10
#define HAKIOS_SOC_BASE        0x00400000ul    /* where the loader says the phone's peripherals begin */

static uint32_t last_step, pause_ms = 2200, listen_seconds = 3;
static uint32_t slpi_delay;              /* boot-arg slpi_delay: seconds to let the system start before the steps */
static uint32_t step;                   /* the one being performed */
static uint32_t new_from;               /* the first of the steps that have not been seen to work: they wait */
static char last_write[96] = "nothing written";
static bool leaving;                    /* on the way back to the loader after a panic: no lock is taken, nothing sleeps */

/*
 * Every line goes to the log the loader reads from another core as well (as in hakios.wifi.c);
 * with slpi=1 only the few that say how it went (tell()), the rest to the kernel's own log.
 */
extern void loader_log_putc(char c);
extern void hakios_tl(const char *, ...) __printflike(1, 2);

static LCK_MTX_DECLARE(say_lock, &slpi_lock_group);
static bool quiet;

static void
say_line(const char *line, bool aloud)
{
	if (leaving) {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
		return;
	}
	lck_mtx_lock(&say_lock);
	if (!quiet || aloud) {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
	}
	printf("%s", line);
	lck_mtx_unlock(&say_lock);
}

static int say(const char *format, ...) __printflike(1, 2);
static int tell(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	say_line(line, false);
	return length;
}

static int
tell(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	say_line(line, true);
	return length;
}
#define printf say

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static uint64_t
now_us(void)
{
	uint64_t nanoseconds;

	absolutetime_to_nanoseconds(mach_absolute_time(), &nanoseconds);
	return nanoseconds / 1000;
}

/* Until every write to memory so far has been carried out. */
static void
settle(void)
{
	__asm__ volatile ("dsb sy");
}

static bool
option(const char *name)
{
	uint32_t value = 0;

	return PE_parse_boot_argn(name, &value, sizeof(value)) && value != 0;
}

/* ---- register access (as in hakios.wifi.c) ------------------------------------------------------- */

static uint32_t __attribute__((noinline))
rd(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

static void __attribute__((noinline))
wr(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (address) : "memory");
}

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static void
need(struct block *b)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
}

/* Time for the loader to note what has just been said, where it is not yet known to be harmless. */
static void
hold(void)
{
	if (step >= new_from && pause_ms && !leaving) {
		sleep_ms(pause_ms);
	}
}

static void
announce(const char *what)
{
	printf("slpi: step %u: %s\n", step, what);
	hold();
}

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	value = rd(b->base + offset);
	printf("slpi: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	need(b);
	printf("slpi: %u: about to write %s %s at %#x: %#x\n", step, b->name, name, b->phys + offset, value);
	snprintf(last_write, sizeof(last_write), "step %u wrote %#x to %s %s at %#x", step, value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
}

/* ---- the shared memory (hakios.wifi.c, step 1) --------------------------------------------------- */

#define SMEM_PHYS               0x80900000UL
#define SMEM_SIZE               0x00200000u
#define SMEM_US                 0
#define SMEM_SLPI               3               /* dt: qcom,remote-pid of qcom,smp2p-dsps and qcom,glink/dsps */
#define SMEM_GLOBAL             0xfffe
#define SMEM_CANARY             0xa5a5

struct smem_table_entry {
	uint32_t offset, size, flags;
	uint16_t host0, host1;
	uint32_t cacheline, reserved[7];
};
struct smem_table {
	uint8_t magic[4];
	uint32_t version, count, reserved[5];
};
struct smem_partition {
	uint8_t magic[4];
	uint16_t host0, host1;
	uint32_t size, free_uncached, free_cached, reserved[3];
};
struct smem_entry {
	uint16_t canary, item;
	uint32_t size;
	uint16_t padding_data, padding_header;
	uint32_t reserved;
};
struct smem_item {
	uint32_t item, offset, size;
};

/*
 * The DSP's items (dt: qcom,smem of qcom,smp2p-dsps, <443 429>: the item the DSP writes first, then
 * ours -- the Wi-Fi's <617 616> are in the same order; taken the other way round, the DSP made
 * our item its own and never said "up" --, and qcom,smem-id of qcom,lpass@3700000).
 */
#define ITEM_SMP2P_OURS         430
#define ITEM_SMP2P_THEIRS       481
#define ITEM_CRASH_REASON       424
#define ITEM_GLINK_DESCRIPTOR   478
#define ITEM_GLINK_OUR_QUEUE    479
#define ITEM_GLINK_THEIR_QUEUE  480

static const volatile uint8_t *smem;

static bool
smem_peek(uint64_t offset, void *to, uint32_t size)
{
	if (offset > SMEM_SIZE || size > SMEM_SIZE - offset) {
		return false;
	}
	const volatile uint8_t *base = __atomic_load_n(&smem, __ATOMIC_ACQUIRE);
	if (base == NULL) {
		const volatile uint8_t *mapping = (const volatile uint8_t *)ml_io_map_unmappable(
		    SMEM_PHYS, SMEM_SIZE, VM_WIMG_WCOMB);
		if (mapping == NULL) {
			return false;
		}
		if (__atomic_compare_exchange_n(&smem, &base, mapping, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			base = mapping;
		} else {
			ml_io_unmap((vm_offset_t)mapping, SMEM_SIZE);
		}
	}
	for (uint32_t i = 0; i < size; i++) {
		((uint8_t *)to)[i] = base[offset + i];
	}
	return true;
}

static void
smem_poke(uint32_t offset, uint32_t value)
{
	wr((vm_offset_t)smem + offset, value);
}

static uint32_t
smem_word(uint32_t offset)
{
	return rd((vm_offset_t)smem + offset);
}

static uint32_t
smem_partition(uint16_t one, uint16_t other, uint32_t *cacheline, uint32_t *size)
{
	struct smem_table table;
	struct smem_table_entry entry;
	struct smem_partition header;

	if (!smem_peek(SMEM_SIZE - 0x1000, &table, sizeof(table)) || memcmp(table.magic, "$TOC", 4) != 0 || table.version != 1 ||
	    table.count > 64) {
		return 0;
	}
	for (uint32_t i = 0; i < table.count; i++) {
		if (!smem_peek(SMEM_SIZE - 0x1000 + sizeof(table) + i * sizeof(entry), &entry, sizeof(entry)) || entry.offset == 0 ||
		    entry.size == 0) {
			continue;
		}
		if (!((entry.host0 == one && entry.host1 == other) || (entry.host0 == other && entry.host1 == one))) {
			continue;
		}
		if ((uint64_t)entry.offset + entry.size > SMEM_SIZE - 0x1000 || !smem_peek(entry.offset, &header, sizeof(header)) ||
		    memcmp(header.magic, "$PRT", 4) != 0 || header.size != entry.size) {
			return 0;
		}
		*cacheline = entry.cacheline;
		*size = entry.size;
		return entry.offset;
	}
	return 0;
}

static unsigned
smem_items(uint32_t partition, uint32_t cacheline, struct smem_item *found, unsigned max)
{
	struct smem_partition header;
	struct smem_entry entry;
	uint32_t at, step_back;
	unsigned count = 0;

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.size ||
	    header.free_cached > header.size) {
		return 0;
	}
	for (at = sizeof(header); at + sizeof(entry) <= header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY || entry.size > header.size) {
			break;
		}
		/*
		 * The DSP can write this header: padding larger than the item would make the size below wrap to about 4 GB,
		 * and an item that ends beyond its partition would send the readers out of the shared memory. Stop at it.
		 */
		if (entry.padding_data > entry.size ||
		    (uint64_t)at + sizeof(entry) + entry.padding_header + entry.size > header.size) {
			break;
		}
		if (count < max) {
			found[count].item = entry.item;
			found[count].offset = partition + at + sizeof(entry) + entry.padding_header;
			found[count].size = entry.size - entry.padding_data;
		}
		count++;
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	if (cacheline == 0 || (cacheline & (cacheline - 1))) {
		return count;
	}
	step_back = ((uint32_t)sizeof(entry) + cacheline - 1) & ~(cacheline - 1);
	for (at = header.size - step_back; at > header.free_cached && at < header.size;) {
		/* (padding larger than the item would make the size below wrap to about 4 GB) */
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY || entry.size > at ||
		    entry.padding_data > entry.size) {
			break;
		}
		if (count < max) {
			found[count].item = entry.item;
			found[count].offset = partition + at - entry.size;
			found[count].size = entry.size - entry.padding_data;
		}
		count++;
		if (entry.size + step_back > at) {
			break;
		}
		at -= entry.size + step_back;
	}
	return count;
}

/* An item the DSP and we share: in the partition of the two, or else in the global one. Where it is; 0: nowhere. */
static uint32_t
smem_find_item(uint16_t remote, uint32_t item, uint32_t *size, struct smem_item *found, unsigned capacity)
{
	const uint16_t hosts[2][2] = { { SMEM_US, remote }, { SMEM_GLOBAL, SMEM_GLOBAL } };

	for (unsigned h = 0; h < 2; h++) {
		uint32_t cacheline = 0, partition_size = 0;
		uint32_t partition = smem_partition(hosts[h][0], hosts[h][1], &cacheline, &partition_size);
		unsigned count = smem_items(partition, cacheline, found, capacity);

		for (unsigned i = 0; i < count && i < capacity; i++) {
			if (found[i].item == item) {
				*size = found[i].size;
				return found[i].offset;
			}
		}
	}
	return 0;
}

static uint32_t
smem_item(uint32_t item, uint32_t *size)
{
	static struct smem_item found[256];

	return smem_find_item(SMEM_SLPI, item, size, found, sizeof(found) / sizeof(found[0]));
}

static void
show_partition(void)
{
	static struct smem_item found[256];
	struct smem_partition header;
	uint32_t cacheline = 0, size = 0, partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
	unsigned count;
	char line[320];

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		printf("slpi: %u: there is no partition for us and the sensor DSP (0 and 3)\n", step);
		return;
	}
	count = smem_items(partition, cacheline, found, 256);
	printf("slpi: %u: the partition for us and the sensor DSP (0 and 3): at %#lx, %#x bytes, of which %#x free; %u items\n", step,
	    SMEM_PHYS + partition, size, header.free_cached - header.free_uncached, count);
	for (unsigned i = 0; i < count && i < 256;) {
		int at = 0;

		for (unsigned n = 0; n < 12 && i < count && i < 256; n++, i++) {
			at += snprintf(line + at, sizeof(line) - (size_t)at, " %u (%u)", found[i].item, found[i].size);
		}
		printf("slpi: %u:   items (bytes):%s\n", step, line);
	}
}

/* A diagnostic: the global item table, where SMP2P and GLINK's items may be instead of in our partition. */
static void
show_global(void)
{
	static struct smem_item found[512];
	struct smem_partition header;
	uint32_t cacheline = 0, size = 0;
	uint32_t partition = smem_partition(SMEM_GLOBAL, SMEM_GLOBAL, &cacheline, &size);
	unsigned count;
	char line[320];

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		printf("slpi: %u: there is no global partition\n", step);
		return;
	}
	count = smem_items(partition, cacheline, found, 512);
	printf("slpi: %u: the global partition at %#lx, %#x bytes; %u items\n", step, SMEM_PHYS + partition, size, count);
	for (unsigned i = 0; i < count && i < 512;) {
		int at = 0;

		for (unsigned n = 0; n < 16 && i < count && i < 512; n++, i++) {
			at += snprintf(line + at, sizeof(line) - (size_t)at, " %u (%u)", found[i].item, found[i].size);
		}
		printf("slpi: %u:   items (bytes):%s\n", step, line);
	}
}

/*
 * The printable text inside the partition's large items: the SLPI's logging
 * ring lives in one of them (QSH/diag), and when the sensor process stalls its
 * init it is the only place that says where. slpi_smem_dump=1 asks for it
 * after the SNS part; the DMA is byte-wise, so each item is capped and only a
 * few of the largest are read.
 */
static void
smem_strings(uint32_t partition, uint32_t cacheline, bool global)
{
	static struct smem_item found[512];
	struct smem_partition header;
	uint32_t size = 0, at_most = global ? 512 : 256;
	unsigned count, shown = 0;

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		return;
	}
	count = smem_items(partition, cacheline, found, at_most);
	for (unsigned i = 0; i < count && i < at_most && shown < 8; i++) {
		uint32_t limit;
		char run[97];
		int len = 0;

		if (found[i].size < 0x1000) {
			continue;
		}
		shown++;
		limit = found[i].size > (64u << 10) ? (64u << 10) : found[i].size;
		printf("slpi: %u:   item %u (%u bytes), the text in its first %u bytes:\n", step, found[i].item, found[i].size, limit);
		{
			int at = 0;
			char head[3 * 24 + 1];

			for (unsigned k = 0; k < 24 && k < found[i].size; k++) {
				uint8_t c;

				if (!smem_peek(found[i].offset + k, &c, 1)) {
					break;
				}
				at += snprintf(head + at, sizeof(head) - (size_t)at, "%02x ", c);
			}
			printf("slpi: %u:     head: %s\n", step, head);
		}
		for (uint32_t k = 0; k < limit; k++) {
			uint8_t c;

			if (!smem_peek(found[i].offset + k, &c, 1)) {
				break;
			}
			if (c >= 0x20 && c < 0x7f) {
				if (len < (int)sizeof(run) - 1) {
					run[len++] = (char)c;
				}
			} else {
				if (len >= 8) {
					run[len] = 0;
					printf("slpi: %u:     \"%s\"\n", step, run);
				}
				len = 0;
			}
		}
		if (len >= 8) {
			run[len] = 0;
			printf("slpi: %u:     \"%s\"\n", step, run);
		}
	}
}

/* ---- SMP2P ---------------------------------------------------------------------------------------- */

struct smp2p {
	uint32_t magic;
	uint32_t version;
	uint16_t local, remote, total, valid;
	uint32_t flags;
	struct {
		char name[16];
		uint32_t value;
	} entry[16];
};
#define SMP2P_MAGIC             0x504d5324
#define SMP2P_VERSION           1
#define SMP2P_RESTART_ACKS      1u
#define SMP2P_RESTART_DONE      (1u << 0)
#define SMP2P_RESTART_ACK       (1u << 1)
#define SMP2P_AT_VERSION        4
#define SMP2P_AT_PROCESSORS     8
#define SMP2P_AT_COUNTS         12
#define SMP2P_AT_FLAGS          16
#define SMP2P_AT_NAME(i)        (20 + 20 * (i))
#define SMP2P_AT_VALUE(i)       (36 + 20 * (i))

/* The bits of the DSP's entry "slave-kernel" (dt: the interrupts of qcom,lpass@3700000). */
#define DSP_FATAL               (1u << 0)
#define DSP_READY               (1u << 1)
#define DSP_HANDOVER            (1u << 2)
#define DSP_STOP_ACK            (1u << 3)
#define DSP_SHUTDOWN_ACK        (1u << 7)

/* Our entries (dt: the children "master-kernel" and "sleepstate-out" of qcom,smp2p-dsps;
 * "qcom,force-stop" of qcom,lpass@3700000 is the first). */
#define OUR_ENTRY_STOP          "master-kernel"
#define OUR_ENTRY_SLEEP         "sleepstate"
#define DSP_STOP                (1u << 0)

static bool
dsp_words(struct smp2p *words)
{
	static uint32_t at;
	uint32_t size = 0;

	if (at == 0) {
		at = smem_item(ITEM_SMP2P_THEIRS, &size);
		if (at == 0 || size < sizeof(*words)) {
			at = 0;
			return false;
		}
	}
	return smem_peek(at, words, sizeof(*words)) && words->magic == SMP2P_MAGIC;
}

static int
smp2p_entry(const struct smp2p *words, const char *name)
{
	for (unsigned i = 0; i < words->valid && i < 16; i++) {
		if (strncmp(words->entry[i].name, name, sizeof(words->entry[i].name)) == 0) {
			return (int)i;
		}
	}
	return -1;
}

/* Thyme qcom,smp2p-cdsp: remote PID 5; CDSP writes 94, APSS writes 432. */
enum { CDSP_PID = 5, CDSP_SMP2P_INBOUND = 94, CDSP_SMP2P_OUTBOUND = 432 };
bool hakios_thyme_cdsp_smp2p(uint32_t *state);
bool hakios_thyme_cdsp_publish(void);
void hakios_thyme_cdsp_kick(void);
void hakios_thyme_cdsp_edge_summary(void);

bool
hakios_thyme_cdsp_smp2p(uint32_t *state)
{
	/* The keys thread samples this edge. It must not use SLPI's search buffer. */
	static struct smem_item found[512];
	struct smp2p words = { 0 };
	uint32_t size = 0;
	uint32_t at = smem_find_item(CDSP_PID, CDSP_SMP2P_INBOUND, &size, found, sizeof(found) / sizeof(found[0]));
	const uint32_t header = SMP2P_AT_NAME(0);

	if (at == 0 || size < header ||
	    !smem_peek(at, &words, MIN(size, sizeof(words))) ||
	    words.magic != SMP2P_MAGIC || (words.version & 0xffu) != SMP2P_VERSION ||
	    words.local != CDSP_PID || words.remote != SMEM_US ||
	    words.valid > words.total || words.valid > sizeof(words.entry) / sizeof(words.entry[0]) ||
	    words.valid > (size - header) / sizeof(words.entry[0])) {
		return false;
	}
	int entry = smp2p_entry(&words, "slave-kernel");
	if (entry < 0) {
		return false;
	}
	*state = words.entry[entry].value;
	return true;
}

/* GLINK item numbers repeat on each edge. Inspect only the private CDSP partition. */
void
hakios_thyme_cdsp_edge_summary(void)
{
	static struct smem_item found[256];
	uint32_t cacheline = 0, size = 0;
	uint32_t part = smem_partition(SMEM_US, CDSP_PID, &cacheline, &size);
	unsigned count = smem_items(part, cacheline, found, sizeof(found) / sizeof(found[0]));
	uint32_t smp2p_size = 0, descriptor = 0, rx_size = 0, tx_size = 0;
	uint32_t indices[4] = { 0 };
	for (unsigned i = 0; i < count && i < sizeof(found) / sizeof(found[0]); i++) {
		switch (found[i].item) {
		case CDSP_SMP2P_INBOUND:
			smp2p_size = found[i].size;
			break;
		case ITEM_GLINK_DESCRIPTOR:
			if (found[i].size >= sizeof(indices) && smem_peek(found[i].offset, indices, sizeof(indices))) {
				descriptor = found[i].size;
			}
			break;
		case ITEM_GLINK_OUR_QUEUE:
			tx_size = found[i].size;
			break;
		case ITEM_GLINK_THEIR_QUEUE:
			rx_size = found[i].size;
			break;
		}
	}
	printf("UMI cdsp: private SMEM size=%u items=%u SMP2P=%u GLINK descriptor=%u tx=%u rx=%u indices=%u/%u/%u/%u\n",
	    size, count, smp2p_size, descriptor, tx_size, rx_size, indices[0], indices[1], indices[2], indices[3]);
}

static uint32_t
dsp_state(const struct smp2p *words)
{
	int entry = smp2p_entry(words, "slave-kernel");

	return entry < 0 ? 0 : words->entry[entry].value;
}

static void
show_words(const char *prefix, const struct smp2p *words)
{
	char line[320];
	int at = 0;

	line[0] = 0;
	for (unsigned i = 0; i < words->valid && i < 16 && at < (int)sizeof(line) - 40; i++) {
		at += snprintf(line + at, sizeof(line) - (size_t)at, " %.16s = %#x;", words->entry[i].name, words->entry[i].value);
	}
	printf("slpi: %u: %s: SMP2P version %u, features %#x, from processor %u to %u, flags %#x, %u of %u entries:%s\n", step, prefix,
	    words->version & 0xff, words->version >> 8, words->local, words->remote, words->flags, words->valid, words->total, line);
}

static void
show_smem_item(uint32_t id)
{
	char text[257];
	uint32_t size = 0, at = smem_item(id, &size);

	if (at == 0 || size == 0) {
		printf("slpi: %u: item %u, the DSP's last words: not there\n", step, id);
		return;
	}
	bzero(text, sizeof(text));
	smem_peek(at, text, size < sizeof(text) - 1 ? size : sizeof(text) - 1);
	if (text[0] == 0) {
		printf("slpi: %u: item %u, the DSP's last words (%u bytes): none\n", step, id, size);
	} else {
		printf("slpi: %u: THE SENSOR DSP'S LAST WORDS (item %u, %u bytes): \"%s\"\n", step, id, size, text);
	}
}

static void
show_crash_reason(void)
{
	show_smem_item(ITEM_CRASH_REASON);
}

/*
 * slpi_watch_item=N: read shared-memory item N every 20 s once step 10 has
 * run. The user-PD watchdog fires around 164 s, late in a run the loader's
 * log no longer keeps whole; a watchdog's text in item 424 is the DSP's own
 * statement of where it stalled.
 */
static uint32_t slpi_watch_item;

/*
 * slpi_sleep=0 leaves the AP's "sleepstate" entry out of the dsps SMP2P block.
 * The phone's dt has it (qcom,smp2p-dsps), and the sensor framework's
 * sns_sig_remote_proc_state thread reads it; the entry is there by default.
 */
static uint32_t slpi_sleep = 1;

/*
 * The AP's state in that entry. The phone's smp2p_sleepstate driver keeps bit
 * 1 set while the AP is awake (SLEEP_STATE_WAKEUP) and bit 0 when it suspends;
 * the DSP's remote-process-state sensor reads the value and its own
 * "sleepstate_see" entry is what it writes back. slpi_sleep_value changes it
 * from 2 for an experiment.
 */
static uint32_t slpi_sleep_value = 2;

static void
watch_item_thread(__unused void *parameter, __unused wait_result_t result)
{
	while (slpi_watch_item != 0) {
		sleep_ms(20000);
		show_smem_item(slpi_watch_item);
	}
	thread_terminate(current_thread());
}

/* ---- the doorbells, and the mailbox to the always-on processor (hakios.wifi.c, steps 2 and 7) ------ */

#define QMP_MAGIC               0x00
#define QMP_MAGIC_VALUE         0x4d41494c
#define QMP_VERSION             0x04
#define QMP_THEIR_LINK          0x0c
#define QMP_THEIR_LINK_ACK      0x10
#define QMP_THEIR_CHANNEL       0x14
#define QMP_THEIR_CHANNEL_ACK   0x18
#define QMP_OUR_LINK            0x24
#define QMP_OUR_LINK_ACK        0x28
#define QMP_OUR_CHANNEL         0x2c
#define QMP_OUR_CHANNEL_ACK     0x30
#define QMP_OUR_BOX_SIZE        0x34
#define QMP_OUR_BOX             0x38
#define QMP_UP                  0x0000ffffu
#define QMP_DOWN                0xffff0000u
#define QMP_MESSAGE             64

static struct block aoss = { "mailbox", 0x0c300000, 0x400 };

#define IPCC_SEND               0x0c
#define IPCC_RECEIVED           0x10
#define IPCC_ENABLE             0x14
#define IPCC_DISABLE            0x18
#define IPCC_CLEAR              0x1c
#define IPCC_NOBODY             0xffffffffu
#define IPCC_AOP                0u
#define IPCC_SLPI              4u              /* dt: mboxes of qcom,smp2p-dsps and qcom,glink/dsps */
#define IPCC_CDSP               6u              /* dt: mboxes of qcom,smp2p-cdsp and qcom,glink/cdsp */
#define IPCC_GLINK              0u
#define IPCC_SMP2P              2u

static struct block ipcc = { "ipcc", 0x00408000, 0x1000 };

static struct {
	uint32_t glink, smp2p, said;
	uint64_t since;
} doorbell;

/*
 * The sensor DSP's rings, counted and cleared. Another's ring (the Wi-Fi DSP's, the always-on
 * processor's) is left for whoever listens for it: IPCC names the same one until it is cleared,
 * so the look ends there.
 */
static void
doorbells(void)
{
	for (unsigned i = 0; i < 8; i++) {
		uint32_t who = rd(ipcc.base + IPCC_RECEIVED);

		if (who == IPCC_NOBODY || who >> 16 != IPCC_SLPI) {
			return;
		}
		wr(ipcc.base + IPCC_CLEAR, who);
		doorbell.glink += (who & 0xffff) == IPCC_GLINK;
		doorbell.smp2p += (who & 0xffff) == IPCC_SMP2P;
		if (doorbell.said < 24) {
			uint64_t now = now_us() - doorbell.since;

			doorbell.said++;
			printf("slpi: doorbell: +%llu.%03llu ms: signal %u of the sensor DSP; heard and cleared\n", now / 1000, now % 1000,
			    who & 0xffff);
		}
	}
}

static uint32_t our_box;                /* where in the message memory our mailbox is; 0: not open */

static bool
mailbox_wait(uint32_t offset, uint32_t value, uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 10; i++) {
		if (rd(aoss.base + offset) == value) {
			return true;
		}
		sleep_us(100);
	}
	return rd(aoss.base + offset) == value;
}

static void
ring_aop(void)
{
	wr(ipcc.base + IPCC_SEND, IPCC_AOP << 16 | 0);
}

/* Linux's qmp_open(), as hakios.wifi.c does it; what is done already is found done. Under the mailbox's lock. */
static bool
mailbox_open(void)
{
	uint32_t box, size;

	need(&aoss);
	need(&ipcc);
	if (get(&aoss, "magic", QMP_MAGIC) != QMP_MAGIC_VALUE || get(&aoss, "version", QMP_VERSION) != 1) {
		printf("slpi: %u: not a mailbox this knows\n", step);
		return false;
	}
	box = get(&aoss, "our mailbox", QMP_OUR_BOX);
	size = get(&aoss, "our mailbox's size", QMP_OUR_BOX_SIZE);
	/* (box and size come from the always-on processor: "box + size" could wrap in 32 bits and pass, so it is compared as a difference) */
	if (size < QMP_MESSAGE + 4 || box < 0x3c || box >= aoss.size || size > aoss.size - box || (box & 3)) {
		printf("slpi: %u: our mailbox is not where a message fits\n", step);
		return false;
	}
	if (rd(aoss.base + QMP_OUR_LINK) == QMP_UP && rd(aoss.base + QMP_OUR_LINK_ACK) == QMP_UP &&
	    rd(aoss.base + QMP_OUR_CHANNEL) == QMP_UP && rd(aoss.base + QMP_THEIR_CHANNEL) == QMP_UP &&
	    rd(aoss.base + QMP_OUR_CHANNEL_ACK) == QMP_UP) {
		printf("slpi: %u: the mailbox is open already (the Wi-Fi's start, or a kernel before this one, opened it)\n", step);
		our_box = box;
		return true;
	}
	put(&aoss, "their link, seen by us", QMP_THEIR_LINK_ACK, rd(aoss.base + QMP_THEIR_LINK));
	put(&aoss, "our link", QMP_OUR_LINK, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_OUR_LINK_ACK, QMP_UP, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT ACKNOWLEDGE OUR LINK within a second; taken down again\n", step);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_THEIR_CHANNEL, QMP_UP, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT OPEN ITS CHANNEL within a second; ours is taken down again\n", step);
		put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_DOWN);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	put(&aoss, "their channel, seen by us", QMP_THEIR_CHANNEL_ACK, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_OUR_CHANNEL_ACK, QMP_UP, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT ACKNOWLEDGE OUR CHANNEL within a second; taken down again\n", step);
		put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_DOWN);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	printf("slpi: %u: THE MAILBOX TO THE ALWAYS-ON PROCESSOR IS OPEN\n", step);
	our_box = box;
	return true;
}

/* A message to the always-on processor (Linux's qmp_send()), under the lock the Wi-Fi's start takes too. */
static bool
mailbox_send(const char *text)
{
	uint32_t words[QMP_MESSAGE / 4] = { 0 };
	bool sent = false;

	if (!leaving) {
		lck_mtx_lock(&hakios_aop_mailbox_lock);
	}
	if (our_box == 0 && (leaving || !mailbox_open())) {
		goto out;
	}
	strlcpy((char *)words, text, sizeof(words));
	printf("slpi: %u: about to tell the always-on processor \"%s\"\n", step, text);
	snprintf(last_write, sizeof(last_write), "step %u sent the always-on processor a message", step);
	if (rd(aoss.base + our_box) != 0) {
		printf("slpi: %u: our mailbox still holds a message of %u bytes: not sent\n", step, rd(aoss.base + our_box));
		goto out;
	}
	for (unsigned i = 0; i < QMP_MESSAGE / 4; i++) {
		wr(aoss.base + our_box + 4 + 4 * i, words[i]);
	}
	wr(aoss.base + our_box, QMP_MESSAGE);
	(void)rd(aoss.base + our_box);
	ring_aop();
	if (!mailbox_wait(our_box, 0, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT TAKE THE MESSAGE within a second; it is taken back\n", step);
		wr(aoss.base + our_box, 0);
		goto out;
	}
	printf("slpi: %u: the always-on processor has taken it\n", step);
	sent = true;
out:
	if (!leaving) {
		lck_mtx_unlock(&hakios_aop_mailbox_lock);
	}
	return sent;
}

/* ---- RPMh: the DSP's two rails, asked for while it boots ------------------------------------------------ */

/*
 * The sensor DSP's logic and memories run from LPASS's own rails, LCX and LMX (dt: vdd_cx and
 * vdd_mx of qcom,lpass@3700000 are PM7325 L5 and L4 "level" regulators, RPMh resources lcx.lvl and
 * lmx.lvl), which the boot loader leaves at retention (16). Linux and Android ask for level 384
 * while the DSP boots, until it says it has asked for its own (bit 2, "proxy-unvote"); without it
 * the DSP rang once and left "SFR Init: wdog or kernel error suspected." in its last words.
 *
 * A request goes to RPMh through the application processor's sequencer (dt: rsc@18200000, DRV 2,
 * qcom,tcs-offset 0xd00, qcom,tcs-config: TCSs 0 and 1 are for requests made at once), as Linux's
 * rpmh-rsc.c writes one: the command's message id, address and value into a TCS that is idle, the
 * command enabled and marked to be waited for, the TCS put in "active" mode and triggered, and its
 * bit in the status of completions looked for. A rail asked for by level is asked by position in
 * the list of its levels that the boot loader's command database keeps (cmd-db.c), the first
 * position at or above the level wanted.
 */
#define CMD_DB_PHYS             0x80860000UL
#define CMD_DB_SIZE             0x20000UL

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

static const struct cmd_db_header *cmd_db;

static struct block rsc = { "rsc", 0x18220000, 0x10000 };
#define RSC_TCS_BASE            0xd00
#define RSC_IRQ_STATUS          (RSC_TCS_BASE + 0x04)   /* a bit per TCS: done */
#define RSC_IRQ_CLEAR           (RSC_TCS_BASE + 0x08)
#define RSC_TCS(n)              (RSC_TCS_BASE + 672 * (n))
#define TCS_WAIT_FOR_DONE       0x10
#define TCS_CONTROL             0x14
#define TCS_STATUS              0x18                    /* not zero: idle */
#define TCS_ENABLED             0x1c
#define TCS_COMMAND(c)          (0x30 + 20 * (c))       /* message id, address, value, status */
#define TCS_ACTIVE_MODE         (1u << 16)
#define TCS_TRIGGER             (1u << 24)
#define MSGID_WRITE_WAITED      (8u | 1u << 8 | 1u << 16)       /* four bytes, an answer wanted, a write */
#define RPMH_TCS                0                       /* the first of the two for requests made at once */

/* The level position RPMh takes for that rail and level; -1: not found. */
static int
rail_position(const char *name, uint32_t level, uint32_t *address)
{
	char id[8] = { 0 };

	if (cmd_db == NULL) {
		cmd_db = (const struct cmd_db_header *)ml_io_map_unmappable(CMD_DB_PHYS, CMD_DB_SIZE, VM_WIMG_WCOMB);
	}
	if (!(cmd_db->magic[0] == 0xdb && cmd_db->magic[1] == 0x30 && cmd_db->magic[2] == 0x03 && cmd_db->magic[3] == 0x0c)) {
		printf("slpi: %u: the boot loader's command database is not there\n", step);
		return -1;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &cmd_db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(cmd_db->data + slave->header_offset);

		if (slave->id == 0 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			const uint8_t *data;
			char levels[160];
			int at;

			if (memcmp(entry[i].id, id, sizeof(id)) != 0) {
				continue;
			}
			if ((unsigned)slave->data_offset + entry[i].offset + entry[i].length > CMD_DB_SIZE - 0x1000) {
				return -1;
			}
			data = cmd_db->data + slave->data_offset + entry[i].offset;
			at = snprintf(levels, sizeof(levels), "%s at %#x, levels:", name, entry[i].address);
			for (unsigned l = 0; l < entry[i].length / 2u && l < 16; l++) {
				unsigned value = data[2 * l] | data[2 * l + 1] << 8;

				if (l > 0 && value == 0) {
					break;
				}
				at += snprintf(levels + at, sizeof(levels) - (size_t)at, " %u", value);
			}
			printf("slpi: %u: RPMh has %s\n", step, levels);
			for (unsigned l = 0; l < entry[i].length / 2u && l < 16; l++) {
				if ((uint32_t)(data[2 * l] | data[2 * l + 1] << 8) >= level) {
					*address = entry[i].address;
					return (int)l;
				}
			}
			return -1;
		}
	}
	printf("slpi: %u: RPMh has no \"%s\"\n", step, name);
	return -1;
}

/* The two rails at that level (Linux's proxy request), or given back (level 0). True: RPMh has said done. */
static bool
rails(uint32_t level)
{
	static const char *const names[2] = { "lcx.lvl", "lmx.lvl" };
	uint32_t addresses[2] = { 0, 0 }, values[2] = { 0, 0 }, done = 0;
	uint64_t began;

	for (unsigned r = 0; r < 2; r++) {
		int position = level == 0 ? 0 : rail_position(names[r], level, &addresses[r]);

		if (level == 0) {
			rail_position(names[r], 0, &addresses[r]);
		}
		if (position < 0 || addresses[r] == 0) {
			printf("slpi: %u: no position for %s at level %u: the rails are not asked\n", step, names[r], level);
			return false;
		}
		values[r] = (uint32_t)position;
	}
	need(&rsc);
	/* (on a panic's way back to the loader no lock is taken: the other processors are stopped, and one of them may hold this one for good) */
	if (!leaving) {
		lck_mtx_lock(&hakios_rsc_lock);
	}
	/* (the boot loader leaves the trigger set after its last request, done: idle is what the status says) */
	if (rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_STATUS) == 0) {
		printf("slpi: %u: TCS %u of the sequencer is busy (status %#x, control %#x): the rails are not asked\n", step, RPMH_TCS,
		    rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_STATUS), rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL));
		if (!leaving) {
			lck_mtx_unlock(&hakios_rsc_lock);
		}
		return false;
	}
	printf("slpi: %u: about to ask RPMh, through TCS %u, for lcx.lvl (%#x) = %u and lmx.lvl (%#x) = %u (level %u%s)\n", step,
	    RPMH_TCS, addresses[0], values[0], addresses[1], values[1], level, level == 0 ? ": given back" : "");
	snprintf(last_write, sizeof(last_write), "step %u asked RPMh for the sensor DSP's rails at level %u", step, level);
	hold();
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << RPMH_TCS);
	for (unsigned r = 0; r < 2; r++) {
		wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(r), MSGID_WRITE_WAITED);
		wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(r) + 4, addresses[r]);
		wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(r) + 8, values[r]);
	}
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_WAIT_FOR_DONE, 3);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_ENABLED, 3);
	settle();
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) & ~TCS_TRIGGER);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) | TCS_ACTIVE_MODE);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) | TCS_TRIGGER);
	began = now_us();
	while (now_us() - began < 100000) {
		done = rd(rsc.base + RSC_IRQ_STATUS) & (1u << RPMH_TCS);
		if (done) {
			break;
		}
		sleep_us(50);
	}
	printf("slpi: %u: RPMh %s after %llu us; the commands' status %#x %#x, the TCS's %#x\n", step, done ? "HAS DONE IT" :
	    "HAS NOT SAID DONE", now_us() - began, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(0) + 12),
	    rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(1) + 12), rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_STATUS));
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << RPMH_TCS);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) & ~(TCS_TRIGGER | TCS_ACTIVE_MODE));
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_ENABLED, 0);
	if (!leaving) {
		lck_mtx_unlock(&hakios_rsc_lock);
	}
	return done != 0;
}

/* ---- step 1: the shared memory --------------------------------------------------------------------- */

static bool
step_survey(void)
{
	struct smp2p words;
	uint32_t size = 0;

	announce("read our partition with the sensor DSP in the shared memory (0x80900000), and its items");
	show_partition();
	show_global();
	if (dsp_words(&words)) {
		show_words("the DSP's item (481) is there: it has run since the phone was started", &words);
	} else {
		printf("slpi: %u: the DSP's SMP2P item (481) is not there: it has not run since the phone was started\n", step);
	}
	printf("slpi: %u: our SMP2P item (430): %s; GLINK's descriptor (478): %s, our queue (479): %s, the DSP's (480): %s\n", step,
	    smem_item(ITEM_SMP2P_OURS, &size) ? "there" : "not there", smem_item(478, &size) ? "there" : "NOT THERE",
	    smem_item(479, &size) ? "there" : "NOT THERE", smem_item(480, &size) ? "there" : "not there (the DSP makes it)");
	show_crash_reason();
	need(&ipcc);
	printf("slpi: %u: the doorbells say %#x\n", step, rd(ipcc.base + IPCC_RECEIVED));
	return smem_partition(SMEM_US, SMEM_SLPI, &size, &size) != 0;
}

/* ---- step 2: the firmware -------------------------------------------------------------------------- */

#define HAKIOS_SLPI_MEMORY     0x88c00000u     /* Local Mi 10S DTB: reserved-memory pil_slpi_region@88c00000 */
#define HAKIOS_SLPI_SIZE       0x02f00000u
#define UMI_SLPI_MEMORY         0x88c00000u     /* Local Mi 10S DTB: reserved-memory pil_slpi_region@88c00000 */
#define UMI_SLPI_SIZE           0x02f00000u
#define PAS_SLPI                12               /* dt: qcom,pas-id */

/* The SLPI's PAS carveout (dt: pil_slpi_region@8e800000). */
static uint32_t slpi_memory = HAKIOS_SLPI_MEMORY;
static uint32_t slpi_memory_size = HAKIOS_SLPI_SIZE;


/*
 * A file of /fw on the root file system, read whole into memory of ours: the system image, where
 * userland/build.sh puts fw-slpi/ when it makes that image. It is compressed there, which the file
 * system undoes and the reading of the small image's memory below does not; and it is there only
 * once the root is mounted, so only slpi=1, which waits for that on its own thread, finds it so.
 */
static const uint8_t *
root_file(const char *name, uint64_t *size)
{
	char path[64];
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	if (rootvnode == NULLVP) {
		return NULL;
	}
	snprintf(path, sizeof(path), "/fw/%s", name);
	if (vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_data_size == 0 ||
	    attributes.va_data_size > slpi_memory_size) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data(attributes.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
	    vfs_context_ucred(context), &left, vfs_context_proc(context));
	vnode_put(vnode);
	if (error != 0 || left != 0) {
		printf("slpi: %u: %s: read error %d, %d bytes left\n", step, path, error, left);
		kfree_data(data, attributes.va_data_size);
		return NULL;
	}
	*size = attributes.va_data_size;
	return data;
}

static bool from_root;                  /* the image is in memory of ours (root_file()), to be given back once written */

/* For the sound (hakios.sound.c): a file of /fw on the root, read whole into memory of ours, and given back. */
const uint8_t *
hakios_slpi_fw_file(const char *name, uint64_t *size)
{
	return root_file(name, size);
}

void
hakios_slpi_fw_free(const uint8_t *data, uint64_t size)
{
	uint8_t *ours = __DECONST(uint8_t *, data);

	kfree_data(ours, size);
}

/* A file of fw/ in the small image (SLPI=1 userland/build.sh puts fw-slpi/ there), else of /fw on the root (above). */
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
static const uint8_t *
image_file(const char *name, uint64_t *size)
{
	{
		const uint8_t *data = hakios_image_file("fw", name, size, NULL);  /* (hakios.image.c) */

		if (data != NULL) {
			return data;
		}
	}
	{
		const uint8_t *data = root_file(name, size);

		if (data != NULL) {
			from_root = true;
			return data;
		}
	}
	printf("slpi: %u: no fw/%s in the small image nor on the root: put the phone's /vendor/firmware_mnt/image/%s into "
	    "fw-slpi/ and run SYSTEM=1 userland/build.sh (or SLPI=1, for the small image)\n", step, name, name);
	return NULL;
}


#define MDT_HASH(flags)         (((flags) >> 24 & 7) == 2)
#define MDT_RELOCATABLE         (1u << 27)
#define MAX_SEGMENTS            48

struct elf_segment {
	uint32_t type, offset, vaddr, paddr, file_size, memory_size, flags, align;
};

static struct {
	const uint8_t *header;
	uint64_t header_size;
	struct {
		uint32_t at;
		uint32_t file_size, memory_size;
		const uint8_t *file;
	} segment[MAX_SEGMENTS];
	unsigned segments;
	uint32_t size, segment_base;
} image;

/* The image's files given back, if they were read into memory of ours. */
static void
image_forget(void)
{
	if (!from_root) {
		return;
	}
	if (image.header != NULL) {
		void *data = (void *)(uintptr_t)image.header;

		kfree_data(data, image.header_size);
	}
	for (unsigned s = 0; s < image.segments; s++) {
		if (image.segment[s].file != NULL) {
			void *data = (void *)(uintptr_t)image.segment[s].file;

			kfree_data(data, image.segment[s].file_size);
		}
	}
	bzero(&image, sizeof(image));
	from_root = false;
}

static bool
step_firmware(void)
{
	struct elf_segment segment;
	const uint8_t *header;
	uint64_t size = 0, files = 0, highest = 0;
	uint32_t count, hashes = 0, lowest = ~0u;
	unsigned loadable = 0;
	bool relocatable = false;
	uint8_t first[4] = { 0 };

	announce("find the sensor DSP's image in the small image or on the root, and check it against its own header");
	image_forget();
	image.segments = 0;
	header = image_file("slpi.mdt", &size);
	if (header == NULL) {
		return false;
	}
	image.header = header;
	image.header_size = size;
	count = size >= 52 + 2 * 32 ? header[44] | header[45] << 8 : 0;
	/* (a file of 1 to 4 bytes is shorter than what is compared and printed: both look only at what is there) */
	memcpy(first, header, size < sizeof(first) ? size : sizeof(first));
	if (size < 5 || memcmp(header, "\177ELF\1", 5) != 0 || count < 3 || count > MAX_SEGMENTS || 52 + 32 * count > size ||
	    size > PAGE_SIZE) {
		printf("slpi: %u: fw/slpi.mdt is not such a header (%02x %02x %02x %02x, %u segments, %llu bytes)\n", step, first[0],
		    first[1], first[2], first[3], count, size);
		goto fail;
	}
	/* Qualcomm's relocatable MDTs use segment addresses relative to their lowest segment. PAS
	 * memory setup relocates that span into the reserved carveout from the device tree. */
	for (uint32_t i = 0; i < count; i++) {
		uint64_t end;

		memcpy(&segment, header + 52 + 32 * i, sizeof(segment));
		if (MDT_HASH(segment.flags)) {
			hashes = segment.file_size;
		}
		if (segment.type != 1 || MDT_HASH(segment.flags) || segment.memory_size == 0) {
			continue;
		}
		if (segment.file_size > segment.memory_size) {
			printf("slpi: %u: segment %u has %u file bytes but only %u memory bytes\n", step, i, segment.file_size,
			    segment.memory_size);
			goto fail;
		}
		relocatable |= (segment.flags & MDT_RELOCATABLE) != 0;
		end = (uint64_t)segment.paddr + segment.memory_size;
		if (end > UINT32_MAX) {
			printf("slpi: %u: segment %u wraps the firmware address space\n", step, i);
			goto fail;
		}
		if (segment.paddr < lowest) {
			lowest = segment.paddr;
		}
		if (end > highest) {
			highest = end;
		}
		loadable++;
	}
	image.segment_base = relocatable ? lowest : slpi_memory;
	if (loadable == 0 || lowest < image.segment_base || highest < image.segment_base ||
	    highest - image.segment_base > slpi_memory_size ||
	    ((highest - image.segment_base + 0xfff) & ~0xfffull) > slpi_memory_size) {
		printf("slpi: %u: the image span %#x..%#llx (%s) does not fit the DSP's %#x-byte carveout at %#x\n", step, lowest,
		    highest, relocatable ? "relocatable" : "fixed", slpi_memory_size, slpi_memory);
		goto fail;
	}
	image.size = (uint32_t)((highest - image.segment_base + 0xfff) & ~0xfffull);
	for (uint32_t i = 0; i < count; i++) {
		char name[16];

		memcpy(&segment, header + 52 + 32 * i, sizeof(segment));
		if (segment.type != 1 || MDT_HASH(segment.flags) || segment.memory_size == 0) {
			continue;
		}
		unsigned s = image.segments++;
		image.segment[s].at = segment.paddr - image.segment_base;
		image.segment[s].file_size = segment.file_size;
		image.segment[s].memory_size = segment.memory_size;
		image.segment[s].file = NULL;
		if (segment.file_size != 0) {
			uint64_t file_size = 0;

			snprintf(name, sizeof(name), "slpi.b%02u", i);
			image.segment[s].file = image_file(name, &file_size);
			if (image.segment[s].file == NULL) {
				goto fail;
			}
			if (file_size != segment.file_size) {
				printf("slpi: %u: fw/%s has %llu bytes, the header says %u\n", step, name, file_size, segment.file_size);
				image.segment[s].file_size = (uint32_t)file_size;
				goto fail;
			}
			files += file_size;
		}
	}
	if (image.segments != loadable || 52 + 32 * count + (uint64_t)hashes != size) {
		printf("slpi: %u: not what TrustZone takes: %u segments to load, the lowest at %#x; the header file has %llu bytes, "
		    "the header %u and the hashes %u\n", step, image.segments, lowest, size, 52 + 32 * count, hashes);
		goto fail;
	}
	image.header = header;
	image.header_size = size;
	printf("slpi: %u: the image is whole (%s, %s MDT): a header of %llu bytes (%u of hashes), %u segments, %llu bytes of files, "
	    "span %#x from %#x relocated into the DSP's %#x-byte carveout at %#x\n", step,
	    from_root ? "from /fw on the root" : "from the small image", relocatable ? "relocatable" : "fixed", size, hashes,
	    image.segments, files, image.size, image.segment_base, slpi_memory_size, slpi_memory);
	return true;
fail:
	image_forget();
	image.segments = 0;
	return false;
}

/* ---- step 3: the mailbox --------------------------------------------------------------------------- */

static bool
step_mailbox(void)
{
	bool open;

	announce("open the mailbox to the always-on processor, unless it is open: words of its message memory, and its doorbell");
	lck_mtx_lock(&hakios_aop_mailbox_lock);
	open = mailbox_open();
	lck_mtx_unlock(&hakios_aop_mailbox_lock);
	return open;
}

/* ---- TrustZone, and stopping the DSP --------------------------------------------------------------- */

#define SCM_64                  (1ull << 30)
#define SCM_SIP                 (2ull << 24)
#define SCM_CALL(service, command) ((uint64_t)(service) << 8 | (command))
#define SCM_PAS_INIT_IMAGE      SCM_CALL(2, 1)
#define SCM_PAS_MEM_SETUP       SCM_CALL(2, 2)
#define SCM_PAS_AUTH_AND_RESET  SCM_CALL(2, 5)
#define SCM_PAS_SHUTDOWN        SCM_CALL(2, 6)
#define SCM_ONE_VALUE           1
#define SCM_THREE_VALUES        3
#define SCM_VALUE_AND_BUFFER    (2 | 2 << 6)
#define SCM_INTERRUPTED         1
#define SCM_MP_ASSIGN           SCM_CALL(0x0c, 0x16)

static LCK_MTX_DECLARE(dsp_lock, &slpi_lock_group);     /* the DSP being started or stopped */
static bool rails_asked;                /* our request for its rails stands (until it asks for its own, or is shut down) */
static bool dsp_started;
static bool stopped_by_its_word;
static uint32_t our_item;
static bool smp2p_agreed, smp2p_restart_acks, smp2p_restart_acked;

static int32_t
scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third, uint64_t *answer)
{
	uint64_t session = 0;

	function |= SCM_64 | SCM_SIP;
	printf("slpi: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx\n", step, what, function, first,
	    second, third);
	snprintf(last_write, sizeof(last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", step, function, first, second);
	for (int i = 0; i < 100; i++) {
		register uint64_t x0 __asm__("x0") = i == 0 ? function : SCM_INTERRUPTED;
		register uint64_t x1 __asm__("x1") = arguments;
		register uint64_t x2 __asm__("x2") = first;
		register uint64_t x3 __asm__("x3") = second;
		register uint64_t x4 __asm__("x4") = third;
		register uint64_t x5 __asm__("x5") = 0;
		register uint64_t x6 __asm__("x6") = session;
		register uint64_t x7 __asm__("x7") = 0;

		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6),
		    "+r" (x7) : : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			printf("slpi: %u: TrustZone returns %d, answer %#llx\n", step, (int32_t)x0, x1);
			*answer = x1;
			return (int32_t)x0;
		}
	}
	printf("slpi: %u: TrustZone keeps saying the call was interrupted\n", step);
	return -1;
}

/* The same call with six arguments after the argument description, as the memory-protect calls use. */
static int32_t
scm6(const char *what, uint64_t function, uint64_t argument_info, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t a4, uint64_t a5, uint64_t *answer)
{
	uint64_t session = 0;

	function |= SCM_64 | SCM_SIP;
	printf("slpi: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx, %#llx, %#llx, %#llx, %#llx\n", step,
	    what, function, argument_info, a0, a1, a2, a3, a4, a5);
	for (int i = 0; i < 100; i++) {
		register uint64_t x0 __asm__("x0") = i == 0 ? function : SCM_INTERRUPTED;
		register uint64_t x1 __asm__("x1") = argument_info;
		register uint64_t x2 __asm__("x2") = a0;
		register uint64_t x3 __asm__("x3") = a1;
		register uint64_t x4 __asm__("x4") = a2;
		register uint64_t x5 __asm__("x5") = a3;
		register uint64_t x6 __asm__("x6") = a4;
		register uint64_t x7 __asm__("x7") = a5;

		__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6),
		    "+r" (x7) : : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			printf("slpi: %u: TrustZone returns %d, answer %#llx\n", step, (int32_t)x0, x1);
			if (answer != NULL) {
				*answer = x1;
			}
			return (int32_t)x0;
		}
	}
	printf("slpi: %u: TrustZone keeps saying the call was interrupted\n", step);
	return -1;
}

static uint32_t
our_item_find(void)
{
	uint32_t size = 0, at = smem_item(ITEM_SMP2P_OURS, &size);

	/* (step_our_item() writes the whole struct there without a bounds check: it has to lie inside the SMEM window) */
	return at != 0 && size >= sizeof(struct smp2p) && (uint64_t)at + sizeof(struct smp2p) <= SMEM_SIZE ? at : 0;
}

/* What Linux does when the DSP rings for SMP2P: agree on the features once, and answer a restart. */
static void
dsp_listen(const struct smp2p *theirs)
{
	struct smp2p ours;

	if (our_item == 0 || !smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC) {
		return;
	}
	if (!smp2p_agreed) {
		uint32_t features = (ours.version >> 8) & (theirs->version >> 8);

		if ((theirs->version & 0xff) != (ours.version & 0xff)) {
			return;
		}
		if (features != ours.version >> 8) {
			smem_poke(our_item + SMP2P_AT_VERSION, features << 8 | (ours.version & 0xff));
		}
		smp2p_restart_acks = features & SMP2P_RESTART_ACKS;
		smp2p_agreed = true;
		printf("slpi: %u: the DSP and we agree on SMP2P: version %u, features %#x\n", step, ours.version & 0xff, features);
	}
	if (smp2p_restart_acks && ((theirs->flags & SMP2P_RESTART_DONE) != 0) != smp2p_restart_acked) {
		smp2p_restart_acked = !smp2p_restart_acked;
		printf("slpi: %u: the DSP's flags say it has restarted (%#x): answered in our flags (bit 1 = %u), and its SMP2P doorbell\n",
		    step, theirs->flags, smp2p_restart_acked);
		smem_poke(our_item + SMP2P_AT_FLAGS, (ours.flags & ~SMP2P_RESTART_ACK) | (smp2p_restart_acked ? SMP2P_RESTART_ACK : 0));
		settle();
		wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	}
}

/* Linux's qcom_q6v5_request_stop(): our bit "stop", the DSP's "stop ack" waited for, our bit taken back. */
static bool
dsp_ask_to_stop(uint32_t bound_ms)
{
	struct smp2p ours, theirs;
	uint32_t at = our_item_find(), state, value_at;
	uint64_t asked, now;
	int entry = -1;

	if (at == 0 || !smem_peek(at, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC || (ours.version & 0xff) != SMP2P_VERSION ||
	    (entry = smp2p_entry(&ours, OUR_ENTRY_STOP)) < 0) {
		printf("slpi: %u: the DSP is not asked to stop first: there is no SMP2P item of ours to ask it with\n", step);
		return false;
	}
	if (!dsp_words(&theirs) || smp2p_entry(&theirs, "slave-kernel") < 0) {
		printf("slpi: %u: the DSP is not asked to stop first: its item has no entry to answer in\n", step);
		return false;
	}
	state = dsp_state(&theirs);
	if (state & DSP_STOP_ACK) {
		printf("slpi: %u: the DSP is not asked to stop: its entry says %#x, that it has stopped when asked before\n", step, state);
		return true;
	}
	if (!(state & DSP_READY) || (state & DSP_FATAL)) {
		printf("slpi: %u: the DSP is not asked to stop first: its entry says %#x, not \"up\"\n", step, state);
		return false;
	}
	need(&ipcc);
	value_at = at + SMP2P_AT_VALUE((uint32_t)entry);
	printf("slpi: %u: about to ask the DSP to stop: bit 0 of our entry \"%s\" at %#lx, and its SMP2P doorbell\n", step,
	    OUR_ENTRY_STOP, SMEM_PHYS + value_at);
	snprintf(last_write, sizeof(last_write), "step %u asked the sensor DSP to stop", step);
	smem_poke(value_at, ours.entry[entry].value | DSP_STOP);
	settle();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	asked = now = now_us();
	while (now - asked < bound_ms * 1000ull) {
		if (dsp_words(&theirs) && (dsp_state(&theirs) & (DSP_STOP_ACK | DSP_FATAL))) {
			break;
		}
		sleep_us(200);
		now = now_us();
	}
	state = dsp_words(&theirs) ? dsp_state(&theirs) : 0;
	printf("slpi: %u: %s after %llu.%03llu ms; its entry says %#x\n", step, state & DSP_STOP_ACK ?
	    "THE SENSOR DSP ACKNOWLEDGES THE STOP" : "THE SENSOR DSP DOES NOT ACKNOWLEDGE THE STOP", (now - asked) / 1000,
	    (now - asked) % 1000, state);
	smem_poke(value_at, ours.entry[entry].value & ~DSP_STOP);
	settle();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	return (state & DSP_STOP_ACK) != 0;
}

static void link_stop(void);
static void fastrpc_smmu_restore(void);

/* Asked to stop, then shut down by TrustZone, then the always-on processor told that the image is gone. */
static bool
dsp_shutdown(const char *why)
{
	uint64_t answer = ~0ull;
	int32_t result;

	printf("slpi: %u: %s: the sensor DSP is asked to stop, then TrustZone to shut it down\n", step, why);
	if (!leaving) {
		link_stop();
	}
	stopped_by_its_word = dsp_ask_to_stop(leaving ? 2000 : 5000);
	result = scm("to shut the sensor DSP down", SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_SLPI, 0, 0, &answer);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT SHUT THE SENSOR DSP DOWN: the call returns %d, its answer is %#llx\n", step, result,
		    answer);
		return false;
	}
	printf("slpi: %u: THE SENSOR DSP IS SHUT DOWN\n", step);
	need(&ipcc);
	wr(ipcc.base + IPCC_DISABLE, IPCC_SLPI << 16 | IPCC_SMP2P);
	doorbells();
	dsp_started = false;
	mailbox_send("{class: image, res: load_state, name: slpi, val: off}");
	if (rails_asked) {
		rails(0);
		rails_asked = false;
	}
	fastrpc_smmu_restore();
	return true;
}

/* ---- step 4: TrustZone takes the header ------------------------------------------------------------ */

static bool
step_header(void)
{
	struct smp2p words;
	vm_offset_t page = 0;
	uint64_t answer = ~0ull;
	int32_t result;

	if (image.segments == 0) {
		return false;
	}
	if (dsp_words(&words)) {
		show_words("the DSP has left words in the shared memory", &words);
		announce("ask TrustZone to shut down an sensor DSP that a kernel before this one may have left running");
		if (!dsp_shutdown("it may be running")) {
			return false;
		}
		if (!stopped_by_its_word && !option("slpi_again")) {
			printf("slpi: %u: THE SENSOR DSP IS NOT STARTED AGAIN: it was shut down without having acknowledged a stop, and "
			    "with the Wi-Fi's DSP a start after that reset the phone (slpi_again=1 to try all the same)\n", step);
			return false;
		}
	} else {
		printf("slpi: %u: the DSP has left nothing in the shared memory: it has not run since the phone was started\n", step);
	}

	announce("hand the image's header to TrustZone to check its signature (image 1), in a page of ours");
	if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("slpi: %u: no memory\n", step);
		return false;
	}
	memcpy((void *)page, image.header, image.header_size);
	for (vm_offset_t line = page; line < page + PAGE_SIZE; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	settle();
	result = scm("to take the sensor DSP's header", SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_SLPI, kvtophys(page), 0, &answer);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT TAKE THE HEADER: the call returns %d, its answer is %#llx\n", step, result, answer);
		return false;
	}
	printf("slpi: %u: TRUSTZONE ACCEPTS THE SENSOR DSP'S SIGNATURE FROM THIS KERNEL\n", step);

	announce("tell TrustZone where the image will be");
	result = scm("where the image will be", SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_SLPI, slpi_memory, image.size, &answer);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT TAKE THE PLACE: the call returns %d, its answer is %#llx\n", step, result, answer);
		return false;
	}
	printf("slpi: %u: TrustZone takes the place: %#x bytes at %#x\n", step, image.size, slpi_memory);
	return true;
}

/* ---- step 5: the image, in the DSP's memory --------------------------------------------------------- */

static bool image_written;

static uint64_t
segment_word(unsigned s, uint32_t at)
{
	uint64_t word = 0;

	for (unsigned b = 0; b < 8 && at + b < image.segment[s].file_size; b++) {
		word |= (uint64_t)image.segment[s].file[at + b] << (8 * b);
	}
	return word;
}

static uint8_t
segment_byte(unsigned s, uint32_t at)
{
	return at < image.segment[s].file_size ? image.segment[s].file[at] : 0;
}

static bool
step_image(void)
{
	volatile uint8_t *dsp_memory;
	uint64_t written = 0, cleared = 0, wrong = 0;

	if (image.segments == 0) {
		return false;
	}
	announce("put the image's segments into the sensor DSP's reserved memory, with zeroes where a segment is longer than its "
	    "file, and read them back");
	dsp_memory = (volatile uint8_t *)ml_io_map_unmappable(slpi_memory, slpi_memory_size, VM_WIMG_WCOMB);
	snprintf(last_write, sizeof(last_write), "step %u wrote the image at %#x", step, slpi_memory);
	for (unsigned s = 0; s < image.segments; s++) {
		uint32_t at = image.segment[s].at, i = 0, size = image.segment[s].memory_size;

		/* Keep exact segment boundaries. Most MDTs are word-aligned, but the UMI image ends
		 * one read-only segment on a four-byte boundary, before its separate BSS segment. */
		while (i < size && ((at + i) & 7)) {
			dsp_memory[at + i] = segment_byte(s, i);
			i++;
		}
		for (; i + 8 <= size; i += 8) {
			volatile uint64_t *to = (volatile uint64_t *)(dsp_memory + at + i);

			*to = segment_word(s, i);
		}
		for (; i < size; i++) {
			dsp_memory[at + i] = segment_byte(s, i);
		}
		written += image.segment[s].file_size;
		cleared += image.segment[s].memory_size - image.segment[s].file_size;
	}
	settle();
	for (unsigned s = 0; s < image.segments; s++) {
		uint32_t at = image.segment[s].at, i = 0, size = image.segment[s].memory_size;

		while (i < size && ((at + i) & 7)) {
			wrong += dsp_memory[at + i] != segment_byte(s, i);
			i++;
		}
		for (; i + 8 <= size; i += 8) {
			volatile uint64_t *from = (volatile uint64_t *)(dsp_memory + at + i);

			wrong += *from != segment_word(s, i);
		}
		for (; i < size; i++) {
			wrong += dsp_memory[at + i] != segment_byte(s, i);
		}
	}
	printf("slpi: %u: %u segments, %llu bytes written and %llu cleared; read back, %llu bytes differ\n", step,
	    image.segments, written, cleared, wrong);
	settle();
	ml_io_unmap((vm_offset_t)dsp_memory, slpi_memory_size);
	image_written = wrong == 0;
	image_forget();                         /* (it is in the DSP's memory now: what was read of the root, given back) */
	return image_written;
}

/* ---- step 6: our SMP2P item ------------------------------------------------------------------------ */

static struct block smem_lock = { "shared memory's lock", 0x01f43000, 0x1000 };
#define LOCK_OWNER              0x000
#define LOCK_US                 1u

/* An item made in the partition, as Linux's qcom_smem_alloc_private() makes one. */
static bool
smem_private_item_make(uint32_t partition, uint32_t item, uint32_t bytes)
{
	struct smem_partition header;
	struct smem_entry entry;
	const uint32_t item_size = (bytes + 7) & ~7u, need_bytes = sizeof(entry) + item_size;
	uint32_t owner = ~0u, at;
	bool made = false;

	lck_mtx_lock(&hakios_smem_alloc_lock);         /* (the Wi-Fi's start allocates under the same hardware lock) */
	need(&smem_lock);
	printf("slpi: %u: about to take the lock (%#x), write an entry for item %u with %u bytes behind it at the partition's mark, "
	    "move the mark by %u, and release the lock\n", step, smem_lock.phys + LOCK_OWNER, item, item_size, need_bytes);
	snprintf(last_write, sizeof(last_write), "step %u took the shared memory's lock for item %u", step, item);
	for (uint32_t ms = 0; ms <= 1000; ms++) {
		wr(smem_lock.base + LOCK_OWNER, LOCK_US);
		owner = rd(smem_lock.base + LOCK_OWNER);
		if (owner == LOCK_US) {
			break;
		}
		sleep_ms(1);
	}
	if (owner != LOCK_US) {
		printf("slpi: %u: THE LOCK IS HELD BY PROCESSOR %u AND STAYS SO FOR A SECOND: nothing is written\n", step, owner);
		lck_mtx_unlock(&hakios_smem_alloc_lock);
		return false;
	}
	if (!smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.free_cached ||
	    header.free_cached > header.size) {
		printf("slpi: %u: the partition's marks make no sense: nothing is written\n", step);
		goto out;
	}
	for (at = sizeof(header); at < header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY || entry.size > header.size) {
			break;
		}
		if (entry.item == item) {
			printf("slpi: %u: item %u appeared while the allocation lock was held: nothing is written\n", step, item);
			goto out;
		}
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	if (at != header.free_uncached) {
		printf("slpi: %u: the partition's entries do not end at its mark (+%#x, the mark is +%#x), or the item has appeared: "
		    "nothing is written\n", step, at, header.free_uncached);
		goto out;
	}
	if (at + need_bytes > header.free_cached) {
		printf("slpi: %u: no room: %u bytes wanted, %u free: nothing is written\n", step, need_bytes, header.free_cached - at);
		goto out;
	}
	smem_poke(partition + at, SMEM_CANARY | item << 16);
	smem_poke(partition + at + 4, item_size);
	smem_poke(partition + at + 8, item_size - bytes);
	smem_poke(partition + at + 12, 0);
	for (uint32_t offset = 0; offset < item_size; offset += 4) {
		smem_poke(partition + at + sizeof(entry) + offset, 0);
	}
	settle();
	smem_poke(partition + __offsetof(struct smem_partition, free_uncached), at + need_bytes);
	settle();
	made = true;
out:
	wr(smem_lock.base + LOCK_OWNER, 0);
	printf("slpi: %u: the lock is released (it reads %u)\n", step, rd(smem_lock.base + LOCK_OWNER));
	lck_mtx_unlock(&hakios_smem_alloc_lock);
	return made;
}

/* Publish the APSS side of the CDSP edge, before the CDSP is released from reset. */
bool
hakios_thyme_cdsp_publish(void)
{
	static struct smem_item found[512];
	uint32_t size = 0;
	uint32_t at = smem_find_item(CDSP_PID, CDSP_SMP2P_OUTBOUND, &size, found, sizeof(found) / sizeof(found[0]));
	struct smp2p words;
	if (at == 0) {
		uint32_t cacheline = 0, partition_size = 0;
		uint32_t partition = smem_partition(SMEM_US, CDSP_PID, &cacheline, &partition_size);
		if (partition == 0 || !smem_private_item_make(partition, CDSP_SMP2P_OUTBOUND, sizeof(words))) {
			printf("UMI cdsp: cannot allocate APSS SMP2P item 432\n");
			return false;
		}
		at = smem_find_item(CDSP_PID, CDSP_SMP2P_OUTBOUND, &size, found, sizeof(found) / sizeof(found[0]));
		if (at == 0 || size != sizeof(words) || (at & 3u) != 0) {
			return false;
		}
		smem_poke(at, SMP2P_MAGIC);
		smem_poke(at + SMP2P_AT_PROCESSORS, SMEM_US | CDSP_PID << 16);
		uint32_t name[4] = { 0 };
		strlcpy((char *)name, OUR_ENTRY_STOP, sizeof(name));
		for (unsigned i = 0; i < sizeof(name) / sizeof(name[0]); i++) {
			smem_poke(at + SMP2P_AT_NAME(0) + i * sizeof(name[0]), name[i]);
		}
		smem_poke(at + SMP2P_AT_COUNTS, 16u | (1u << 16));
		settle();
		/* Publish version last, with no optional restart feature negotiated. */
		smem_poke(at + SMP2P_AT_VERSION, SMP2P_VERSION);
		settle();
	}
	bool valid = size == sizeof(words) && smem_peek(at, &words, sizeof(words)) &&
	    words.magic == SMP2P_MAGIC && words.version == SMP2P_VERSION &&
	    words.local == SMEM_US && words.remote == CDSP_PID &&
	    words.valid == 1 && words.total == 16 &&
	    smp2p_entry(&words, OUR_ENTRY_STOP) == 0 && words.entry[0].value == 0;
	printf("UMI cdsp: APSS SMP2P item 432 valid=%d\n", valid);
	return valid;
}

void
hakios_thyme_cdsp_kick(void)
{
	need(&ipcc);
	if (ipcc.base != 0) {
		wr(ipcc.base + IPCC_SEND, IPCC_CDSP << 16 | IPCC_SMP2P);
		printf("UMI cdsp: sent APSS SMP2P notification (IPCC 6:2)\n");
	}
}

/* Our SMP2P item and GLINK's 16 KiB host-to-DSP queue are private items in this partition. */
static bool
our_item_make(uint32_t partition)
{
	return smem_private_item_make(partition, ITEM_SMP2P_OURS, sizeof(struct smp2p));
}

/* Repair a malformed old entry only when its allocation is exactly the requested size. */
static bool
smem_private_item_repair_padding(uint32_t partition, uint32_t item, uint32_t bytes)
{
	struct smem_partition header;
	struct smem_entry entry;
	const uint32_t item_size = (bytes + 7) & ~7u, expected_padding = item_size - bytes;
	uint32_t owner = ~0u, at;
	bool repaired = false;

	lck_mtx_lock(&hakios_smem_alloc_lock);
	need(&smem_lock);
	for (uint32_t ms = 0; ms <= 1000; ms++) {
		wr(smem_lock.base + LOCK_OWNER, LOCK_US);
		owner = rd(smem_lock.base + LOCK_OWNER);
		if (owner == LOCK_US) {
			break;
		}
		sleep_ms(1);
	}
	if (owner != LOCK_US) {
		printf("slpi: %u: cannot inspect item %u: shared-memory lock stays with processor %u\n", step, item, owner);
		goto out;
	}
	if (!smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.free_cached ||
	    header.free_cached > header.size) {
		printf("slpi: %u: cannot inspect item %u: the partition's marks make no sense\n", step, item);
		goto out;
	}
	for (at = sizeof(header); at < header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY || entry.size > header.size) {
			break;
		}
		if (entry.item == item) {
			if (entry.size != item_size || entry.padding_header != 0 || entry.padding_data > entry.size) {
				printf("slpi: %u: item %u cannot be repaired safely: allocation %u bytes, padding %u/%u\n", step, item,
				    entry.size, entry.padding_header, entry.padding_data);
				goto out;
			}
			if (entry.padding_data != expected_padding) {
				printf("slpi: %u: correcting item %u padding from %u to %u bytes; its allocation remains %u bytes\n", step,
				    item, entry.padding_data, expected_padding, entry.size);
				smem_poke(partition + at + 8, expected_padding | (uint32_t)entry.padding_header << 16);
				settle();
			}
			repaired = true;
			break;
		}
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	if (!repaired) {
		printf("slpi: %u: item %u was not found in this private partition to repair\n", step, item);
	}
out:
	if (owner == LOCK_US) {
		wr(smem_lock.base + LOCK_OWNER, 0);
	}
	lck_mtx_unlock(&hakios_smem_alloc_lock);
	return repaired;
}

static void glink_reset(void);

static bool
step_our_item(void)
{
	struct smem_partition header;
	struct smp2p ours;
	uint32_t cacheline = 0, size = 0, partition, entries, name[4] = { 0 };

	announce("look for an SMP2P item of ours (430) in our partition with the sensor DSP, make it if there is none, and fill it in");
	partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		printf("slpi: %u: there is no such partition\n", step);
		return false;
	}
	our_item = our_item_find();
	if (our_item != 0) {
		printf("slpi: %u: item %u is there, at %#lx: a kernel before this one made it, and it is used again\n", step,
		    ITEM_SMP2P_OURS, SMEM_PHYS + our_item);
	} else {
		if (!our_item_make(partition)) {
			return false;
		}
		our_item = our_item_find();
		if (our_item == 0) {
			printf("slpi: %u: THE ITEM IS NOT FOUND where it was just made\n", step);
			return false;
		}
		printf("slpi: %u: item %u made, at %#lx\n", step, ITEM_SMP2P_OURS, SMEM_PHYS + our_item);
	}
	/* zeroes; from processor 0 to 2, room for 16 entries, "master-kernel" at zero and
	 * "sleepstate" at one, feature bit 0; last the version */
	snprintf(last_write, sizeof(last_write), "step %u filled in our SMP2P item", step);
	for (uint32_t at = 0; at < sizeof(ours); at += 4) {
		smem_poke(our_item + at, 0);
	}
	settle();
	smem_poke(our_item, SMP2P_MAGIC);
	smem_poke(our_item + SMP2P_AT_PROCESSORS, SMEM_US | SMEM_SLPI << 16);
	strlcpy((char *)name, OUR_ENTRY_STOP, sizeof(name));
	for (uint32_t word = 0; word < 4; word++) {
		smem_poke(our_item + SMP2P_AT_NAME(0) + 4 * word, name[word]);
	}
	/* The phone's dt gives the dsps block four entries: "master-kernel", "slave-kernel",
	 * "sleepstate" and "sleepstate_see" (qcom,smp2p-dsps). The DSP makes the two that are
	 * its own; the two of the AP's come from here, and the sensor framework's
	 * sns_sig_remote_proc_state thread reads "sleepstate" -- without it the framework's
	 * remote-process-state sensor never gets an entry. slpi_sleep=0 leaves it out. */
	entries = 1;
	if (slpi_sleep != 0) {
		memset(name, 0, sizeof(name));
		strlcpy((char *)name, OUR_ENTRY_SLEEP, sizeof(name));
		for (uint32_t word = 0; word < 4; word++) {
			smem_poke(our_item + SMP2P_AT_NAME(1) + 4 * word, name[word]);
		}
		smem_poke(our_item + SMP2P_AT_VALUE(1), slpi_sleep_value);
		entries = 2;
	}
	smem_poke(our_item + SMP2P_AT_COUNTS, 16 | entries << 16);
	smem_poke(our_item + SMP2P_AT_VERSION, SMP2P_RESTART_ACKS << 8);
	settle();
	smem_poke(our_item + SMP2P_AT_VERSION, SMP2P_RESTART_ACKS << 8 | SMP2P_VERSION);
	settle();
	smp2p_agreed = smp2p_restart_acks = smp2p_restart_acked = false;
	need(&ipcc);
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	if (!smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC || smp2p_entry(&ours, OUR_ENTRY_STOP) < 0
	    || (slpi_sleep != 0 && smp2p_entry(&ours, OUR_ENTRY_SLEEP) < 0)) {
		printf("slpi: %u: OUR ITEM DOES NOT READ BACK AS WRITTEN\n", step);
		return false;
	}
	show_words("our item reads back", &ours);
	{
		uint32_t queue_size = 0, queue = smem_item(ITEM_GLINK_OUR_QUEUE, &queue_size);

		if (queue != 0) {
			if (queue_size != 0x4000) {
				printf("slpi: %u: GLINK's host queue (item %u) reads as %u bytes; checking its private allocation\n", step,
				    ITEM_GLINK_OUR_QUEUE, queue_size);
				if (!smem_private_item_repair_padding(partition, ITEM_GLINK_OUR_QUEUE, 0x4000)) {
					return false;
				}
				queue = smem_item(ITEM_GLINK_OUR_QUEUE, &queue_size);
				if (queue == 0 || queue_size != 0x4000) {
					printf("slpi: %u: GLINK's host queue (item %u) remains the wrong size (%u; expected 16384)\n", step,
					    ITEM_GLINK_OUR_QUEUE, queue_size);
					return false;
				}
			}
			printf("slpi: %u: GLINK's host queue (item %u) is already there, at %#lx, %u bytes\n", step,
			    ITEM_GLINK_OUR_QUEUE, SMEM_PHYS + queue, queue_size);
		} else {
			if (!smem_private_item_make(partition, ITEM_GLINK_OUR_QUEUE, 0x4000)) {
				return false;
			}
			queue = smem_item(ITEM_GLINK_OUR_QUEUE, &queue_size);
			if (queue == 0 || queue_size != 0x4000) {
				printf("slpi: %u: GLINK's host queue (item %u) did not read back at 16384 bytes\n", step,
				    ITEM_GLINK_OUR_QUEUE);
				return false;
			}
			printf("slpi: %u: made GLINK's host queue (item %u), at %#lx, %u bytes\n", step,
			    ITEM_GLINK_OUR_QUEUE, SMEM_PHYS + queue, queue_size);
		}
	}
	{
		uint32_t descriptor_size = 0, descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &descriptor_size);

		if (descriptor == 0) {
			if (!smem_private_item_make(partition, ITEM_GLINK_DESCRIPTOR, 32)) {
				return false;
			}
			descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &descriptor_size);
			if (descriptor == 0 || descriptor_size != 32) {
				printf("slpi: %u: GLINK's descriptor (item %u) did not read back at 32 bytes\n", step,
				    ITEM_GLINK_DESCRIPTOR);
				return false;
			}
			for (uint32_t at = 0; at < 32; at += 4) {
				smem_poke(descriptor + at, 0);
			}
			settle();
			printf("slpi: %u: made GLINK's descriptor (item %u), at %#lx, 32 bytes\n", step,
			    ITEM_GLINK_DESCRIPTOR, SMEM_PHYS + descriptor);
		} else if (descriptor_size != 32) {
			printf("slpi: %u: GLINK's descriptor (item %u) is %u bytes, not 32\n", step,
			    ITEM_GLINK_DESCRIPTOR, descriptor_size);
			return false;
		} else {
			printf("slpi: %u: GLINK's descriptor (item %u) is already there, at %#lx\n", step,
			    ITEM_GLINK_DESCRIPTOR, SMEM_PHYS + descriptor);
		}
	}
	glink_reset();
	return true;
}

/*
 * Announce the AP's sleep state in the entry the DSP's remote-process-state
 * sensor reads. The value is already there when the DSP starts (step_our_item
 * writes it); after the DSP is up, one more write with the SMP2P doorbell is
 * its event, and the 0 in between is a real transition for a sensor that only
 * acts on changes.
 */
static void
say_sleepstate(uint32_t value)
{
	struct smp2p ours;
	int entry;

	if (slpi_sleep == 0 || our_item == 0) {
		return;
	}
	if (!smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC ||
	    (entry = smp2p_entry(&ours, OUR_ENTRY_SLEEP)) < 0) {
		return;
	}
	need(&ipcc);
	snprintf(last_write, sizeof(last_write), "step %u announced the AP's sleep state", step);
	smem_poke(our_item + SMP2P_AT_VALUE((uint32_t)entry), 0);
	settle();
	smem_poke(our_item + SMP2P_AT_VALUE((uint32_t)entry), value);
	settle();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	printf("slpi: %u: the AP's sleep state is %#x in the \"%s\" entry, and the DSP has its doorbell\n", step, value,
	    OUR_ENTRY_SLEEP);
}

/* ---- step 7: the DSP, started ---------------------------------------------------------------------- */

/*
 * Android's kernel (this phone, dmesg): the image loaded at 8.92 s, "brought out of reset" at
 * 9.10, "error ready" 40 ms later; the sensor services' protection domain up at 9.39.
 * Here (runs 085341 and later): the DSP's SMP2P item appears 17 ms after TrustZone returns, with
 * a ring of its SMP2P and GLINK doorbells; at 41 ms "slave-kernel" says 6, up and asking for its
 * own power, and our request for the rails is given back; at 2.2 s it adds "sleepstate_see".
 * Asked to stop, it acknowledges within 25 ms (0x10e), and it starts again in the same session.
 */
static uint32_t fastrpc_early;           /* boot-arg fastrpc_early: the listener as the link opens, not after the QRTR listen */
static uint64_t dsp_boot_started;        /* timestamp (us) when TrustZone let the sensor DSP out of reset */
static uint64_t fastrpc_registered_us;   /* us after dsp_boot_started when adsp_default_listener_register returned */

static bool
step_start(void)
{
	struct smp2p words, last;
	uint64_t answer = ~0ull, started, now, ready_at = 0, limit;
	uint32_t state = 0, rang, changes = 0, wait_seconds = 10;
	int32_t result;
	bool have, spoke = false, handed_over = false;

	if (!image_written) {
		printf("slpi: %u: the image is not in place\n", step);
		return false;
	}
	PE_parse_boot_argn("slpi_wait", &wait_seconds, sizeof(wait_seconds));
	PE_parse_boot_argn("fastrpc_early", &fastrpc_early, sizeof(fastrpc_early));
	bzero(&last, sizeof(last));
	have = dsp_words(&last);
	announce("listen for the sensor DSP's doorbells, ask RPMh for its rails, tell the always-on processor that its image is "
	    "loaded, and ask TrustZone to authenticate the image and let the DSP out of reset");
	need(&ipcc);
	for (unsigned i = 0; i < 8 && (rang = rd(ipcc.base + IPCC_RECEIVED)) != IPCC_NOBODY && rang >> 16 == IPCC_SLPI; i++) {
		put(&ipcc, "heard", IPCC_CLEAR, rang);
	}
	put(&ipcc, "listened for", IPCC_ENABLE, IPCC_SLPI << 16 | IPCC_SMP2P);
	put(&ipcc, "listened for", IPCC_ENABLE, IPCC_SLPI << 16 | IPCC_GLINK);
	bzero(&doorbell, sizeof(doorbell));
	lck_mtx_lock(&dsp_lock);
	if (!rails(384)) {
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	rails_asked = true;
	if (!mailbox_send("{class: image, res: load_state, name: slpi, val: on}")) {
		rails(0);
		rails_asked = false;
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	result = scm("to authenticate the sensor DSP's image and start it", SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_SLPI, 0, 0,
	    &answer);
	doorbell.since = dsp_boot_started = started = now_us();
	fastrpc_registered_us = 0;
	image_written = false;
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT START THE SENSOR DSP: the call returns %d, its answer is %#llx\n", step, result,
		    answer);
		mailbox_send("{class: image, res: load_state, name: slpi, val: off}");
		rails(0);
		rails_asked = false;
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	dsp_started = true;
	lck_mtx_unlock(&dsp_lock);
	printf("slpi: %u: TRUSTZONE HAS AUTHENTICATED THE IMAGE AND LET THE SENSOR DSP OUT OF RESET; watching for %u s\n", step,
	    wait_seconds);
	limit = started + wait_seconds * 1000000ull;
	for (;;) {
		now = now_us();
		if (now >= limit || !dsp_started) {
			break;
		}
		doorbells();
		spoke = spoke || doorbell.glink + doorbell.smp2p != 0;
		if (dsp_words(&words) && (!have || memcmp(&words, &last, sizeof(words)) != 0)) {
			char when[64];

			snprintf(when, sizeof(when), "+%llu.%03llu ms: the DSP's item %s", (now - started) / 1000, (now - started) % 1000,
			    have ? "changes" : "APPEARS");
			if (changes++ < 40) {
				show_words(when, &words);
			}
			last = words;
			have = spoke = true;
			dsp_listen(&words);
			state = dsp_state(&words);
			if ((state & DSP_READY) && ready_at == 0) {
				ready_at = now;
				limit = now + 3000000ull;
				printf("slpi: %u: THE SENSOR DSP SAYS IT IS UP: \"slave-kernel\" says %#x, %llu.%03llu ms after TrustZone started "
				    "it\n", step, state, (now - started) / 1000, (now - started) % 1000);
				say_sleepstate(slpi_sleep_value);
			}
			if ((state & DSP_HANDOVER) && !handed_over) {
				handed_over = true;
				printf("slpi: %u: the DSP says it has asked for its own power (bit 2), %llu.%03llu ms after the start: ours is "
				    "given back\n", step, (now - started) / 1000, (now - started) % 1000);
				lck_mtx_lock(&dsp_lock);
				if (rails_asked) {
					rails(0);
					rails_asked = false;
				}
				lck_mtx_unlock(&dsp_lock);
			}
			if (state & DSP_FATAL) {
				printf("slpi: %u: THE SENSOR DSP SAYS IT HAS GIVEN UP\n", step);
				show_crash_reason();
				break;
			}
			if (fastrpc_early && ready_at != 0 && handed_over) {
				printf("slpi: %u: fastrpc_early: leaving watch at +%llu.%03llu ms so adsp_default_listener precedes SNS_REG_INIT\n",
				    step, (now - started) / 1000, (now - started) % 1000);
				return true;
			}
		}
		sleep_us(200);
	}
	printf("slpi: %u: the watch is over after %llu ms; its doorbells heard: GLINK %u, SMP2P %u\n", step,
	    (now_us() - started) / 1000, doorbell.glink, doorbell.smp2p);
	show_partition();
	if (our_item != 0 && smem_peek(our_item, &words, sizeof(words))) {
		show_words("our item (430) now", &words);
	}
	{
		/* (what is at the bottom of our partition, entry by entry, as it is now) */
		uint32_t cacheline = 0, size = 0, partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
		struct smem_partition header;
		struct smem_entry entry;

		if (partition != 0 && smem_peek(partition, &header, sizeof(header))) {
			printf("slpi: %u: the partition's header: hosts %u and %u, size %#x, free from the bottom at +%#x, from the top at "
			    "+%#x; the table's line size %u\n", step, header.host0, header.host1, header.size, header.free_uncached,
			    header.free_cached, cacheline);
			for (uint32_t at = sizeof(header), n = 0; at + sizeof(entry) <= header.size && n < 8; n++) {
				smem_peek(partition + at, &entry, sizeof(entry));
				printf("slpi: %u:   +%#x: canary %#x item %u size %u padding %u/%u\n", step, at, entry.canary, entry.item,
				    entry.size, entry.padding_data, entry.padding_header);
				if (entry.canary != SMEM_CANARY) {
					break;
				}
				at += sizeof(entry) + entry.padding_header + entry.size;
			}
		}
	}
	if (state & DSP_FATAL) {
		return false;
	}
	if (ready_at == 0) {
		printf("slpi: %u: %s\n", step, spoke ? "THE SENSOR DSP RUNS BUT HAS NOT SAID \"UP\"" : "NOT A WORD FROM THE SENSOR DSP");
		show_crash_reason();
	}
	return ready_at != 0;
}

/* ---- GLINK (hakios.wifi.c; items 478 to 480 of our partition with the sensor DSP) ------------------- */

#define GLINK_OUR_TAIL          0
#define GLINK_OUR_HEAD          4
#define GLINK_THEIR_TAIL        8
#define GLINK_THEIR_HEAD        12
#define GLINK_RESERVE           16

enum {
	GLINK_VERSION = 0, GLINK_VERSION_ACK = 1, GLINK_OPEN = 2, GLINK_CLOSE = 3, GLINK_OPEN_ACK = 4, GLINK_INTENT = 5,
	GLINK_DONE = 6, GLINK_INTENT_REQUEST = 7, GLINK_INTENT_REQUEST_ACK = 8, GLINK_DATA = 9, GLINK_CLOSE_ACK = 11,
	GLINK_DATA_MORE = 12, GLINK_READ_NOTIFY = 13, GLINK_DONE_REUSE = 14, GLINK_SIGNALS = 15,
};
#define GLINK_VERSION_1         1
#define GLINK_INTENT_REUSE      1u

struct glink_message {
	uint16_t command, param1;
	uint32_t param2;
};
enum {
	CDSP_GLINK_QUEUE_SIZE = 16384,
	CDSP_FASTRPC_LOCAL_ID = 1,
	CDSP_FASTRPC_MIN_TX_SIZE = 40,
	CDSP_FASTRPC_INTENT_SIZE = 64,
	CDSP_FASTRPC_MAX_INTENTS = 64,
};
static const char cdsp_fastrpc_name[] = "fastrpcglink-apps-dsp";
static struct {
	uint32_t descriptor, tx, rx;
	bool allocated, sent, remote_version, acknowledged;
	bool fastrpc_sent, fastrpc_ack;
	bool intent_offered, intent_requested;
	uint16_t fastrpc_remote_id;
	uint32_t remote_intent_size, remote_intent_id;
} cdsp_glink;

static int
cdsp_glink_find(void)
{
	static struct smem_item items[256];
	uint32_t cacheline = 0, part_size = 0;
	uint32_t part = smem_partition(SMEM_US, CDSP_PID, &cacheline, &part_size);
	unsigned count = smem_items(part, cacheline, items, sizeof(items) / sizeof(items[0]));
	uint32_t descriptor = 0, tx = 0, rx = 0;
	for (unsigned i = 0; i < count && i < sizeof(items) / sizeof(items[0]); i++) {
		const struct smem_item *entry = &items[i];
		switch (entry->item) {
		case ITEM_GLINK_DESCRIPTOR:
			if (descriptor != 0 || entry->size != 32 || (entry->offset & 3u) != 0) {
				return -1;
			}
			descriptor = entry->offset;
			break;
		case ITEM_GLINK_OUR_QUEUE:
		case ITEM_GLINK_THEIR_QUEUE: {
			uint32_t *queue = entry->item == ITEM_GLINK_OUR_QUEUE ? &tx : &rx;
			if (*queue != 0 || entry->size != CDSP_GLINK_QUEUE_SIZE || (entry->offset & 7u) != 0) {
				return -1;
			}
			*queue = entry->offset;
			break;
		}
		}
	}
	if (descriptor == 0 || rx == 0) {
		return 0;
	}
	if (tx == 0) {
		if (cdsp_glink.allocated || !smem_private_item_make(part, ITEM_GLINK_OUR_QUEUE, CDSP_GLINK_QUEUE_SIZE)) {
			return -1;
		}
		cdsp_glink.allocated = true;
		return 0;
	}
	if (!cdsp_glink.allocated || smem_word(descriptor + GLINK_OUR_HEAD) != 0 ||
	    smem_word(descriptor + GLINK_THEIR_TAIL) != 0) {
		return -1; /* Never attach to or reset an inherited active edge. */
	}
	cdsp_glink.descriptor = descriptor;
	cdsp_glink.tx = tx;
	cdsp_glink.rx = rx;
	printf("UMI cdsp: GLINK private queues found, tx=%u rx=%u\n", CDSP_GLINK_QUEUE_SIZE, CDSP_GLINK_QUEUE_SIZE);
	return 1;
}

static bool
cdsp_glink_index_ok(uint32_t value)
{
	return value < CDSP_GLINK_QUEUE_SIZE && (value & 7u) == 0;
}

static bool
cdsp_glink_send(struct glink_message message, const char *body, uint32_t length)
{
	uint32_t descriptor = cdsp_glink.descriptor;
	uint32_t head = smem_word(descriptor + GLINK_OUR_HEAD);
	uint32_t tail = smem_word(descriptor + GLINK_OUR_TAIL);
	if (!cdsp_glink_index_ok(head) || !cdsp_glink_index_ok(tail)) {
		return false;
	}
	uint32_t bytes = (sizeof(message) + length + 7) & ~7u;
	uint32_t room = tail <= head ? CDSP_GLINK_QUEUE_SIZE - head + tail : tail - head;
	if (room < GLINK_RESERVE + bytes) {
		return false;
	}
	need(&ipcc);
	if (ipcc.base == 0) {
		return false;
	}
	smem_poke(cdsp_glink.tx + head, message.command | ((uint32_t)message.param1 << 16));
	smem_poke(cdsp_glink.tx + head + 4, message.param2);
	for (uint32_t i = 0; i < bytes - sizeof(message); i += 4) {
		uint32_t word = 0;
		if (i < length) {
			memcpy(&word, body + i, MIN(length - i, sizeof(word)));
		}
		smem_poke(cdsp_glink.tx + (head + sizeof(message) + i) % CDSP_GLINK_QUEUE_SIZE, word);
	}
	settle();
	smem_poke(descriptor + GLINK_OUR_HEAD, (head + bytes) % CDSP_GLINK_QUEUE_SIZE);
	settle();
	wr(ipcc.base + IPCC_SEND, IPCC_CDSP << 16 | IPCC_GLINK);
	return true;
}

static bool
cdsp_glink_control(uint16_t command)
{
	return cdsp_glink_send((struct glink_message){ command, GLINK_VERSION_1, 0 }, NULL, 0);
}

static int
cdsp_glink_fastrpc(struct glink_message message, uint32_t tail, uint32_t waiting)
{
	if (message.command == GLINK_OPEN_ACK && message.param1 == CDSP_FASTRPC_LOCAL_ID) {
		cdsp_glink.fastrpc_ack = true;
		printf("UMI cdsp: GLINK FastRPC OPEN_ACK local=%u\n", message.param1);
		return sizeof(message);
	}
	if (message.command != GLINK_OPEN || message.param1 == 0) {
		return -1;
	}
	char name[33];
	uint32_t length = message.param2 & 0xffffu;
	if (length < 2 || length > sizeof(name)) {
		return -1;
	}
	uint32_t frame_size = (sizeof(message) + length + 7) & ~7u;
	if (waiting < frame_size) {
		return 0;
	}
	for (uint32_t i = 0; i < length; i++) {
		uint32_t offset = (tail + sizeof(message) + i) % CDSP_GLINK_QUEUE_SIZE;
		if (!smem_peek(cdsp_glink.rx + offset, &name[i], 1)) {
			return -1;
		}
	}
	if (memchr(name, '\0', length) != &name[length - 1]) {
		return -1;
	}
	if (strcmp(name, cdsp_fastrpc_name) == 0) {
		if (cdsp_glink.fastrpc_remote_id != 0 && cdsp_glink.fastrpc_remote_id != message.param1) {
			return -1;
		}
		if (!cdsp_glink_send((struct glink_message){ GLINK_OPEN_ACK, message.param1, 0 }, NULL, 0)) {
			return -1;
		}
		cdsp_glink.fastrpc_remote_id = message.param1;
		printf("UMI cdsp: GLINK acknowledged FastRPC OPEN remote=%u\n", message.param1);
	}
	return frame_size;
}

static int
cdsp_glink_intents(struct glink_message message, uint32_t tail, uint32_t waiting)
{
	if (cdsp_glink.fastrpc_remote_id == 0 || message.param1 != cdsp_glink.fastrpc_remote_id) {
		return -1;
	}
	if (message.command == GLINK_INTENT_REQUEST_ACK && cdsp_glink.intent_requested) {
		printf("UMI cdsp: GLINK FastRPC intent request %s\n", message.param2 ? "granted" : "denied");
		return message.param2 ? (int)sizeof(message) : -1;
	}
	if (message.command != GLINK_INTENT || message.param2 == 0 || message.param2 > CDSP_FASTRPC_MAX_INTENTS) {
		return -1;
	}
	uint32_t pair[2];
	uint32_t bytes = sizeof(message) + message.param2 * sizeof(pair);
	if (waiting < bytes) {
		return 0;
	}
	uint32_t largest = 0, largest_id = 0;
	for (uint32_t i = 0; i < message.param2; i++) {
		uint32_t off = (tail + sizeof(message) + i * sizeof(pair)) % CDSP_GLINK_QUEUE_SIZE;
		if (!smem_peek(cdsp_glink.rx + off, pair, sizeof(pair))) {
			return -1;
		}
		/* Intent IDs are allocated by the sender and can start at zero. */
		if (pair[0] == 0) {
			printf("UMI cdsp: GLINK FastRPC empty intent id=%u\n", pair[1]);
			return -1;
		}
		if (pair[0] > largest) {
			largest = pair[0];
			largest_id = pair[1];
		}
	}
	if (largest > cdsp_glink.remote_intent_size) {
		cdsp_glink.remote_intent_size = largest;
		cdsp_glink.remote_intent_id = largest_id;
	}
	printf("UMI cdsp: GLINK FastRPC remote intents=%u largest=%u id=%u\n", message.param2, largest, largest_id);
	return bytes;
}

static bool
cdsp_glink_intents_ready(void)
{
	return cdsp_glink.intent_offered && cdsp_glink.remote_intent_size >= CDSP_FASTRPC_MIN_TX_SIZE;
}

/* Keys thread only. 0: keep polling, 1: requested handshake completed, -1: stop. */
int hakios_thyme_cdsp_glink_step(unsigned stage, bool *negotiated, bool *opened);

int
hakios_thyme_cdsp_glink_step(unsigned stage, bool *negotiated, bool *opened)
{
	bool open_fastrpc = stage >= 4;
	bool exchange_intents = stage >= 5;
	*opened = cdsp_glink.fastrpc_ack && cdsp_glink.fastrpc_remote_id != 0;
	*negotiated = cdsp_glink.acknowledged && cdsp_glink.remote_version;
	if (cdsp_glink.descriptor == 0) {
		int found = cdsp_glink_find();
		if (found != 1) {
			return found;
		}
	}
	if (!cdsp_glink.sent) {
		if (!cdsp_glink_control(GLINK_VERSION)) {
			return -1;
		}
		cdsp_glink.sent = true;
		printf("UMI cdsp: GLINK sent VERSION 1 features=0\n");
	}
	if (open_fastrpc && *negotiated && !cdsp_glink.fastrpc_sent) {
		const uint32_t size = sizeof(cdsp_fastrpc_name);
		if (!cdsp_glink_send((struct glink_message){ GLINK_OPEN, CDSP_FASTRPC_LOCAL_ID, size },
		    cdsp_fastrpc_name, size)) {
			return -1;
		}
		cdsp_glink.fastrpc_sent = true;
		printf("UMI cdsp: GLINK sent FastRPC OPEN local=%u\n", CDSP_FASTRPC_LOCAL_ID);
	}
	uint32_t descriptor = cdsp_glink.descriptor;
	uint32_t head = smem_word(descriptor + GLINK_THEIR_HEAD);
	uint32_t tail = smem_word(descriptor + GLINK_THEIR_TAIL);
	if (!cdsp_glink_index_ok(head) || !cdsp_glink_index_ok(tail)) {
		return -1;
	}
	if (exchange_intents && *opened && !cdsp_glink.intent_offered) {
		const uint32_t pair[] = { CDSP_FASTRPC_INTENT_SIZE, 1 };
		if (!cdsp_glink_send((struct glink_message){ GLINK_INTENT, CDSP_FASTRPC_LOCAL_ID, 1 },
		    (const char *)pair, sizeof(pair))) {
			return -1;
		}
		cdsp_glink.intent_offered = true;
		printf("UMI cdsp: GLINK offered FastRPC receive intent id=1 size=%u\n", pair[0]);
	}
	if (exchange_intents && cdsp_glink_intents_ready()) {
		return 1;
	}
	if (head == tail) {
		if (exchange_intents && *opened && !cdsp_glink.intent_requested) {
			if (!cdsp_glink_send((struct glink_message){ GLINK_INTENT_REQUEST, CDSP_FASTRPC_LOCAL_ID,
			    CDSP_FASTRPC_INTENT_SIZE }, NULL, 0)) {
				return -1;
			}
			cdsp_glink.intent_requested = true;
			printf("UMI cdsp: GLINK requested FastRPC receive intent size=%u\n", CDSP_FASTRPC_INTENT_SIZE);
		}
		return 0;
	}
	struct glink_message message;
	int consumed = sizeof(message);
	settle();
	if (!smem_peek(cdsp_glink.rx + tail, &message, sizeof(message))) {
		return -1;
	}
	if (message.command == GLINK_VERSION && message.param1 == GLINK_VERSION_1) {
		if (!cdsp_glink_control(GLINK_VERSION_ACK)) {
			return -1;
		}
		cdsp_glink.remote_version = true;
		printf("UMI cdsp: GLINK received VERSION 1 features=%#x, sent VERSION_ACK\n", message.param2);
	} else if (message.command == GLINK_VERSION_ACK && message.param1 == GLINK_VERSION_1 &&
	    message.param2 == 0) {
		cdsp_glink.acknowledged = true;
		printf("UMI cdsp: GLINK received VERSION_ACK 1 features=0\n");
	} else if (open_fastrpc && *negotiated) {
		uint32_t waiting = head >= tail ? head - tail : CDSP_GLINK_QUEUE_SIZE - tail + head;
		if (exchange_intents && (message.command == GLINK_INTENT || message.command == GLINK_INTENT_REQUEST_ACK)) {
			consumed = cdsp_glink_intents(message, tail, waiting);
		} else {
			consumed = cdsp_glink_fastrpc(message, tail, waiting);
		}
	} else {
		consumed = -1;
	}
	if (consumed <= 0) {
		if (consumed < 0) {
			printf("UMI cdsp: GLINK left frame cmd=%u version/id=%u data=%#x in RX\n",
			    message.command, message.param1, message.param2);
		}
		return consumed;
	}
	settle();
	smem_poke(descriptor + GLINK_THEIR_TAIL, (tail + (uint32_t)consumed) % CDSP_GLINK_QUEUE_SIZE);
	*negotiated = cdsp_glink.acknowledged && cdsp_glink.remote_version;
	*opened = cdsp_glink.fastrpc_ack && cdsp_glink.fastrpc_remote_id != 0;
	return exchange_intents ? cdsp_glink_intents_ready() : open_fastrpc ? *opened : *negotiated;
}

struct glink_packet {
	struct glink_packet *next;
	uint32_t length;
	uint8_t data[];
};

/*
 * The channels we answer when the DSP opens them, each with our number for it and the intents
 * we give it when it is open both ways (how many buffers of which size the DSP may send into):
 * IPCRTR, which carries QRTR (dt: qcom,intents of qcom,slpi_qrtr), and apr_audio_svc, which
 * carries APR, the sensor services' own protocol (below; Android's apr_tal_rpmsg.c asks for no
 * particular intents: what the DSP sends there is a few hundred bytes, up to a few kilobytes).
 */
enum { CHANNEL_QRTR, CHANNEL_APR, CHANNEL_PMIC, CHANNEL_FASTRPC, CHANNEL_DIAG, CHANNELS };

struct glink_channel {
	const char *name;
	uint32_t ours;                          /* our number for it */
	struct {
		uint32_t size, count;
	} intents[3];
	uint32_t theirs;                        /* the DSP's number for it; 0: it has not opened it */
	bool asked, acknowledged, open;         /* our open sent; acknowledged; both ways done and our intents told */
	bool request_answered, request_granted; /* our last request for an intent */
	struct {
		uint32_t id, size;
		bool there, in_use;
	} their_intents[64];                    /* what we may send into */
	struct {
		uint32_t size, fill;
		uint8_t *data;
	} our_intents[24];                      /* what the DSP may send into; an intent's number is its place here + 1 */
	uint32_t our_intent_count;
	struct glink_packet *first, *last;      /* received, in order */
};

static LCK_MTX_DECLARE(glink_lock, &slpi_lock_group);
static struct {
	uint32_t descriptor, ours, ours_size, theirs, theirs_size;
	bool up, broken;
	uint32_t features;
	bool agreed;
	/* what the link's control messages did, for the teardown summary: the
	 * boot log keeps its first 256 KB and its last 1 MB, and these lines
	 * fall between them in a long run. */
	uint32_t sent[16];
	uint32_t seen[16];
	struct glink_channel channel[CHANNELS];
	uint32_t said, heard, trace;
	char others[4][33];                     /* the channels the DSP opens that nobody here speaks (for the log) */
} glink = {
	.channel = {
		[CHANNEL_QRTR] = { .name = "IPCRTR", .ours = 1, .intents = { { 0x800, 5 }, { 0x2000, 3 }, { 0x4400, 2 } } },
		[CHANNEL_APR] = { .name = "apr_audio_svc", .ours = 2, .intents = { { 0x200, 8 }, { 0x1000, 4 }, { 0x2000, 2 } } },
		/* the battery manager's (battmgr below): answers of a few dozen bytes, a name of 128 */
		[CHANNEL_PMIC] = { .name = "PMIC_RTR_SLPI_APPS", .ours = 3, .intents = { { 0x200, 6 }, { 0x1000, 2 }, { 0, 0 } } },
		/* the DSP's FastRPC: the AP serves its registry files (dt: qcom,msm_fastrpc_rpmsg, intents 0x64 x 64) */
		[CHANNEL_FASTRPC] = { .name = "fastrpcglink-apps-dsp", .ours = 4, .intents = { { 0x64, 24 }, { 0, 0 }, { 0, 0 } } },
		/*
		 * The DSP's diag router, if it registers one: the sensor framework's own log goes through it, and
		 * nothing else on this boot has shown where the sensor process stops. Opening a channel nobody
		 * answers is harmless; the link says whether it was acknowledged.
		 */
		[CHANNEL_DIAG] = { .name = "DIAG", .ours = 5, .intents = { { 0x1000, 4 }, { 0x2000, 2 }, { 0, 0 } } },
	},
};

static struct glink_channel *
glink_theirs(uint32_t theirs)
{
	for (unsigned c = 0; c < CHANNELS; c++) {
		if (glink.channel[c].theirs != 0 && glink.channel[c].theirs == theirs) {
			return &glink.channel[c];
		}
	}
	return NULL;
}

static bool
glink_find(void)
{
	uint32_t size = 0;

	glink.descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);
	/* (the descriptor and both queues are read and written without further checks: all three must lie inside the SMEM window) */
	if (glink.descriptor == 0 || size != 32 || (uint64_t)glink.descriptor + size > SMEM_SIZE) {
		return false;
	}
	glink.ours = smem_item(ITEM_GLINK_OUR_QUEUE, &glink.ours_size);
	glink.theirs = smem_item(ITEM_GLINK_THEIR_QUEUE, &glink.theirs_size);
	return glink.ours != 0 && glink.theirs != 0 && glink.ours_size >= 1024 && glink.theirs_size >= 1024 &&
	       !(glink.ours_size & 7) && !(glink.theirs_size & 7) &&
	       (uint64_t)glink.ours + glink.ours_size <= SMEM_SIZE && (uint64_t)glink.theirs + glink.theirs_size <= SMEM_SIZE;
}

static void
glink_reset(void)
{
	uint32_t size = 0, descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);

	/* (and inside the SMEM window: the words below are read and written without a bounds check) */
	if (descriptor == 0 || size != 32 || (uint64_t)descriptor + size > SMEM_SIZE) {
		printf("slpi: %u: GLINK's descriptor (item %u) is not there: nothing to reset\n", step, ITEM_GLINK_DESCRIPTOR);
		return;
	}
	printf("slpi: %u: GLINK's descriptor at %#lx: our queue read to %#x and written to %#x, the DSP's read to %#x and written "
	    "to %#x\n", step, SMEM_PHYS + descriptor, smem_word(descriptor + GLINK_OUR_TAIL), smem_word(descriptor + GLINK_OUR_HEAD),
	    smem_word(descriptor + GLINK_THEIR_TAIL), smem_word(descriptor + GLINK_THEIR_HEAD));
	if (smem_word(descriptor + GLINK_OUR_HEAD) != 0 || smem_word(descriptor + GLINK_THEIR_TAIL) != 0) {
		printf("slpi: %u: about to write our two marks there (+4, +8): 0\n", step);
		smem_poke(descriptor + GLINK_OUR_HEAD, 0);
		smem_poke(descriptor + GLINK_THEIR_TAIL, 0);
		settle();
	}
}

static uint32_t
glink_waiting(void)
{
	uint32_t head = smem_word(glink.descriptor + GLINK_THEIR_HEAD), tail = smem_word(glink.descriptor + GLINK_THEIR_TAIL);

	if (head >= glink.theirs_size || tail >= glink.theirs_size) {
		return 0;
	}
	return head >= tail ? head - tail : glink.theirs_size - tail + head;
}

static void
glink_peek(void *to, uint32_t offset, uint32_t count)
{
	uint32_t at = (smem_word(glink.descriptor + GLINK_THEIR_TAIL) + offset) % glink.theirs_size;

	for (uint32_t i = 0; i < count; i++) {
		((uint8_t *)to)[i] = smem[glink.theirs + (at + i) % glink.theirs_size];
	}
}

static void
glink_advance(uint32_t count)
{
	smem_poke(glink.descriptor + GLINK_THEIR_TAIL, (smem_word(glink.descriptor + GLINK_THEIR_TAIL) + count) % glink.theirs_size);
}

static uint32_t
glink_room(void)
{
	uint32_t head = smem_word(glink.descriptor + GLINK_OUR_HEAD), tail = smem_word(glink.descriptor + GLINK_OUR_TAIL), room;

	if (head >= glink.ours_size || tail >= glink.ours_size) {
		return 0;
	}
	room = tail <= head ? glink.ours_size - head + tail : tail - head;
	return room < GLINK_RESERVE ? 0 : room - GLINK_RESERVE;
}

static bool
glink_put(const void *first, uint32_t first_length, const void *second, uint32_t second_length)
{
	volatile uint8_t *queue = (volatile uint8_t *)(uintptr_t)smem + glink.ours;
	uint32_t head = smem_word(glink.descriptor + GLINK_OUR_HEAD), length = first_length + second_length;
	uint32_t padded = (length + 7) & ~7u;

	if (!glink.up || glink_room() < padded) {
		return false;
	}
	for (uint32_t i = 0; i < padded; i++) {
		queue[(head + i) % glink.ours_size] = i < first_length ? ((const uint8_t *)first)[i] :
		    i < length ? ((const uint8_t *)second)[i - first_length] : 0;
	}
	settle();
	smem_poke(glink.descriptor + GLINK_OUR_HEAD, (head + padded) % glink.ours_size);
	settle();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_GLINK);
	glink.said++;
	return true;
}

static const char *
glink_name(unsigned command)
{
	static const char *const names[] = {
		"version", "version-ack", "open", "close", "open-ack", "intent", "done", "intent-request", "intent-request-ack",
		"data", "10", "close-ack", "data-more", "read-notify", "done-reuse", "signals"
	};

	return command < sizeof(names) / sizeof(names[0]) ? names[command] : "?";
}

static void
glink_say(unsigned command, uint32_t param1, uint32_t param2, const void *more, uint32_t more_length)
{
	struct glink_message message = { .command = (uint16_t)command, .param1 = (uint16_t)param1, .param2 = param2 };
	bool sent = glink_put(&message, sizeof(message), more, more_length);

	if (command < 16) {
		glink.sent[command]++;
	}
	if (glink.trace > 0 || !sent) {
		glink.trace -= glink.trace > 0;
		printf("slpi: glink: > %s %u %#x%s\n", glink_name(command), param1, param2, sent ? "" : ": NO ROOM IN OUR QUEUE, not sent");
	}
}

static bool
glink_offer(struct glink_channel *channel, uint32_t size)
{
	uint32_t words[2] = { size, channel->our_intent_count + 1 }, i = channel->our_intent_count;

	if (i >= sizeof(channel->our_intents) / sizeof(channel->our_intents[0]) || size == 0 || size > 0x10000) {
		return false;
	}
	if (channel->our_intents[i].data == NULL || channel->our_intents[i].size != size) {
		/* (a buffer of another size from an earlier run is given back first: replacing the pointer would leak it) */
		if (channel->our_intents[i].data != NULL) {
			kfree_data(channel->our_intents[i].data, channel->our_intents[i].size);
			channel->our_intents[i].data = NULL;
		}
		channel->our_intents[i].data = kalloc_data(size, Z_WAITOK | Z_ZERO);
	}
	if (channel->our_intents[i].data == NULL) {
		return false;
	}
	channel->our_intents[i].size = size;
	channel->our_intents[i].fill = 0;
	channel->our_intent_count++;
	glink_say(GLINK_INTENT, channel->ours, 1, words, sizeof(words));
	return true;
}

/* Everything the DSP has put into its queue, taken out and acted on (Linux's qcom_glink_native_rx()). With glink_lock held. */
static void
glink_pump(void)
{
	struct glink_message message;
	struct glink_channel *channel;
	uint32_t words[4];
	char name[33];

	while (glink.up && !glink.broken) {
		uint32_t waiting = glink_waiting(), length;
		/*
		 * The length is worked out in 64 bits: the DSP writes the fields it comes from, and in 32 bits a value such as
		 * 0xfffffff8 wrapped it to 0, so that the message was never taken out and this loop never ended (with glink_lock held).
		 */
		uint64_t wide = sizeof(message);

		if (waiting < sizeof(message)) {
			return;
		}
		glink_peek(&message, 0, sizeof(message));
		if (message.command == GLINK_OPEN) {
			wide += message.param2;
		} else if (message.command == GLINK_INTENT) {
			wide += 8ull * message.param2;
		} else if (message.command == GLINK_DATA || message.command == GLINK_DATA_MORE) {
			if (waiting < 16) {
				return;
			}
			glink_peek(words, 8, 8);
			wide = 16ull + words[0];
		}
		wide = (wide + 7) & ~7ull;
		if (wide > glink.theirs_size - 8) {
			printf("slpi: glink: A MESSAGE OF %llu BYTES (%s %u %#x): not believed, and nothing more is read\n", wide,
			    glink_name(message.command), message.param1, message.param2);
			glink.broken = true;
			return;
		}
		length = (uint32_t)wide;
		if (waiting < length) {
			return;
		}
		glink.heard++;
		if (message.command < 16) {
			glink.seen[message.command]++;
		}
		if (glink.trace > 0 && message.command != GLINK_DATA && message.command != GLINK_DATA_MORE &&
		    message.command != GLINK_INTENT && message.command != GLINK_DONE_REUSE) {
			glink.trace--;
			printf("slpi: glink: < %s %u %#x\n", glink_name(message.command), message.param1, message.param2);
		}
		switch (message.command) {
		case GLINK_VERSION:
			if (message.param1 == GLINK_VERSION_1) {
				glink.features &= message.param2;
			}
			glink_advance(length);
			glink_say(GLINK_VERSION_ACK, GLINK_VERSION_1, glink.features, NULL, 0);
			/*
			 * The VERSION sent when the link started can go out before the
			 * DSP listens for it: its ACK then never comes, glink.agreed
			 * stays false and the DIAG channel below is never asked for.
			 * Send ours again now that the DSP is talking; its ACK is what
			 * asks for that channel.
			 */
			if (!glink.agreed && !glink.broken) {
				glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
			}
			break;
		case GLINK_VERSION_ACK:
			glink_advance(length);
			if (message.param1 == GLINK_VERSION_1 && message.param2 == glink.features) {
				glink.agreed = true;
			} else if (message.param1 != 0) {
				glink.features &= message.param2;
				glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
			}
			/* the diag router's channel, asked for once the versions agree (an open before that is ignored) */
			if (glink.agreed && !glink.channel[CHANNEL_DIAG].asked) {
				struct glink_channel *diag = &glink.channel[CHANNEL_DIAG];
				uint32_t size = (uint32_t)strlen(diag->name) + 1;
				char diag_name[16] = "DIAG";

				glink_say(GLINK_OPEN, diag->ours, size, diag_name, (size + 7) & ~7u);
				diag->asked = true;
				printf("slpi: glink: asked the DSP for its \"DIAG\" channel (ours %u)\n", diag->ours);
			}
			break;
		case GLINK_OPEN:
			bzero(name, sizeof(name));
			glink_peek(name, sizeof(message), message.param2 < sizeof(name) - 1 ? message.param2 : sizeof(name) - 1);
			glink_advance(length);
			channel = NULL;
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (strcmp(name, glink.channel[c].name) == 0) {
					channel = &glink.channel[c];
				}
			}
			if (channel == NULL) {
				printf("slpi: glink: the DSP opens \"%s\" as its channel %u: left unanswered, nobody here speaks it\n", name,
				    message.param1);
				for (unsigned i = 0; i < 4; i++) {
					if (glink.others[i][0] == 0) {
						strlcpy(glink.others[i], name, sizeof(glink.others[i]));
						break;
					}
				}
				break;
			}
			printf("slpi: glink: the DSP opens \"%s\" as its channel %u: acknowledged, and opened from our side as channel %u\n",
			    name, message.param1, channel->ours);
			channel->theirs = message.param1;
			glink_say(GLINK_OPEN_ACK, channel->theirs, channel->ours, NULL, 0);
			if (!channel->asked) {
				uint32_t size = (uint32_t)strlen(channel->name) + 1;

				bzero(name, sizeof(name));
				strlcpy(name, channel->name, sizeof(name));
				glink_say(GLINK_OPEN, channel->ours, size, name, (size + 7) & ~7u);
				channel->asked = true;
			}
			break;
		case GLINK_OPEN_ACK:
			glink_advance(length);
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (message.param1 == glink.channel[c].ours) {
					glink.channel[c].acknowledged = true;
					/*
					 * GLINK's OPEN_ACK carries the acking side's
					 * channel id in param2. A channel opened from
					 * this side has no `theirs` otherwise, and the
					 * open check below then never fires: the DIAG
					 * channel stayed closed for exactly this.
					 */
					if (glink.channel[c].theirs == 0 && message.param2 != 0) {
						glink.channel[c].theirs = message.param2;
					}
				}
			}
			break;
		case GLINK_INTENT:
			channel = glink_theirs(message.param1);
			if (channel == NULL) {
				/*
				 * This DSP sends no channel id in OPEN_ACK (param2 is 0), so a
				 * channel opened from this side learns the DSP's id from the
				 * first intent it sends on that channel.
				 */
				for (unsigned c = 0; c < CHANNELS; c++) {
					if (glink.channel[c].acknowledged && glink.channel[c].theirs == 0) {
						channel = &glink.channel[c];
						channel->theirs = message.param1;
						printf("slpi: glink: the DSP's channel %u is \"%s\", from its first intent\n",
						    message.param1, channel->name);
						break;
					}
				}
			}
			for (uint32_t i = 0; channel != NULL && i < message.param2; i++) {
				glink_peek(words, 8 + 8 * i, 8);
				for (unsigned n = 0; n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
					if (!channel->their_intents[n].there || channel->their_intents[n].id == words[1]) {
						channel->their_intents[n].there = true;
						channel->their_intents[n].in_use = false;
						channel->their_intents[n].size = words[0];
						channel->their_intents[n].id = words[1];
						break;
					}
				}
			}
			glink_advance(length);
			break;
		case GLINK_DONE:
		case GLINK_DONE_REUSE:
			channel = glink_theirs(message.param1);
			for (unsigned n = 0; channel != NULL && n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
				if (channel->their_intents[n].there && channel->their_intents[n].id == message.param2) {
					channel->their_intents[n].in_use = false;
					channel->their_intents[n].there = message.command == GLINK_DONE_REUSE;
				}
			}
			glink_advance(length);
			break;
		case GLINK_INTENT_REQUEST:
			glink_advance(length);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				bool granted = glink_offer(channel, message.param2);

				glink_say(GLINK_INTENT_REQUEST_ACK, channel->ours, granted, NULL, 0);
			}
			break;
		case GLINK_INTENT_REQUEST_ACK:
			glink_advance(length);
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (message.param1 == glink.channel[c].theirs || message.param1 == glink.channel[c].ours) {
					glink.channel[c].request_answered = true;
					glink.channel[c].request_granted = message.param2 != 0;
				}
			}
			break;
		case GLINK_DATA:
		case GLINK_DATA_MORE: {
			uint32_t intent = message.param2 - 1;

			channel = glink_theirs(message.param1);
			if (channel == NULL || intent >= channel->our_intent_count ||
			    words[0] > channel->our_intents[intent].size - channel->our_intents[intent].fill) {
				printf("slpi: glink: < data of %u bytes on channel %u for intent %u: NOT OURS OR TOO MUCH, dropped\n", words[0],
				    message.param1, message.param2);
				glink_advance(length);
				break;
			}
			glink_peek(channel->our_intents[intent].data + channel->our_intents[intent].fill, 16, words[0]);
			channel->our_intents[intent].fill += words[0];
			glink_advance(length);
			if (words[1] == 0) {
				struct glink_packet *packet = kalloc_data(sizeof(*packet) + channel->our_intents[intent].fill, Z_WAITOK);

				if (packet != NULL) {
					packet->next = NULL;
					packet->length = channel->our_intents[intent].fill;
					memcpy(packet->data, channel->our_intents[intent].data, packet->length);
					if (channel->last != NULL) {
						channel->last->next = packet;
					} else {
						channel->first = packet;
					}
					channel->last = packet;
				}
				channel->our_intents[intent].fill = 0;
				glink_say(GLINK_DONE_REUSE, channel->ours, message.param2, NULL, 0);
			}
			break;
		}
		case GLINK_READ_NOTIFY:
			glink_advance(length);
			wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_GLINK);
			break;
		case GLINK_CLOSE:
			glink_advance(length);
			glink_say(GLINK_CLOSE_ACK, message.param1, 0, NULL, 0);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				printf("slpi: glink: THE DSP CLOSES \"%s\"\n", channel->name);
				channel->open = false;
				channel->theirs = 0;
			}
			break;
		case GLINK_CLOSE_ACK:
		case GLINK_SIGNALS:
			glink_advance(length);
			break;
		default:
			printf("slpi: glink: A MESSAGE THIS DOES NOT KNOW (%u, %u, %#x): nothing more is read\n", message.command,
			    message.param1, message.param2);
			glink.broken = true;
			return;
		}
		for (unsigned c = 0; c < CHANNELS; c++) {
			channel = &glink.channel[c];
			if (channel->theirs != 0 && channel->acknowledged && !channel->open) {
				channel->open = true;
				printf("slpi: glink: THE CHANNEL \"%s\" IS OPEN both ways (ours %u, the DSP's %u); telling the DSP our intents\n",
				    channel->name, channel->ours, channel->theirs);
				for (unsigned i = 0; i < 3; i++) {
					for (unsigned n = 0; n < channel->intents[i].count; n++) {
						glink_offer(channel, channel->intents[i].size);
					}
				}
			}
		}
	}
}

/* One whole message to the DSP on a channel; waits up to five seconds for an intent of the DSP's that it fits. */
static int
glink_send(struct glink_channel *channel, const void *data, uint32_t length)
{
	struct {
		struct glink_message message;
		uint32_t size, left;
	} header = { { GLINK_DATA, (uint16_t)channel->ours, 0 }, length, 0 };
	bool asked = false, fits;
	int found = -1;

	lck_mtx_lock(&glink_lock);
	if (glink.up && length + sizeof(header) + 8 > glink.ours_size - GLINK_RESERVE) {
		lck_mtx_unlock(&glink_lock);
		return EMSGSIZE;
	}
	for (unsigned waited = 0;; waited++) {
		glink_pump();
		if (!glink.up || !channel->open || glink.broken) {
			lck_mtx_unlock(&glink_lock);
			return ENOTCONN;
		}
		found = -1;
		fits = false;
		for (unsigned n = 0; n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
			if (!channel->their_intents[n].there || channel->their_intents[n].size < length) {
				continue;
			}
			fits = true;
			if (!channel->their_intents[n].in_use &&
			    (found < 0 || channel->their_intents[n].size < channel->their_intents[found].size)) {
				found = (int)n;
			}
		}
		if (found >= 0 && glink_room() >= ((length + sizeof(header) + 7) & ~7u)) {
			break;
		}
		if (!fits && !asked) {
			channel->request_answered = false;
			glink_say(GLINK_INTENT_REQUEST, channel->ours, length, NULL, 0);
			asked = true;
		}
		if (waited >= 5000 || (!fits && asked && channel->request_answered && !channel->request_granted)) {
			lck_mtx_unlock(&glink_lock);
			return found < 0 ? ENOBUFS : EAGAIN;
		}
		lck_mtx_unlock(&glink_lock);
		sleep_ms(1);
		lck_mtx_lock(&glink_lock);
	}
	channel->their_intents[found].in_use = true;
	header.message.param2 = channel->their_intents[found].id;
	glink_put(&header, sizeof(header), data, length);
	lck_mtx_unlock(&glink_lock);
	return 0;
}

/* ---- QRTR: hello, and the services the DSP tells of (hakios.wifi.c, without ports of our own yet) ---- */

#define QRTR_US                 1u
#define QRTR_CONTROL            0xfffffffeu
enum { QRTR_DATA = 1, QRTR_HELLO = 2, QRTR_BYE = 3, QRTR_NEW_SERVER = 4, QRTR_DEL_SERVER = 5, QRTR_DEL_CLIENT = 6, QRTR_RESUME_TX = 7,
       QRTR_NEW_LOOKUP = 10, QRTR_DEL_LOOKUP = 11 };

/* The APSS service locator (Android's pd-mapper): QRTR service 64, the QMI
 * messages of servreg_loc.h in the open-source pd-mapper. The sensor DSP's
 * servreg asks it where "tms/servreg" is served before its protection domain
 * finishes starting; with nobody answering, the domain's watchdog reports a
 * stalled initialization (docs/slpi-fastrpc.md).
 */
#define SERVREG_LOC_SERVICE     64u
#define SERVREG_LOC_PORT        0x102u
#define SERVREG_LOC_GET_DOMAIN_LIST 0x21u
#define SERVREG_LOC_PFR         0x24u

static void servreg_loc_advertise(void);

struct qrtr_header {
	uint32_t version, type, from_node, from_port, confirm, size, to_node, to_port;
};
struct qrtr_control {
	uint32_t command;
	uint32_t words[4];
};

static struct {
	uint32_t service, instance, node, port;
	bool there;
} qrtr_servers[64];
static uint32_t qrtr_peer, qrtr_in, qrtr_out, qrtr_hellos, qrtr_lookups;
static uint32_t sns_enabled;             /* sns=1: print every QRTR datagram while the SNS client runs */

static int
qrtr_out_packet(uint32_t type, uint32_t from_port, uint32_t to_node, uint32_t to_port, const void *data, uint32_t length)
{
	uint32_t padded = (length + 3) & ~3u;
	struct qrtr_header *packet;
	int error;

	packet = kalloc_data(sizeof(*packet) + padded, Z_WAITOK | Z_ZERO);
	if (packet == NULL) {
		return ENOMEM;
	}
	packet->version = 1;
	packet->type = type;
	packet->from_node = QRTR_US;
	packet->from_port = from_port;
	packet->size = length;
	packet->to_node = to_node;
	packet->to_port = to_port;
	memcpy(packet + 1, data, length);
	error = glink_send(&glink.channel[CHANNEL_QRTR], packet, (uint32_t)sizeof(*packet) + padded);
	kfree_data(packet, sizeof(*packet) + padded);
	qrtr_out += error == 0;
	return error;
}

static void
qrtr_control(const struct qrtr_header *header, const struct qrtr_control *control)
{
	struct qrtr_control hello = { .command = QRTR_HELLO };
	int found = -1, error;

	switch (control->command) {
	case QRTR_HELLO:
		if (qrtr_hellos++ != 0) {
			break;
		}
		error = qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, header->from_node, QRTR_CONTROL, &hello, sizeof(hello));
		printf("slpi: qrtr: HELLO FROM NODE %u; ours to it: %s\n", header->from_node, error == 0 ? "SENT" : "NOT SENT");
		break;
	case QRTR_NEW_SERVER:
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == control->words[2] && qrtr_servers[i].port == control->words[3]) {
				found = (int)i;
				break;
			}
			if (!qrtr_servers[i].there && found < 0) {
				found = (int)i;
			}
		}
		if (found >= 0) {
			qrtr_servers[found].there = true;
			qrtr_servers[found].service = control->words[0];
			qrtr_servers[found].instance = control->words[1];
			qrtr_servers[found].node = control->words[2];
			qrtr_servers[found].port = control->words[3];
		}
		printf("slpi: qrtr: a service: %u (%#x), version %u, instance %u, at node %u port %u\n", control->words[0],
		    control->words[0], control->words[1] & 0xff, control->words[1] >> 8, control->words[2], control->words[3]);
		break;
	case QRTR_DEL_SERVER:
		printf("slpi: qrtr: service %u at node %u port %u has gone\n", control->words[0], control->words[2], control->words[3]);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == control->words[2] && qrtr_servers[i].port == control->words[3]) {
				qrtr_servers[i].there = false;
			}
		}
		break;
	case QRTR_NEW_LOOKUP:
		/* the DSP looks for a service of ours: the service locator is the one
		 * its servreg needs before a protection domain's start completes */
		if (control->words[0] == SERVREG_LOC_SERVICE) {
			servreg_loc_advertise();
		}
		if (qrtr_lookups++ < 16) {
			printf("slpi: qrtr: the DSP looks for service %u (%#x), instance %u%s\n", control->words[0],
			    control->words[0], control->words[1],
			    control->words[0] == SERVREG_LOC_SERVICE ? " (the service locator, told of it)" : ": nobody here offers it");
		}
		break;
	case QRTR_BYE:
		printf("slpi: qrtr: BYE from node %u\n", header->from_node);
		bzero(qrtr_servers, sizeof(qrtr_servers));
		break;
	default:
		break;
	}
}

#define SNS_OUR_PORT            0x100u
#define SNS_REG_PORT            0x10fu          /* the AP's Sensor Registry service, as the mainline sns-reg serves it */
#define SERVREG_OUR_PORT        0x101u          /* where the tms/servreg notifier's answers arrive */
#define SERVREG_NOTIF_SERVICE   66u             /* QRTR service 0x42: tms/servreg, the protection-domain state notifier */

static void sns_input(const uint8_t *data, uint32_t length);
static void sns_reg_input(uint32_t node, uint32_t port, const uint8_t *data, uint32_t length);
static void servreg_input(uint32_t node, uint32_t port, const uint8_t *data, uint32_t length);
static void servreg_loc_input(uint32_t node, uint32_t port, const uint8_t *data, uint32_t length);

static void
qrtr_input(const uint8_t *data, uint32_t length)
{
	struct qrtr_header header;
	uint32_t at;

	if (length >= sizeof(header) && data[0] == 1) {
		memcpy(&header, data, sizeof(header));
		at = sizeof(header);
	} else if (length >= 16 && data[0] == 3) {
		bzero(&header, sizeof(header));
		header.type = data[1];
		header.confirm = data[2] & 1;
		memcpy(&header.size, data + 4, 4);
		header.from_node = (uint32_t)(data[8] | data[9] << 8);
		header.from_port = (uint32_t)(data[10] | data[11] << 8);
		header.to_node = (uint32_t)(data[12] | data[13] << 8);
		header.to_port = (uint32_t)(data[14] | data[15] << 8);
		header.from_port = header.from_port == 0xfffe ? QRTR_CONTROL : header.from_port;
		header.to_port = header.to_port == 0xfffe ? QRTR_CONTROL : header.to_port;
		at = 16 + data[3];
	} else {
		printf("slpi: qrtr: %u bytes that are no datagram (they begin %#x)\n", length, length ? data[0] : 0);
		return;
	}
	/* (the datagram's size is the DSP's word: "at + size" could wrap in 32 bits and pass, so it is compared as a difference) */
	if (header.size == 0 || at > length || header.size > length - at) {
		printf("slpi: qrtr: a datagram of %u bytes in a message of %u: dropped\n", header.size, length);
		return;
	}
	qrtr_in++;
	if (sns_enabled && qrtr_in <= 40) {
		printf("slpi: qrtr: < type %u from %u:%u to %u:%u, %u bytes\n", header.type, header.from_node, header.from_port,
		    header.to_node, header.to_port, header.size);
	}
	if (qrtr_peer == 0) {
		qrtr_peer = header.from_node;
	}
	if (header.type == QRTR_RESUME_TX) {
		return;
	}
	if (header.confirm) {
		struct qrtr_control resume = { .command = QRTR_RESUME_TX, .words = { header.to_node, header.to_port } };

		qrtr_out_packet(QRTR_RESUME_TX, header.to_port, header.from_node, header.from_port, &resume, sizeof(resume));
	}
	if (header.to_port == QRTR_CONTROL || header.type == QRTR_HELLO || header.type == QRTR_BYE ||
	    header.type == QRTR_NEW_SERVER || header.type == QRTR_DEL_SERVER || header.type == QRTR_NEW_LOOKUP) {
		struct qrtr_control control = { 0 };

		memcpy(&control, data + at, header.size < sizeof(control) ? header.size : sizeof(control));
		qrtr_control(&header, &control);
		return;
	}
	if (header.type == QRTR_DATA && header.to_port == SNS_OUR_PORT) {
		sns_input(data + at, header.size);
		return;
	}
	if (header.type == QRTR_DATA && header.to_port == SNS_REG_PORT) {
		sns_reg_input(header.from_node, header.from_port, data + at, header.size);
		return;
	}
	if (header.type == QRTR_DATA && header.to_port == SERVREG_LOC_PORT) {
		servreg_loc_input(header.from_node, header.from_port, data + at, header.size);
		return;
	}
	if (header.type == QRTR_DATA && header.to_port == SERVREG_OUR_PORT) {
		servreg_input(header.from_node, header.from_port, data + at, header.size);
		return;
	}
	printf("slpi: qrtr: a datagram of %u bytes from node %u port %u to our port %u: nobody here listens there\n", header.size,
	    header.from_node, header.from_port, header.to_port);
}

/* ---- SNS: the sensor protocol above QRTR (a first client, for the accelerometer) --------------------- */

#define SNS_SERVICE             400u            /* QRTR service 400 (0x190): the SNS client */
#define SNS_MSG_SUID_REQ        512u            /* SNS_SUID_MSGID_SNS_SUID_REQ */
#define SNS_MSG_SENSOR_CONFIG   513u            /* SNS_STD_SENSOR_MSGID_SNS_STD_SENSOR_CONFIG */
#define SNS_MSG_ON_CHANGE_CFG   514u            /* SNS_STD_SENSOR_MSGID_SNS_STD_ON_CHANGE_CONFIG */
#define SNS_MSG_SUID_EVENT      768u            /* SNS_SUID_MSGID_SNS_SUID_EVENT */
#define SNS_MSG_PROXIMITY_EVENT     769u        /* SNS_PROXIMITY_MSGID_SNS_PROXIMITY_EVENT */
#define SNS_MSG_DEVICE_ORIENT_EVENT 776u        /* SNS_DEVICE_ORIENT_MSGID_SNS_DEVICE_ORIENT_EVENT */
#define SNS_MSG_SENSOR_EVENT        1025u       /* SNS_STD_SENSOR_MSGID_SNS_STD_SENSOR_EVENT */
#define SNS_MSG_PEDOMETER_EVENT     1028u       /* SNS_PEDOMETER_MSGID_SNS_STEP_EVENT */

static uint8_t sns_suid[16], sns_als_suid[16], sns_prox_suid[16];
static uint8_t sns_gyro_live_suid[16], sns_mag_suid[16], sns_mag_cal_suid[16], sns_press_suid[16];
static uint8_t sns_rear_als_suid[16], sns_pedo_suid[16], sns_orient_suid[16];
static bool sns_have_suid, sns_have_registry, sns_have_als, sns_have_prox;
static bool sns_have_gyro, sns_have_mag, sns_have_mag_cal, sns_have_mag_bias, sns_have_press;
static bool sns_have_rear_als, sns_have_pedo, sns_have_orient;
static bool sns_accel_configured, sns_als_configured, sns_prox_configured;
static bool sns_gyro_configured, sns_mag_configured, sns_mag_cal_configured, sns_press_configured;
static bool sns_rear_als_configured, sns_pedo_configured, sns_orient_configured;

/*
 * Fixed-point sensor snapshot exported via kern.hakios.sensor_state for backboardd
 * (userland/src/inject.c) to dispatch virtual IOHIDEvent services. Pure integer
 * representation avoids kernel floating-point ABI issues.
 */
struct hakios_sensor_state {
	uint32_t version;           /* 3 */
	uint32_t flags;             /* bit0=accel, 1=als, 2=prox, 3=gyro, 4=mag, 5=press, 6=rear_als, 7=pedo, 8=orient */
	uint64_t accel_seq;
	int32_t  accel_mmps2[3];    /* milli-m/s^2 (1 g ~= 9807) */
	uint32_t accel_pad;
	uint64_t als_seq;
	int32_t  als_mlux;          /* milli-lux (1 lux = 1000) */
	int32_t  als_raw;
	uint64_t prox_seq;
	uint32_t prox_near;         /* 0 = FAR, 1 = NEAR */
	uint32_t prox_raw;
	uint64_t gyro_seq;
	int32_t  gyro_mradps[3];    /* milli-rad/s */
	uint32_t gyro_pad;
	uint64_t mag_seq;
	int32_t  mag_mut[3];        /* milli-uT */
	uint32_t mag_pad;
	uint64_t pressure_seq;
	int32_t  pressure_mhpa;     /* milli-hPa (sea level ~= 1013250) */
	uint32_t pressure_pad;
	uint64_t rear_als_seq;
	int32_t  rear_als_mlux;
	int32_t  rear_als_raw;
	uint64_t step_seq;
	uint32_t step_count;
	uint32_t step_pad;
	uint64_t orient_seq;
	int32_t  orient_state;
	uint32_t orient_pad;
};

static LCK_MTX_DECLARE(sensor_state_lock, &slpi_lock_group);
static struct hakios_sensor_state sensor_state = { .version = 3 };
static int32_t sns_mag_bias_mut[3];
static uint32_t sns_als_samples, sns_prox_samples, sns_gyro_samples, sns_mag_samples, sns_mag_cal_samples, sns_press_samples;
static uint32_t sns_rear_als_samples, sns_pedo_samples, sns_orient_samples, sns_qmi_ind_logged;

SYSCTL_DECL(_kern_hakios);

static int
sysctl_sensor_state(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	struct hakios_sensor_state snap;

	lck_mtx_lock(&sensor_state_lock);
	snap = sensor_state;
	lck_mtx_unlock(&sensor_state_lock);
	return SYSCTL_OUT(req, &snap, sizeof(snap));
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, sensor_state,
    CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    0, 0, sysctl_sensor_state, "S,hakios_sensor_state",
    "Latest SLPI accelerometer, ambient-light, and proximity sensor snapshot");

/* Pure-integer IEEE-754 single-precision float -> milli-units (value * 1000). */
static int32_t
ieee754_to_milli(uint32_t bits)
{
	uint32_t sign = bits >> 31;
	int exp_raw = (int)((bits >> 23) & 0xffu);
	uint32_t frac = bits & 0x7fffffu;
	uint64_t scaled;
	int exp, shift;

	if (exp_raw == 0) {
		return 0;
	}
	if (exp_raw == 0xff) {
		return sign ? -2000000000 : 2000000000;
	}
	exp = exp_raw - 127;
	if (exp > 20) {
		return sign ? -2000000000 : 2000000000;
	}
	scaled = (uint64_t)(frac | 0x800000u) * 1000ull;
	shift = 23 - exp;
	if (shift >= 64) {
		return 0;
	}
	if (shift > 0) {
		scaled >>= shift;
	} else if (shift < 0) {
		scaled <<= -shift;
	}
	if (scaled > 2000000000ull) {
		scaled = 2000000000ull;
	}
	return sign ? -(int32_t)scaled : (int32_t)scaled;
}

/*
 * The accelerometer's SUID as the phone's own DSP reports it to
 * android.hardware.sensors@1.0-service (root strace of the HAL: the sns_suid_event
 * for the lookup "accel", low 0x9a418d19f8d7ba44, high 0x1fbb6afc01727ea6). With
 * fastrpc's reverse tunnel still silent, this lets the config be sent without the
 * lookup the registry cannot answer.
 */
static const uint8_t sns_accel_suid[16] = {
	0x44, 0xba, 0xd7, 0xf8, 0x19, 0x8d, 0x41, 0x9a,
	0xa6, 0x7e, 0x72, 0x01, 0xfc, 0x6a, 0xbb, 0x1f,
};
static uint32_t sns_accel_direct;        /* boot-arg sns_accel_direct: configure the accelerometer by that SUID */
/* boot-arg sns_ask_name=NAME: one more SUID lookup, for the firmware's own
 * sensor names (the registry sensor's is SNS_REG_INIT; "registry" is what the
 * driver already asks). Its answer says whether the boot list reached that
 * sensor. */
static char sns_ask_name[32];
static bool sns_have_ask_name;

/*
 * The DSP process's own boot state, for a run where its framework never runs:
 * the framework init (sns_fw_init's 63-entry list) is phase 8 of a state
 * machine that writes a phase byte (vaddr 0xb242fd79 -> paddr 0x8a22fd79) and
 * a "framework inited" flag (0xb2a234e0 -> 0x8a8234e0). Boot-arg slpi_phase=1
 * maps those pages of the SLPI's DDR carveout (the AP's ramdump path reads
 * the same memory) and prints them; a read that the carveout does not allow
 * leaves the loader to bring the phone back, which is the measurement.
 */
static uint32_t slpi_phase;

static void
slpi_dsp_phase(const char *when)
{
	vm_offset_t page, flag;

	if (!slpi_phase) {
		return;
	}
	page = ml_io_map(0x8a22f000, 0x1000);
	flag = ml_io_map(0x8a823000, 0x1000);
	printf("slpi: dsp phase: %s: phase %u, framework flag %u\n", when,
	    page != 0 ? *(volatile uint8_t *)(page + 0xd79) : 0xff,
	    flag != 0 ? *(volatile uint8_t *)(flag + 0x4e0) : 0xff);
}

/* The gyroscope's SUID from the same capture (high 0x97d3c48969f972a0, low 0xb9418a10491511c1). */
static const uint8_t sns_gyro_suid[16] = {
	0xc1, 0x11, 0x15, 0x49, 0x10, 0x8a, 0x41, 0xb9,
	0xa0, 0x72, 0xf9, 0x69, 0x89, 0xc4, 0xd3, 0x97,
};
static uint32_t sns_gyro_direct;         /* boot-arg sns_gyro_direct: configure the gyroscope by that SUID */

/*
 * The registry service itself, addressed by the data type's name as its SUID: the
 * phone's SUID events show that a sensor whose attributes carry its name yields the
 * name as the 128-bit SUID (ambient_light is the bytes "amsTCS3701ALS___").
 */
static const uint8_t sns_registry_suid[16] = {
	'r', 'e', 'g', 'i', 's', 't', 'r', 'y', 0, 0, 0, 0, 0, 0, 0, 0,
};
/* The observed SUIDs pad a short name with underscores (ambient_light is "amsTCS3701ALS___"). */
static const uint8_t sns_registry_suid_us[16] = {
	'r', 'e', 'g', 'i', 's', 't', 'r', 'y', '_', '_', '_', '_', '_', '_', '_', '_',
};
static const uint8_t sns_registry_suid_sns[16] = {
	's', 'n', 's', '_', 'r', 'e', 'g', 'i', 's', 't', 'r', 'y', '_', '_', '_', '_',
};
/*
 * The sensor DSP's own SUID table (firmware file offset 0x481948, 40-byte
 * records: SUID, a length, five function pointers). The accelerometer's and
 * gyroscope's entries are the first two -- their values match what the phone's
 * SUID events report -- and two more are built in; one of them may be the
 * registry service the groups are uploaded to.
 */
static const uint8_t sns_builtin_suids[4][16] = {
	{ 0x44, 0xba, 0xd7, 0xf8, 0x19, 0x8d, 0x41, 0x9a, 0xa6, 0x7e, 0x72, 0x01, 0xfc, 0x6a, 0xbb, 0x1f },
	{ 0xc1, 0x11, 0x15, 0x49, 0x10, 0x8a, 0x41, 0xb9, 0xa0, 0x72, 0xf9, 0x69, 0x89, 0xc4, 0xd3, 0x97 },
	{ 0xcd, 0x4b, 0x1a, 0x6d, 0x68, 0xda, 0x4a, 0x77, 0x85, 0xab, 0x46, 0xe2, 0xcd, 0xa5, 0x68, 0x0b },
	{ 0x79, 0x32, 0xb8, 0x9c, 0xdc, 0x02, 0x40, 0xaf, 0xa3, 0x8f, 0x80, 0xc0, 0xc0, 0x15, 0x36, 0x97 },
};
/*
 * The registry sensor's real SUID, as the phone's own DSP reports it: a
 * freestanding QRTR probe on Android (tools/qrtrprobe.c, 10 November) sent
 * the "registry" lookup to service 400 and the DSP's event carried field 3
 * with the name and low 0x5e2541b4701e2275 / high 0xe12754a7007f2759 (the
 * same probe's "accel" event carries the accelerometer's known SUID, byte for
 * byte). This is the address a registry group is read from or written to.
 */
static const uint8_t sns_registry_suid_real[16] = {
	0x75, 0x22, 0x1e, 0x70, 0xb4, 0x41, 0x25, 0x5e,
	0x59, 0x27, 0x7f, 0x00, 0xa7, 0x54, 0x27, 0xe1,
};
static uint32_t sns_registry_probe;      /* boot-arg sns_registry_probe: read a registry group by that SUID */
static uint32_t sns_registry_write;      /* boot-arg sns_registry_write: write the sns_cm group to the registry */
static uint32_t sns_write_tries = 1;     /* boot-arg sns_write_tries: how many times, 2 s apart (the registry comes up late) */
static uint32_t slpi_smem_dump;          /* boot-arg slpi_smem_dump: list the shared-memory items and their text after the SNS part */
static uint32_t sns_quiet;               /* boot-arg sns_quiet: the listener and the file service, but no SNS message at all */
static uint32_t sns_registry_upload;     /* boot-arg sns_registry_upload: send every registry group file to the registry */
static unsigned sns_txn = 1, sns_samples;
static uint8_t sns_client_byte;         /* the TLV 0x10 byte: 0 as sensh sends it, and what the service says to others */
static uint32_t sns_raw;                 /* boot-arg sns_raw: print every SNS event payload as bytes */
static uint32_t sns_client_probe;        /* boot-arg sns_client_probe: the phone's client request (message 1) before the config */
static uint32_t sns_client_tries = 1;    /* boot-arg sns_client_tries: repeat message 1 until one is answered 0 */
static uint32_t sns_registry_client;     /* boot-arg sns_registry_client: message 1 to the registry's own SUID before the write */
static uint32_t sns_start_delay;         /* boot-arg sns_start_delay: seconds to wait before the first sensor message */
static uint32_t sns_upload_rounds = 1;   /* boot-arg sns_upload_rounds: send the group files again, the registry comes up late */
static volatile uint32_t sns_ok_count;   /* QMI 0x20 responses that came back result 0 */
static uint32_t sns_bad_count;           /* ... and those that did not */
static uint32_t sns_last_result;        /* the last of either, for the teardown summary */
static uint32_t sns_registry_written;   /* group files the registry upload sent */
static uint32_t sns_last_msg;            /* the last request sent, for naming a refusal */
static uint8_t sns_last_suid[16];
static uint32_t sns_first_bad_msg;       /* the first QMI 0x20 answer with a non-zero result */
static uint32_t sns_first_bad_result;
static uint8_t sns_first_bad_suid[16];
static const char *sns_last_group;       /* the registry group file being written, if any */
static uint32_t sns_cm_result_seen;      /* the client manager's group write was answered */
static uint32_t sns_cm_result;           /* ... with this */
static uint32_t sns_cm_sns_seen;         /* ... and at the SNS layer, with this */
static uint32_t sns_cm_sns_result;
static char sns_first_bad_group[40];
struct sns_bad_record {
	uint32_t msg;
	uint32_t result;
	uint8_t suid[16];
	char group[24];
};
static struct sns_bad_record sns_bad_records[8];
/*
 * What each transaction asked, so an answer is named by its own request:
 * the registry upload sends 189 writes back to back, and "the last one
 * sent" would put every answer in the last group's name.
 */
struct sns_txn_note {
	uint16_t txn;
	uint32_t msg;
	uint8_t suid[16];
	char group[24];
};
static struct sns_txn_note sns_txn_notes[32];
static uint32_t sns_txn_notes_at;
static uint32_t sns_bad_records_count;
static uint32_t sns_msg1_result, sns_msg1_seen;   /* message 1: the client instance */
static uint32_t sns_client_bad;           /* SNS responses (TLV 0x11) with a non-zero result */
static uint32_t sns_client_bad_msg, sns_client_bad_result;
static uint8_t sns_client_bad_suid[16];
static uint32_t sns_conf_result, sns_conf_seen;   /* 513: the sensor config */
static uint32_t sns_registry_total;     /* ... of this many */

static bool
sns_server(uint32_t *node, uint32_t *port)
{
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		if (qrtr_servers[i].there && qrtr_servers[i].service == SNS_SERVICE) {
			*node = qrtr_servers[i].node;
			*port = qrtr_servers[i].port;
			return true;
		}
	}
	return false;
}

static uint8_t *
sns_varint(uint8_t *p, uint64_t value)
{
	while (value >= 0x80) {
		*p++ = (uint8_t)(value | 0x80);
		value >>= 7;
	}
	*p++ = (uint8_t)value;
	return p;
}

static uint8_t *
sns_key(uint8_t *p, uint32_t field, uint32_t wire)
{
	return sns_varint(p, (uint64_t)field << 3 | wire);
}

static uint8_t *
sns_bytes(uint8_t *p, uint32_t field, const void *data, uint32_t length)
{
	p = sns_key(p, field, 2);
	p = sns_varint(p, length);
	memcpy(p, data, length);
	return p + length;
}

static uint8_t *
sns_fixed32(uint8_t *p, uint32_t field, uint32_t value)
{
	p = sns_key(p, field, 5);
	memcpy(p, &value, 4);
	return p + 4;
}

static uint8_t *
sns_fixed64(uint8_t *p, uint32_t field, uint64_t value)
{
	p = sns_key(p, field, 1);
	memcpy(p, &value, 8);
	return p + 8;
}

static uint8_t *
sns_float(uint8_t *p, uint32_t field, float value)
{
	p = sns_key(p, field, 5);
	memcpy(p, &value, 4);
	return p + 4;
}

static uint64_t
sns_read_varint(const uint8_t **at, const uint8_t *end)
{
	uint64_t value = 0;
	unsigned shift = 0;

	while (*at < end && shift < 64) {
		uint8_t byte = *(*at)++;

		value |= (uint64_t)(byte & 0x7f) << shift;
		if ((byte & 0x80) == 0) {
			break;
		}
		shift += 7;
	}
	return value;
}

static uint32_t
sns_request(uint32_t msg_id, const uint8_t suid[16], const void *payload, uint32_t payload_length, uint8_t *out,
    uint32_t capacity)
{
	uint8_t suid_bytes[32], pm[16], varint[16];
	uint8_t *p = out, *q;
	uint32_t suid_length, pm_length, inner = 0;
	uint64_t low, high;

	memcpy(&low, suid, 8);
	memcpy(&high, suid + 8, 8);
	q = suid_bytes;
	q = sns_fixed64(q, 1, low);
	q = sns_fixed64(q, 2, high);
	suid_length = (uint32_t)(q - suid_bytes);
	q = pm;
	q = sns_varint(q, 0x08);        /* client_proc_type = 1 */
	q = sns_varint(q, 1);
	q = sns_varint(q, 0x10);        /* delivery_type = 0 */
	q = sns_varint(q, 0);
	pm_length = (uint32_t)(q - pm);
	/*
	 * The body is one nested message (field 2) holding the payload; a registry
	 * group runs to several kilobytes, so it is written straight into `out`
	 * rather than through a fixed buffer, and the room it needs is counted
	 * before a byte goes out (the old body[64] and out of 512 bytes were the
	 * stack that a group's write smashed, 10 November).
	 */
	if (payload != NULL && payload_length != 0) {
		q = sns_varint(varint, payload_length);
		inner = (uint32_t)(q - varint) + 1 + payload_length;   /* field 2's key, its length, the bytes */
	}
	if (64 + suid_length + pm_length + inner > capacity) {
		return 0;
	}
	p = sns_bytes(p, 1, suid_bytes, suid_length);
	p = sns_fixed32(p, 2, msg_id);
	p = sns_bytes(p, 3, pm, pm_length);
	p = sns_key(p, 4, 2);
	p = sns_varint(p, inner);
	if (inner != 0) {
		p = sns_key(p, 2, 2);
		p = sns_varint(p, payload_length);
		memcpy(p, payload, payload_length);
		p += payload_length;
	}
	return (uint32_t)(p - out);
}

static int
sns_qmi_send(uint32_t msg_id, const uint8_t suid[16], const void *payload, uint32_t payload_length)
{
	uint8_t proto_stack[512], qmi_stack[600];
	uint8_t *proto = proto_stack, *qmi = qmi_stack;
	uint32_t proto_length, qmi_length, node, port, capacity;
	bool heap = false;
	uint8_t *p;
	int error;

	if (!sns_server(&node, &port)) {
		printf("slpi: sns: the SNS client service (%u) is not in the DSP's list\n", SNS_SERVICE);
		return ENOENT;
	}
	/*
	 * A registry group's write is kilobytes: it gets its buffers from the heap,
	 * while the small requests keep the stack ones (a 16 KiB kernel stack has no
	 * room for both at a group's size). sns_request says how much it needs.
	 */
	if (payload_length > 65535) {
		return EMSGSIZE;
	}
	capacity = payload_length + 96;
	if (capacity > sizeof(proto_stack)) {
		proto = kalloc_data(capacity, Z_WAITOK | Z_ZERO);
		qmi = kalloc_data(capacity + 32, Z_WAITOK | Z_ZERO);
		if (proto == NULL || qmi == NULL) {
			if (proto != NULL) {
				kfree_data(proto, capacity);
			}
			if (qmi != NULL) {
				kfree_data(qmi, capacity + 32);
			}
			return ENOMEM;
		}
		heap = true;
	}
	sns_last_msg = msg_id;
	memcpy(sns_last_suid, suid, sizeof(sns_last_suid));
	proto_length = sns_request(msg_id, suid, payload, payload_length, proto, capacity);
	if (proto_length == 0 || proto_length + 32 > (heap ? capacity + 32 : sizeof(qmi_stack))) {
		error = EINVAL;
		goto out;
	}
	p = qmi;
	*p++ = 0;                       /* request */
	{
		struct sns_txn_note *n = &sns_txn_notes[sns_txn_notes_at];

		n->txn = (uint16_t)sns_txn;
		n->msg = msg_id;
		memcpy(n->suid, suid, sizeof(n->suid));
		n->group[0] = 0;
		if (sns_last_group != NULL) {
			strlcpy(n->group, sns_last_group, sizeof(n->group));
			sns_last_group = NULL;      /* one group per call: consumed here */
		}
		sns_txn_notes_at = (sns_txn_notes_at + 1) % 32;
	}
	*p++ = (uint8_t)(sns_txn & 0xff);
	*p++ = (uint8_t)(sns_txn >> 8);
	sns_txn++;
	*p++ = 0x20;                    /* SNS_CLIENT_REQ_V01 */
	*p++ = 0;
	*p++ = 0;                       /* the QMI length, filled below */
	*p++ = 0;
	*p++ = 0x01;                    /* TLV 0x01: the protobuf, as the SSC array TLV (outer = inner + 2) */
	*p++ = (uint8_t)((proto_length + 2) & 0xff);
	*p++ = (uint8_t)((proto_length + 2) >> 8);
	*p++ = (uint8_t)(proto_length & 0xff);
	*p++ = (uint8_t)(proto_length >> 8);
	memcpy(p, proto, proto_length);
	p += proto_length;
	/*
	 * TLV 0x10, one byte, value 1: the phone's HAL sends type 0x10, length 0x0001,
	 * value 0x01. The old writer put the value in the length's high byte, so every
	 * request it made was either length 1/value 0 or a malformed 0x0101.
	 */
	*p++ = 0x10;
	*p++ = 1;
	*p++ = 0;
	*p++ = 1;
	qmi_length = (uint32_t)(p - qmi);
	qmi[5] = (uint8_t)((qmi_length - 7) & 0xff);
	qmi[6] = (uint8_t)((qmi_length - 7) >> 8);
	printf("slpi: sns: > QMI %u, %u bytes, to node %u port %u, TLV 0x10=1\n", msg_id, qmi_length, node, port);
	error = qrtr_out_packet(QRTR_DATA, SNS_OUR_PORT, node, port, qmi, qmi_length);
out:
	if (heap) {
		kfree_data(proto, capacity);
		kfree_data(qmi, capacity + 32);
	}
	return error;
}

static void
sns_config_rate(const uint8_t suid[16], float hz, const char *what)
{
	uint8_t inner[8];
	uint8_t *p = inner;

	p = sns_float(p, 1, hz);     /* samples a second */
	sns_qmi_send(SNS_MSG_SENSOR_CONFIG, suid, inner, (uint32_t)(p - inner));
	printf("slpi: sns: enabled %s at %u Hz\n", what, (unsigned)hz);
}

static void
sns_config(void)
{
	sns_config_rate(sns_suid, 20.0f, "accelerometer");
}

static void
sns_config_on_change(const uint8_t suid[16], const char *what)
{
	sns_qmi_send(SNS_MSG_ON_CHANGE_CFG, suid, NULL, 0);
	printf("slpi: sns: enabled %s (on-change msg %u)\n", what, SNS_MSG_ON_CHANGE_CFG);
}

static void
sns_sensor_event(const uint8_t event_suid[16], const uint8_t *data, uint32_t length)
{
	const uint8_t *at = data, *end = data + length;
	uint32_t raw_bits[8];
	unsigned count = 0;

	while (at < end) {
		uint64_t key = sns_read_varint(&at, end);
		uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);

		if (field == 1 && wire == 5 && at + 4 <= end && count < 8) {
			memcpy(&raw_bits[count], at, 4);
			count++;
			at += 4;
		} else if (field == 1 && wire == 2) {
			/* proto3 packed repeated float */
			uint64_t n = sns_read_varint(&at, end);

			if (n > (uint64_t)(end - at)) {
				break;
			}
			for (uint64_t off = 0; off + 4 <= n && count < 8; off += 4) {
				memcpy(&raw_bits[count], at + off, 4);
				count++;
			}
			at += n;
		} else if (wire == 0) {
			(void)sns_read_varint(&at, end);
		} else if (wire == 1) {
			at += 8;
		} else if (wire == 2) {
			uint64_t n = sns_read_varint(&at, end);

			if (n > (uint64_t)(end - at)) {
				break;
			}
			at += n;
		} else {
			break;
		}
	}
	if (count == 0) {
		return;
	}
	if (sns_have_suid && memcmp(event_suid, sns_suid, 16) == 0 && count >= 3) {
		int32_t x = ieee754_to_milli(raw_bits[0]);
		int32_t y = ieee754_to_milli(raw_bits[1]);
		int32_t z = ieee754_to_milli(raw_bits[2]);

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 1u;
		sensor_state.accel_seq++;
		sensor_state.accel_mmps2[0] = x;
		sensor_state.accel_mmps2[1] = y;
		sensor_state.accel_mmps2[2] = z;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_samples < 8) {
			printf("slpi: sns: accelerometer %u: mm/s^2=(%d, %d, %d)\n", ++sns_samples, x, y, z);
		} else {
			sns_samples++;
		}
	} else if (sns_have_als && memcmp(event_suid, sns_als_suid, 16) == 0) {
		int32_t mlux = ieee754_to_milli(raw_bits[0]);
		int32_t raw = count >= 2 ? ieee754_to_milli(raw_bits[1]) / 1000 : 0;

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 2u;
		sensor_state.als_seq++;
		sensor_state.als_mlux = mlux;
		sensor_state.als_raw = raw;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_als_samples < 10) {
			printf("slpi: sns: ambient_light %u: mlux=%d raw=%d\n", ++sns_als_samples, mlux, raw);
		} else {
			sns_als_samples++;
		}
	} else if (sns_have_prox && memcmp(event_suid, sns_prox_suid, 16) == 0) {
		int32_t v0 = ieee754_to_milli(raw_bits[0]);
		uint32_t near = (v0 > 0 && v0 <= 1000) ? 1u : 0u;

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 4u;
		sensor_state.prox_seq++;
		sensor_state.prox_near = near;
		sensor_state.prox_raw = (uint32_t)(v0 >= 0 ? v0 : 0);
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_prox_samples < 10) {
			printf("slpi: sns: proximity(std) %u: v0=%d near=%u\n", ++sns_prox_samples, v0, near);
		} else {
			sns_prox_samples++;
		}
	} else if (sns_have_gyro && memcmp(event_suid, sns_gyro_live_suid, 16) == 0 && count >= 3) {
		int32_t gx = ieee754_to_milli(raw_bits[0]);
		int32_t gy = ieee754_to_milli(raw_bits[1]);
		int32_t gz = ieee754_to_milli(raw_bits[2]);

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 8u;
		sensor_state.gyro_seq++;
		sensor_state.gyro_mradps[0] = gx;
		sensor_state.gyro_mradps[1] = gy;
		sensor_state.gyro_mradps[2] = gz;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_gyro_samples < 6) {
			printf("slpi: sns: gyro %u: mrad/s=(%d, %d, %d)\n", ++sns_gyro_samples, gx, gy, gz);
		} else {
			sns_gyro_samples++;
		}
	} else if (sns_have_mag && memcmp(event_suid, sns_mag_suid, 16) == 0 && count >= 3) {
		int32_t rx = ieee754_to_milli(raw_bits[0]);
		int32_t ry = ieee754_to_milli(raw_bits[1]);
		int32_t rz = ieee754_to_milli(raw_bits[2]);
		int32_t mx = sns_have_mag_bias ? rx - sns_mag_bias_mut[0] : rx;
		int32_t my = sns_have_mag_bias ? ry - sns_mag_bias_mut[1] : ry;
		int32_t mz = sns_have_mag_bias ? rz - sns_mag_bias_mut[2] : rz;

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 16u;
		sensor_state.mag_seq++;
		sensor_state.mag_mut[0] = mx;
		sensor_state.mag_mut[1] = my;
		sensor_state.mag_mut[2] = mz;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_mag_samples < 6) {
			printf("slpi: sns: mag %u: muT=(%d, %d, %d) raw=(%d, %d, %d)%s\n", ++sns_mag_samples, mx, my, mz, rx, ry, rz,
			    sns_have_mag_bias ? " [cal]" : "");
		} else {
			sns_mag_samples++;
		}
	} else if (sns_have_mag_cal && memcmp(event_suid, sns_mag_cal_suid, 16) == 0 && count >= 3) {
		int32_t bx = ieee754_to_milli(raw_bits[0]);
		int32_t by = ieee754_to_milli(raw_bits[1]);
		int32_t bz = ieee754_to_milli(raw_bits[2]);

		lck_mtx_lock(&sensor_state_lock);
		sns_mag_bias_mut[0] = bx;
		sns_mag_bias_mut[1] = by;
		sns_mag_bias_mut[2] = bz;
		sns_have_mag_bias = true;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_mag_cal_samples < 6) {
			printf("slpi: sns: mag_cal %u: bias_muT=(%d, %d, %d)\n", ++sns_mag_cal_samples, bx, by, bz);
		} else {
			sns_mag_cal_samples++;
		}
	} else if (sns_have_press && memcmp(event_suid, sns_press_suid, 16) == 0) {
		int32_t mhpa = ieee754_to_milli(raw_bits[0]);

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 32u;
		sensor_state.pressure_seq++;
		sensor_state.pressure_mhpa = mhpa;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_press_samples < 6) {
			printf("slpi: sns: pressure %u: mhPa=%d\n", ++sns_press_samples, mhpa);
		} else {
			sns_press_samples++;
		}
	} else if (sns_have_rear_als && memcmp(event_suid, sns_rear_als_suid, 16) == 0) {
		int32_t mlux = ieee754_to_milli(raw_bits[0]);
		int32_t raw = count >= 2 ? ieee754_to_milli(raw_bits[1]) / 1000 : 0;

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 64u;
		sensor_state.rear_als_seq++;
		sensor_state.rear_als_mlux = mlux;
		sensor_state.rear_als_raw = raw;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_rear_als_samples < 6) {
			printf("slpi: sns: rear_als %u: mlux=%d raw=%d\n", ++sns_rear_als_samples, mlux, raw);
		} else {
			sns_rear_als_samples++;
		}
	} else if (sns_have_pedo && memcmp(event_suid, sns_pedo_suid, 16) == 0) {
		uint32_t steps = (uint32_t)(ieee754_to_milli(raw_bits[0]) / 1000);

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 128u;
		sensor_state.step_seq++;
		sensor_state.step_count = steps;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_pedo_samples < 6) {
			printf("slpi: sns: pedometer(std) %u: steps=%u\n", ++sns_pedo_samples, steps);
		} else {
			sns_pedo_samples++;
		}
	} else if (sns_have_orient && memcmp(event_suid, sns_orient_suid, 16) == 0) {
		int32_t st = ieee754_to_milli(raw_bits[0]) / 1000;

		lck_mtx_lock(&sensor_state_lock);
		sensor_state.flags |= 256u;
		sensor_state.orient_seq++;
		sensor_state.orient_state = st;
		lck_mtx_unlock(&sensor_state_lock);
		if (sns_orient_samples < 6) {
			printf("slpi: sns: device_orient(std) %u: state=%d\n", ++sns_orient_samples, st);
		} else {
			sns_orient_samples++;
		}
	}
}

static void
sns_pedometer_event(const uint8_t *data, uint32_t length)
{
	const uint8_t *at = data, *end = data + length;
	uint32_t steps = 0;

	while (at < end) {
		uint64_t key = sns_read_varint(&at, end);
		uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);

		if (field == 1 && wire == 0) {
			steps = (uint32_t)sns_read_varint(&at, end);
		} else if (wire == 0) {
			(void)sns_read_varint(&at, end);
		} else if (wire == 1) {
			at += 8;
		} else if (wire == 2) {
			uint64_t n = sns_read_varint(&at, end);
			if (n > (uint64_t)(end - at)) break;
			at += n;
		} else if (wire == 5 && at + 4 <= end) {
			at += 4;
		} else {
			break;
		}
	}
	lck_mtx_lock(&sensor_state_lock);
	sensor_state.flags |= 128u;
	sensor_state.step_seq++;
	sensor_state.step_count = steps;
	lck_mtx_unlock(&sensor_state_lock);
	if (sns_pedo_samples < 6) {
		printf("slpi: sns: pedometer %u: steps=%u\n", ++sns_pedo_samples, steps);
	} else {
		sns_pedo_samples++;
	}
}

static void
sns_orient_event(const uint8_t *data, uint32_t length)
{
	const uint8_t *at = data, *end = data + length;
	int32_t st = -1;

	while (at < end) {
		uint64_t key = sns_read_varint(&at, end);
		uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);

		if (field == 1 && wire == 0) {
			st = (int32_t)sns_read_varint(&at, end);
		} else if (wire == 0) {
			(void)sns_read_varint(&at, end);
		} else if (wire == 1) {
			at += 8;
		} else if (wire == 2) {
			uint64_t n = sns_read_varint(&at, end);
			if (n > (uint64_t)(end - at)) break;
			at += n;
		} else if (wire == 5 && at + 4 <= end) {
			at += 4;
		} else {
			break;
		}
	}
	lck_mtx_lock(&sensor_state_lock);
	sensor_state.flags |= 256u;
	sensor_state.orient_seq++;
	sensor_state.orient_state = st;
	lck_mtx_unlock(&sensor_state_lock);
	if (sns_orient_samples < 6) {
		printf("slpi: sns: device_orient %u: state=%d\n", ++sns_orient_samples, st);
	} else {
		sns_orient_samples++;
	}
}

static void
sns_proximity_event(const uint8_t event_suid[16], const uint8_t *data, uint32_t length)
{
	const uint8_t *at = data, *end = data + length;
	uint32_t ptype = 0, raw_adc = 0;

	(void)event_suid;
	while (at < end) {
		uint64_t key = sns_read_varint(&at, end);
		uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);

		if (field == 1 && wire == 0) {
			ptype = (uint32_t)sns_read_varint(&at, end);
		} else if (field == 2 && wire == 0) {
			raw_adc = (uint32_t)sns_read_varint(&at, end);
		} else if (field == 2 && wire == 5 && at + 4 <= end) {
			memcpy(&raw_adc, at, 4);
			at += 4;
		} else if (wire == 0) {
			(void)sns_read_varint(&at, end);
		} else if (wire == 1) {
			at += 8;
		} else if (wire == 2) {
			uint64_t n = sns_read_varint(&at, end);

			if (n > (uint64_t)(end - at)) {
				break;
			}
			at += n;
		} else if (wire == 5 && at + 4 <= end) {
			at += 4;
		} else {
			break;
		}
	}
	lck_mtx_lock(&sensor_state_lock);
	sensor_state.flags |= 4u;
	sensor_state.prox_seq++;
	sensor_state.prox_near = (ptype == 1u) ? 1u : 0u;
	sensor_state.prox_raw = raw_adc;
	lck_mtx_unlock(&sensor_state_lock);
	if (sns_prox_samples < 10) {
		printf("slpi: sns: proximity %u: type=%u (%s) raw=%u\n", ++sns_prox_samples, ptype,
		    ptype == 1u ? "NEAR" : "FAR", raw_adc);
	} else {
		sns_prox_samples++;
	}
}

static void
sns_suid_event(const uint8_t *data, uint32_t length)
{
	const uint8_t *at = data, *end = data + length;
	uint8_t suids[4][16];
	unsigned suid_count = 0;
	char name[32] = "";

	bzero(suids, sizeof(suids));
	while (at < end) {
		uint64_t key = sns_read_varint(&at, end);
		uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);

		if (field == 1 && wire == 2) {
			uint64_t n = sns_read_varint(&at, end);

			if (n >= sizeof(name)) {
				n = sizeof(name) - 1;
			}
			memcpy(name, at, n);
			name[n] = 0;
			at += n;
		} else if (field == 2 && wire == 2) {
			uint64_t n = sns_read_varint(&at, end);
			const uint8_t *send = at + n;
			uint8_t cur[16] = { 0 };

			while (at < send) {
				uint64_t k = sns_read_varint(&at, send);
				uint32_t f = (uint32_t)(k >> 3), w = (uint32_t)(k & 7);

				if (w == 1 && at + 8 <= send) {
					if (f == 1) {
						memcpy(cur, at, 8);
					} else if (f == 2) {
						memcpy(cur + 8, at, 8);
					}
					at += 8;
				} else {
					break;
				}
			}
			if (suid_count < 4) {
				memcpy(suids[suid_count++], cur, 16);
			}
			at = send;
		} else if (wire == 0) {
			(void)sns_read_varint(&at, end);
		} else if (wire == 1) {
			at += 8;
		} else if (wire == 2) {
			uint64_t n = sns_read_varint(&at, end);

			if (n > (uint64_t)(end - at)) {
				break;
			}
			at += n;
		} else {
			break;
		}
	}
	if (name[0] != 0) {
		uint8_t chosen[16] = { 0 };
		bool have = false;

		for (unsigned idx = 0; idx < suid_count; idx++) {
			const uint8_t *s = suids[idx];
			bool nonzero = false;

			for (unsigned i = 0; i < 16; i++) {
				nonzero |= s[i] != 0;
			}
			printf("slpi: sns: \"%s\"[%u] has SUID %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
			    name, idx, s[15], s[14], s[13], s[12], s[11], s[10], s[9], s[8], s[7], s[6], s[5], s[4], s[3], s[2],
			    s[1], s[0]);
			if (!nonzero) {
				continue;
			}
			/* Prefer front TCS3701 when multiple ALS/proximity sensors are reported. */
			if (!have || memcmp(s, "amsTCS3701", 10) == 0) {
				memcpy(chosen, s, 16);
				have = true;
			}
		}
		if (!have) {
			return;
		}
		if (strcmp(name, "accel") == 0) {
			memcpy(sns_suid, chosen, sizeof(sns_suid));
			sns_have_suid = true;
			if (!sns_accel_configured) {
				sns_accel_configured = true;
				sns_config();
			}
		} else if (strcmp(name, "ambient_light") == 0) {
			memcpy(sns_als_suid, chosen, sizeof(sns_als_suid));
			sns_have_als = true;
			if (!sns_als_configured) {
				sns_als_configured = true;
				sns_config_on_change(sns_als_suid, "ambient_light");
			}
		} else if (strcmp(name, "gyro") == 0) {
			memcpy(sns_gyro_live_suid, chosen, sizeof(sns_gyro_live_suid));
			sns_have_gyro = true;
			if (!sns_gyro_configured) {
				sns_gyro_configured = true;
				sns_config_rate(sns_gyro_live_suid, 20.0f, "gyroscope");
			}
		} else if (strcmp(name, "mag") == 0) {
			memcpy(sns_mag_suid, chosen, sizeof(sns_mag_suid));
			sns_have_mag = true;
			if (!sns_mag_configured) {
				sns_mag_configured = true;
				sns_config_rate(sns_mag_suid, 25.0f, "magnetometer");
			}
		} else if (strcmp(name, "mag_cal") == 0) {
			memcpy(sns_mag_cal_suid, chosen, sizeof(sns_mag_cal_suid));
			sns_have_mag_cal = true;
			if (!sns_mag_cal_configured) {
				sns_mag_cal_configured = true;
				sns_config_on_change(sns_mag_cal_suid, "mag_cal");
			}
		} else if (strcmp(name, "pressure") == 0) {
			memcpy(sns_press_suid, chosen, sizeof(sns_press_suid));
			sns_have_press = true;
			if (!sns_press_configured) {
				sns_press_configured = true;
				sns_config_rate(sns_press_suid, 1.0f, "barometer");
			}
		} else if (strcmp(name, "ambient_light_back") == 0) {
			memcpy(sns_rear_als_suid, chosen, sizeof(sns_rear_als_suid));
			sns_have_rear_als = true;
			if (!sns_rear_als_configured) {
				sns_rear_als_configured = true;
				sns_config_on_change(sns_rear_als_suid, "ambient_light_back");
			}
		} else if (strcmp(name, "pedometer") == 0) {
			memcpy(sns_pedo_suid, chosen, sizeof(sns_pedo_suid));
			sns_have_pedo = true;
			if (!sns_pedo_configured) {
				sns_pedo_configured = true;
				sns_config_on_change(sns_pedo_suid, "pedometer");
			}
		} else if (strcmp(name, "device_orient") == 0) {
			memcpy(sns_orient_suid, chosen, sizeof(sns_orient_suid));
			sns_have_orient = true;
			if (!sns_orient_configured) {
				sns_orient_configured = true;
				sns_config_on_change(sns_orient_suid, "device_orient");
			}
		} else if (strcmp(name, "proximity") == 0) {
			memcpy(sns_prox_suid, chosen, sizeof(sns_prox_suid));
			sns_have_prox = true;
			if (!sns_prox_configured) {
				sns_prox_configured = true;
				sns_config_on_change(sns_prox_suid, "proximity");
			}
		} else if (strcmp(name, "registry") == 0) {
			sns_have_registry = true;
		} else if (sns_ask_name[0] != 0 && strcmp(name, sns_ask_name) == 0) {
			sns_have_ask_name = true;
		}
	}
}

static void
sns_event(const uint8_t *data, uint32_t length)
{
	const uint8_t *at = data, *end = data + length;
	uint8_t event_suid[16] = { 0 };

	while (at < end) {
		uint64_t key = sns_read_varint(&at, end);
		uint32_t field = (uint32_t)(key >> 3), wire = (uint32_t)(key & 7);

		if (field == 1 && wire == 2) {
			uint64_t n = sns_read_varint(&at, end);

			if (n > (uint64_t)(end - at)) {
				break;
			}
			const uint8_t *s = at, *se = at + n;
			while (s < se) {
				uint64_t k = sns_read_varint(&s, se);
				uint32_t f = (uint32_t)(k >> 3), w = (uint32_t)(k & 7);

				if (w == 1 && s + 8 <= se) {
					if (f == 1) {
						memcpy(event_suid, s, 8);
					} else if (f == 2) {
						memcpy(event_suid + 8, s, 8);
					}
					s += 8;
				} else {
					break;
				}
			}
			at += n;
		} else if (field == 2 && wire == 2) {
			uint64_t n = sns_read_varint(&at, end);
			const uint8_t *e = at, *ee = at + n;
			uint32_t msg_id = 0;
			const uint8_t *payload = NULL;
			uint32_t payload_length = 0;

			while (e < ee) {
				uint64_t k = sns_read_varint(&e, ee);
				uint32_t f = (uint32_t)(k >> 3), w = (uint32_t)(k & 7);

				if (f == 1 && w == 5 && e + 4 <= ee) {
					memcpy(&msg_id, e, 4);
					e += 4;
				} else if (f == 2 && w == 1 && e + 8 <= ee) {
					e += 8;
				} else if (f == 3 && w == 2) {
					uint64_t l = sns_read_varint(&e, ee);

					if (l > (uint64_t)(ee - e)) {
						break;
					}
					payload = e;
					payload_length = (uint32_t)l;
					e += l;
				} else {
					break;
				}
			}
			if (sns_raw && payload != NULL) {
				printf("slpi: sns: event %u, %u bytes:", msg_id, payload_length);
				for (uint32_t i = 0; i < payload_length && i < 48; i++) {
					printf(" %02x", payload[i]);
				}
				printf("\n");
			}
			if (msg_id == SNS_MSG_SUID_EVENT && payload != NULL) {
				sns_suid_event(payload, payload_length);
			} else if ((msg_id == SNS_MSG_SENSOR_EVENT ||
			    (sns_have_mag_cal && memcmp(event_suid, sns_mag_cal_suid, 16) == 0)) && payload != NULL) {
				if (msg_id != SNS_MSG_SENSOR_EVENT && sns_mag_cal_samples == 0) {
					printf("slpi: sns: mag_cal event msg_id=%u bytes=%u\n", msg_id, payload_length);
				}
				sns_sensor_event(event_suid, payload, payload_length);
			} else if (msg_id == SNS_MSG_PROXIMITY_EVENT && payload != NULL) {
				sns_proximity_event(event_suid, payload, payload_length);
			} else if (msg_id == SNS_MSG_PEDOMETER_EVENT && payload != NULL) {
				sns_pedometer_event(payload, payload_length);
			} else if (msg_id == SNS_MSG_DEVICE_ORIENT_EVENT && payload != NULL) {
				sns_orient_event(payload, payload_length);
			} else if (msg_id != 0 && sns_qmi_ind_logged < 32) {
				printf("slpi: sns: event %u, %u bytes\n", msg_id, payload_length);
			}
			at += n;
		} else if (wire == 0) {
			(void)sns_read_varint(&at, end);
		} else if (wire == 1) {
			at += 8;
		} else if (wire == 2) {
			uint64_t n = sns_read_varint(&at, end);

			if (n > (uint64_t)(end - at)) {
				break;
			}
			at += n;
		} else {
			break;
		}
	}
}

static void
sns_input(const uint8_t *data, uint32_t length)
{
	uint16_t message, qmi_length, txn;
	uint32_t at;
	struct sns_txn_note *note = NULL;
	uint32_t resp_msg;
	const uint8_t *resp_suid;
	const char *resp_group;

	if (length < 7) {
		return;
	}
	message = (uint16_t)(data[3] | data[4] << 8);
	qmi_length = (uint16_t)(data[5] | data[6] << 8);
	if (qmi_length > length - 7) {
		qmi_length = (uint16_t)(length - 7);
	}
	txn = (uint16_t)(data[1] | data[2] << 8);
	for (uint32_t i = 0; i < sizeof(sns_txn_notes) / sizeof(sns_txn_notes[0]); i++) {
		if (sns_txn_notes[i].msg != 0 && sns_txn_notes[i].txn == txn) {
			note = &sns_txn_notes[i];
			break;
		}
	}
	resp_msg = note != NULL ? note->msg : sns_last_msg;
	resp_suid = note != NULL ? note->suid : sns_last_suid;
	resp_group = note != NULL ? note->group : sns_last_group;
	if (sns_enabled && (message != 0x22 || sns_qmi_ind_logged++ < 25)) {
		printf("slpi: sns: < QMI %u, %u bytes:", message, length);
		for (uint32_t i = 0; i < length && i < 40; i++) {
			printf(" %02x", data[i]);
		}
		printf("\n");
	}
	at = 7;
	while (at + 3 <= 7 + qmi_length) {
		uint8_t type = data[at];
		uint16_t l = (uint16_t)(data[at + 1] | data[at + 2] << 8);

		at += 3;
		if (at + l > 7 + qmi_length) {
			break;
		}
		if (type == 0x02 && message == 0x20 && l >= 4) {
			sns_last_result = data[at] | data[at + 1] << 8;
			if (sns_last_result != 0) {
				sns_bad_count++;
				if (sns_first_bad_result == 0) {
					sns_first_bad_result = sns_last_result;
					sns_first_bad_msg = resp_msg;
					memcpy(sns_first_bad_suid, resp_suid, sizeof(sns_first_bad_suid));
					if (resp_group != NULL) {
						strlcpy(sns_first_bad_group, resp_group, sizeof(sns_first_bad_group));
					}
				}
				if (sns_bad_records_count < 8) {
					struct sns_bad_record *r = &sns_bad_records[sns_bad_records_count++];

					r->msg = resp_msg;
					r->result = sns_last_result;
					memcpy(r->suid, resp_suid, sizeof(r->suid));
					if (resp_group != NULL) {
						strlcpy(r->group, resp_group, sizeof(r->group));
					}
				}
				/* the client manager's own group is the one the gate needs; the
				 * refusal ring holds only the last eight answers, so take its
				 * result here whatever it is */
				if (resp_group != NULL && strcmp(resp_group, "sns_cm") == 0 &&
				    !sns_cm_result_seen) {
					sns_cm_result_seen = 1;
					sns_cm_result = sns_last_result;
				}
			}
			printf("slpi: sns: < QMI result %u, error %u\n", data[at] | data[at + 1] << 8,
			    data[at + 2] | data[at + 3] << 8);
		} else if (type == 0x02) {
			/* the SSC sends an array TLV: outer length, then inner length, then the payload */
			if (l >= 2 && (uint16_t)(data[at] | data[at + 1] << 8) + 2 == l) {
				sns_event(data + at + 2, (uint32_t)(l - 2));
			} else {
				sns_event(data + at, l);
			}
		} else if (type == 0x11 && message == 0x20) {
			uint16_t result = l >= 2 ? (uint16_t)(data[at] | data[at + 1] << 8) : 0xffff;

			if (resp_msg == 1) {
				sns_msg1_result = result;
				sns_msg1_seen = 1;
			} else if (resp_msg == 513) {
				sns_conf_result = result;
				sns_conf_seen = 1;
			} else if (resp_msg == 0x202 && resp_group != NULL &&
			    strcmp(resp_group, "sns_cm") == 0 && !sns_cm_sns_seen) {
				sns_cm_sns_seen = 1;
				sns_cm_sns_result = result;
			}
			if (result == 0) {
				sns_ok_count++;
			} else {
				sns_client_bad++;
				if (sns_client_bad_result == 0) {
					sns_client_bad_result = result;
					sns_client_bad_msg = resp_msg;
					memcpy(sns_client_bad_suid, resp_suid, sizeof(sns_client_bad_suid));
				}
			}
			printf("slpi: sns: < response: result %u\n", result);
		}
		at += l;
	}
}

static void
sns_ask(const char *type)
{
	uint8_t inner[32], suid[16];
	uint8_t *p = inner;

	/*
	 * The phone's HAL sends, per strace of android.hardware.sensors@1.0-service:
	 * the SUID is all 0xab for a lookup, field 2 is 1, and field 3 is 0 for the
	 * registry but 1 for every sensor. The bytes here are that request.
	 */
	memset(suid, 0xab, sizeof(suid));
	p = sns_bytes(p, 1, type, (uint32_t)strlen(type));
	p = sns_varint(p, 0x10);        /* field 2 = 1, as the phone sends it */
	p = sns_varint(p, 1);
	p = sns_varint(p, 0x18);        /* field 3: 0 for the registry, 1 for a sensor */
	p = sns_varint(p, strcmp(type, "registry") == 0 ? 0 : 1);
	sns_qmi_send(SNS_MSG_SUID_REQ, suid, inner, (uint32_t)(p - inner));
}

static void
sns_registry_read(const char *group, const uint8_t suid[16])
{
	uint8_t inner[64];
	uint8_t *p = inner;
	char shown[33];

	for (unsigned i = 0; i < 16; i++) {
		snprintf(shown + 2 * i, 3, "%02x", suid[i]);
	}
	p = sns_bytes(p, 1, group, (uint32_t)strlen(group));
	printf("slpi: sns: asking the registry (SUID %s) for group \"%s\"\n", shown, group);
	/* 0x200 is the registry suite's read_req, and the SUID selects which service gets it */
	sns_qmi_send(0x200, suid, inner, (uint32_t)(p - inner));
}
/*
 * REGISTRY_WRITE_REQ for one group: `{1: name, 2: {3: [{1: item,
 * 2: version, 13: sfixed64 value}...]}}` -- the protobuf layout read off
 * libsnsapi (slpi-fastrpc.md) and the sns_cm persist file's own items.
 *
 * The message id is 0x202: the registry enum runs read_req 0x200,
 * read_event 0x201, write_req 0x202, write_event 0x300 (libsnsapi's
 * sns_registry_msgid_IsValid: `msgid - 0x200 < 3 || msgid == 0x300` with
 * that order). The earlier writes went out as 0x201 -- a read_event sent as
 * a request -- which the client service acknowledges whatever its target
 * (a write to an SUID that does not exist is answered result 0 too, on the
 * phone) and the registry never sees.
 */
static void
sns_registry_write_cm(const uint8_t suid[16])
{
	uint8_t data[256], payload[320], item[128];
	uint8_t *p = data, *s = payload, *q;
	static const struct { const char *name; uint64_t value; } ints[] = {
		{ "heap_size", 1572864 },               /* the client manager's heap, 1.5 MB */
		{ "max_batch_disabled", 0 },
		{ "min_batch_period_thrshld_ms", 10 },
	};
	char shown[33];

	/*
	 * The "owner" the persist file names is not an item on the wire: a write
	 * with it added (field 11 string, 194 bytes) is not even answered, while
	 * the same group without it (169 bytes) is accepted with result 0.
	 */
	for (unsigned i = 0; i < sizeof(ints) / sizeof(ints[0]); i++) {
		q = item;
		q = sns_bytes(q, 1, ints[i].name, (uint32_t)strlen(ints[i].name));
		q = sns_fixed32(q, 2, 0);
		q = sns_fixed64(q, 13, ints[i].value);
		p = sns_bytes(p, 3, item, (uint32_t)(q - item));
	}
	s = sns_bytes(s, 1, "sns_cm", 6);
	s = sns_bytes(s, 2, data, (uint32_t)(p - data));
	for (unsigned i = 0; i < 16; i++) {
		snprintf(shown + 2 * i, 3, "%02x", suid[i]);
	}
	printf("slpi: sns: writing the registry group \"sns_cm\" to SUID %s\n", shown);
	sns_qmi_send(0x202, suid, payload, (uint32_t)(s - payload));
}

/* ---- the registry's group files, parsed and sent as write requests ---------------- */

struct sns_reg_group {
	uint8_t         data[4096];     /* the sns_registry_data: repeated item (field 3) */
	uint32_t        length;
	char            name[96];
};

/* The quoted string at `at` (which must point at its opening quote). */
static const char *
sns_json_string(const char *at, char *out, size_t max)
{
	size_t n = 0;

	if (*at != '"') {
		return NULL;
	}
	at++;
	while (*at != 0 && *at != '"') {
		if (n + 1 < max) {
			out[n++] = *at;
		}
		at++;
	}
	if (*at != '"') {
		return NULL;
	}
	out[n] = 0;
	return at + 1;
}

static uint64_t
sns_uint(const char *s)
{
	uint64_t v = 0;
	bool neg = false;

	if (*s == '-') {
		neg = true;
		s++;
	}
	while (*s >= '0' && *s <= '9') {
		v = v * 10 + (uint64_t)(*s - '0');
		s++;
	}
	return neg ? (uint64_t)(-(int64_t)v) : v;
}

static float
sns_float_parse(const char *s)
{
	float v = 0, scale = 1;
	bool neg = false, frac = false;

	if (*s == '-') {
		neg = true;
		s++;
	}
	while ((*s >= '0' && *s <= '9') || *s == '.') {
		if (*s == '.') {
			frac = true;
			s++;
			continue;
		}
		if (!frac) {
			v = v * 10 + (float)(*s - '0');
		} else {
			scale /= 10;
			v += (float)(*s - '0') * scale;
		}
		s++;
	}
	return neg ? -v : v;
}

static const char *sns_strstr(const char *hay, const char *needle);

/* "<name>":{"type":"<type>","ver":"<ver>","data":"<data>"} appended to the group. */
static const char *
sns_registry_item_parse(struct sns_reg_group *group, const char *at)
{
	char name[96], type[16], ver[16], data[256];
	uint8_t item[512];
	uint8_t *q = item, *end;
	const char *p;

	if ((p = sns_json_string(at, name, sizeof(name))) == NULL || name[0] == 0 || strncmp(p, ":{", 2) != 0) {
		return NULL;
	}
	p += 2;
	/* the needle ends with the value's opening quote: step to it, not past it */
	if ((p = sns_strstr(p, "\"type\":\"")) == NULL || (p = sns_json_string(p + 7, type, sizeof(type))) == NULL) {
		return NULL;
	}
	if ((p = sns_strstr(p, "\"ver\":\"")) == NULL || (p = sns_json_string(p + 6, ver, sizeof(ver))) == NULL) {
		return NULL;
	}
	if ((p = sns_strstr(p, "\"data\":\"")) == NULL || (p = sns_json_string(p + 7, data, sizeof(data))) == NULL) {
		return NULL;
	}
	q = sns_bytes(q, 1, name, (uint32_t)strlen(name));
	q = sns_fixed32(q, 2, (uint32_t)sns_uint(ver));
	if (strcmp(type, "grp") == 0) {
		q = sns_bytes(q, 10, "", 0);
	} else if (strcmp(type, "str") == 0) {
		q = sns_bytes(q, 11, data, (uint32_t)strlen(data));
	} else if (strcmp(type, "flt") == 0) {
		q = sns_float(q, 12, sns_float_parse(data));
	} else {
		q = sns_fixed64(q, 13, sns_uint(data));
	}
	if ((uint32_t)(q - item) + group->length + 8 > sizeof(group->data)) {
		return NULL;
	}
	end = sns_bytes(group->data + group->length, 3, item, (uint32_t)(q - item));
	if (end == NULL) {
		return NULL;
	}
	group->length = (uint32_t)(end - group->data);
	return p;
}

/* (the image reader is the same one the camera and Wi-Fi use; libkern has no strstr) */
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

static const char *
sns_strstr(const char *hay, const char *needle)
{
	size_t n = strlen(needle);

	for (; *hay != 0; hay++) {
		if (strncmp(hay, needle, n) == 0) {
			return hay;
		}
	}
	return NULL;
}


/* One group file's bytes: its name, its items, one write request to the registry sensor. */
static int
sns_registry_parse_send(const uint8_t *file, uint32_t size, const uint8_t suid[16])
{
	struct sns_reg_group *group;
	uint8_t *payload, *text, *s;
	const char *at;
	char owner[96];
	int result = -1;

	if (file == NULL || size == 0 || size > 65535) {
		return -1;
	}
	group = kalloc_data(sizeof(*group), Z_WAITOK | Z_ZERO);
	payload = kalloc_data(8192, Z_WAITOK | Z_ZERO);
	/*
	 * The image keeps a file's bytes as they are, with no terminator: read as a
	 * C string, the parser ran past the last '}' into whatever follows in the
	 * image and could add items from it (a group of several kilobytes, whose
	 * write then overflowed the sender's stack, 10 November). The copy ends the
	 * parse at the file's own last byte.
	 */
	text = kalloc_data((vm_size_t)size + 1, Z_WAITOK | Z_ZERO);
	if (group == NULL || payload == NULL || text == NULL) {
		if (group != NULL) {
			kfree_data(group, sizeof(*group));
		}
		if (payload != NULL) {
			kfree_data(payload, 8192);
		}
		if (text != NULL) {
			kfree_data(text, (vm_size_t)size + 1);
		}
		return -2;
	}
	memcpy(text, file, size);
	at = (const char *)text;
	at = strchr(at, '"');
	if (at == NULL || (at = sns_json_string(at, group->name, sizeof(group->name))) == NULL || group->name[0] == 0) {
		goto done;
	}
	if ((at = sns_strstr(at, "\"owner\":\"")) == NULL || (at = sns_json_string(at + 8, owner, sizeof(owner))) == NULL) {
		goto done;
	}
	while (*at != 0) {
		at = strchr(at, '"');
		if (at == NULL) {
			break;
		}
		if ((at = sns_registry_item_parse(group, at)) == NULL) {
			break;
		}
	}
	if (group->length == 0) {
		goto done;
	}
	s = payload;
	s = sns_bytes(s, 1, group->name, (uint32_t)strlen(group->name));
	s = sns_bytes(s, 2, group->data, group->length);
	sns_qmi_send(0x202, suid, payload, (uint32_t)(s - payload));
	result = 0;
done:
	kfree_data(group, sizeof(*group));
	kfree_data(payload, 8192);
	kfree_data(text, (vm_size_t)size + 1);
	return result;
}

/* One group file of the scene, by its path under fw/ (the small image). */
static int
sns_registry_image(const char *name, const uint8_t suid[16])
{
	static int said;
	uint64_t size = 0;
	const uint8_t *file = hakios_image_file("fw", name, &size, NULL);

	if (file == NULL) {
		if (said++ < 2) {
			printf("slpi: sns: %s: no such file in the image\n", name);
		}
		return -1;
	}
	if (size == 0 || size > 65535) {
		if (said++ < 2) {
			printf("slpi: sns: %s: %llu bytes, not a group file\n", name, size);
		}
		return -1;
	}
	{
		int result = sns_registry_parse_send(file, (uint32_t)size, suid);

		if (result != 0 && said++ < 2) {
			printf("slpi: sns: %s: %llu bytes, the parse failed\n", name, size);
		}
		return result;
	}
}

/*
 * The scene's persist registry files (fw-sensors/persist/registry/registry,
 * generated into this table): the phone's HAL uploads its 189 groups the same
 * way. They are read from the image itself, because when the steps run the
 * scene's mount is not there yet (a VFS lookup of /redwood/... and /fw/...
 * found no file).
 */
static const char *const sns_registry_files[] = {
	"ak0991x_0", "ak0991x_0.mag", "ak0991x_0.mag.config", "ak0991x_0.mag.config_2",
	"ak0991x_0_platform", "ak0991x_0_platform.config", "ak0991x_0_platform.mag", "ak0991x_0_platform.mag.fac_cal",
	"ak0991x_0_platform.mag.fac_cal.bias", "ak0991x_0_platform.mag.fac_cal.corr_mat", "ak0991x_0_platform.orient", "ak0991x_0_platform.pdc_parameter",
	"ak0991x_0_platform.placement", "bmp285_0", "bmp285_0.pressure", "bmp285_0.pressure.config",
	"bmp285_0.temp", "bmp285_0.temp.config", "bmp285_0_platform", "bmp285_0_platform.config",
	"bmp285_0_platform.placement", "bmp285_0_platform.pressure", "bmp285_0_platform.pressure.fac_cal", "bmp285_0_platform.pressure.fac_cal.bias",
	"bmp285_0_platform.pressure.fac_cal.scale", "bmp285_0_platform.temp", "bmp285_0_platform.temp.fac_cal", "bmp285_0_platform.temp.fac_cal.bias",
	"bmp285_0_platform.temp.fac_cal.scale", "ccd_amd", "ccd_ttw", "ccd_walk",
	"dae", "dbtap", "dbtap.AccVal", "dbtap.Accxy",
	"dbtap.GroVal", "dbtap.times", "lsm6dso_0", "lsm6dso_0.accel",
	"lsm6dso_0.accel.config", "lsm6dso_0.gyro", "lsm6dso_0.gyro.config", "lsm6dso_0.md",
	"lsm6dso_0.md.config", "lsm6dso_0.temp", "lsm6dso_0.temp.config", "lsm6dso_0_platform",
	"lsm6dso_0_platform.accel", "lsm6dso_0_platform.accel.fac_cal", "lsm6dso_0_platform.accel.fac_cal.bias", "lsm6dso_0_platform.accel.fac_cal.corr_mat",
	"lsm6dso_0_platform.config", "lsm6dso_0_platform.gyro", "lsm6dso_0_platform.gyro.fac_cal", "lsm6dso_0_platform.gyro.fac_cal.bias",
	"lsm6dso_0_platform.gyro.fac_cal.corr_mat", "lsm6dso_0_platform.md", "lsm6dso_0_platform.md.config", "lsm6dso_0_platform.orient",
	"lsm6dso_0_platform.placement", "lsm6dso_0_platform.temp", "lsm6dso_0_platform.temp.fac_cal", "lsm6dso_0_platform.temp.fac_cal.bias",
	"lsm6dso_0_platform.temp.fac_cal.scale", "power", "power.island", "power.mcps",
	"sar_algo", "sar_algo.params", "sar_algo.params_reg2", "sensors_registry",
	"sns_amd", "sns_aod", "sns_aod.params", "sns_aont",
	"sns_cm", "sns_device_orient_platform", "sns_device_orient_platform.config", "sns_diag_config",
	"sns_diag_sensor_datatype", "sns_dpc", "sns_fmv_platform", "sns_fmv_platform.config",
	"sns_geomag_rv", "sns_geomag_rv.config", "sns_gyro_cal_config", "sns_mag_cal_config",
	"sns_nonui", "sns_nonui.params", "sns_oem13", "sns_oem13.Light",
	"sns_oem13.rotate_angle", "sns_pedometer", "sns_reg_config", "sns_rmd",
	"sns_rotv_platform", "sns_rotv_platform.config", "sns_screen_down", "sns_screen_down.params",
	"sns_screen_down.params1", "sns_smd", "sns_tilt", "sns_tilt_to_wake",
	"sx933x_0", "sx933x_0.sar", "sx933x_0.sar.config", "sx933x_0_platform",
	"sx933x_0_platform.config", "sx933x_0_platform.offset", "sx933x_0_platform.placement", "sx933x_0_platform.register",
	"sx933x_0_platform.thresh", "tcs3408", "tcs3408.als", "tcs3408.als.config",
	"tcs3408.prox", "tcs3408.prox.config", "tcs3408.rgb", "tcs3408.rgb.config",
	"tcs3408_platform", "tcs3408_platform.als", "tcs3408_platform.als.fac_cal", "tcs3408_platform.channel",
	"tcs3408_platform.channel.fac_cal", "tcs3408_platform.coefficient", "tcs3408_platform.config", "tcs3408_platform.prox",
	"tcs3408_platform.prox.fac_cal", "tcs3408_platform.rgb", "tcs3408_platform.rgb.fac_cal", "tcs3701",
	"tcs3701.als", "tcs3701.als.config", "tcs3701.prox", "tcs3701.prox.config",
	"tcs3701_platform", "tcs3701_platform.60hz_max_cmp_factor", "tcs3701_platform.60hz_panel2_step_cmp_factor", "tcs3701_platform.60hz_step_cmp_factor",
	"tcs3701_platform.90hz_max_cmp_factor", "tcs3701_platform.90hz_panel2_step_cmp_factor", "tcs3701_platform.90hz_step_cmp_factor", "tcs3701_platform.als",
	"tcs3701_platform.als.fac_cal", "tcs3701_platform.coefficient", "tcs3701_platform.coefficient_panel2", "tcs3701_platform.config",
	"tcs3701_platform.oled_cal_factor", "tcs3701_platform.oled_cal_factor_90hz", "tcs3701_platform.oled_fca_cal_factor_60hz", "tcs3701_platform.oled_fca_cal_factor_90hz",
	"tcs3701_platform.oled_pwm_cal_factor_60hz", "tcs3701_platform.oled_pwm_cal_factor_90hz", "tcs3701_platform.prox", "tcs3701_platform.prox.fac_cal",
	"tcs3701_platform.prox_cal_offset", "tcs3701_platform.under_oled_para", "tsl2540_rear", "tsl2540_rear.als",
	"tsl2540_rear.als.config", "tsl2540_rear_platform", "tsl2540_rear_platform.als", "tsl2540_rear_platform.als.fac_cal",
	"tsl2540_rear_platform.coefficient", "tsl2540_rear_platform.config", "vl53l1_tof", "vl53l1_tof.config",
	"vl53l1_tof_platform", "vl53l1_tof_platform.cam", "vl53l1_tof_platform.cam.config", "vl53l1_tof_platform.config",
	"vl53l1_tof_platform.prox", "vl53l1_tof_platform.prox.add_off_cal_data", "vl53l1_tof_platform.prox.cal_peak_rate_map", "vl53l1_tof_platform.prox.cal_peak_rate_map_mcps",
	"vl53l1_tof_platform.prox.cust_dmax_cal", "vl53l1_tof_platform.prox.customer", "vl53l1_tof_platform.prox.fac_cal", "vl53l1_tof_platform.prox.fmt_dmax_cal",
	"vl53l1_tof_platform.prox.gain_cal", "vl53l1_tof_platform.prox.optical_centre", "vl53l1_tof_platform.prox.xtalkhisto", "vl53l1_tof_platform.prox.xtalkhisto.xtalk_hist_removed",
	"vl53l1_tof_platform.prox.xtalkhisto.xtalk_hist_removed_bin_data", "vl53l1_tof_platform.prox.xtalkhisto.xtalk_hist_removed_bin_rep", "vl53l1_tof_platform.prox.xtalkhisto.xtalk_hist_removed_bin_seq", "vl53l1_tof_platform.prox.xtalkhisto.xtalk_shape",
	"vl53l1_tof_platform.prox.xtalkhisto.xtalk_shape_bin_data",
};

/* A group with a name and no items: the phone's own sensors_registry is exactly
 * that (0 bytes on /mnt/vendor/persist/sensors/registry/registry), and it is the
 * group the framework's registry sensor reads first. */
static int
sns_registry_send_empty(const char *name, const uint8_t suid[16])
{
	uint8_t payload[512];
	uint8_t *s = payload;

	s = sns_bytes(s, 1, name, (uint32_t)strlen(name));
	s = sns_bytes(s, 2, "", 0);
	return sns_qmi_send(0x202, suid, payload, (uint32_t)(s - payload));
}

static void
sns_registry_upload_all(const uint8_t suid[16])
{
	char path[160];
	uint32_t count = (uint32_t)(sizeof(sns_registry_files) / sizeof(sns_registry_files[0])), wrote = 0;

	sns_registry_total = count;

	printf("slpi: sns: %u registry group files in the image\n", count);
	for (uint32_t i = 0; i < count; i++) {
		snprintf(path, sizeof(path), "sensors/persist/registry/registry/%s", sns_registry_files[i]);
		sns_last_group = sns_registry_files[i];
		if (sns_registry_image(path, suid) == 0) {
			wrote++;
		} else if (strcmp(sns_registry_files[i], "sensors_registry") == 0) {
			/* never a file in the image: the phone's is an empty group */
			if (sns_registry_send_empty(sns_registry_files[i], suid) == 0) {
				printf("slpi: sns: sensors_registry sent as an empty group\n");
				wrote++;
			}
		}
		sleep_ms(2);
	}
	sns_registry_written = wrote;
	printf("slpi: sns: %u of %u registry groups written\n", wrote, count);
}

static bool
sns_ensure_lookup(uint32_t *lookup_port)
{
	uint32_t node = 0, port = 0;

	if (!sns_server(&node, &port)) {
		return false;
	}
	if (*lookup_port != port) {
		struct qrtr_control lookup = { .command = QRTR_NEW_LOOKUP, .words = { SNS_SERVICE, 1, 0 } };

		printf("slpi: sns: looking up service %u (port %u) from our port %#x\n", SNS_SERVICE, port, SNS_OUR_PORT);
		qrtr_out_packet(QRTR_NEW_LOOKUP, SNS_OUR_PORT, node, QRTR_CONTROL, &lookup, sizeof(lookup));
		*lookup_port = port;
		sleep_ms(50);
	}
	return true;
}

static void
sns_start(void)
{
	uint32_t lookup_port = 0;

	sns_enabled = 1;
	/* register our port with the router for this service, so that its answers come back */
	(void)sns_ensure_lookup(&lookup_port);
	/*
	 * sns_quiet=1: the listener and the file service stay, but no SNS message
	 * goes out. If the sensor process is disturbed by a message arriving
	 * while it initializes, this boot is where it finds out: the DSP's own
	 * file calls (a config or registry directory read, not only hw_platform)
	 * would then appear in the log with no message of ours before them.
	 */
	if (sns_quiet) {
		printf("slpi: sns: quiet: the listener stays, no SNS message is sent\n");
		return;
	}
	/*
	 * sns_start_delay=N: wait N seconds before the first sensor message. The
	 * sensor PD's own user watchdog restarts it about two minutes after its
	 * start (dog_virtual_user.c); a delayed probe is the one that meets the
	 * restarted instance, whose QRTR services come back before the run ends.
	 */
	if (sns_start_delay != 0) {
		printf("slpi: sns: waiting %u s before the sensor messages\n", sns_start_delay);
		sleep_ms(sns_start_delay * 1000);
	}
	/*
	 * Ensure SNS_SERVICE (400) has appeared and received QRTR_NEW_LOOKUP after the
	 * startup delay (handles late sensor PD registration or watchdog restart).
	 */
	for (unsigned w = 0; w < 100 && !sns_ensure_lookup(&lookup_port); w++) {
		sleep_ms(50);
	}
	/*
	 * TLV 0x10 is 1 in every request the phone's HAL sends (strace of
	 * android.hardware.sensors@1.0-service): the earlier 0 came from a guess, and the
	 * failed variant sweeps are what broke the sensor process's initialization (a boot
	 * without any request had no protection-domain failure at all).
	 */
	sns_client_byte = 1;
	if (sns_registry_probe) {
		sns_registry_read("sns_cm", sns_registry_suid);
		sns_registry_read("sns_cm", sns_registry_suid_us);
		sns_registry_read("sns_cm", sns_registry_suid_sns);
		sns_registry_read("sns_cm", sns_registry_suid_real);
		for (unsigned i = 0; i < sizeof(sns_builtin_suids) / sizeof(sns_builtin_suids[0]); i++) {
			sns_registry_read("sns_cm", sns_builtin_suids[i]);
		}
	}
	if (sns_registry_write) {
		/*
		 * The registry sensor's instance comes up some seconds after the
		 * sensor process starts, and how many is not the same run to run: a
		 * write sent before that is answered result 5 (no resources) and one
		 * after it result 0 (logs/124920-run.log against logs/154557-run.log,
		 * same bytes, same 35 s after the start). Repeating the write every
		 * 2 s rides that out; the last one that matters is the one the client
		 * manager reads, and a repeat of an already-stored group is harmless.
		 */
		if (sns_registry_client) {
			/* The phone's HAL asks the registry's own SUID for a client before
			 * it writes a group; a write with no client behind it is what the
			 * result 5 answers have in common so far. */
			static const uint8_t client_inner[4] = { 0x12, 0x02, 0x10, 0x00 };
			uint32_t tries = sns_client_tries != 0 ? sns_client_tries : 1;
			bool answered = false;

			for (uint32_t i = 0; i < tries && !answered; i++) {
				uint32_t before = sns_ok_count;

				sns_qmi_send(1, sns_registry_suid_real, client_inner, sizeof(client_inner));
				printf("slpi: sns: message 1 to the registry's own SUID, try %u\n", i + 1);
				sleep_ms(1000);
				answered = sns_ok_count != before;
			}
			printf("slpi: sns: the registry's client request %s\n", answered ? "WAS ANSWERED 0" : "was never answered 0");
		}
		for (uint32_t i = 0; i < (sns_write_tries != 0 ? sns_write_tries : 1); i++) {
			uint32_t before = sns_ok_count;

			sns_registry_write_cm(sns_registry_suid_real);
			sleep_ms(2000);
			if (sns_ok_count != before) {
				printf("slpi: sns: the registry TOOK the sns_cm group (result 0) on write %u\n", i + 1);
				break;
			}
		}
	}
	if (sns_registry_upload) {
		/*
		 * The registry sensor's instance is not there when the steps reach
		 * it (a write at +1.2 s is answered result 5, "no resources"), and
		 * how long it takes is not the same run to run. Repeating the whole
		 * set rides that out; a group written twice is harmless.
		 */
		uint32_t rounds = sns_upload_rounds != 0 ? sns_upload_rounds : 1;

		for (uint32_t r = 0; r < rounds; r++) {
			uint32_t before = sns_ok_count;

			sns_registry_upload_all(sns_registry_suid_real);
			sleep_ms(2000);
			if (sns_ok_count != before) {
				printf("slpi: sns: the registry took a group (result 0) in round %u\n", r + 1);
				break;
			}
		}
	}
	if (sns_accel_direct || sns_gyro_direct) {
		memcpy(sns_suid, sns_gyro_direct ? sns_gyro_suid : sns_accel_suid, sizeof(sns_suid));
		sns_have_suid = true;
		printf("slpi: sns: the %s is configured by the SUID the phone's DSP reports\n",
		    sns_gyro_direct ? "gyroscope" : "accelerometer");
		if (sns_client_probe) {
			/*
			 * The phone's HAL first sends message 1, a 4-byte payload
			 * `12 02 10 00`, to each sensor's SUID before configuring it
			 * (root strace of android.hardware.sensors@1.0-service). It is
			 * the client request the client manager is created for; without
			 * it every config is answered result 5. The manager comes up
			 * some seconds after the sensor process, so sns_client_tries
			 * repeats the request until one is answered 0.
			 */
			static const uint8_t client_inner[4] = { 0x12, 0x02, 0x10, 0x00 };
			uint32_t tries = sns_client_tries != 0 ? sns_client_tries : 1;
			bool answered = false;

			for (uint32_t i = 0; i < tries && !answered; i++) {
				uint32_t before = sns_ok_count;

				sns_qmi_send(1, sns_suid, client_inner, sizeof(client_inner));
				printf("slpi: sns: the phone's client request (message 1) sent%s\n", i == 0 ? "" : " again");
				sleep_ms(1000);
				answered = sns_ok_count != before;
			}
			printf("slpi: sns: the client request %s\n",
			    answered ? "WAS ANSWERED 0: the client manager is up" : "was never answered 0");
			sleep_ms(200);
		}
		sns_config();
	} else {
		/* the sensor process may still be initialising at three seconds: ask again for a while */
		for (unsigned attempt = 0; attempt < ((sns_have_suid && sns_have_gyro && sns_have_mag) ? 8u : 12u) &&
		    !(sns_have_registry && sns_have_suid && sns_have_gyro &&
		    sns_have_mag && sns_have_als && sns_have_press &&
		    ((sns_have_rear_als && sns_have_pedo && sns_have_orient && sns_have_prox) || attempt >= 3) &&
		    (sns_ask_name[0] == 0 || sns_have_ask_name)); attempt++) {
			(void)sns_ensure_lookup(&lookup_port);
			if (!sns_have_registry) {
				sns_ask("registry");
			}
			if (!sns_have_suid) {
				sns_ask("accel");
			}
			if (!sns_have_gyro) {
				sns_ask("gyro");
			}
			if (!sns_have_mag) {
				sns_ask("mag");
			}
			if (!sns_have_mag_cal) {
				sns_ask("mag_cal");
			}
			if (!sns_have_als) {
				sns_ask("ambient_light");
			}
			if (!sns_have_press) {
				sns_ask("pressure");
			}
			if (attempt == 1 || attempt == 2) {
				if (!sns_have_rear_als) {
					sns_ask("ambient_light_back");
				}
				if (!sns_have_pedo) {
					sns_ask("pedometer");
				}
				if (!sns_have_orient) {
					sns_ask("device_orient");
				}
				if (!sns_have_prox) {
					sns_ask("proximity");
				}
			}
			if (sns_ask_name[0] != 0 && !sns_have_ask_name) {
				sns_ask(sns_ask_name);
			}
			sleep_ms(1500);
		}
	}
	printf("slpi: sns: registry %s, accel %s, gyro %s, mag %s, ambient_light %s, pressure %s, rear_als %s, pedometer %s, device_orient %s, proximity %s\n",
	    sns_have_registry ? "ANSWERED" : "silent", sns_have_suid ? "ANSWERED" : "silent",
	    sns_have_gyro ? "ANSWERED" : "silent", sns_have_mag ? "ANSWERED" : "silent",
	    sns_have_als ? "ANSWERED" : "silent", sns_have_press ? "ANSWERED" : "silent",
	    sns_have_rear_als ? "ANSWERED" : "silent", sns_have_pedo ? "ANSWERED" : "silent",
	    sns_have_orient ? "ANSWERED" : "silent", sns_have_prox ? "ANSWERED" : "silent");
	if (sns_ask_name[0] != 0) {
		printf("slpi: sns: \"%s\" %s\n", sns_ask_name, sns_have_ask_name ? "ANSWERED" : "silent");
	}
	slpi_dsp_phase("after the sns asks");
	if (slpi_smem_dump) {
		uint32_t cacheline = 0, partition_size = 0;
		uint32_t partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &partition_size);

		printf("slpi: sns: the shared memory after the sensor messages (slpi_smem_dump):\n");
		show_partition();
		show_global();
		smem_strings(partition, cacheline, false);
		{
			uint32_t global_cacheline = 0, global_size = 0;
			uint32_t global = smem_partition(SMEM_GLOBAL, SMEM_GLOBAL, &global_cacheline, &global_size);

			if (global != 0) {
				smem_strings(global, global_cacheline, true);
			}
		}
	}
}

/* ---- servreg: asking the DSP's tms/servreg notifier to start the sensor PD --------------------------- */

/*
 * The phone's kernel registers a "service location" client for the sensors PD before it attaches
 * (downstream adsprpc.c: SENSORS_PDR_SLPI_SERVICE_LOCATION_CLIENT_NAME, service "tms/servreg").
 * Without that registration our FastRPC attach starts a protection domain whose QDI devices do
 * not exist: the sensor process dies at qdi_open("/dev/timers"). The notifier's protocol is the
 * mainline pdr_interface one: QMI message 0x20 (REGISTER_LISTENER_REQ) with TLV 0x01 = enable
 * and TLV 0x02 = the service path, answered with a result and the current PD state.
 */

static uint32_t servreg_txn = 1;
static bool servreg_answered;
static uint16_t servreg_result = 0xffff, servreg_error = 0xffff;
static uint32_t servreg_state = 0xffffffff;
static bool servreg_have_state;

static const char *
servreg_state_name(uint32_t state)
{
	switch (state) {
	case 0x1fffffffu: return "UP";
	case 0x0fffffffu: return "DOWN";
	case 0x2fffffffu: return "EARLY DOWN";
	case 0x7fffffffu: return "UNINIT";
	case 0x1u: return "LOCATOR ERROR";
	default: return "?";
	}
}

static bool
servreg_server(uint32_t *node, uint32_t *port)
{
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		if (qrtr_servers[i].there && qrtr_servers[i].service == SERVREG_NOTIF_SERVICE) {
			*node = qrtr_servers[i].node;
			*port = qrtr_servers[i].port;
			return true;
		}
	}
	return false;
}

static int
servreg_register(const char *path)
{
	uint8_t msg[128], *p = msg;
	uint32_t node = 0, port = 0, txn = servreg_txn++, path_length, qmi_length;

	if (!servreg_server(&node, &port)) {
		printf("slpi: servreg: the notifier service %u is not in the DSP's list\n", SERVREG_NOTIF_SERVICE);
		return ENOENT;
	}
	*p++ = 0;                               /* a QMI request */
	*p++ = (uint8_t)(txn & 0xff);
	*p++ = (uint8_t)(txn >> 8);
	*p++ = 0x20;                            /* SERVREG_REGISTER_LISTENER_REQ */
	*p++ = 0;
	*p++ = 0;                               /* the QMI length, filled below */
	*p++ = 0;
	*p++ = 0x01;                            /* TLV 0x01: enable */
	*p++ = 1;
	*p++ = 0;
	*p++ = 1;
	path_length = (uint32_t)strlen(path) + 1;
	if (path_length > 64) {
		return EINVAL;
	}
	*p++ = 0x02;                            /* TLV 0x02: the service path, NUL included */
	*p++ = (uint8_t)(path_length & 0xff);
	*p++ = (uint8_t)(path_length >> 8);
	memcpy(p, path, path_length);
	p += path_length;
	qmi_length = (uint32_t)(p - msg) - 7;
	msg[5] = (uint8_t)(qmi_length & 0xff);
	msg[6] = (uint8_t)(qmi_length >> 8);
	printf("slpi: servreg: > register listener for \"%s\" to node %u port %u (%u bytes)\n", path, node, port,
	    (uint32_t)(p - msg));
	return qrtr_out_packet(QRTR_DATA, SERVREG_OUR_PORT, node, port, msg, (uint32_t)(p - msg));
}

/* Dump one shared-memory item as text: the DSP's own log and trace buffers live in items like this. */
static void
dump_smem_hex(uint32_t id)
{
	uint32_t size = 0, at = smem_item(id, &size);

	if (at == 0 || size == 0) {
		printf("slpi: item %u: not there\n", id);
		return;
	}
	if (size > 512) {
		size = 512;
	}
	printf("slpi: item %u, %u bytes, as hex:\n", id, size);
	for (uint32_t row = 0; row < size; row += 16) {
		printf("slpi: item %u | %04x:", id, row);
		for (uint32_t i = 0; i < 16 && row + i < size; i++) {
			uint8_t byte = 0;

			smem_peek(at + row + i, &byte, 1);
			printf(" %02x", byte);
		}
		printf("\n");
	}
}

static void
dump_smem_item(uint32_t id)
{
	uint32_t size = 0, at = smem_item(id, &size);
	char line[100];
	unsigned n = 0;

	if (at == 0 || size == 0) {
		printf("slpi: item %u: not there\n", id);
		return;
	}
	if (size > 8192) {
		size = 8192;
	}
	printf("slpi: item %u, %u bytes, as text:\n", id, size);
	line[0] = 0;
	for (uint32_t i = 0; i < size; i++) {
		char c = 0;

		smem_peek(at + i, &c, 1);
		if (c == '\n' || n >= 88) {
			line[n] = 0;
			if (n >= 2) {
				printf("slpi: item %u | %s\n", id, line);
			}
			n = 0;
			continue;
		}
		line[n++] = (c >= 0x20 && c <= 0x7e) ? c : '.';
	}
	if (n >= 2) {
		line[n] = 0;
		printf("slpi: item %u | %s\n", id, line);
	}
}

static void
servreg_input(uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	uint16_t message, qmi_length;
	uint32_t at;

	if (length < 7) {
		return;
	}
	message = (uint16_t)(data[3] | data[4] << 8);
	qmi_length = (uint16_t)(data[5] | data[6] << 8);
	if (qmi_length > length - 7) {
		qmi_length = (uint16_t)(length - 7);
	}
	at = 7;
	if (message == 0x22) {
		/*
		 * The state-updated indication. Its publisher keeps a pending-ack list --
		 * the firmware's strings say 'servreg_get_pending_acks()' and 'QMI ACK RX
		 * from' -- and times out when the listener does not answer ('Servreg ack
		 * timedout: msm/slpi/sensor_pd: State: 0xfffffff'). The answer is
		 * SERVREG_SET_ACK_REQ, message 0x23, TLV 0x01 the service path as a QMI
		 * string and TLV 0x02 the indication's own transaction id (mainline: 
		 * drivers/soc/qcom/qcom_pdr_msg.c, pdr_interface.c's pdr_send_indack_msg).
		 */
		const uint8_t *path = 0;
		uint32_t path_length = 0;
		uint16_t ack_txn = 0;
		bool have_txn = false;

		for (uint32_t w = 7; w + 3 <= 7 + qmi_length; ) {
			uint8_t ty = data[w];
			uint16_t ln = (uint16_t)(data[w + 1] | data[w + 2] << 8);

			w += 3;
			if (w + ln > 7 + qmi_length) {
				break;
			}
			if (ty == 0x02) {
				path = data + w;
				path_length = ln;
			} else if (ty == 0x03 && ln >= 2) {
				ack_txn = (uint16_t)(data[w] | data[w + 1] << 8);
				have_txn = true;
			}
			w += ln;
		}
		if (path != 0 && path_length > 0 && path_length < 64 && have_txn) {
			uint8_t ack[96], *q = ack;
			char shown[65];
			uint16_t ack_length;

			memcpy(shown, path, path_length);
			shown[path_length] = 0;
			*q++ = 0;
			*q++ = (uint8_t)(servreg_txn & 0xff);
			*q++ = (uint8_t)(servreg_txn >> 8);
			servreg_txn++;
			*q++ = 0x23;
			*q++ = 0;
			*q++ = 0;
			*q++ = 0;
			*q++ = 0x01;
			*q++ = (uint8_t)(path_length & 0xff);
			*q++ = (uint8_t)(path_length >> 8);
			memcpy(q, path, path_length);
			q += path_length;
			*q++ = 0x02;
			*q++ = 2;
			*q++ = 0;
			*q++ = (uint8_t)(ack_txn & 0xff);
			*q++ = (uint8_t)(ack_txn >> 8);
			ack_length = (uint16_t)(q - ack - 7);
			ack[5] = (uint8_t)(ack_length & 0xff);
			ack[6] = (uint8_t)(ack_length >> 8);
			printf("slpi: servreg: > ack \"%s\" txn %u to node %u port %u (%u bytes)\n", shown, ack_txn,
			    node, port, (uint32_t)(q - ack));
			qrtr_out_packet(QRTR_DATA, SERVREG_OUR_PORT, node, port, ack, (uint32_t)(q - ack));
		} else {
			printf("slpi: servreg: the state indication has no path or transaction id to ack\n");
		}
	}
	printf("slpi: servreg: < QMI %u, %u bytes:", message, length);
	for (uint32_t i = 0; i < length && i < 48; i++) {
		printf(" %02x", data[i]);
	}
	printf("\n");
	while (at + 3 <= 7 + qmi_length) {
		uint8_t type = data[at];
		uint16_t l = (uint16_t)(data[at + 1] | data[at + 2] << 8);

		at += 3;
		if (at + l > 7 + qmi_length) {
			break;
		}
		if (type == 0x02 && l >= 4) {
			servreg_result = (uint16_t)(data[at] | data[at + 1] << 8);
			servreg_error = (uint16_t)(data[at + 2] | data[at + 3] << 8);
			printf("slpi: servreg: < QMI %u: result %u, error %u\n", message, servreg_result, servreg_error);
		} else if (type == 0x10 && l >= 4) {
			servreg_state = (uint32_t)(data[at] | data[at + 1] << 8 | data[at + 2] << 16 | data[at + 3] << 24);
			servreg_have_state = true;
			printf("slpi: servreg: < state %#x (%s)\n", servreg_state, servreg_state_name(servreg_state));
		}
		at += l;
	}
	servreg_answered = true;
}

static void
servreg_start(void)
{
	uint32_t node = 0, port = 0;

	if (!servreg_server(&node, &port)) {
		printf("slpi: servreg: no tms/servreg notifier among the DSP's services\n");
		return;
	}
	{
		struct qrtr_control lookup = { .command = QRTR_NEW_LOOKUP, .words = { SERVREG_NOTIF_SERVICE, 1, 0 } };

		qrtr_out_packet(QRTR_NEW_LOOKUP, SERVREG_OUR_PORT, qrtr_peer, QRTR_CONTROL, &lookup, sizeof(lookup));
		sleep_ms(50);
	}
	servreg_register("msm/slpi/sensor_pd");
	for (unsigned attempt = 0; attempt < 30 && !servreg_answered; attempt++) {
		sleep_ms(100);
	}
	printf("slpi: servreg: %s%s%s\n", servreg_answered ? "answered" : "no answer",
	    servreg_have_state ? "" : " without a state",
	    servreg_result != 0xffff ? "" : " and without a result");
}

/* ---- the AP's Sensor Registry service (0x10f), as mainline's sns-reg serves it ----------------------- */

static void
sns_reg_advertise(void)
{
	struct qrtr_control server = { .command = QRTR_NEW_SERVER, .words = { 0x10f, 2, 1, SNS_REG_PORT } };

	if (qrtr_peer == 0) {
		return;
	}
	qrtr_out_packet(QRTR_NEW_SERVER, QRTR_CONTROL, qrtr_peer, QRTR_CONTROL, &server, sizeof(server));
	printf("slpi: qrtr: advertised the sensor registry service %#x at node 1 port %#x\n", 0x10f, SNS_REG_PORT);
}

static void
sns_reg_input(uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	uint8_t out[32];
	uint8_t *p = out;
	uint16_t txn, msg, id = 0xffff;
	uint32_t at;

	if (length < 7) {
		return;
	}
	txn = (uint16_t)(data[1] | data[2] << 8);
	msg = (uint16_t)(data[3] | data[4] << 8);
	for (at = 7; at + 3 <= length;) {
		uint8_t type = data[at];
		uint16_t l = (uint16_t)(data[at + 1] | data[at + 2] << 8);

		at += 3;
		if (at + l > length) {
			break;
		}
		if (type == 0x01 && l >= 2) {
			id = (uint16_t)(data[at] | data[at + 1] << 8);
		}
		at += l;
	}
	printf("slpi: sns-reg: group %u requested by node %u port %u (QMI %u, %u bytes)\n", id, node, port, msg, length);
	p = out;
	*p++ = 2;                       /* response */
	*p++ = (uint8_t)(txn & 0xff);
	*p++ = (uint8_t)(txn >> 8);
	*p++ = 0x04;                    /* SNS_REG_GROUP_MSG_ID */
	*p++ = 0;
	*p++ = 0;                       /* length, below */
	*p++ = 0;
	*p++ = 0x02;                    /* result: failure (no registry map yet) */
	*p++ = 2;
	*p++ = 0;
	*p++ = 1;
	*p++ = 0;
	*p++ = 0x03;                    /* the group asked for */
	*p++ = 2;
	*p++ = 0;
	*p++ = (uint8_t)(id & 0xff);
	*p++ = (uint8_t)(id >> 8);
	{
		uint32_t l = (uint32_t)(p - out);

		out[5] = (uint8_t)((l - 7) & 0xff);
		out[6] = (uint8_t)((l - 7) >> 8);
	}
	qrtr_out_packet(QRTR_DATA, SNS_REG_PORT, node, port, out, (uint32_t)(p - out));
}

/* ---- the APSS service locator: the domains "tms/servreg" is served in --------------------------------- */

/*
 * The phone's pd-mapper answers the DSP's servreg with the domains a service is
 * served in, taken from the firmware's slpir/slpius/adspr/adspua/cdspr.jsn:
 * here the one service the sensor DSP asks about, "tms/servreg", and the five
 * domains those files name (qmi_instance_id each). The QMI layout is the
 * open-source pd-mapper's (servreg_loc.qmi): service 64, get_domain_list 0x21
 * with the service name in TLV 1, the answer's result in TLV 2, the domains in
 * TLV 0x12 as a count and name/instance/valid/data entries.
 */
static const struct {
	const char *domain;
	uint32_t instance;
} servreg_loc_domains[] = {
	{ "msm/slpi/root_pd", 90 },             /* slpir.jsn */
	{ "msm/slpi/sensor_pd", 90 },           /* slpius.jsn */
	{ "msm/adsp/root_pd", 74 },             /* adspr.jsn */
	{ "msm/adsp/audio_pd", 74 },            /* adspua.jsn */
	{ "msm/cdsp/root_pd", 76 },             /* cdspr.jsn */
};

/*
 * The other service the sensor DSP asks the locator about. The phone's maps
 * hold "tms/pdr_enabled" for the modem's domain (sdx55m/modemr.jsn, instance
 * 165) and no entry for "tms/pddump_disabled"; answering the first with the
 * modem's domain is what the phone's pd-mapper does, and the DSP's timer
 * service registers against it -- with the empty answer it asked again and
 * again, and the sensor process's timer client (TMR_CLNT_1:0x89) stalled.
 */
static const struct {
	const char *domain;
	uint32_t instance;
} servreg_loc_modem[] = {
	{ "msm/slpi/root_pd", 90 },             /* (the SLPI root PD as a TMS of its own: the experiment) */
	{ "mdm/modem/root_pd", 165 },           /* sdx55m/modemr.jsn */
};

static void
servreg_loc_advertise(void)
{
	struct qrtr_control server = { .command = QRTR_NEW_SERVER, .words = { SERVREG_LOC_SERVICE, 0x0101, 1, SERVREG_LOC_PORT } };

	if (qrtr_peer == 0) {
		return;                 /* (the DSP has not said hello yet) */
	}
	qrtr_out_packet(QRTR_NEW_SERVER, QRTR_CONTROL, qrtr_peer, QRTR_CONTROL, &server, sizeof(server));
	printf("slpi: qrtr: the service locator (service %u, version 1 instance 1) is at node 1 port %#x\n", SERVREG_LOC_SERVICE,
	    SERVREG_LOC_PORT);
}

static void
servreg_loc_input(uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	uint8_t out[512], name[64];
	uint16_t txn, msg;
	uint32_t at;

	if (length < 7) {
		return;
	}
	txn = (uint16_t)(data[1] | data[2] << 8);
	msg = (uint16_t)(data[3] | data[4] << 8);
	if (msg == SERVREG_LOC_PFR) {
		/*
		 * SERVREG_LOC_PFR_REQ (0x24): TLV 0x01 the failing service's path, TLV 0x02 the
		 * reason (mainline's servreg_loc_pfr_req). The DSP's monitor expects the answer;
		 * without one it reports the same failure again.
		 */
		char service[65] = { 0 }, reason[65] = { 0 };
		uint16_t service_length = 0, reason_length = 0;
		uint8_t *answer = out;

		for (at = 7; at + 3 <= length;) {
			uint8_t type = data[at];
			uint16_t l = (uint16_t)(data[at + 1] | data[at + 2] << 8);
			uint32_t n;

			at += 3;
			if (at + l > length) {
				break;
			}
			if (type == 0x01) {
				n = l < sizeof(service) - 1 ? l : sizeof(service) - 1;
				memcpy(service, data + at, n);
				service_length = (uint16_t)n;
			} else if (type == 0x02) {
				n = l < sizeof(reason) - 1 ? l : sizeof(reason) - 1;
				memcpy(reason, data + at, n);
				reason_length = (uint16_t)n;
			}
			at += l;
		}
		service[service_length] = 0;
		reason[reason_length] = 0;
		printf("slpi: servreg-loc: the protection domain \"%s\" failed: \"%s\", from node %u port %u\n", service,
		    reason, node, port);
		*answer++ = 2;                  /* a response */
		*answer++ = (uint8_t)(txn & 0xff);
		*answer++ = (uint8_t)(txn >> 8);
		*answer++ = SERVREG_LOC_PFR;
		*answer++ = 0;
		*answer++ = 7;
		*answer++ = 0;
		*answer++ = 0x02;               /* TLV 2: the result, success */
		*answer++ = 4;
		*answer++ = 0;
		*answer++ = 0;
		*answer++ = 0;
		*answer++ = 0;
		qrtr_out_packet(QRTR_DATA, SERVREG_LOC_PORT, node, port, out, (uint32_t)(answer - out));
		return;
	}
	if (msg != SERVREG_LOC_GET_DOMAIN_LIST) {
		printf("slpi: servreg-loc: QMI %u from node %u port %u: no answer written for it\n", msg, node, port);
		return;
	}
	bzero(name, sizeof(name));
	for (at = 7; at + 3 <= length;) {
		uint8_t type = data[at];
		uint16_t l = (uint16_t)(data[at + 1] | data[at + 2] << 8);

		at += 3;
		if (at + l > length) {
			break;
		}
		if (type == 1) {
			uint32_t n = l < sizeof(name) - 1 ? l : sizeof(name) - 1;

			memcpy(name, data + at, n);
			name[n] = 0;
		}
		at += l;
	}
	const struct {
		const char *domain;
		uint32_t instance;
	} *list = NULL;
	uint32_t total = 0;

	if (strcmp(name, "tms/servreg") == 0) {
		list = servreg_loc_domains;
		total = (uint32_t)(sizeof(servreg_loc_domains) / sizeof(servreg_loc_domains[0]));
	} else if (strcmp(name, "tms/pdr_enabled") == 0) {
		list = servreg_loc_modem;
		total = (uint32_t)(sizeof(servreg_loc_modem) / sizeof(servreg_loc_modem[0]));
	}
	{
		uint8_t *p = out;

		*p++ = 2;                       /* response */
		*p++ = (uint8_t)(txn & 0xff);
		*p++ = (uint8_t)(txn >> 8);
		*p++ = SERVREG_LOC_GET_DOMAIN_LIST;
		*p++ = 0;
		*p++ = 0;                       /* the QMI length, below */
		*p++ = 0;
		*p++ = 2;                       /* TLV 2: the result, success */
		*p++ = 4;
		*p++ = 0;
		*p++ = 0;
		*p++ = 0;
		*p++ = 0;
		*p++ = 0;
		*p++ = 0x10;                    /* TLV 0x10: how many domains */
		*p++ = 2;
		*p++ = 0;
		*p++ = (uint8_t)(total & 0xff);
		*p++ = (uint8_t)(total >> 8);
		*p++ = 0x11;                    /* TLV 0x11: the database's revision */
		*p++ = 2;
		*p++ = 0;
		*p++ = 1;
		*p++ = 0;
		if (total != 0) {
			uint8_t *len_at;

			*p++ = 0x12;            /* TLV 0x12: the domains, a count and entries */
			len_at = p;
			p += 2;
			*p++ = (uint8_t)total;
			for (uint32_t i = 0; i < total; i++) {
				size_t n = strlen(list[i].domain);
				uint32_t instance = list[i].instance;
				uint32_t data_word = 0;

				*p++ = (uint8_t)n;
				memcpy(p, list[i].domain, n);
				p += n;
				memcpy(p, &instance, 4);
				p += 4;
				*p++ = 0;       /* service_data_valid */
				memcpy(p, &data_word, 4);
				p += 4;
			}
			uint16_t l = (uint16_t)(p - (len_at + 2));

			len_at[0] = (uint8_t)(l & 0xff);
			len_at[1] = (uint8_t)(l >> 8);
		}
		uint16_t l = (uint16_t)(p - out - 7);

		out[5] = (uint8_t)(l & 0xff);
		out[6] = (uint8_t)(l >> 8);
		printf("slpi: servreg-loc: \"%s\" asked by node %u port %u: %u domain(s) answered\n", name, node, port, total);
		qrtr_out_packet(QRTR_DATA, SERVREG_LOC_PORT, node, port, out, (uint32_t)(p - out));
	}
}

/* ---- FastRPC: the DSP's calls to the AP (the registry file service) ---------------------------------- */

struct fastrpc_msg {
	int32_t client_id;
	int32_t tid;
	uint64_t ctx;
	uint32_t handle;
	uint32_t sc;
	uint64_t addr;
	uint64_t size;
};

/*
 * Responses can arrive for a call other than the one a thread waits for: the listener thread's
 * next2 stays outstanding while the control thread opens and registers the default listener, which
 * is the order the phone's own daemon uses. Each call claims a slot and waits for its own context.
 */
#define FASTRPC_RESPONSES 8
static struct {
	volatile uint64_t ctx;
	volatile int32_t retval;
	volatile bool seen;
	volatile bool claimed;
} fastrpc_responses[FASTRPC_RESPONSES];
static volatile int fastrpc_response_lock;
static int32_t fastrpc_call_retval;      /* the return value of this thread's last fastrpc_call */

static int
fastrpc_response_claim(uint64_t context)
{
	int slot = -1;

	while (__atomic_test_and_set(&fastrpc_response_lock, __ATOMIC_ACQUIRE)) {
	}
	for (int i = 0; i < FASTRPC_RESPONSES; i++) {
		if (fastrpc_responses[i].claimed && fastrpc_responses[i].ctx == context) {
			fastrpc_responses[i].seen = false;
		}
	}
	for (int i = 0; i < FASTRPC_RESPONSES; i++) {
		if (!fastrpc_responses[i].claimed) {
			slot = i;
			break;
		}
	}
	if (slot < 0) {
		slot = 0;
	}
	fastrpc_responses[slot].ctx = context;
	fastrpc_responses[slot].retval = 0;
	fastrpc_responses[slot].seen = false;
	fastrpc_responses[slot].claimed = true;
	__atomic_clear(&fastrpc_response_lock, __ATOMIC_RELEASE);
	return slot;
}

static void
fastrpc_response_deliver(uint64_t ctx, int32_t retval)
{
	for (int i = 0; i < FASTRPC_RESPONSES; i++) {
		if (fastrpc_responses[i].claimed && fastrpc_responses[i].ctx == ctx && !fastrpc_responses[i].seen) {
			fastrpc_responses[i].retval = retval;
			__atomic_store_n(&fastrpc_responses[i].seen, true, __ATOMIC_RELEASE);
			return;
		}
	}
	printf("slpi: fastrpc: a response for ctx %#llx matches no outstanding call\n", ctx);
}

static void
fastrpc_input(const uint8_t *data, uint32_t length)
{
	printf("slpi: fastrpc: %u bytes:", length);
	for (uint32_t i = 0; i < length && i < 64; i++) {
		printf(" %02x", data[i]);
	}
	printf("\n");
	if (length >= 12 && length < sizeof(struct fastrpc_msg)) {
		/* the invoke response: a context and the DSP's return value */
		uint64_t ctx;
		int32_t retval;

		memcpy(&ctx, data, 8);
		memcpy(&retval, data + 8, 4);
		fastrpc_response_deliver(ctx, retval);
		printf("slpi: fastrpc: < response ctx %#llx retval %d\n", ctx, retval);
	} else if (length >= sizeof(struct fastrpc_msg)) {
		struct fastrpc_msg msg;

		memcpy(&msg, data, sizeof(msg));
		printf("slpi: fastrpc: client %d tid %d ctx %#llx handle %u sc %#x addr %#llx size %llu\n", msg.client_id, msg.tid,
		    msg.ctx, msg.handle, msg.sc, msg.addr, msg.size);
	}
}

struct fastrpc_remote_buf {
	uint64_t pv, len;
} __attribute__((packed));
struct fastrpc_invoke_buf {
	uint32_t num, pgidx;
} __attribute__((packed));
struct fastrpc_phy_page {
	uint64_t addr, size;
} __attribute__((packed));

#define FASTRPC_FDLIST_BYTES     (8u * 16)
#define FASTRPC_CRCLIST_BYTES    (4u * 64)

/* Lay out the metadata and the inline buffers as Linux's fastrpc_get_args does. Returns the page size to send. */
static uint32_t
fastrpc_build(uint8_t *buf, uint64_t pv_base, uint64_t physical, uint32_t count, const uint32_t *lengths,
    const void *const *sources)
{
	uint32_t meta = (16 + 8 + 16) * count + FASTRPC_FDLIST_BYTES + FASTRPC_CRCLIST_BYTES + 4;
	uint32_t at = (meta + 127) & ~127u;
	struct fastrpc_remote_buf *rpra = (struct fastrpc_remote_buf *)buf;
	struct fastrpc_invoke_buf *list = (struct fastrpc_invoke_buf *)(buf + 16 * count);
	struct fastrpc_phy_page *pages = (struct fastrpc_phy_page *)(buf + 24 * count);

	for (uint32_t i = 0; i < count; i++) {
		at = (at + 127) & ~127u;
		rpra[i].pv = lengths[i] != 0 ? pv_base + at : 0;
		rpra[i].len = lengths[i];
		list[i].num = lengths[i] != 0;
		list[i].pgidx = i;
		if (lengths[i] == 0) {
			/* as Linux leaves it: no page behind a buffer of no bytes */
			continue;
		}
		pages[i].addr = (physical + at) & ~0xfffull;
		pages[i].size = ((physical + at + lengths[i] - 1) & ~0xfffull) - pages[i].addr + 0x1000;
		if (sources[i] != NULL) {
			memcpy(buf + at, sources[i], lengths[i]);
		}
		at += lengths[i];
	}
	return (at + 0xfff) & ~0xfffu;
}

/*
 * A FastRPC argument packet in the shared memory the sensor DSP reads anyway (its GLINK queues are
 * there): 4 KB, in an item of ours in the partition for processor 0 and the DSP. The DSP has to
 * read the packet before it can answer, and this memory is proven reachable by the link itself.
 */
#define ITEM_FASTRPC_ARGS        621
#define ITEM_FASTRPC_OPEN        622
#define ITEM_FASTRPC_LISTENER    623       /* the listener thread's packet: it can be outstanding while a control call runs */
#define ITEM_FASTRPC_LISTENER2   626       /* the second listener (phone=4 runs one in the root PD and one in the sensors PD) */
#define ITEM_FASTRPC_GROW        627       /* the remote heap offered to the DSP with remotectl_grow_heap */
/*
 * The listener's shared packet. The phone's daemon reserves a much larger one;
 * this one has to hold the reply to a nested call, and the DSP's module loader
 * reads its libraries 4 KB at a time (fread 0x1000), so a 1 KB reply cap left
 * every skel load failing with an empty answer (logs/232344-run.log). 16 KB
 * carries a 4 KB read with room for the next next2's buffers.
 */
#define FASTRPC_PACKET_SIZE      (16u << 10)

static uint8_t *
fastrpc_smem_item_size(uint32_t item, uint32_t size, uint32_t *offset)
{
	uint32_t cacheline = 0, partition_size = 0, bytes = 0, at;
	uint32_t partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &partition_size);

	if (partition == 0) {
		printf("slpi: fastrpc: no partition with the sensor DSP for the argument packet\n");
		return NULL;
	}
	if (size < 4096) {
		size = 4096;
	}
	size = (size + 4095) & ~4095u;
	at = smem_item(item, &bytes);
	if (at == 0 || bytes < size) {
		smem_private_item_make(partition, item, size);
		at = smem_item(item, &bytes);
		if (at == 0 || bytes < size) {
			printf("slpi: fastrpc: the shared %u-byte buffer could not be made (%u bytes)\n", size, bytes);
			return NULL;
		}
	}
	*offset = at;
	return (uint8_t *)(uintptr_t)(smem + at);
}

static uint8_t *
fastrpc_smem_item(uint32_t item, uint32_t *offset)
{
	return fastrpc_smem_item_size(item, 4096, offset);
}

static uint8_t *
fastrpc_smem_buffer(uint32_t *offset)
{
	return fastrpc_smem_item(ITEM_FASTRPC_ARGS, offset);
}

static void
fastrpc_smem_put(uint32_t offset, const uint8_t *packet, uint32_t size)
{
	memcpy((void *)(uintptr_t)(smem + offset), packet, size);
	settle();
}

static void
fastrpc_smem_get(uint32_t offset, uint8_t *to, uint32_t size)
{
	memcpy(to, (const void *)(uintptr_t)(smem + offset), size);
	settle();
}

static uint32_t fastrpc_call_tid = 1;    /* the tid of the call being sent */

static bool
fastrpc_send_async(uint32_t client_id, uint32_t handle, uint32_t sc, uint32_t context, uint64_t physical, uint32_t size)
{
	struct fastrpc_msg msg;

	if (!glink.channel[CHANNEL_FASTRPC].open) {
		return false;
	}
	bzero(&msg, sizeof(msg));
	msg.client_id = (int32_t)client_id;
	msg.tid = (int32_t)fastrpc_call_tid;
	msg.ctx = context;
	msg.handle = handle;
	msg.sc = sc;
	msg.addr = physical;
	msg.size = (size + 0xfff) & ~0xfffu;
	return glink_send(&glink.channel[CHANNEL_FASTRPC], &msg, (uint32_t)sizeof(msg)) == 0;
}

static volatile bool link_wanted, link_runs;
static volatile bool fastrpc_listener_wanted;

static bool
fastrpc_call_as(uint32_t client_id, uint32_t tid, uint32_t handle, uint32_t sc, uint32_t context, uint64_t physical,
    uint32_t size, uint32_t wait_ms, const char *what)
{
	struct fastrpc_msg msg;
	int slot;

	if (!glink.channel[CHANNEL_FASTRPC].open) {
		printf("slpi: fastrpc: the channel is not open\n");
		return false;
	}
	slot = fastrpc_response_claim(context);
	bzero(&msg, sizeof(msg));
	msg.client_id = (int32_t)client_id;
	msg.tid = (int32_t)tid;
	msg.ctx = context;
	msg.handle = handle;
	msg.sc = sc;
	msg.addr = physical;
	msg.size = (size + 0xfff) & ~0xfffu;
	if (glink_send(&glink.channel[CHANNEL_FASTRPC], &msg, (uint32_t)sizeof(msg)) != 0) {
		printf("slpi: fastrpc: %s: the channel did not take the call\n", what);
		fastrpc_responses[slot].claimed = false;
		return false;
	}
	printf("slpi: fastrpc: > %s client %u tid %u handle %u sc %#x ctx %#x addr %#llx size %u\n", what, client_id, tid, handle, sc,
	    context, physical, size);
	bool fast_poll = fastrpc_early && fastrpc_registered_us == 0;
	unsigned polls = fast_poll ? wait_ms * 5u : wait_ms;

	for (unsigned i = 0; i < polls; i++) {
		if (fastrpc_responses[slot].seen && fastrpc_responses[slot].ctx == context) {
			break;
		}
		if (!link_runs && !fastrpc_listener_wanted) {
			break;
		}
		if (fast_poll) {
			sleep_us(200);
		} else {
			sleep_ms(1);
		}
	}
	if (!(fastrpc_responses[slot].seen && fastrpc_responses[slot].ctx == context)) {
		printf("slpi: fastrpc: %s: no response in %u ms\n", what, wait_ms);
		fastrpc_responses[slot].claimed = false;
		return false;
	}
	fastrpc_call_retval = fastrpc_responses[slot].retval;
	printf("slpi: fastrpc: %s: ctx %#llx retval %d\n", what, fastrpc_responses[slot].ctx, fastrpc_responses[slot].retval);
	fastrpc_responses[slot].claimed = false;
	return true;
}

static bool
fastrpc_call(uint32_t client_id, uint32_t handle, uint32_t sc, uint32_t context, uint64_t physical, uint32_t size,
    uint32_t wait_ms, const char *what)
{
	return fastrpc_call_as(client_id, fastrpc_call_tid, handle, sc, context, physical, size, wait_ms, what);
}

/*
 * One look at the reverse tunnel: adsp_listener_next2 (handle 3, method 4) hands us the next call
 * the DSP wants the AP to serve. Its inputs are the previous call's context and result and the
 * previous call's encoded output buffers; its outputs are the next call's context, handle, scalars
 * and input buffers. Nothing is served yet: this stage only shows what the sensor process asks for.
 */
static uint32_t fastrpc_pd = 2;          /* the PD the listener's calls are addressed to (boot-arg fastrpc_pd; the sensors PD) */
static uint32_t fastrpc_service = 3;     /* the listener's handle: the fixed one, or the open's (boot-arg fastrpc_lhandle) */
static uint32_t fastrpc_lhandle;         /* 0: the fixed 3; 1: the handle remotectl_open returned; else that value */
static uint32_t fastrpc_listener1;       /* boot-arg fastrpc_listener1: the modern adsp_listener1 interface (methods 5 and 6) */
static uint32_t fastrpc_init2_sc = 0x03000000;
/*
 * The phone's listener (read off sscrpcd's INVOKE with ioctlspy): handle 3,
 * sc 0x04020200 = REMOTE_SCALARS_MAKE(4, 2, 2) -- method 4, two inputs and two
 * outputs. The old 0x040202 decodes as method 0 with four inputs (an open), so
 * the DSP never queued a reverse call.
 */
static uint32_t fastrpc_next2_sc = 0x04020200;
static uint32_t fastrpc_debug;           /* boot-arg fastrpc_debug: print each reverse call's decoded arguments */
static uint32_t fastrpc_attach_late;     /* boot-arg fastrpc_attach_late: register the listener before the sensors PD starts */
static uint32_t fastrpc_restart;         /* boot-arg fastrpc_restart: release the sensors PD and attach it again */
static uint32_t fastrpc_delay;           /* boot-arg fastrpc_delay: seconds between the first attach and the listener */
static uint32_t fastrpc_wait;            /* boot-arg fastrpc_wait: seconds for the DSP's control plane to settle before the chain */
static uint32_t fastrpc_bare;            /* boot-arg fastrpc_bare: the static listener first, the sensors PD after it */
static uint32_t fastrpc_attach_mid;      /* boot-arg fastrpc_attach_mid: register, attach the sensors PD, then the listener thread */
static uint32_t fastrpc_static_open;     /* boot-arg fastrpc_static_open: open the adsp_listener module for init2/next2 */
static uint32_t fastrpc_open_wait = 20000; /* boot-arg fastrpc_open_wait: ms to wait for that module load */
static uint32_t fastrpc_open_async;      /* boot-arg fastrpc_open_async: send the open, let the listener serve it */
static uint32_t fastrpc_create;          /* boot-arg fastrpc_create: take the 8 MB remote heap and INIT_CREATE_STATIC */
static uint32_t fastrpc_create_pd = 1;   /* the PD of the create call (Linux uses USER_PD) */
static uint32_t fastrpc_heap_mb = 8;     /* boot-arg fastrpc_heap_mb: the remote heap size to try */
static uint32_t fastrpc_heap_smem;       /* boot-arg fastrpc_heap_smem: take the heap from the shared memory */
static uint32_t fastrpc_assign = 1;      /* boot-arg fastrpc_assign: hand the heap to the DSP with SCM */
static uint32_t fastrpc_open_after;      /* boot-arg fastrpc_open_after: send it after the listener is waiting */
static uint32_t fastrpc_open_pd = 0xffffffff; /* boot-arg fastrpc_open_pd: the PD of that open (unset: fastrpc_pd) */
static uint32_t fastrpc_attach0;         /* boot-arg fastrpc_attach0: the guest-OS attach (PD 0) before the listener */
static uint32_t fastrpc_attach_client;   /* boot-arg fastrpc_attach_client: the client session of the sensors attach */
/* fastrpc_early declared above step_start() */
static uint32_t fastrpc_attach_tid;      /* boot-arg fastrpc_attach_tid: the DSP thread the sensors attach runs on */
static uint32_t fastrpc_close;           /* boot-arg fastrpc_close: close the default listener's control handle after registering */
static uint32_t fastrpc_phone;           /* boot-arg fastrpc_phone: the phone daemon's order: attach, init2, next2, then open and register */
static uint32_t fastrpc_client = 1;      /* boot-arg fastrpc_client: the session's client id; the DSP names its kthreads by it */
static uint32_t fastrpc_listener_tid = 2; /* boot-arg fastrpc_listener_tid: the thread id the next2 loop runs on */
static uint32_t fastrpc_open_registry;   /* boot-arg fastrpc_open_registry: open the registry's fastrpc module from the AP, as the HAL does */
static uint32_t fastrpc_attach_delay = 30; /* boot-arg fastrpc_attach_delay: seconds before phone=3 re-attaches the sensors PD */
static uint32_t fastrpc_grow_kb;         /* boot-arg fastrpc_grow_kb: offer the DSP that much remote heap before the attach */
static uint32_t fastrpc_grow_after;      /* boot-arg fastrpc_grow_after: offer it after the attach instead */
static uint32_t fastrpc_grow_ddr;        /* boot-arg fastrpc_grow_ddr: the heap from kernel memory, not the shared-memory partition */
static vm_offset_t fastrpc_heap_memory;  /* the grow_ddr heap, taken at boot while the low range is still free */
static vm_offset_t fastrpc_heap_bytes;
static uint64_t fastrpc_heap_physical;
static uint32_t fastrpc_create_probe;    /* boot-arg fastrpc_create_probe: ask the DSP to create candidate static PD names */

static void
fastrpc_listener_poll(uint64_t physical, uint32_t shared_offset, bool shared, uint8_t *packet, uint8_t *reply)
{
	uint8_t nested[2048];
	/* the phone's first next2 input is {context 0, result -1, 0, 0}: no call before it */
	uint32_t sizes[4] = { 0, 0xffffffffu, 0, 0 }, numbers[4] = { 0, 0, 0, 0 }, lengths[4], size;
	const void *sources[4];

	lengths[0] = sizeof(sizes);
	sources[0] = sizes;
	lengths[1] = 0;
	sources[1] = NULL;
	lengths[2] = sizeof(numbers);
	sources[2] = numbers;
	lengths[3] = sizeof(nested);
	sources[3] = nested;
	memset(packet, 0, 4096);
	size = fastrpc_build(packet, physical, physical, 4, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (!fastrpc_call(fastrpc_client, fastrpc_service, fastrpc_next2_sc, 0x500 | fastrpc_pd, physical, size, 10000,
	    "adsp_listener_next2")) {
		return;
	}
	if (shared) {
		struct fastrpc_remote_buf *rpra = (struct fastrpc_remote_buf *)reply;

		fastrpc_smem_get(shared_offset, reply, 4096);
		fastrpc_smem_get(shared_offset + (uint32_t)(rpra[2].pv - physical), (uint8_t *)numbers, sizeof(numbers));
		fastrpc_smem_get(shared_offset + (uint32_t)(rpra[3].pv - physical), nested, sizeof(nested));
	} else {
		struct fastrpc_remote_buf *rpra = (struct fastrpc_remote_buf *)packet;
		uint32_t *out = (uint32_t *)(uintptr_t)rpra[2].pv;
		uint8_t *in = (uint8_t *)(uintptr_t)rpra[3].pv;

		memcpy(numbers, out, sizeof(numbers));
		memcpy(nested, in, sizeof(nested));
	}
	printf("slpi: fastrpc: the DSP asks for handle %u sc %#x with %u bytes of inputs (ctx %#x)\n", numbers[1], numbers[2],
	    numbers[3], numbers[0]);
	for (uint32_t i = 0; i < numbers[3] && i < sizeof(nested); i++) {
		printf("%s%02x", i % 16 == 0 ? "\nslpi: fastrpc:   " : " ", nested[i]);
	}
	if (numbers[3] != 0) {
		printf("\n");
	}
}

/* ---- the reverse tunnel's apps_std: the sensor registry and configuration, served from fw/sensors ---- */

#define FASTRPC_FILE_SLOTS      32
#define FASTRPC_DIR_SLOTS       4
#define FASTRPC_DIR_NAMES       256
#define FASTRPC_DIR_NAME_LEN    96
#define FASTRPC_FILE_LIMIT      (512 * 1024)
#define FASTRPC_OUT_LIMIT       1024
/* One nested call's out buffers: the DSP's module loader reads its libraries
 * 4 KB at a time (fread 0x1000), so the old 1 KB cap left every skel load
 * with a truncated reply (logs/233427-run.log: 1048 bytes for a 4 KB read). */
#define FASTRPC_OUT_MAX         (8u << 10)
#define FASTRPC_STORE_FILES     256
#define FASTRPC_STORE_PATH      192
#define FASTRPC_STORE_LIMIT     (4 * 1024 * 1024)
#define FASTRPC_FILE_NOTES      32

/* AEEStdErr.h: the DSP's codes are AEE_EOFFSET (0x80000400) plus the number. */
#define AEE_EBADPARM            0x8000040Eu
#define AEE_EFAILED             0x80000401u
#define AEE_ENOMEMORY           0x80000402u

struct fastrpc_io {
	uint32_t size;
	uint8_t *data;
};

struct fastrpc_file_slot {
	bool used;
	bool write;                     /* a slot opened "w"/"a": its data lives in the store */
	uint32_t fd;
	uint8_t *data;
	uint32_t size, offset;
	char path[FASTRPC_STORE_PATH];
};

struct fastrpc_dir_slot {
	bool used;
	uint32_t fd;
	uint32_t count, at;
	char names[FASTRPC_DIR_NAMES][FASTRPC_DIR_NAME_LEN];
};

static struct fastrpc_file_slot fastrpc_files[FASTRPC_FILE_SLOTS];
static struct fastrpc_dir_slot fastrpc_dirs[FASTRPC_DIR_SLOTS];
/* Qualcomm's apps_std_imp.c starts its file handles at APPS_FD_BASE = 100 */
static uint32_t fastrpc_next_fd = 100;
/*
 * The files the DSP asks for, kept for the teardown summary: a long run's
 * boot log loses its middle, and the registry process's own start is what
 * these reads say.
 */
struct fastrpc_file_note {
	char path[64];
	int ok;
	uint32_t size;
};
static struct fastrpc_file_note fastrpc_file_notes[FASTRPC_FILE_NOTES];
static uint32_t fastrpc_file_notes_at, fastrpc_file_notes_total, fastrpc_file_fails;
static uint32_t fastrpc_module_opens, fastrpc_apps_std_calls;
static char fastrpc_last_module[32];

static const char *const sns_config_files[] = {
	"ak991x_dri_0.json", "bmp285_0.json", "lsm6dso_0.json", "sm8250_ak991x_0.json",
	"sm8250_bmp285_0.json", "sm8250_lsm6dso_0.json", "sm8250_power_0.json", "sm8250_sx933x_0.json",
	"sm8250_tcs3408.json", "sm8250_tcs3701.json", "sm8250_tsl2540.json", "sm8250_vl53l1_tof_0.json",
	"sns_amd.json", "sns_amd_sw_disabled.json", "sns_amd_sw_enabled.json", "sns_aod.json",
	"sns_aont.json", "sns_ccd.json", "sns_ccd_v2_walk.json", "sns_ccd_v3_walk.json",
	"sns_cm.json", "sns_dae.json", "sns_dbtap.json", "sns_device_orient.json",
	"sns_diag_filter.json", "sns_dpc.json", "sns_fmv.json", "sns_geomag_rv.json",
	"sns_gyro_cal.json", "sns_mag_cal.json", "sns_mag_cal_legacy.json", "sns_nonui.json",
	"sns_oem13.json", "sns_pedometer.json", "sns_rmd.json", "sns_rotv.json",
	"sns_sar_algo.json", "sns_screen_down.json", "sns_smd.json", "sns_tilt.json",
	"sns_tilt_sw_disabled.json", "sns_tilt_sw_enabled.json", "sns_tilt_to_wake.json", "sns_wrist_pedo.json",
	"sx933x_0.json", "tcs3408.json", "tcs3701.json", "tsl2540.json",
	"vl53l1_tof_0.json",
};

#define FASTRPC_CREATED_DIRS    16
static char fastrpc_created_dirs[FASTRPC_CREATED_DIRS][FASTRPC_STORE_PATH];
static uint32_t fastrpc_created_dir_count;

static void
fastrpc_strip_slash(char *path)
{
	size_t n = strlen(path);

	while (n > 1 && path[n - 1] == '/') {
		path[--n] = 0;
	}
}

static bool
fastrpc_is_sensor_dir(const char *path)
{
	static const char *const dirs[] = {
		"/fw",
		"/fw/sensors",
		"/fw/sensors/config",
		"/fw/sensors/persist",
		"/fw/sensors/persist/registry",
		"/fw/sensors/persist/registry/registry",
		"/fw/sensors/adsp",
		"/fw/sensors/soc0",
	};
	char clean[FASTRPC_STORE_PATH];

	strlcpy(clean, path, sizeof(clean));
	fastrpc_strip_slash(clean);
	for (unsigned i = 0; i < sizeof(dirs) / sizeof(dirs[0]); i++) {
		if (strcmp(clean, dirs[i]) == 0) {
			return true;
		}
	}
	for (uint32_t i = 0; i < fastrpc_created_dir_count; i++) {
		if (strcmp(clean, fastrpc_created_dirs[i]) == 0) {
			return true;
		}
	}
	return false;
}

static void
fastrpc_note_file(const char *path, int ok, uint32_t size)
{
	struct fastrpc_file_note *n = &fastrpc_file_notes[fastrpc_file_notes_at];

	strlcpy(n->path, path, sizeof(n->path));
	n->ok = ok;
	n->size = size;
	fastrpc_file_notes_at = (fastrpc_file_notes_at + 1) % FASTRPC_FILE_NOTES;
	fastrpc_file_notes_total++;
	if (!ok) {
		fastrpc_file_fails++;
	}
}

/*
 * The DSP's writable files.  The sensor registry keeps its parsed groups under
 * /mnt/vendor/persist/sensors/registry/registry -- the phone's directory holds
 * 189 of them, written by the DSP itself through this API -- and the registry
 * parser opens its output directory and files with fopen "w"/mkdir/stat.  The
 * scene image is read-only, so writes land in this RAM store and every read
 * consults it first; it lives until the boot ends, which is all a RAM boot can
 * offer and what the DSP treats the persist directory as.
 */
struct fastrpc_store_file {
	bool used;
	char path[FASTRPC_STORE_PATH];
	uint8_t *data;
	uint32_t size, capacity;
};

static struct fastrpc_store_file fastrpc_store[FASTRPC_STORE_FILES];
static uint32_t fastrpc_store_bytes;

static struct fastrpc_store_file *
fastrpc_store_find(const char *path)
{
	for (unsigned i = 0; i < FASTRPC_STORE_FILES; i++) {
		if (fastrpc_store[i].used && strcmp(fastrpc_store[i].path, path) == 0) {
			return &fastrpc_store[i];
		}
	}
	return NULL;
}

static struct fastrpc_store_file *
fastrpc_store_create(const char *path, bool truncate)
{
	struct fastrpc_store_file *file = fastrpc_store_find(path);
	unsigned i;

	if (file != NULL) {
		if (truncate) {
			fastrpc_store_bytes -= file->size;
			file->size = 0;
		}
		return file;
	}
	if (strlen(path) >= FASTRPC_STORE_PATH) {
		return NULL;
	}
	for (i = 0; i < FASTRPC_STORE_FILES && fastrpc_store[i].used; i++) {
		;
	}
	if (i == FASTRPC_STORE_FILES) {
		return NULL;
	}
	file = &fastrpc_store[i];
	bzero(file, sizeof(*file));
	file->used = true;
	strlcpy(file->path, path, sizeof(file->path));
	return file;
}

static bool
fastrpc_store_write(struct fastrpc_store_file *file, const uint8_t *data, uint32_t length)
{
	uint32_t needed = file->size + length;

	if (length != 0 && (needed > FASTRPC_FILE_LIMIT || fastrpc_store_bytes + length > FASTRPC_STORE_LIMIT)) {
		return false;
	}
	if (needed > file->capacity) {
		uint32_t capacity = (needed + 0xfff) & ~0xfffu;
		uint8_t *data_new = kalloc_data(capacity, Z_WAITOK | Z_ZERO);

		if (data_new == NULL) {
			return false;
		}
		if (file->size != 0) {
			memcpy(data_new, file->data, file->size);
		}
		if (file->data != NULL) {
			kfree_data(file->data, file->capacity);
		}
		file->data = data_new;
		file->capacity = capacity;
	}
	if (length != 0) {
		memcpy(file->data + file->size, data, length);
		file->size += length;
		fastrpc_store_bytes += length;
	}
	return true;
}

static void
fastrpc_store_remove(struct fastrpc_store_file *file)
{
	fastrpc_store_bytes -= file->size;
	if (file->data != NULL) {
		kfree_data(file->data, file->capacity);
	}
	bzero(file, sizeof(*file));
}

/* A copy of a stored file, for the read paths (which free their data with size + 1). */
static uint8_t *
fastrpc_store_read(const char *path, uint32_t *size)
{
	struct fastrpc_store_file *file = fastrpc_store_find(path);
	uint8_t *data;

	if (file == NULL) {
		return NULL;
	}
	data = kalloc_data(file->size + 1, Z_WAITOK | Z_ZERO);
	if (data == NULL) {
		return NULL;
	}
	if (file->size != 0) {
		memcpy(data, file->data, file->size);
	}
	*size = file->size;
	return data;
}

/* The DSP's paths, to the copies in the root image that userland/build.sh puts there from fw-sensors/. */
static const char *
fastrpc_path(const char *name, char *to, size_t length)
{
	static const struct {
		const char *from, *to;
	} map[] = {
		{ "/vendor/etc/sensors/sns_reg_config", "/fw/sensors/sns_reg_config" },
		{ "/vendor/etc/sensors/config/", "/fw/sensors/config/" },
		{ "/vendor/etc/sensors/config", "/fw/sensors/config" },
		{ "/etc/qcom/sns_reg.conf", "/fw/sensors/sns_reg_config" },
		{ "/etc/qcom/sensors.d/", "/fw/sensors/config/" },
		{ "/etc/qcom/sensors.d", "/fw/sensors/config" },
		{ "/var/lib/qcom/sensors/", "/fw/sensors/persist/" },
		{ "/var/lib/qcom/sensors", "/fw/sensors/persist" },
		{ "/mnt/vendor/persist/sensors/", "/fw/sensors/persist/" },
		{ "/mnt/vendor/persist/sensors", "/fw/sensors/persist" },
		{ "/usr/lib/qcom/adsp/avs/", "/fw/acdbdata/" },
		{ "/usr/lib/qcom/adsp/avs", "/fw/acdbdata" },
		{ "/usr/lib/qcom/adsp/", "/fw/sensors/adsp/" },
		{ "/usr/lib/qcom/adsp", "/fw/sensors/adsp" },
		{ "/vendor/dsp/adsp/", "/fw/sensors/adsp/" },
		{ "/sys/devices/soc0/", "/fw/sensors/soc0/" },
	};

	for (unsigned i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
		size_t n = strlen(map[i].from);

		if (strncmp(name, map[i].from, n) == 0) {
			snprintf(to, length, "%s%s", map[i].to, name + n);
			return to;
		}
	}
	return NULL;
}

/*
 * /sys/devices/soc0's values on this phone, read off Android (9 November):
 * the DSP's registry config reads them through apps_std, and a scene built
 * without a soc0 copy must still answer. The driver maps /sys/devices/soc0/
 * to /fw/sensors/soc0/ and falls back here when that file is not there.
 */
static const struct {
	const char *name, *value;
} fastrpc_soc0[] = {
	{ "hw_platform", "THYME\n" },
	{ "platform_subtype", "Unknown\n" },
	{ "platform_subtype_id", "0\n" },
	{ "platform_version", "589824\n" },
	{ "soc_id", "356\n" },
	{ "revision", "2.1\n" },
	{ "machine", "SM8250\n" },
	{ "family", "Snapdragon\n" },
};

static uint8_t *
fastrpc_soc0_read(const char *name, uint32_t *size)
{
	for (unsigned i = 0; i < sizeof(fastrpc_soc0) / sizeof(fastrpc_soc0[0]); i++) {
		size_t length;

		if (strcmp(name, fastrpc_soc0[i].name) != 0) {
			continue;
		}
		length = strlen(fastrpc_soc0[i].value);
		uint8_t *data = kalloc_data(length + 1, Z_WAITOK | Z_ZERO);

		if (data == NULL) {
			return NULL;
		}
		memcpy(data, fastrpc_soc0[i].value, length);
		*size = (uint32_t)length;
		return data;
	}
	return NULL;
}

/* A file of the root image, whole, up to a limit. */
static uint8_t *
fastrpc_root_read(const char *path, uint64_t limit, uint32_t *size)
{
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	if (rootvnode == NULLVP || vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_data_size > limit ||
	    attributes.va_data_size > 0xffffffffull) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data((size_t)attributes.va_data_size + 1, Z_WAITOK | Z_ZERO);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	if (attributes.va_data_size != 0) {
		error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
		    vfs_context_ucred(context), &left, vfs_context_proc(context));
		if (error != 0 || left != 0) {
			kfree_data(data, (size_t)attributes.va_data_size + 1);
			vnode_put(vnode);
			return NULL;
		}
	}
	vnode_put(vnode);
	*size = (uint32_t)attributes.va_data_size;
	return data;
}

/*
 * Mi 10S OLED panel sysfs attributes read by the under-OLED TCS3701 ALS/proximity
 * driver inside SLPI (captured read-only from Android /sys/class/... on 2026-11-26).
 */
int hakios_display_backlight_level_2047(void) __attribute__((weak));
int hakios_display_backlight_level_2047(void) { return 1228; }

static const char *
fastrpc_sysfs_value(const char *path)
{
	static char brightness_buf[16];
	static const struct {
		const char *path, *value;
	} table[] = {
		{ "/sys/class/drm/card0-DSI-1/panel_info", "panel_name=mdss_dsi_j2s_mp_42_02_0a_dsc_cmd\n" },
		{ "/sys/class/backlight/panel0-backlight/max_brightness", "2047\n" },
		{ "/sys/class/drm/card0-DSI-1/dynamic_fps", "90\n" },
	};

	if (strcmp(path, "/sys/class/backlight/panel0-backlight/brightness") == 0) {
		int lvl = hakios_display_backlight_level_2047 != NULL ? hakios_display_backlight_level_2047() : 1228;

		snprintf(brightness_buf, sizeof(brightness_buf), "%d\n", lvl);
		return brightness_buf;
	}
	for (unsigned i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
		if (strcmp(path, table[i].path) == 0) {
			return table[i].value;
		}
	}
	return NULL;
}

/* A file of the DSP's filesystem: what it wrote this boot first, then the scene. */
static uint8_t *
fastrpc_file_data(const char *path, uint32_t *size)
{
	uint8_t *data = fastrpc_store_read(path, size);
	const char *sysfs_val;

	if (data != NULL) {
		return data;
	}
	if ((sysfs_val = fastrpc_sysfs_value(path)) != NULL) {
		size_t length = strlen(sysfs_val);
		uint8_t *copy = kalloc_data(length + 1, Z_WAITOK | Z_ZERO);

		if (copy != NULL) {
			memcpy(copy, sysfs_val, length);
			*size = (uint32_t)length;
			return copy;
		}
	}
	if (strncmp(path, "/fw/sensors/soc0/", sizeof("/fw/sensors/soc0/") - 1) == 0) {
		return fastrpc_soc0_read(path + sizeof("/fw/sensors/soc0/") - 1, size);
	}
	if (strncmp(path, "/fw/sensors/", sizeof("/fw/sensors/") - 1) == 0) {
		/*
		 * The sensor tree travels in the scene image (md1, mounted at /redwood),
		 * not in the mounted root; the root has no /fw/sensors. The DSP's module
		 * loader asks for its skels through here (the registry's own
		 * libsns_registry_skel.so among them), so when the root lookup would
		 * fail, read the file from the scene and hand back a copy of its own
		 * (the caller frees what it is given).
		 */
		uint64_t image_size = 0;
		const uint8_t *image = hakios_image_file("fw", path + sizeof("/fw/") - 1, &image_size, NULL);

		if (image != NULL && image_size <= FASTRPC_FILE_LIMIT) {
			uint8_t *copy = kalloc_data((size_t)image_size + 1, Z_WAITOK | Z_ZERO);

			if (copy != NULL) {
				if (image_size != 0) {
					memcpy(copy, image, (size_t)image_size);
				}
				*size = (uint32_t)image_size;
				return copy;
			}
		}
	}
	return fastrpc_root_read(path, FASTRPC_FILE_LIMIT, size);
}

/* The entries of a directory of the root image, by name. */
static uint32_t
fastrpc_root_dir(const char *path, char names[][FASTRPC_DIR_NAME_LEN], uint32_t max)
{
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint32_t count = 0;
	off_t offset = 0;
	bool eof = false;

	if (rootvnode == NULLVP || vnode_lookup(path, 0, &vnode, context) != 0) {
		return 0;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_mode);
	if (vnode_getattr(vnode, &attributes, context) != 0 || (attributes.va_mode & S_IFMT) != S_IFDIR) {
		vnode_put(vnode);
		return 0;
	}
	while (!eof && count < max) {
		char *buffer = kalloc_data(4096, Z_WAITOK | Z_ZERO);
		struct uio auio;
		int eofflag = 0, numdirent = 0;
		uint32_t used;
		char *at;

		if (buffer == NULL) {
			break;
		}
		uio_reset(&auio, offset, UIO_READ, UIO_SYSSPACE);
		uio_addiov(&auio, (uintptr_t)buffer, 4096);
		if (VNOP_READDIR(vnode, &auio, 0, &eofflag, &numdirent, context) != 0) {
			kfree_data(buffer, 4096);
			break;
		}
		used = 4096 - (uint32_t)auio.uio_resid_64;
		offset = auio.uio_offset;
		for (at = buffer; at + offsetof(struct dirent, d_name) + 1 <= buffer + used && count < max;) {
			struct dirent *entry = (struct dirent *)at;

			if (entry->d_reclen < offsetof(struct dirent, d_name) + 1 || at + entry->d_reclen > buffer + used) {
				break;
			}
			if (entry->d_namlen != 0 && strcmp(entry->d_name, ".") != 0 && strcmp(entry->d_name, "..") != 0) {
				strlcpy(names[count++], entry->d_name, FASTRPC_DIR_NAME_LEN);
			}
			at += entry->d_reclen;
		}
		eof = eofflag != 0 || used == 0;
		kfree_data(buffer, 4096);
	}
	vnode_put(vnode);
	return count;
}

static struct fastrpc_file_slot *
fastrpc_file_slot(uint32_t fd)
{
	for (unsigned i = 0; i < FASTRPC_FILE_SLOTS; i++) {
		if (fastrpc_files[i].used && fastrpc_files[i].fd == fd) {
			return &fastrpc_files[i];
		}
	}
	return NULL;
}

static struct fastrpc_dir_slot *
fastrpc_dir_slot(uint32_t fd)
{
	for (unsigned i = 0; i < FASTRPC_DIR_SLOTS; i++) {
		if (fastrpc_dirs[i].used && fastrpc_dirs[i].fd == fd) {
			return &fastrpc_dirs[i];
		}
	}
	return NULL;
}

static const char *
fastrpc_string(const struct fastrpc_io *io)
{
	if (io->data == NULL || io->size == 0 || io->data[io->size - 1] != 0) {
		return NULL;
	}
	return (const char *)io->data;
}

/* The input buffers of a nested call, decoded: [size][padding][data], as the DSP encodes them. */
static int
fastrpc_decode(uint32_t sc, const uint8_t *blob, uint32_t length, struct fastrpc_io *io, uint32_t max)
{
	uint32_t count = (sc >> 16) & 0xff, at = 0, align = 0;

	if (count > max) {
		return -1;
	}
	for (uint32_t i = 0; i < count; i++) {
		uint32_t size, skip;

		if (length - at < 4) {
			return -1;
		}
		memcpy(&size, blob + at, 4);
		at += 4;
		align = (align + 4) & 7;
		io[i].size = 0;
		io[i].data = NULL;
		if (size == 0) {
			continue;
		}
		skip = align ? 8 - align : 0;
		if (skip > length - at || size > length - at - skip) {
			return -1;
		}
		at += skip;
		align = (align + skip) & 7;
		io[i].size = size;
		io[i].data = __DECONST(uint8_t *, blob + at);
		at += size;
		align = (align + size) & 7;
	}
	return (int)count;
}

/* The output buffers of a nested call, encoded the same way, into the blob the next call returns. */
static uint32_t
fastrpc_encode(const struct fastrpc_io *io, uint32_t count, uint8_t *blob, uint32_t capacity)
{
	uint32_t at = 0, align = 0;

	for (uint32_t i = 0; i < count; i++) {
		uint32_t skip;

		if (at + 4 > capacity) {
			return 0;
		}
		memcpy(blob + at, &io[i].size, 4);
		at += 4;
		align = (align + 4) & 7;
		if (io[i].size == 0) {
			continue;
		}
		skip = align ? 8 - align : 0;
		if (at + skip + io[i].size > capacity) {
			return 0;
		}
		memset(blob + at, 0, skip);
		at += skip;
		align = (align + skip) & 7;
		memcpy(blob + at, io[i].data, io[i].size);
		at += io[i].size;
		align = (align + io[i].size) & 7;
	}
	return at;
}

/* apps_std's methods, as far as the sensor registry needs them: method, in numbers, in buffers, out numbers, out buffers. */
static const struct {
	uint8_t method, in_numbers, in_buffers, out_numbers, out_buffers;
} fastrpc_apps_std[] = {
	{ 0, 0, 2, 1, 0 },      /* fopen: in {name, mode}, out {FILE} */
	{ 1, 1, 0, 1, 1 },      /* freopen */
	{ 2, 1, 0, 0, 0 },      /* fflush */
	{ 3, 1, 0, 0, 0 },      /* fclose */
	{ 4, 1, 0, 2, 1 },      /* fread */
	{ 5, 1, 1, 2, 0 },      /* fwrite: in {fd, buf}, out {written, bEOF} */
	{ 9, 3, 0, 0, 0 },      /* fseek */
	{ 19, 0, 4, 1, 0 },     /* fopen_with_env */
	{ 23, 1, 0, 0, 0 },     /* fsync */
	{ 24, 0, 1, 0, 0 },     /* fremove */
	{ 26, 0, 1, 2, 0 },     /* opendir */
	{ 27, 2, 0, 0, 0 },     /* closedir */
	{ 28, 2, 0, 66, 0 },    /* readdir */
	{ 29, 1, 1, 0, 0 },     /* mkdir */
	{ 31, 0, 1, 24, 0 },    /* stat */
};

/*
 * The out buffers' lengths follow the input buffers in a listener call's blob
 * (listener_android.c: unpack_in_bufs, then unpack_out_lens). The served
 * function writes into buffers of exactly those lengths, and the reply packs
 * them back; the DSP rejects a reply whose out buffers differ.
 */
static int
fastrpc_out_lens(uint32_t sc, const uint8_t *blob, uint32_t length, uint32_t *lens, uint32_t max)
{
	uint32_t count = (sc >> 16) & 0xff, outs = (sc >> 8) & 0xff, at = 0, align = 0;

	for (uint32_t i = 0; i < count; i++) {
		uint32_t size, skip;

		if (length - at < 4) {
			return -1;
		}
		memcpy(&size, blob + at, 4);
		at += 4;
		align = (align + 4) & 7;
		if (size == 0) {
			continue;
		}
		skip = align ? 8 - align : 0;
		if (skip > length - at || size > length - at - skip) {
			return -1;
		}
		at += skip;
		align = (align + skip) & 7;
		at += size;
		align = (align + size) & 7;
	}
	if (outs > max) {
		outs = max;
	}
	for (uint32_t i = 0; i < outs; i++) {
		uint32_t len = 0;

		if (length - at >= 4) {
			memcpy(&len, blob + at, 4);
			at += 4;
		}
		lens[i] = len;
	}
	return (int)outs;
}

/*
 * The module opens the DSP makes on handle 0 (apps_remotectl.open): the name
 * decides the handle the rest of its calls carry.  apps_std is 1; the
 * sns_registry module -- the parser's `property=` lines read through
 * libsns_registry_skel.so's get_property, which the phone implements over
 * Android's property_get -- gets 2 so its method 0 does not collide with
 * apps_std's fopen.
 */
static int32_t
fastrpc_serve_remotectl(uint32_t sc, const uint8_t *blob, uint32_t length, struct fastrpc_io *out, uint32_t max_out,
    uint32_t *out_count, const uint32_t *call_out_lens)
{
	struct fastrpc_io in[8];
	uint32_t method = (sc >> 24) & 0x1f, handle = 1, numbers_size, why_size;
	int32_t result = (int32_t)AEE_EBADPARM;

	*out_count = 0;
	if (method != 0 || max_out < 2) {
		printf("slpi: fastrpc: remotectl method %u is not served\n", method);
		return result;
	}
	if (fastrpc_decode(sc, blob, length, in, 8) < 0 || in[0].size < 8) {
		return result;
	}
	if (in[1].size != 0) {
		const char *name = fastrpc_string(&in[1]);

		if (name != NULL) {
			fastrpc_module_opens++;
			strlcpy(fastrpc_last_module, name, sizeof(fastrpc_last_module));
		}
		if (name != NULL && strcmp(name, "sns_registry") == 0) {
			handle = 2;
		}
	}
	numbers_size = call_out_lens != NULL && call_out_lens[0] >= 8 ? call_out_lens[0] : 8;
	why_size = call_out_lens != NULL && call_out_lens[1] != 0 ? call_out_lens[1] : 256;
	if (why_size > 256) {
		why_size = 256;
	}
	out[0].size = numbers_size;
	out[0].data = kalloc_data(numbers_size, Z_WAITOK | Z_ZERO);
	out[1].size = why_size;
	out[1].data = kalloc_data(why_size != 0 ? why_size : 1, Z_WAITOK | Z_ZERO);
	if (out[0].data == NULL || out[1].data == NULL) {
		if (out[0].data != NULL) {
			kfree_data(out[0].data, out[0].size);
		}
		if (out[1].data != NULL) {
			kfree_data(out[1].data, out[1].size != 0 ? out[1].size : 1);
		}
		out[0].data = out[1].data = NULL;
		return (int32_t)AEE_ENOMEMORY;
	}
	((uint32_t *)out[0].data)[0] = handle;
	((uint32_t *)out[0].data)[1] = 0;
	*out_count = 2;
	printf("slpi: fastrpc: the DSP opened its module; handle %u\n", handle);
	return 0;
}

/* sns_registry.get_property: an unset property answers the empty string. */
static int32_t
fastrpc_serve_registry(uint32_t sc, const uint8_t *blob, uint32_t length, struct fastrpc_io *out, uint32_t max_out,
    uint32_t *out_count, const uint32_t *call_out_lens)
{
	struct fastrpc_io in[8];
	uint32_t method = (sc >> 24) & 0x1f, size;
	int32_t result = (int32_t)AEE_EBADPARM;

	*out_count = 0;
	if (method != 0 || max_out < 1) {
		printf("slpi: fastrpc: sns_registry method %u is not served\n", method);
		return result;
	}
	if (fastrpc_decode(sc, blob, length, in, 8) < 0 || in[0].size < 8) {
		return result;
	}
	size = call_out_lens != NULL ? call_out_lens[0] : 0;
	if (size > 256) {
		size = 256;
	}
	out[0].size = size;
	out[0].data = kalloc_data(size != 0 ? size : 1, Z_WAITOK | Z_ZERO);
	if (out[0].data == NULL) {
		return (int32_t)AEE_ENOMEMORY;
	}
	*out_count = 1;
	if (fastrpc_debug) {
		const char *name = in[1].size != 0 ? fastrpc_string(&in[1]) : NULL;

		printf("slpi: fastrpc: sns_registry: property \"%s\" -> \"\"\n", name != NULL ? name : "?");
	}
	return 0;
}

static int32_t
fastrpc_serve(uint32_t handle, uint32_t sc, const uint8_t *blob, uint32_t length, struct fastrpc_io *out,
    uint32_t max_out, uint32_t *out_count, const uint32_t *call_out_lens)
{
	struct fastrpc_io in[8];
	uint32_t method = (sc >> 24) & 0x1f, def = 0, want, sizes[16];
	int32_t result = (int32_t)AEE_EBADPARM;
	uint32_t *numbers = NULL;

	*out_count = 0;
	if (handle == 0) {
		return fastrpc_serve_remotectl(sc, blob, length, out, max_out, out_count, call_out_lens);
	}
	if (handle == 2) {
		return fastrpc_serve_registry(sc, blob, length, out, max_out, out_count, call_out_lens);
	}
	/*
	 * The DSP's own apps_std calls carry handle -1 (and its module open
	 * handle 0); the first reverse calls read off the phone ask for
	 * "/sys/devices/soc0/hw_platform" through fopen_with_env on -1. Serve
	 * those as apps_std too; anything else keeps the EBADPARM answer.
	 */
	if (handle != 1 && handle != 0xffffffffu) {
		printf("slpi: fastrpc: a call for handle %u is not served\n", handle);
		return result;
	}
	fastrpc_apps_std_calls++;
	while (def < sizeof(fastrpc_apps_std) / sizeof(fastrpc_apps_std[0]) && fastrpc_apps_std[def].method != method) {
		def++;
	}
	if (def == sizeof(fastrpc_apps_std) / sizeof(fastrpc_apps_std[0])) {
		printf("slpi: fastrpc: apps_std method %u is not served\n", method);
		return result;
	}
	if (fastrpc_decode(sc, blob, length, in, 8) < 0 || in[0].size < 4) {
		printf("slpi: fastrpc: apps_std %u: the arguments do not decode\n", method);
		return result;
	}
	if (fastrpc_debug) {
		printf("slpi: fastrpc: apps_std %u decode: sc %#x, in[0] %u bytes:", method, sc, in[0].size);
		for (uint32_t i = 0; i < 8 && 4 * i + 4 <= in[0].size; i++) {
			uint32_t v;

			memcpy(&v, in[0].data + 4 * i, 4);
			printf(" %u", v);
		}
		printf("; buffers:");
		for (uint32_t i = 1; i < 8; i++) {
			if (in[i].size != 0) {
				printf(" in[%u]=%u", i, in[i].size);
			}
		}
		printf("\n");
	}
	memset(sizes, 0, sizeof(sizes));
	for (uint32_t i = 0; i < fastrpc_apps_std[def].in_numbers + fastrpc_apps_std[def].in_buffers +
	    fastrpc_apps_std[def].out_buffers && i < 16; i++) {
		if (4 * i + 4 <= in[0].size) {
			memcpy(&sizes[i], in[0].data + 4 * i, 4);
		}
	}
	want = (fastrpc_apps_std[def].out_numbers ? 1 : 0) + fastrpc_apps_std[def].out_buffers;
	if (want > max_out) {
		return result;
	}
	for (uint32_t i = 0; i < want; i++) {
		uint32_t size;

		if (i == 0 && fastrpc_apps_std[def].out_numbers) {
			size = 4 * fastrpc_apps_std[def].out_numbers;
		} else {
			uint32_t which = (fastrpc_apps_std[def].out_numbers ? i - 1 : i);

			size = sizes[fastrpc_apps_std[def].in_numbers + fastrpc_apps_std[def].in_buffers + which];
			/*
			 * The call's own out-buffer lengths run in wire order, the primary
			 * out (the numbers when the method has them) first: index them by
			 * the buffer's position, not by how many buffers precede it. The
			 * DSP's stub asserts its data buffer's nLen is at least the length
			 * it asked for, so an fread answered with the numbers' 8-byte
			 * length is an invalid reply and the registry retries forever.
			 */
			if (call_out_lens != NULL && call_out_lens[i] != 0) {
				size = call_out_lens[i];
			}
		}
		if (size > FASTRPC_OUT_MAX) {
			size = FASTRPC_OUT_MAX;
		}
		out[i].size = size;
		out[i].data = kalloc_data(size ? size : 1, Z_WAITOK | Z_ZERO);
		if (out[i].data == NULL) {
			for (uint32_t n = 0; n < i; n++) {
				kfree_data(out[n].data, out[n].size ? out[n].size : 1);
				out[n].data = NULL;
				out[n].size = 0;
			}
			*out_count = 0;
			return (int32_t)AEE_ENOMEMORY;
		}
		*out_count = i + 1;
	}
	if (fastrpc_apps_std[def].out_numbers && want > 0) {
		numbers = (uint32_t *)out[0].data;
	}

	switch (method) {
	case 0: {                          /* fopen */
		const char *name = in[1].size != 0 ? fastrpc_string(&in[1]) : NULL;
		const char *mode = in[2].size != 0 ? fastrpc_string(&in[2]) : NULL;
		char path[FASTRPC_STORE_PATH];
		uint8_t *data;
		uint32_t file_size = 0;
		int slot;

		if (name == NULL || mode == NULL || numbers == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (fastrpc_path(name, path, sizeof(path)) == NULL) {
			snprintf(path, sizeof(path), "%s", name);
		}
		for (slot = 0; slot < FASTRPC_FILE_SLOTS && fastrpc_files[slot].used; slot++) {
			;
		}
		if (slot == FASTRPC_FILE_SLOTS) {
			result = (int32_t)AEE_ENOMEMORY;
			break;
		}
		bzero(&fastrpc_files[slot], sizeof(fastrpc_files[slot]));
		fastrpc_files[slot].used = true;
		fastrpc_files[slot].fd = fastrpc_next_fd++;
		numbers[0] = fastrpc_files[slot].fd;
		if (mode[0] == 'w' || mode[0] == 'W' || mode[0] == 'a' || mode[0] == 'A') {
			struct fastrpc_store_file *store = fastrpc_store_create(path, mode[0] == 'w' || mode[0] == 'W');

			if (store == NULL) {
				bzero(&fastrpc_files[slot], sizeof(fastrpc_files[slot]));
				printf("slpi: fastrpc: apps_std: cannot create \"%s\" for writing\n", path);
				result = (int32_t)AEE_EFAILED;
				break;
			}
			fastrpc_files[slot].write = true;
			strlcpy(fastrpc_files[slot].path, path, sizeof(fastrpc_files[slot].path));
			fastrpc_note_file(path, 1, 0);
			printf("slpi: fastrpc: apps_std: opened %s for writing as %u\n", path, fastrpc_files[slot].fd);
			result = 0;
			break;
		}
		data = fastrpc_file_data(path, &file_size);
		if (data == NULL) {
			bzero(&fastrpc_files[slot], sizeof(fastrpc_files[slot]));
			fastrpc_note_file(path, 0, 0);
			printf("slpi: fastrpc: apps_std: cannot read \"%s\"\n", path);
			result = (int32_t)AEE_EFAILED;
			break;
		}
		fastrpc_files[slot].data = data;
		fastrpc_files[slot].size = file_size;
		fastrpc_files[slot].offset = 0;
		fastrpc_note_file(path, 1, file_size);
		printf("slpi: fastrpc: apps_std: opened %s (%u bytes) as %u\n", path, file_size, fastrpc_files[slot].fd);
		result = 0;
		break;
	}
	case 19: {                         /* fopen_with_env */
		const char *name = NULL, *mode;
		char path[160];
		uint32_t file_size = 0;
		uint8_t *data;
		int slot;

		if (in[3].size != 0) {
			name = fastrpc_string(&in[3]);
		}
		mode = in[4].size != 0 ? fastrpc_string(&in[4]) : NULL;
		if (name == NULL || mode == NULL || (mode[0] != 'r' && mode[0] != 'R')) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (fastrpc_path(name, path, sizeof(path)) == NULL) {
			const char *env = in[1].size != 0 ? fastrpc_string(&in[1]) : NULL;

			if (name[0] == '/') {
				snprintf(path, sizeof(path), "%s", name);
			} else if (env != NULL && strcmp(env, "ADSP_LIBRARY_PATH") == 0) {
				snprintf(path, sizeof(path), "/fw/sensors/adsp/%s", name);
			} else if (env != NULL && strcmp(env, "ADSP_AVS_CFG_PATH") == 0) {
				snprintf(path, sizeof(path), "/fw/acdbdata/%s", name);
			} else {
				snprintf(path, sizeof(path), "/fw/sensors/%s", name);
			}
		}
		data = fastrpc_file_data(path, &file_size);
		if (data == NULL) {
			fastrpc_note_file(path, 0, 0);
			printf("slpi: fastrpc: apps_std: cannot read \"%s\"\n", path);
			result = (int32_t)AEE_EFAILED;
			break;
		}
		for (slot = 0; slot < FASTRPC_FILE_SLOTS && fastrpc_files[slot].used; slot++) {
			;
		}
		if (slot == FASTRPC_FILE_SLOTS) {
			kfree_data(data, file_size + 1);
			result = (int32_t)AEE_ENOMEMORY;
			break;
		}
		fastrpc_files[slot].used = true;
		fastrpc_files[slot].fd = fastrpc_next_fd++;
		fastrpc_files[slot].data = data;
		fastrpc_files[slot].size = file_size;
		fastrpc_files[slot].offset = 0;
		if (numbers != NULL) {
			numbers[0] = fastrpc_files[slot].fd;
		}
		fastrpc_note_file(path, 1, file_size);
		printf("slpi: fastrpc: apps_std: opened %s (%u bytes) as %u\n", path, file_size, fastrpc_files[slot].fd);
		result = 0;
		break;
	}
	case 4: {                          /* fread */
		struct fastrpc_file_slot *file = fastrpc_file_slot(sizes[0]);
		uint32_t got;

		if (file == NULL || file->write || numbers == NULL || out[1].data == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		got = file->size - file->offset;
		if (got > sizes[1]) {
			got = sizes[1];
		}
		if (got > out[1].size) {
			got = out[1].size;
		}
		memcpy(out[1].data, file->data + file->offset, got);
		file->offset += got;
		numbers[0] = got;
		numbers[1] = file->offset >= file->size;
		result = 0;
		break;
	}
	case 9: {                          /* fseek */
		struct fastrpc_file_slot *file = fastrpc_file_slot(sizes[0]);

		if (file == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (sizes[2] == 0) {
			file->offset = sizes[1];
		} else if (sizes[2] == 1) {
			file->offset += sizes[1];
		} else {
			file->offset = (uint32_t)((int32_t)file->size + (int32_t)sizes[1]);
		}
		if (file->offset > file->size) {
			file->offset = file->size;
		}
		result = 0;
		break;
	}
	case 3: {                          /* fclose */
		struct fastrpc_file_slot *file = fastrpc_file_slot(sizes[0]);

		if (file == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (!file->write && file->data != NULL) {
			kfree_data(file->data, file->size + 1);
		}
		bzero(file, sizeof(*file));
		result = 0;
		break;
	}
	case 5: {                          /* fwrite */
		struct fastrpc_file_slot *file = fastrpc_file_slot(sizes[0]);
		struct fastrpc_store_file *store;

		if (file == NULL || !file->write || numbers == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		store = fastrpc_store_find(file->path);
		if (store == NULL || !fastrpc_store_write(store, in[1].data, in[1].size)) {
			result = (int32_t)AEE_ENOMEMORY;
			break;
		}
		if (fastrpc_debug) {
			printf("slpi: fastrpc: apps_std: fwrite %u bytes to %s\n", in[1].size, file->path);
		}
		numbers[0] = in[1].size;
		numbers[1] = 0;
		result = 0;
		break;
	}
	case 23:                           /* fsync: the store is memory */
		result = fastrpc_file_slot(sizes[0]) != NULL ? 0 : (int32_t)AEE_EBADPARM;
		break;
	case 24: {                         /* fremove */
		const char *name = in[1].size != 0 ? fastrpc_string(&in[1]) : NULL;
		char path[FASTRPC_STORE_PATH];
		struct fastrpc_store_file *store;

		if (name == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (fastrpc_path(name, path, sizeof(path)) == NULL) {
			snprintf(path, sizeof(path), "%s", name);
		}
		store = fastrpc_store_find(path);
		if (store == NULL) {
			printf("slpi: fastrpc: apps_std: fremove %s: not in the store\n", path);
			result = (int32_t)AEE_EFAILED;
			break;
		}
		fastrpc_store_remove(store);
		printf("slpi: fastrpc: apps_std: fremove %s\n", path);
		result = 0;
		break;
	}
	case 29: {                         /* mkdir: remember virtual dir so subsequent stat() sees S_IFDIR */
		const char *name = in[1].size != 0 ? fastrpc_string(&in[1]) : NULL;
		char path[FASTRPC_STORE_PATH];

		if (name == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (fastrpc_path(name, path, sizeof(path)) == NULL) {
			snprintf(path, sizeof(path), "%s", name);
		}
		fastrpc_strip_slash(path);
		if (!fastrpc_is_sensor_dir(path) && fastrpc_created_dir_count < FASTRPC_CREATED_DIRS) {
			strlcpy(fastrpc_created_dirs[fastrpc_created_dir_count++], path, FASTRPC_STORE_PATH);
		}
		printf("slpi: fastrpc: apps_std: mkdir %s\n", path);
		result = 0;
		break;
	}
	case 26: {                         /* opendir */
		const char *name = in[1].size != 0 ? fastrpc_string(&in[1]) : NULL;
		char path[160], redwood_path[192];
		int slot;
		uint32_t count = 0;

		if (name == NULL || numbers == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (fastrpc_path(name, path, sizeof(path)) == NULL) {
			snprintf(path, sizeof(path), "%s", name);
		}
		fastrpc_strip_slash(path);
		for (slot = 0; slot < FASTRPC_DIR_SLOTS && fastrpc_dirs[slot].used; slot++) {
			;
		}
		if (slot == FASTRPC_DIR_SLOTS) {
			result = (int32_t)AEE_ENOMEMORY;
			break;
		}
		bzero(&fastrpc_dirs[slot], sizeof(fastrpc_dirs[slot]));
		fastrpc_dirs[slot].used = true;
		fastrpc_dirs[slot].fd = fastrpc_next_fd++;
		if (strcmp(path, "/fw/sensors/persist/registry/registry") == 0) {
			for (unsigned i = 0; i < sizeof(sns_registry_files) / sizeof(sns_registry_files[0]) && count < FASTRPC_DIR_NAMES; i++) {
				strlcpy(fastrpc_dirs[slot].names[count++], sns_registry_files[i], FASTRPC_DIR_NAME_LEN);
			}
			static const char prefix[] = "/fw/sensors/persist/registry/registry/";
			size_t plen = sizeof(prefix) - 1;
			for (unsigned i = 0; i < FASTRPC_STORE_FILES && count < FASTRPC_DIR_NAMES; i++) {
				if (!fastrpc_store[i].used || strncmp(fastrpc_store[i].path, prefix, plen) != 0) {
					continue;
				}
				const char *base = fastrpc_store[i].path + plen;
				if (base[0] == 0 || strchr(base, '/') != NULL) {
					continue;
				}
				bool dup = false;
				for (uint32_t j = 0; j < count; j++) {
					if (strcmp(fastrpc_dirs[slot].names[j], base) == 0) {
						dup = true;
						break;
					}
				}
				if (!dup) {
					strlcpy(fastrpc_dirs[slot].names[count++], base, FASTRPC_DIR_NAME_LEN);
				}
			}
		} else if (strcmp(path, "/fw/sensors/config") == 0) {
			for (unsigned i = 0; i < sizeof(sns_config_files) / sizeof(sns_config_files[0]) && count < FASTRPC_DIR_NAMES; i++) {
				strlcpy(fastrpc_dirs[slot].names[count++], sns_config_files[i], FASTRPC_DIR_NAME_LEN);
			}
		} else {
			count = fastrpc_root_dir(path, fastrpc_dirs[slot].names, FASTRPC_DIR_NAMES);
			if (count == 0 && strncmp(path, "/fw/", 4) == 0) {
				snprintf(redwood_path, sizeof(redwood_path), "/redwood%s", path);
				count = fastrpc_root_dir(redwood_path, fastrpc_dirs[slot].names, FASTRPC_DIR_NAMES);
			}
		}
		fastrpc_dirs[slot].count = count;
		fastrpc_dirs[slot].at = 0;
		{
			uint64_t fd = fastrpc_dirs[slot].fd;

			memcpy(numbers, &fd, sizeof(fd));
		}
		fastrpc_note_file(path, 1, count);
		printf("slpi: fastrpc: apps_std: opened %s, %u entries\n", path, fastrpc_dirs[slot].count);
		result = 0;
		break;
	}
	case 28: {                         /* readdir */
		uint64_t fd = 0;
		struct fastrpc_dir_slot *dir;
		/* slpi.b15 apps_std_readdir (0xb22d9cf4): 0x104-byte {inode, name[256]} followed by uint32_t is_eof at +0x104 (total 0x108) */
		struct {
			uint32_t inode;
			char name[256];
			uint32_t is_eof;
		} __attribute__((packed)) *entry = (void *)out[0].data;

		if (in[0].size >= 8) {
			memcpy(&fd, in[0].data, 8);
		}
		dir = fastrpc_dir_slot((uint32_t)fd);
		if (dir == NULL || entry == NULL || out[0].size < sizeof(*entry)) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		if (dir->at < dir->count) {
			strlcpy(entry->name, dir->names[dir->at++], sizeof(entry->name));
			entry->is_eof = 0;
		} else {
			entry->name[0] = 0;
			entry->is_eof = 1;
		}
		entry->inode = 0;
		result = 0;
		break;
	}
	case 27: {                         /* closedir */
		uint64_t fd = 0;
		struct fastrpc_dir_slot *dir;

		if (in[0].size >= 8) {
			memcpy(&fd, in[0].data, 8);
		}
		dir = fastrpc_dir_slot((uint32_t)fd);
		if (dir == NULL) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		bzero(dir, sizeof(*dir));
		result = 0;
		break;
	}
	case 31: {                         /* stat */
		char name[160], path[160], redwood_path[192];
		vfs_context_t context = vfs_context_kernel();
		vnode_t vnode = NULLVP;
		struct vnode_attr attributes;
		struct {
			uint64_t tsz, dev, ino;
			uint32_t mode, nlink;
			uint64_t rdev, size;
			int64_t atime, atimensec, mtime, mtimensec, ctime, ctimensec;
		} *stats = (void *)out[0].data;

		if (in[1].size == 0 || in[1].size >= sizeof(name) || stats == NULL || out[0].size < sizeof(*stats)) {
			result = (int32_t)AEE_EBADPARM;
			break;
		}
		memcpy(name, in[1].data, in[1].size);
		name[in[1].size] = 0;
		if (fastrpc_path(name, path, sizeof(path)) == NULL) {
			snprintf(path, sizeof(path), "%s", name);
		}
		stats->tsz = sizeof(*stats);
		{
			struct fastrpc_store_file *store = fastrpc_store_find(path);

			if (store != NULL) {
				stats->dev = 0;
				stats->ino = 1;
				stats->mode = 0100666;      /* S_IFREG | rw-rw-rw- */
				stats->nlink = 1;
				stats->size = store->size;
				fastrpc_note_file(path, 1, store->size);
				printf("slpi: fastrpc: apps_std: stat %s: the store's %u bytes\n", path, store->size);
				result = 0;
				break;
			}
		}
		if (fastrpc_is_sensor_dir(path)) {
			stats->dev = 0;
			stats->ino = 2;
			stats->mode = 0040755;          /* S_IFDIR | rwxr-xr-x */
			stats->nlink = 2;
			stats->size = 4096;
			fastrpc_note_file(path, 1, 4096);
			printf("slpi: fastrpc: apps_std: stat %s: directory\n", path);
			result = 0;
			break;
		}
		{
			const char *sysfs_val = fastrpc_sysfs_value(path);

			if (sysfs_val != NULL) {
				stats->dev = 0;
				stats->ino = 40;
				stats->mode = 0100444;
				stats->nlink = 1;
				stats->size = strlen(sysfs_val);
				fastrpc_note_file(path, 1, (uint32_t)stats->size);
				printf("slpi: fastrpc: apps_std: stat %s: sysfs %llu bytes\n", path, stats->size);
				result = 0;
				break;
			}
		}
		if (strncmp(path, "/fw/sensors/soc0/", sizeof("/fw/sensors/soc0/") - 1) == 0) {
			const char *key = path + sizeof("/fw/sensors/soc0/") - 1;
			bool matched = false;

			for (unsigned i = 0; i < sizeof(fastrpc_soc0) / sizeof(fastrpc_soc0[0]); i++) {
				if (strcmp(key, fastrpc_soc0[i].name) == 0) {
					stats->dev = 0;
					stats->ino = 3 + i;
					stats->mode = 0100444;
					stats->nlink = 1;
					stats->size = strlen(fastrpc_soc0[i].value);
					fastrpc_note_file(path, 1, (uint32_t)stats->size);
					printf("slpi: fastrpc: apps_std: stat %s: soc0 %llu bytes\n", path, stats->size);
					result = 0;
					matched = true;
					break;
				}
			}
			if (matched) {
				break;
			}
		}
		if (strncmp(path, "/fw/sensors/", sizeof("/fw/sensors/") - 1) == 0) {
			uint64_t image_size = 0;
			const uint8_t *image = hakios_image_file("fw", path + sizeof("/fw/") - 1, &image_size, NULL);

			if (image != NULL) {
				stats->dev = 0;
				stats->ino = 100;
				stats->mode = 0100644;      /* S_IFREG | rw-r--r-- */
				stats->nlink = 1;
				stats->size = image_size;
				fastrpc_note_file(path, 1, (uint32_t)image_size);
				printf("slpi: fastrpc: apps_std: stat %s: image %llu bytes\n", path, image_size);
				result = 0;
				break;
			}
		}
		if (rootvnode == NULLVP || vnode_lookup(path, 0, &vnode, context) != 0) {
			vnode = NULLVP;
			if (rootvnode != NULLVP && strncmp(path, "/fw/", 4) == 0) {
				snprintf(redwood_path, sizeof(redwood_path), "/redwood%s", path);
				if (vnode_lookup(redwood_path, 0, &vnode, context) != 0) {
					vnode = NULLVP;
				}
			}
		}
		if (vnode == NULLVP) {
			fastrpc_note_file(path, 0, 0);
			printf("slpi: fastrpc: apps_std: stat %s: not there (ENOENT)\n", path);
			result = 2; /* ENOENT: platform_fs.c assigns retval directly to errno */
			break;
		}
		VATTR_INIT(&attributes);
		VATTR_WANTED(&attributes, va_mode);
		VATTR_WANTED(&attributes, va_data_size);
		VATTR_WANTED(&attributes, va_fsid);
		VATTR_WANTED(&attributes, va_fileid);
		if (vnode_getattr(vnode, &attributes, context) == 0) {
			stats->dev = attributes.va_fsid;
			stats->ino = attributes.va_fileid;
			stats->mode = (uint32_t)attributes.va_mode;
			stats->nlink = 1;
			stats->size = attributes.va_data_size;
			fastrpc_note_file(path, 1, (uint32_t)attributes.va_data_size);
			printf("slpi: fastrpc: apps_std: stat %s: %llu bytes\n", path, attributes.va_data_size);
			result = 0;
		}
		vnode_put(vnode);
		break;
	}
	case 2:                            /* fflush */
		result = 0;
		break;
	default:
		printf("slpi: fastrpc: apps_std method %u: not served yet\n", method);
		result = (int32_t)AEE_ENOMEMORY;
		break;
	}
	return result;
}

/* The reverse tunnel kept open: each nested call the DSP makes is served from fw/sensors. */
static uint32_t fastrpc_reply_log;       /* the first calls' reply shapes, for the protocol work */

/* What the DSP last said before it died (item 424): the string names the failing process. */
static void
fastrpc_last_words(void)
{
	char text[81];
	uint32_t size = 0, at = smem_item(ITEM_CRASH_REASON, &size);

	if (at == 0 || size == 0) {
		printf("slpi: fastrpc: the DSP's last words: not there\n");
		return;
	}
	bzero(text, sizeof(text));
	smem_peek(at, text, size < sizeof(text) - 1 ? size : sizeof(text) - 1);
	printf("slpi: fastrpc: the DSP's last words: \"%s\"\n", text);
}

struct fastrpc_listener_args {
	uint32_t client, pd, tid, item;
};
static struct fastrpc_listener_args fastrpc_listener_args[2];
static unsigned fastrpc_listener_count;

static void
fastrpc_listener_thread(void *parameter, __unused wait_result_t result)
{
	struct fastrpc_listener_args *args = parameter;
	uint32_t client = args != NULL ? args->client : fastrpc_client;
	uint32_t pd = args != NULL ? args->pd : fastrpc_pd;
	uint32_t tid = args != NULL ? args->tid : fastrpc_listener_tid;
	uint32_t item = args != NULL ? args->item : ITEM_FASTRPC_LISTENER;
	uint8_t *packet = kalloc_data(FASTRPC_PACKET_SIZE, Z_WAITOK | Z_ZERO);
	uint8_t *reply = kalloc_data(FASTRPC_PACKET_SIZE, Z_WAITOK | Z_ZERO);
	uint8_t *returned = kalloc_data(FASTRPC_PACKET_SIZE, Z_WAITOK | Z_ZERO);
	uint32_t offset = 0, physical, rctx = 0, result_code = 0xffffffff, returned_length = 0, calls = 0;
	uint32_t sizes[4], numbers[4], lengths[4], size;
	uint8_t nested[2048];
	const void *sources[4];

	if (packet == NULL || reply == NULL || returned == NULL) {
		printf("slpi: fastrpc: the listener has no buffers\n");
		goto out;
	}
	if (fastrpc_smem_item_size(item, FASTRPC_PACKET_SIZE, &offset) == NULL) {
		goto out;
	}
	physical = SMEM_PHYS + offset;
	while (fastrpc_listener_wanted) {
		/*
		 * {ctx, result, the previous outputs' length, the input buffer's
		 * length}: the phone's zeros are its initial call, where it fetches the
		 * inputs with get_in_bufs2 on demand; this driver hands the DSP a full
		 * nested buffer every time, and a zero there stops the inputs from
		 * arriving (the decode then finds no arguments).
		 */
		sizes[0] = rctx;
		sizes[1] = result_code;
		sizes[2] = returned_length;
		sizes[3] = (uint32_t)sizeof(nested);
		memset(numbers, 0, sizeof(numbers));
		memset(nested, 0, sizeof(nested));
		lengths[0] = sizeof(sizes);
		sources[0] = sizes;
		lengths[1] = returned_length;
		sources[1] = returned_length != 0 ? returned : NULL;
		lengths[2] = sizeof(numbers);
		sources[2] = numbers;
		lengths[3] = (uint32_t)sizeof(nested);
		sources[3] = nested;
		memset(packet, 0, FASTRPC_PACKET_SIZE);
		size = fastrpc_build(packet, physical, physical, 4, lengths, sources);
		if (size > FASTRPC_PACKET_SIZE) {
			printf("slpi: fastrpc: the listener's packet would be %u bytes\n", size);
			break;
		}
		fastrpc_smem_put(offset, packet, size);
		/*
		 * A thread id of its own: an outstanding next2 holds the DSP's thread queue for its tid,
		 * and the control thread still has to open and register the default listener (the phone's
		 * daemon starts its listener before it registers). The DSP names its kthreads after the
		 * client id and this tid, so both can be picked from the boot arguments.
		 */
		if (!fastrpc_call_as(client, tid, fastrpc_service, fastrpc_next2_sc,
		    0x600 | ((calls++ & 7) << 8) | pd, physical, size, 120000, "adsp_listener_next2")) {
			if (!fastrpc_listener_wanted) {
				break;
			}
			/*
			 * Nothing was handed over in two minutes. The DSP still holds the call;
			 * issuing another next2 on the same thread leaves two calls outstanding
			 * at the run's teardown, and the DSP's frpc thread then dies in its
			 * return path (frpc_dsp, PC=0xb20c2dac; logs/185125-run.log,
			 * logs/185755-run.log). The listener stops here instead.
			 */
			fastrpc_last_words();
			printf("slpi: fastrpc: the listener's wait timed out; it stops waiting\n");
			break;
		}
		if (fastrpc_call_retval != 0) {
			/* nothing is waiting in the DSP's listener yet */
			printf("slpi: fastrpc: the listener has nothing waiting (%d)\n", fastrpc_call_retval);
			sleep_ms(100);
			continue;
		}
		{
			struct fastrpc_remote_buf *rpra;

			fastrpc_smem_get(offset, reply, FASTRPC_PACKET_SIZE);
			rpra = (struct fastrpc_remote_buf *)reply;
			fastrpc_smem_get(offset + (uint32_t)(rpra[2].pv - physical), (uint8_t *)numbers, sizeof(numbers));
			fastrpc_smem_get(offset + (uint32_t)(rpra[3].pv - physical), nested, sizeof(nested));
		}
		printf("slpi: fastrpc: [client %u pd %u] the DSP asks for handle %u sc %#x with %u bytes of inputs (ctx %#x)\n", client,
		    pd, numbers[1], numbers[2], numbers[3], numbers[0]);
		for (uint32_t i = 0; i < numbers[3] && i < sizeof(nested); i++) {
			printf("%s%02x", i % 16 == 0 ? "\nslpi: fastrpc:   " : " ", nested[i]);
		}
		if (numbers[3] != 0) {
			printf("\n");
		}
		{
			struct fastrpc_io out[4];
			uint32_t out_count = 0;
			int32_t served;

			/* the registry files are in the root image, which may be mounted a moment after this step */
			for (unsigned ms = 0; ms < 30000 && rootvnode == NULLVP; ms++) {
				sleep_ms(1);
			}
			memset(out, 0, sizeof(out));
			{
				uint32_t call_out_lens[8] = { 0 };
				int outs;

				outs = fastrpc_out_lens(numbers[2], nested,
				    numbers[3] <= sizeof(nested) ? numbers[3] : (uint32_t)sizeof(nested), call_out_lens, 8);
				if (fastrpc_reply_log < 16) {
					printf("slpi: fastrpc: the call's out lengths (%d): %u %u %u %u (sc %#x)\n", outs,
					    call_out_lens[0], call_out_lens[1], call_out_lens[2], call_out_lens[3], numbers[2]);
				}
				served = fastrpc_serve(numbers[1], numbers[2], nested,
				    numbers[3] <= sizeof(nested) ? numbers[3] : (uint32_t)sizeof(nested), out, 4, &out_count,
				    call_out_lens);
			}
			/*
			 * The reply rides the next next2's inputs (the mainline listener model).
			 * A separate reply call (the phone's INVOKE_FD sc 0x05010200, 12-byte
			 * context input and 4-byte result input) was tried on 9 November and
			 * took the DSP down at the first call; the folded form stays.
			 */
			returned_length = out_count != 0 ? fastrpc_encode(out, out_count, returned, FASTRPC_PACKET_SIZE - 2048 - 128) : 0;
			if (fastrpc_reply_log < 16) {
				printf("slpi: fastrpc: the reply for sc %#x is %u bytes:", numbers[2], returned_length);
				for (uint32_t i = 0; i < returned_length && i < 24; i++) {
					printf(" %02x", returned[i]);
				}
				printf("\n");
				fastrpc_reply_log++;
			}
			if (served != 0) {
				printf("slpi: fastrpc: the call is answered with %#x\n", (uint32_t)served);
			}
			for (uint32_t i = 0; i < out_count; i++) {
				if (out[i].data != NULL) {
					kfree_data(out[i].data, out[i].size ? out[i].size : 1);
				}
			}
			rctx = numbers[0];
			result_code = (uint32_t)served;
		}
	}
out:
	if (packet != NULL) {
		kfree_data(packet, FASTRPC_PACKET_SIZE);
	}
	if (reply != NULL) {
		kfree_data(reply, FASTRPC_PACKET_SIZE);
	}
	if (returned != NULL) {
		kfree_data(returned, FASTRPC_PACKET_SIZE);
	}
	thread_terminate(current_thread());
}

/*
 * One waiting listener per (client, PD): the phone's two daemons serve the root PD and the sensors
 * PD with separate sessions, so a test can run both at once. The argument block is static because
 * the thread reads it after the starter returns.
 */
static void
fastrpc_listener_start_as(uint32_t client, uint32_t pd, uint32_t tid, uint32_t item)
{
	thread_t thread;
	struct fastrpc_listener_args *args;

	if (fastrpc_listener_count >= sizeof(fastrpc_listener_args) / sizeof(fastrpc_listener_args[0])) {
		return;
	}
	args = &fastrpc_listener_args[fastrpc_listener_count];
	args->client = client;
	args->pd = pd;
	args->tid = tid;
	args->item = item;
	fastrpc_listener_wanted = true;
	if (kernel_thread_start(fastrpc_listener_thread, args, &thread) != KERN_SUCCESS) {
		printf("slpi: fastrpc: the listener's thread did not start\n");
		return;
	}
	fastrpc_listener_count++;
	thread_deallocate(thread);
	printf("slpi: fastrpc: a listener waits for client %u in PD %u (tid %u)\n", client, pd, tid);
}

static void
fastrpc_listener_start(void)
{
	fastrpc_listener_start_as(fastrpc_client, fastrpc_pd, fastrpc_listener_tid, ITEM_FASTRPC_LISTENER);
}

/* Which names the DSP's remotectl will open on this firmware, and with which handle and error. */
static uint32_t
fastrpc_open_name(const char *name, uint64_t physical, uint32_t shared_offset, uint8_t *packet, uint8_t *reply,
    uint32_t wait_ms)
{
	uint32_t lengths[4], size, handle = 0, handles[2] = { 0, 0 }, scalar[2];
	uint8_t error[256];
	const void *sources[4];

	memset(packet, 0, 4096);
	memset(error, 0, sizeof(error));
	scalar[0] = (uint32_t)strlen(name) + 1;
	scalar[1] = (uint32_t)sizeof(error);
	lengths[0] = 8;
	sources[0] = scalar;
	lengths[1] = scalar[0];
	sources[1] = name;
	lengths[2] = 8;
	sources[2] = handles;
	lengths[3] = (uint32_t)sizeof(error);
	sources[3] = error;
	size = fastrpc_build(packet, physical, physical, 4, lengths, sources);
	fastrpc_smem_put(shared_offset, packet, size);
	if (fastrpc_call(fastrpc_client, 0, 0x20200, 0x200 | fastrpc_pd, physical, size, wait_ms, name)) {
		struct fastrpc_remote_buf *rpra;

		fastrpc_smem_get(shared_offset, reply, 4096);
		rpra = (struct fastrpc_remote_buf *)reply;
		fastrpc_smem_get(shared_offset + (uint32_t)(rpra[2].pv - physical), (uint8_t *)handles, sizeof(handles));
		fastrpc_smem_get(shared_offset + (uint32_t)(rpra[3].pv - physical), error, sizeof(error) - 1);
		handle = handles[0];
		printf("slpi: fastrpc: opened \"%s\": handle %u dlret %d error \"%s\"\n", name, handles[0], (int32_t)handles[1], error);
	}
	return handle;
}

/* INIT_ATTACH, INIT_RELEASE: one buffer with the client id, on the fixed handle 1. */
static bool
fastrpc_pd_call(uint32_t msg_client, uint32_t sc, uint32_t context, uint64_t physical, uint32_t shared_offset,
    bool shared, uint8_t *packet, uint32_t client_id, const char *what)
{
	const void *sources[1];
	uint32_t lengths[1], size;

	uint32_t saved = fastrpc_call_tid;

	memset(packet, 0, 4096);
	lengths[0] = 4;
	sources[0] = &client_id;
	size = fastrpc_build(packet, physical, physical, 1, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (fastrpc_attach_tid != 0 && sc == 0x10000) {
		/* the sensors attach must not wait behind the listener's next2 on another thread */
		fastrpc_call_tid = fastrpc_attach_tid;
	}
	{
		bool sent = fastrpc_call(msg_client, 1, sc, context, physical, size, 2000, what);

		fastrpc_call_tid = saved;
		return sent;
	}
}

/*
 * remotectl_grow_heap(phyAddr, nSize): the vendor's remotectl method 2, one 8-byte input buffer and
 * no output (sc = method 2, 1 in, 0 out). A DSP-side static PD -- the sensor process is one -- has
 * its remote heap handed to it this way; without it the process starts short of memory.
 */
static bool
fastrpc_grow_heap(uint64_t heap_physical, uint32_t heap_size, uint64_t physical, uint32_t shared_offset, bool shared,
    uint8_t *packet)
{
	uint32_t words[2] = { (uint32_t)heap_physical, heap_size }, lengths[1] = { sizeof(words) }, size;
	const void *sources[1] = { words };

	memset(packet, 0, 4096);
	size = fastrpc_build(packet, physical, physical, 1, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	return fastrpc_call(fastrpc_client, 0, 0x02010000, 0x200 | fastrpc_pd, physical, size, 5000, "remotectl_grow_heap");
}

/*
 * Take the grow_ddr heap at boot with the DMA allocator that already exists
 * for the DSP (hakios.thyme_slpi_dma.cpp: an IOBufferMemoryDescriptor with the
 * physical mask 0xffffffff), because the interface's phyAddr is 32 bits and
 * kmem_alloc_contig ignored both max_pnum and KMA_LOMEM, putting every
 * attempt above 4 GB (0x1a1400000, 0x199c00000). Even this allocator finds no
 * 4 MB below 4 GB at boot (logs/104527-run.log): the range has to come from
 * the loader's memory map, as docs/sensors-status.md says.
 */
static void
fastrpc_heap_reserve(void)
{
	uint64_t physical = 0, loader_pa = 0, loader_size = 0;
	void *heap;
	uint32_t size;

	if (fastrpc_heap_memory != 0) {
		return;
	}
	/*
	 * The loader's own range wins: its memory map has free blocks below
	 * 4 GB that XNU's window (with the resident root image at its start)
	 * does not cover, and it passes one as slpi_heap_pa/slpi_heap_size.
	 */
	if (PE_parse_boot_argn("slpi_heap_pa", &loader_pa, sizeof(loader_pa)) && loader_pa != 0 &&
	    loader_pa < 0x100000000ULL &&
	    PE_parse_boot_argn("slpi_heap_size", &loader_size, sizeof(loader_size)) && loader_size >= 0x100000) {
		if (loader_size > 0x01000000ULL) {
			loader_size = 0x01000000ULL;
		}
		fastrpc_heap_memory = (vm_offset_t)loader_pa;
		fastrpc_heap_bytes = (vm_offset_t)loader_size;
		fastrpc_heap_physical = loader_pa;
		printf("slpi: fastrpc: the loader left a %u KB heap at %#llx for the DSP\n", (uint32_t)(loader_size >> 10), loader_pa);
		return;
	}
	if (!fastrpc_grow_ddr || fastrpc_grow_kb == 0) {
		return;
	}
	size = (fastrpc_grow_kb > 16384 ? 16384 : fastrpc_grow_kb) << 10;
	heap = hakios_slpi_heap_alloc((size_t)size, &physical);
	if (heap == NULL) {
		printf("slpi: fastrpc: no low contiguous memory (%u KB) for the DSP's heap at boot; the steps try again\n",
		    fastrpc_grow_kb);
		return;
	}
	fastrpc_heap_memory = (vm_offset_t)heap;
	fastrpc_heap_bytes = size;
	fastrpc_heap_physical = physical;
	printf("slpi: fastrpc: reserved the DSP's %u KB heap at %#llx at boot\n", size >> 10, physical);
}

/* The heap itself: as much shared memory as fits, page-aligned, offered to the DSP. */
static void
fastrpc_offer_heap(uint64_t physical, uint32_t shared_offset, bool shared, uint8_t *packet)
{
	uint32_t kb = fastrpc_grow_kb, grow_offset = 0, heap_size, skip;
	uint64_t heap_physical;
	uint8_t *heap = NULL;

	if (fastrpc_grow_kb == 0 && fastrpc_heap_memory == 0) {
		return;
	}
	/*
	 * fastrpc_grow_ddr: the heap from the DSP's own DMA allocator
	 * (hakios.thyme_slpi_dma.cpp: an IOBufferMemoryDescriptor with the
	 * physical mask 0xffffffff), because remotectl_grow_heap's phyAddr is 32
	 * bits and kmem_alloc_contig ignored max_pnum and KMA_LOMEM, placing
	 * every attempt above 4 GB (0x1a1400000, 0x199c00000); the shared-memory
	 * partition, the other shortcut, is both small and fatal to the sensor
	 * process's fastrpc (PC 0xb20c2dac). docs/sensors-status.md has the
	 * history and what remains: the phone's own heap is the sdsp_region.
	 */
	if (fastrpc_heap_memory != 0) {
		printf("slpi: fastrpc: offering the DSP its boot heap of %u KB at %#llx\n", (uint32_t)fastrpc_heap_bytes >> 10,
		    fastrpc_heap_physical);
		fastrpc_grow_heap(fastrpc_heap_physical, (uint32_t)fastrpc_heap_bytes, physical, shared_offset, shared, packet);
		return;
	}
	if (fastrpc_grow_ddr) {
		uint64_t address = 0;

		heap_size = (fastrpc_grow_kb > 16384 ? 16384 : fastrpc_grow_kb) << 10;
		heap = hakios_slpi_heap_alloc((size_t)heap_size, &address);
		if (heap == NULL) {
			printf("slpi: fastrpc: no low contiguous memory for the %u KB remote heap\n", fastrpc_grow_kb);
			return;
		}
		printf("slpi: fastrpc: offering the DSP a %u KB heap at %#llx\n", heap_size >> 10, address);
		fastrpc_grow_heap(address, heap_size, physical, shared_offset, shared, packet);
		return;
	}
	while (kb >= 16 && (heap = fastrpc_smem_item_size(ITEM_FASTRPC_GROW, kb << 10, &grow_offset)) == NULL) {
		kb >>= 1;
	}
	if (heap == NULL) {
		printf("slpi: fastrpc: no shared memory for the %u KB remote heap\n", fastrpc_grow_kb);
		return;
	}
	heap_physical = SMEM_PHYS + grow_offset;
	heap_size = kb << 10;
	skip = (uint32_t)(heap_physical & 0xfff);
	if (skip != 0) {
		skip = 0x1000 - skip;
		if (heap_size > skip) {
			heap_size -= skip;
			heap_physical += skip;
		}
	}
	printf("slpi: fastrpc: offering the DSP a %u KB remote heap at %#llx\n", heap_size >> 10, heap_physical);
	fastrpc_grow_heap(heap_physical, heap_size, physical, shared_offset, shared, packet);
}

/* Send the module open without waiting: its file requests are for the listener to serve meanwhile. */
static bool
fastrpc_module_open_send(uint32_t pd)
{
	uint32_t offset = 0, lengths[4], size, scalar[2], handles[2] = { 0, 0 };
	uint8_t error[256] = { 0 }, *staging = kalloc_data(4096, Z_WAITOK | Z_ZERO);
	uint8_t *slot = fastrpc_smem_item(ITEM_FASTRPC_OPEN, &offset);
	const void *sources[4];
	uint64_t physical = SMEM_PHYS + offset;
	bool sent = false;

	if (staging != NULL && slot != NULL) {
		scalar[0] = (uint32_t)strlen("adsp_listener") + 1;
		scalar[1] = (uint32_t)sizeof(error);
		lengths[0] = 8;
		sources[0] = scalar;
		lengths[1] = scalar[0];
		sources[1] = "adsp_listener";
		lengths[2] = 8;
		sources[2] = handles;
		lengths[3] = (uint32_t)sizeof(error);
		sources[3] = error;
		size = fastrpc_build(staging, physical, physical, 4, lengths, sources);
		fastrpc_smem_put(offset, staging, size);
		sent = fastrpc_send_async(fastrpc_client, 0, 0x20200, 0x250 | pd, physical, size);
		printf("slpi: fastrpc: the adsp_listener open is sent to PD %u; the listener can serve it while it waits\n", pd);
	}
	if (staging != NULL) {
		kfree_data(staging, 4096);
	}
	return sent;
}

/*
 * The FastRPC remote heap the DSP's module loader needs: 8 MB (the size of the sdsp_region in
 * the device tree), handed to VMIDs 22 and 37 (qcom,adsp-remoteheap-vmid = <0x16 0x25>) with an
 * SCM memory-protect assignment before the DSP may use it.
 */
#define ITEM_FASTRPC_HEAP_DESC   624
#define FASTRPC_HEAP_SIZE        (8u * 1024 * 1024)

static bool
fastrpc_heap_assign(uint64_t heap_physical, uint64_t heap_size)
{
	uint32_t offset = 0;
	uint8_t *staging = kalloc_data(4096, Z_WAITOK | Z_ZERO);
	uint8_t *slot = fastrpc_smem_item(ITEM_FASTRPC_HEAP_DESC, &offset);
	uint64_t answer = ~0ull, desc;
	int32_t status;

	if (staging == NULL || slot == NULL) {
		if (staging != NULL) {
			kfree_data(staging, 4096);
		}
		return false;
	}
	*(uint32_t *)(staging + 0) = 1;                  /* the source owner: HLOS (VMID 1) */
	*(uint64_t *)(staging + 64) = heap_physical;     /* the memory to map */
	*(uint64_t *)(staging + 72) = heap_size;
	*(uint32_t *)(staging + 128) = 22;               /* destination VMIDs, RWX */
	*(uint32_t *)(staging + 132) = 7;
	*(uint32_t *)(staging + 144) = 37;
	*(uint32_t *)(staging + 148) = 7;
	fastrpc_smem_put(offset, staging, 4096);
	kfree_data(staging, 4096);
	desc = SMEM_PHYS + offset;
	status = scm6("to hand the FastRPC heap to the sensor DSP", SCM_MP_ASSIGN, 0x1117, desc + 64, 16, desc, 4, desc + 128, 32,
	    &answer);
	printf("slpi: %u: the heap assignment returns %d, answer %#llx\n", step, status, answer);
	return status == 0;
}

static bool
fastrpc_create_static(uint64_t heap_physical, uint64_t heap_size, uint64_t physical, uint32_t shared_offset, bool shared,
    const char *name, uint8_t *packet)
{
	uint32_t name_length = (uint32_t)strlen(name) + 1;
	uint32_t inbuf[3] = { 1, name_length, 1 };
	uint64_t pages[2] = { heap_physical, heap_size };
	const void *sources[3];
	uint32_t lengths[3], size;

	memset(packet, 0, 4096);
	lengths[0] = sizeof(inbuf);
	sources[0] = inbuf;
	lengths[1] = name_length;
	sources[1] = name;
	lengths[2] = sizeof(pages);
	sources[2] = pages;
	size = fastrpc_build(packet, physical, physical, 3, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	return fastrpc_call(0, 1, 0x08030000, 0x160 | fastrpc_create_pd, physical, size, 20000, "INIT_CREATE_STATIC");
}

/* A small heap out of the shared memory both sides already reach, when no contiguous buffer is free. */
#define ITEM_FASTRPC_HEAP        625

static void *
fastrpc_smem_heap(uint32_t *offset, uint32_t *size)
{
	uint32_t cacheline = 0, partition_size = 0, bytes = 0, at;
	uint32_t partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &partition_size);

	if (partition == 0) {
		return NULL;
	}
	at = smem_item(ITEM_FASTRPC_HEAP, &bytes);
	if (at == 0) {
		smem_private_item_make(partition, ITEM_FASTRPC_HEAP, 64 * 1024);
		at = smem_item(ITEM_FASTRPC_HEAP, &bytes);
	}
	if (at == 0 || bytes < 16 * 1024) {
		return NULL;
	}
	*offset = at;
	*size = bytes;
	return (uint8_t *)(uintptr_t)(smem + at);
}

/*
 * The order the phone's own daemon uses (libssc_default_listener over libsdsprpc): the sensors PD
 * is attached first, the static listener's init2 runs, its next2 loop waits on a thread id of its
 * own, and only then are "adsp_default_listener" opened and registered. The control handle stays
 * open afterwards (the daemon never closes it).
 */
static void
fastrpc_phone_chain(uint64_t physical, uint32_t shared_offset, bool shared, uint8_t *packet, uint8_t *reply)
{
	uint32_t lengths[4], size, handle;
	const void *sources[4];

	if (!fastrpc_grow_after) {
		fastrpc_offer_heap(physical, shared_offset, shared, packet);
	}
	{
		unsigned max_tries = fastrpc_early ? 500u : 1u;
		bool attached = false;

		for (unsigned t = 0; t < max_tries; t++) {
			if (fastrpc_pd == 0) {
				attached = fastrpc_pd_call(0, 0x10000, 0x100, physical, shared_offset, shared, packet, fastrpc_client,
				    "INIT_ATTACH (guest OS, phone)");
			} else {
				attached = fastrpc_pd_call(0, 0x10000, 0x102, physical, shared_offset, shared, packet, fastrpc_client,
				    "INIT_ATTACH_SNS (phone)");
			}
			if (attached && fastrpc_call_retval == 0) {
				if (t > 0) {
					printf("slpi: fastrpc: attach succeeded on early retry %u at +%llu.%03llu ms\n", t + 1,
					    (now_us() - dsp_boot_started) / 1000, (now_us() - dsp_boot_started) % 1000);
				}
				break;
			}
			if (fastrpc_early) {
				sleep_us(500);
			} else {
				sleep_ms(1);
			}
		}
	}
	if (fastrpc_grow_after) {
		/* the PD exists now: the DSP may take a heap that it refused before the attach */
		fastrpc_offer_heap(physical, shared_offset, shared, packet);
	}
	{
		unsigned max_tries = fastrpc_early ? 300u : 1u;
		bool inited = false;

		for (unsigned t = 0; t < max_tries; t++) {
			memset(packet, 0, 4096);
			lengths[0] = 0;
			sources[0] = NULL;
			size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
			if (shared) {
				fastrpc_smem_put(shared_offset, packet, size);
			}
			inited = fastrpc_call(fastrpc_client, 3, 0x03000000, 0x400 | fastrpc_pd, physical, size, 10000,
			    "adsp_listener_init2 (phone)");
			if (inited && fastrpc_call_retval == 0) {
				break;
			}
			if (fastrpc_early) {
				sleep_us(500);
			} else {
				sleep_ms(1);
			}
		}
		if (!inited || fastrpc_call_retval != 0) {
			return;
		}
	}
	if (fastrpc_phone == 1) {
		/* the phone's racy order: the thread starts first, then the main thread opens; the DSP
		 * answers no control call while a next2 is waiting, so this only works if the thread is
		 * slower than the open. */
		fastrpc_listener_start();
		sleep_ms(200);
	}
	handle = 0;
	for (unsigned t = 0; t < (fastrpc_early ? 250u : 1u) && handle == 0; t++) {
		handle = fastrpc_open_name("adsp_default_listener", physical, shared_offset, packet, reply, 5000);
		if (handle == 0 && fastrpc_early) {
			sleep_us(500);
		}
	}
	if (handle == 0) {
		printf("slpi: fastrpc: the phone order: the default listener did not open\n");
		return;
	}
	memset(packet, 0, 4096);
	size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (fastrpc_call(fastrpc_client, handle, 0, 0x300 | fastrpc_pd, physical, size, 5000,
	    "adsp_default_listener_register (phone)") && fastrpc_call_retval == 0 && dsp_boot_started != 0) {
		fastrpc_registered_us = now_us() - dsp_boot_started;
		printf("slpi: fastrpc: adsp_default_listener registered at +%llu.%03llu ms after DSP start\n",
		    fastrpc_registered_us / 1000, fastrpc_registered_us % 1000);
	}
	if (fastrpc_phone == 2) {
		/* everything is registered first, then the thread waits: the DSP serves no control call
		 * behind an outstanding next2, so this order is the one that always completes. */
		fastrpc_listener_start();
	} else if (fastrpc_phone == 3) {
		/*
		 * The sensor process starts with the DSP and reads its registry once, long before this
		 * step: give its stalled instance time to meet the user-PD watchdog, attach a fresh one
		 * with the listener registered, and only then wait for the request.
		 */
		printf("slpi: fastrpc: waiting %u s for the stalled sensor process to meet its watchdog\n", fastrpc_attach_delay);
		sleep_ms(fastrpc_attach_delay * 1000);
		if (fastrpc_pd == 0) {
			fastrpc_pd_call(0, 0x10000, 0x100, physical, shared_offset, shared, packet, fastrpc_client,
			    "INIT_ATTACH (guest OS, late)");
		} else {
			fastrpc_pd_call(0, 0x10000, 0x102, physical, shared_offset, shared, packet, fastrpc_client,
			    "INIT_ATTACH_SNS (late)");
		}
		fastrpc_listener_start();
	}
	if (fastrpc_open_registry) {
		/*
		 * The phone's HAL opens the registry's own fastrpc module and calls its
		 * methods over the direct channel (sensors.ssc.so: direct_channel::
		 * init_fastRPC_symbols, sensor_factory::is_registry_up). The open is an
		 * AP -> DSP remotectl_open, the same control call the listener chain
		 * makes; if the DSP starts the module, its instance may come up with it.
		 * The names are tried in turn and each answer is printed.
		 */
		static const char *const registry_names[] = { "sns_registry", "sns_registry_skel", "sns_suid_sensor" };

		for (unsigned i = 0; i < sizeof(registry_names) / sizeof(registry_names[0]); i++) {
			uint32_t opened = fastrpc_open_name(registry_names[i], physical, shared_offset, packet, reply, 5000);

			printf("slpi: fastrpc: the \"%s\" module open: handle %u\n", registry_names[i], opened);
		}
	}
}

/*
 * The two sessions the phone runs side by side: the root PD's listener (the plain sscrpcd) and the
 * sensors PD's (sscrpcd sensorspd). The DSP's apps_std is served by the default listener of the
 * PD that asks, and a request from the sensor process may go through either, so run both.
 */
static void
fastrpc_dual_chain(uint64_t physical, uint32_t shared_offset, bool shared, uint8_t *packet, uint8_t *reply)
{
	uint32_t lengths[4], size, handle, saved = fastrpc_pd;
	const void *sources[4];

	/* the root PD: client 1 */
	fastrpc_pd = 0;
	fastrpc_pd_call(0, 0x10000, 0x100, physical, shared_offset, shared, packet, 1, "INIT_ATTACH (guest OS, dual)");
	memset(packet, 0, 4096);
	lengths[0] = 0;
	sources[0] = NULL;
	size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (!fastrpc_call(1, 3, 0x03000000, 0x400, physical, size, 10000, "adsp_listener_init2 (root)")) {
		fastrpc_pd = saved;
		return;
	}
	handle = fastrpc_open_name("adsp_default_listener", physical, shared_offset, packet, reply, 5000);
	if (handle == 0) {
		printf("slpi: fastrpc: the root PD's default listener did not open\n");
		fastrpc_pd = saved;
		return;
	}
	memset(packet, 0, 4096);
	size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (!fastrpc_call(1, handle, 0, 0x300, physical, size, 5000, "adsp_default_listener_register (root)")) {
		fastrpc_pd = saved;
		return;
	}
	/* the sensors PD: client 2; the attach is what starts the sensor process */
	fastrpc_pd = 2;
	fastrpc_pd_call(0, 0x10000, 0x102, physical, shared_offset, shared, packet, 2, "INIT_ATTACH_SNS (dual)");
	fastrpc_listener_start_as(1, 0, 2, ITEM_FASTRPC_LISTENER);
	fastrpc_listener_start_as(2, 2, 3, ITEM_FASTRPC_LISTENER2);
	fastrpc_pd = saved;
}

/*
 * The remote heap in the root PD's session: attach to the guest OS (client 1), offer the heap
 * there, then bring up the sensors PD as client 2 and wait. The heap is a DSP-wide resource, so
 * giving it in the PD that exists first may be what the sensor process is missing.
 */
static void
fastrpc_heap_chain(uint64_t physical, uint32_t shared_offset, bool shared, uint8_t *packet, uint8_t *reply)
{
	uint32_t saved_pd = fastrpc_pd, saved_client = fastrpc_client, lengths[4], size, handle;
	const void *sources[4];

	fastrpc_pd = 0;
	fastrpc_client = 1;
	fastrpc_pd_call(0, 0x10000, 0x100, physical, shared_offset, shared, packet, 1, "INIT_ATTACH (guest OS, heap)");
	fastrpc_offer_heap(physical, shared_offset, shared, packet);
	fastrpc_pd = 2;
	fastrpc_client = 2;
	fastrpc_pd_call(0, 0x10000, 0x102, physical, shared_offset, shared, packet, 2, "INIT_ATTACH_SNS (heap)");
	memset(packet, 0, 4096);
	lengths[0] = 0;
	sources[0] = NULL;
	size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (!fastrpc_call(2, 3, 0x03000000, 0x402, physical, size, 10000, "adsp_listener_init2 (heap)")) {
		fastrpc_pd = saved_pd;
		fastrpc_client = saved_client;
		return;
	}
	handle = fastrpc_open_name("adsp_default_listener", physical, shared_offset, packet, reply, 5000);
	if (handle == 0) {
		fastrpc_pd = saved_pd;
		fastrpc_client = saved_client;
		return;
	}
	memset(packet, 0, 4096);
	size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (!fastrpc_call(2, handle, 0, 0x302, physical, size, 5000, "adsp_default_listener_register (heap)")) {
		fastrpc_pd = saved_pd;
		fastrpc_client = saved_client;
		return;
	}
	fastrpc_listener_start_as(2, 2, 2, ITEM_FASTRPC_LISTENER);
	fastrpc_pd = saved_pd;
	fastrpc_client = saved_client;
}

static void
fastrpc_first_calls(uint32_t stage)
{
	static const char listener[] = "adsp_default_listener";
	static const char listener_modern[] = "adsp_listener1";
	const char *open_name = fastrpc_listener1 ? listener_modern : listener;
	uint8_t *buf = NULL, *packet = NULL, *parsed, reply[4096];
	uint64_t physical = 0;
	uint32_t client = fastrpc_client, lengths[4], name_length = (uint32_t)strlen(open_name) + 1;
	uint32_t shared_offset = 0, size, fastrpc_listener = 0;
	bool shared = stage >= 4;
	const void *sources[4];
	uint32_t scalar[2] = { 0, 256 };
	uint32_t handles[2] = { 0, 0 };
	uint8_t error[256];

	/*
	 * A run whose DSP never answered QRTR (the hello) cannot say anything
	 * about the FastRPC chain: skip it and name the reason, so a later log is
	 * not read as a chain result when the DSP was not up at all.
	 */
	if (!fastrpc_early && qrtr_hellos == 0) {
		printf("slpi: fastrpc: the DSP never said hello over QRTR; the chain is skipped\n");
		return;
	}
	if (fastrpc_wait != 0) {
		/*
		 * A plain delay before the chain, for tests that want the DSP to settle
		 * after its boot first.  (The 0x80000434 answers seen when the listener
		 * calls ran before the sensors PD existed decode to AEE_EINVALIDPROCESS,
		 * not to a timing fault: the PD must be attached before its listener
		 * session can be initialized.)
		 */
		printf("slpi: fastrpc: waiting %u s before the chain\n", fastrpc_wait);
		sleep_ms(fastrpc_wait * 1000);
	}
	if (shared) {
		printf("slpi: fastrpc: stage %u: asking for a 4 KB packet in the shared memory\n", stage);
		buf = fastrpc_smem_buffer(&shared_offset);
		if (buf == NULL) {
			return;
		}
		physical = SMEM_PHYS + shared_offset;
		packet = kalloc_data(4096, Z_WAITOK | Z_ZERO);
		if (packet == NULL) {
			printf("slpi: fastrpc: no staging buffer\n");
			return;
		}
		printf("slpi: fastrpc: stage %u: the packet is at %#llx (%#x in the shared memory)\n", stage, physical, shared_offset);
	} else {
		printf("slpi: fastrpc: stage %u: asking for a physically contiguous 4 KB buffer\n", stage);
		buf = hakios_slpi_dma_alloc(4096, &physical);
		if (buf == NULL) {
			printf("slpi: fastrpc: no physically contiguous buffer\n");
			return;
		}
		packet = buf;
		printf("slpi: fastrpc: stage %u: the buffer is %p, physical %#llx\n", stage, buf, physical);
		if (stage == 1) {
			hakios_slpi_dma_free(buf, 4096);
			printf("slpi: fastrpc: stage 1: the buffer is given back\n");
			return;
		}
	}
	memset(packet, 0, 4096);
	lengths[0] = 4;
	sources[0] = &client;
	size = fastrpc_build(packet, physical, physical, 1, lengths, sources);
	if (shared) {
		fastrpc_smem_put(shared_offset, packet, size);
	}
	if (fastrpc_phone == 4) {
		fastrpc_dual_chain(physical, shared_offset, shared, packet, reply);
		goto done;
	}
	if (fastrpc_phone == 6) {
		fastrpc_heap_chain(physical, shared_offset, shared, packet, reply);
		goto done;
	}
	if (fastrpc_phone) {
		fastrpc_phone_chain(physical, shared_offset, shared, packet, reply);
		goto done;
	}
	bool attached = fastrpc_attach_late || fastrpc_bare ||
	    fastrpc_call(0, 1, 0x10000, 0x102, physical, size, 2000, "INIT_ATTACH_SNS");
	if (fastrpc_grow_after && attached) {
		/* the sensors PD exists now: the heap it refused before the attach */
		fastrpc_offer_heap(physical, shared_offset, shared, packet);
	}
	if (attached && fastrpc_delay != 0) {
		/* the first registry read has no listener and fails: wait for the process to be restarted */
		printf("slpi: fastrpc: waiting %u s before the listener exists\n", fastrpc_delay);
		sleep_ms(fastrpc_delay * 1000);
	}
	if (fastrpc_restart == 2 && attached) {
		/* stop the sensor process the first attach started, so a fresh one can start later */
		fastrpc_pd_call(0, 0x01010000, 0x500 | fastrpc_pd, physical, shared_offset, shared, packet, client, "INIT_RELEASE");
		sleep_ms(500);
	}
	if (!fastrpc_bare && attached && (shared ? stage >= 5 : stage >= 3)) {
		memset(packet, 0, 4096);
		memset(error, 0, sizeof(error));
		scalar[0] = name_length;
		lengths[0] = 8;
		sources[0] = scalar;
		lengths[1] = name_length;
		sources[1] = open_name;
		lengths[2] = 8;
		sources[2] = handles;
		lengths[3] = (uint32_t)sizeof(error);
		sources[3] = error;
		size = fastrpc_build(packet, physical, physical, 4, lengths, sources);
		parsed = packet;
		if (shared) {
			fastrpc_smem_put(shared_offset, packet, size);
			fastrpc_smem_get(shared_offset, reply, sizeof(reply));
			parsed = reply;
		}
		if (fastrpc_call(fastrpc_client, 0, 0x20200, 0x200 | fastrpc_pd, physical, size, 2000, "remotectl_open")) {
			struct fastrpc_remote_buf *rpra;

			if (shared) {
				fastrpc_smem_get(shared_offset, reply, sizeof(reply));
				parsed = reply;
			}
			rpra = (struct fastrpc_remote_buf *)parsed;

			if (shared) {
				uint32_t out_offset = (uint32_t)(rpra[2].pv - physical);
				uint32_t why_offset = (uint32_t)(rpra[3].pv - physical);
				uint32_t out[2] = { 0, 0 };
				char why[64] = { 0 };

				fastrpc_smem_get(shared_offset + out_offset, (uint8_t *)out, sizeof(out));
				fastrpc_smem_get(shared_offset + why_offset, (uint8_t *)why, sizeof(why) - 1);
				printf("slpi: fastrpc: remotectl handle %u dlret %d error \"%s\"\n", out[0], (int32_t)out[1], why);
				fastrpc_listener = out[0];
			} else {
				uint32_t *out = (uint32_t *)(uintptr_t)rpra[2].pv;
				char *why = (char *)(uintptr_t)rpra[3].pv;

				printf("slpi: fastrpc: remotectl handle %u dlret %d error \"%.64s\"\n", out[0], (int32_t)out[1], why);
				fastrpc_listener = out[0];
			}
		}
	}
	if (fastrpc_bare && stage >= 6) {
		/*
		 * The way the phone's sscrpcd starts: the static listener is initialized and next2 waits
		 * before any sensors PD exists, and only then does the attach start the sensor process,
		 * whose one registry read finds the listener ready.
		 */
		if (fastrpc_attach0) {
			fastrpc_pd_call(0, 0x10000, 0x100, physical, shared_offset, shared, packet, client, "INIT_ATTACH (guest OS)");
		}
		/*
		 * The registration the DSP needs to know this AP serves the default
		 * listener is always made in the bare order; the sensors attach is
		 * separate, so "register and wait" can be tried without starting (or
		 * restarting) a sensor process of our own.
		 */
		{
			uint32_t dl = fastrpc_open_name("adsp_default_listener", physical, shared_offset, packet, reply, 5000);

			if (dl != 0) {
				memset(packet, 0, 4096);
				size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
				if (shared) {
					fastrpc_smem_put(shared_offset, packet, size);
				}
				fastrpc_call(fastrpc_client, dl, 0, 0x300 | fastrpc_pd, physical, size, 5000, "adsp_default_listener_register");
			}
		}
		if (fastrpc_attach_mid) {
			/*
			 * The order the phone uses with two processes: the AP is the default listener
			 * first, then the sensors PD starts, and only then does this side wait in next2.
			 * Requests the sensor process makes in between are for the registered listener.
			 */
			uint32_t ac = fastrpc_attach_client;
			uint32_t abuf = fastrpc_attach_client ? fastrpc_attach_client : client;

			fastrpc_pd_call(ac, 0x10000, 0x102, physical, shared_offset, shared, packet, abuf,
			    "INIT_ATTACH_SNS (mid)");
			/* the sensors PD exists now: the loader's heap, if it left one, can be handed over */
			if (fastrpc_heap_memory != 0) {
				fastrpc_offer_heap(physical, shared_offset, shared, packet);
			}
		}
		if (fastrpc_create) {
			uint64_t heap_physical = 0;
			uint32_t heap_kb = (fastrpc_heap_mb != 0 ? fastrpc_heap_mb : 8) << 10;
			uint32_t shared_heap_offset = 0, shared_heap_size = 0;
			bool heap_is_smem = false;
			void *heap = NULL;

			while (!fastrpc_heap_smem && heap == NULL && heap_kb >= 16) {
				heap = hakios_slpi_heap_alloc((size_t)heap_kb << 10, &heap_physical);
				if (heap == NULL) {
					heap_kb >>= 1;
				}
			}
			if (heap == NULL) {
				heap = fastrpc_smem_heap(&shared_heap_offset, &shared_heap_size);
				if (heap != NULL) {
					heap_physical = SMEM_PHYS + shared_heap_offset;
					heap_kb = shared_heap_size >> 10;
					heap_is_smem = true;
				}
			}
			if (heap != NULL) {
				printf("slpi: fastrpc: the %u KB heap is %p, physical %#llx%s\n", heap_kb, heap, heap_physical,
				    heap_is_smem ? " (in the shared memory)" : "");
				if (!heap_is_smem && fastrpc_assign && !fastrpc_heap_assign(heap_physical, (uint64_t)heap_kb << 10)) {
					printf("slpi: fastrpc: the heap is not assigned; the DSP may still reach it with the SMMU bypass\n");
				}
				if (fastrpc_create_probe) {
					static const char *const names[] = {
						"sensor_process", "sensorspd", "sensor", "sensors", "sns_process",
						"adsp_sensors", "ssc", "sensor_pd", "sensors_pd",
					};

					for (unsigned n = 0; n < sizeof(names) / sizeof(names[0]); n++) {
						printf("slpi: fastrpc: does this firmware create a static PD named \"%s\"?\n", names[n]);
						fastrpc_create_static(heap_physical, (uint64_t)heap_kb << 10, physical, shared_offset, shared,
						    names[n], packet);
						sleep_ms(200);
					}
				}
				fastrpc_create_static(heap_physical, (uint64_t)heap_kb << 10, physical, shared_offset, shared,
				    "adsp_listener", packet);
				{
					uint32_t opened = fastrpc_open_name("adsp_listener", physical, shared_offset, packet, reply,
					    20000);

					if (opened != 0) {
						fastrpc_service = opened;
						printf("slpi: fastrpc: the adsp_listener service handle is %u\n", fastrpc_service);
					}
				}
			} else {
				printf("slpi: fastrpc: no physically contiguous heap at all\n");
			}
		} else if (fastrpc_static_open) {
			uint32_t opened = fastrpc_open_name("adsp_listener", physical, shared_offset, packet, reply, fastrpc_open_wait);

			if (opened != 0) {
				fastrpc_service = opened;
				printf("slpi: fastrpc: the adsp_listener service handle is %u\n", fastrpc_service);
			}
		}
		memset(packet, 0, 4096);
		size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
		if (shared) {
			fastrpc_smem_put(shared_offset, packet, size);
		}
		if (fastrpc_call(fastrpc_client, fastrpc_service, fastrpc_init2_sc, 0x400 | fastrpc_pd, physical, size, 10000,
		    "adsp_listener_init2") && stage >= 8) {
			if (stage >= 9) {
				fastrpc_listener_start();
			} else {
				fastrpc_listener_poll(physical, shared_offset, shared, packet, reply);
			}
			sleep_ms(200);
			if (!fastrpc_attach_mid) {
				/* a session of its own, so the DSP processes it while the listener's next2 waits */
				uint32_t ac = fastrpc_attach_client;
				uint32_t abuf = fastrpc_attach_client ? fastrpc_attach_client : client;

				fastrpc_pd_call(ac, 0x10000, 0x102, physical, shared_offset, shared, packet, abuf,
				    "INIT_ATTACH_SNS (after the listener)");
			}
		}
	}
	if (!fastrpc_bare && fastrpc_listener != 0) {
		if (fastrpc_listener1) {
			/* the modern interface is opened by name and answered on its own handle */
			fastrpc_service = fastrpc_listener;
			fastrpc_init2_sc = 0x05000000;
			fastrpc_next2_sc = 0x060202;
		} else if (fastrpc_lhandle == 1) {
			fastrpc_service = fastrpc_listener;
		} else if (fastrpc_lhandle > 1) {
			fastrpc_service = fastrpc_lhandle;
		}
		printf("slpi: fastrpc: the listener's service handle is %u (%s)\n", fastrpc_service,
		    fastrpc_listener1 ? "adsp_listener1" : "the static adsp_listener");
	}
	if (fastrpc_listener != 0 && stage >= 6) {
		bool ready = true;

		if (!fastrpc_listener1) {
			/* the handle the open gave, no buffers: the DSP now knows this AP serves its default listener */
			memset(packet, 0, 4096);
			size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
			if (shared) {
				fastrpc_smem_put(shared_offset, packet, size);
			}
			ready = fastrpc_call(fastrpc_client, fastrpc_listener, 0, 0x300 | fastrpc_pd, physical, size, 5000,
			    "adsp_default_listener_register");
			if (ready && fastrpc_close) {
				/*
				 * mainline's reference closes the control handle after registering; the phone's
				 * daemon (libssc_default_listener) keeps it open, and the DSP may treat the close
				 * as the end of the registration.
				 */
				memset(packet, 0, 4096);
				memset(error, 0, sizeof(error));
				scalar[0] = fastrpc_listener;
				scalar[1] = (uint32_t)sizeof(error);
				lengths[0] = 8;
				sources[0] = scalar;
				lengths[1] = 4;
				sources[1] = handles;
				lengths[2] = (uint32_t)sizeof(error);
				sources[2] = error;
				size = fastrpc_build(packet, physical, physical, 3, lengths, sources);
				if (shared) {
					fastrpc_smem_put(shared_offset, packet, size);
				}
				fastrpc_call(fastrpc_client, 0, 0x01010200, 0x310 | fastrpc_pd, physical, size, 2000, "remotectl_close");
			}
		}
		if (ready && fastrpc_static_open && fastrpc_open_async && !fastrpc_open_after) {
			/* the module load may ask the AP for the library: let the listener serve that request */
			fastrpc_module_open_send(fastrpc_open_pd != 0xffffffff ? fastrpc_open_pd : fastrpc_pd);
		} else if (ready && fastrpc_static_open) {
			/* the static interface's handle is the module opened by name, not a fixed number */
			uint32_t opened = fastrpc_open_name("adsp_listener", physical, shared_offset, packet, reply, fastrpc_open_wait);

			if (opened != 0) {
				fastrpc_service = opened;
				fastrpc_init2_sc = 0x03000000;
				fastrpc_next2_sc = 0x040202;
				printf("slpi: fastrpc: the adsp_listener service handle is %u\n", fastrpc_service);
			}
		}
		if (ready && stage >= 7) {
			/* method 3 on the static interface, method 5 on adsp_listener1: the reverse tunnel's first call */
			memset(packet, 0, 4096);
			size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
			if (shared) {
				fastrpc_smem_put(shared_offset, packet, size);
			}
			if (fastrpc_call(fastrpc_client, fastrpc_service, fastrpc_init2_sc, 0x400 | fastrpc_pd, physical, size, 10000,
			    "adsp_listener_init2") && stage >= 8) {
				if (fastrpc_restart == 1 || fastrpc_restart == 4) {
					/*
					 * The sensor process reads the registry when its PD starts, and this
					 * first attach started it before the listener existed. Release it and
					 * attach again now, before next2 waits: an outstanding next2 blocks the
					 * DSP's FastRPC thread, and the release would never be processed.
					 */
					fastrpc_pd_call(0, 0x01010000, 0x500 | fastrpc_pd, physical, shared_offset, shared, packet, client,
					    "INIT_RELEASE");
					sleep_ms(500);
					fastrpc_pd_call(0, 0x10000, 0x102, physical, shared_offset, shared, packet, client,
					    "INIT_ATTACH_SNS (again)");
					if (fastrpc_restart == 4) {
						/*
						 * The listener's session was initialized for the PD the release took
						 * down, and the DSP then answered no next2 at all (the 112921 run).
						 * Initialize it again for the fresh PD, before the listener waits.
						 */
						memset(packet, 0, 4096);
						size = fastrpc_build(packet, physical, physical, 0, lengths, sources);
						if (shared) {
							fastrpc_smem_put(shared_offset, packet, size);
						}
						if (!fastrpc_call(fastrpc_client, fastrpc_service, fastrpc_init2_sc, 0x400 | fastrpc_pd,
						    physical, size, 10000, "adsp_listener_init2 (again)")) {
							printf("slpi: fastrpc: the listener's init2 after the re-attach got no answer\n");
						}
					}
				} else if (fastrpc_restart == 2) {
					/* the release after the first attach stopped the process; start a fresh one now */
					fastrpc_pd_call(0, 0x10000, 0x102, physical, shared_offset, shared, packet, client,
					    "INIT_ATTACH_SNS (again)");
				}
				if (fastrpc_attach_late) {
					/*
					 * The sensor process reads the registry once, when its PD starts: give it a
					 * listener with a next2 already waiting, and only then start the PD.
					 */
					if (stage >= 9) {
						fastrpc_listener_start();
					} else {
						fastrpc_listener_poll(physical, shared_offset, shared, packet, reply);
					}
					uint32_t abuf = fastrpc_attach_client ? fastrpc_attach_client : client;

					sleep_ms(200);
					memset(packet, 0, 4096);
					lengths[0] = 4;
					sources[0] = &abuf;
					size = fastrpc_build(packet, physical, physical, 1, lengths, sources);
					if (shared) {
						fastrpc_smem_put(shared_offset, packet, size);
					}
					/*
					 * The next2 that is now outstanding belongs to client 0, and the DSP serves no
					 * control call behind it on that client; the attach therefore takes a session of
					 * its own (fastrpc_attach_client) when one is asked for.
					 */
					fastrpc_call(fastrpc_attach_client, 1, 0x10000, 0x102, physical, size, 2000,
					    "INIT_ATTACH_SNS (late)");
				} else if (stage >= 9) {
					fastrpc_listener_start();
				} else {
					fastrpc_listener_poll(physical, shared_offset, shared, packet, reply);
				}
			}
		}
	if (fastrpc_static_open && fastrpc_open_async && fastrpc_open_after) {
		/* the listener is waiting now: the module load's file requests can be served */
		fastrpc_module_open_send(fastrpc_open_pd != 0xffffffff ? fastrpc_open_pd : fastrpc_pd);
	}
	if (stage >= 11 && shared) {
		static const char *const names[] = {
			"adsp_default_listener", "apps_std", "listener", "apps_remotectl", "sns_default_listener", "nonexistent",
		};

		for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
			fastrpc_open_name(names[i], physical, shared_offset, packet, reply, 2000);
		}
	}
	}
done:
	if (shared) {
		kfree_data(packet, 4096);
	} else {
		hakios_slpi_dma_free(buf, 4096);
	}
	printf("slpi: fastrpc: stage %u: done\n", stage);
}

/* Read-only look at the apps SMMU for the SLPI's FastRPC stream (dt: sdsprpc-smd, iommus 0x541). */
static void
fastrpc_smmu_look(void)
{
	vm_offset_t smmu = ml_io_map(0x15000000, 0x100000);
	uint32_t scr0, idr0, idr1, matches, contexts, page, pages, valid = 0, covering = 0;

	if (smmu == 0) {
		printf("slpi: fastrpc: the apps SMMU cannot be mapped\n");
		return;
	}
	scr0 = rd(smmu + 0x000);
	idr0 = rd(smmu + 0x020);
	idr1 = rd(smmu + 0x024);
	matches = idr0 & 0xff;
	contexts = idr1 & 0xff;
	page = idr1 >> 31 ? 0x10000 : 0x1000;
	pages = 2u << (idr1 >> 28 & 7);
	printf("slpi: fastrpc: apps SMMU %s; %u match registers, %u contexts, %#x-byte pages; unmatched streams %s\n",
	    scr0 & 1 ? "OFF" : "on", matches, contexts, page, scr0 & 1u << 10 ? "fault" : "pass untranslated");
	for (uint32_t n = 0; n < matches && 0x800 + 4 * n < 0xc00; n++) {
		uint32_t smr = rd(smmu + 0x800 + 4 * n), s2cr = rd(smmu + 0xc00 + 4 * n);
		uint32_t wide = scr0 & 1u << 3, stream = smr & (wide ? 0xffff : 0x7fff);
		uint32_t mask = (smr >> 16) & (wide ? 0xffff : 0x7fff);

		if (!(wide ? s2cr & 1u << 10 : smr >> 31)) {
			continue;
		}
		valid++;
		if (((stream ^ 0x541) & ~mask) != 0) {
			continue;
		}
		covering++;
		printf("slpi: fastrpc: SMR %u covers 0x541: stream %#x mask %#x, s2cr %#x, kind %u context %u\n", n, stream, mask,
		    s2cr, (s2cr >> 16) & 3, s2cr & 0xff);
		{
			uint32_t context = s2cr & 0xff;
			vm_offset_t cb = smmu + (pages + context) * page;

			printf("slpi: fastrpc: context %u: cbar %#x cba2r %#x sctlr %#x ttbr0 %#x fsr %#x far %#x\n", context,
			    rd(smmu + page + 4 * context), rd(smmu + page + 0x800 + 4 * context), rd(cb + 0x00), rd(cb + 0x20),
			    rd(cb + 0x58), rd(cb + 0x60));
		}
	}
	printf("slpi: fastrpc: %u of %u SMRs are in use; %u cover the SLPI's 0x541%s\n", valid, matches, covering,
	    covering ? "" : " (the boot chain set nothing up for it)");
}

/* Read-only inventory for a device's DMA stream. Include the ignored SID bits from its DT. */
void hakios_thyme_smmu_inspect(const char *, uint32_t, uint32_t);

void
hakios_thyme_smmu_inspect(const char *device, uint32_t sid, uint32_t sid_mask)
{
	const vm_size_t size = 0x100000;
	vm_offset_t smmu = ml_io_map_unmappable(0x15000000, size, VM_WIMG_IO);
	if (!smmu) {
		printf("UMI %s: SMMU aperture unavailable\n", device);
		return;
	}

	lck_mtx_lock(&hakios_smmu_lock);
	uint32_t scr0 = rd(smmu), idr0 = rd(smmu + 0x20), idr1 = rd(smmu + 0x24);
	uint32_t matches = idr0 & 0xff, contexts = idr1 & 0xff, stage2 = (idr1 >> 16) & 0xff;
	uint32_t page = idr1 >> 31 ? 0x10000 : 0x1000;
	uint32_t pages = 2u << ((idr1 >> 28) & 7);
	printf("UMI %s: SMMU SCR0=%#x IDR0=%#x IDR1=%#x matches=%u contexts=%u stage2_only=%u\n",
	    device, scr0, idr0, idr1, matches, contexts, stage2);
	if ((idr0 & ((1u << 30) | (1u << 27))) != ((1u << 30) | (1u << 27)) ||
	    !matches || !contexts || stage2 >= contexts || contexts > pages || 2u * page * pages != size) {
		goto out;
	}

	bool wide = (scr0 & (1u << 3)) != 0;
	uint32_t sid_bits = wide ? 0xffff : 0x7fff;
	bool referenced[256] = { false };
	uint32_t conflicts = 0, free_matches = 0, available = 0;
	for (uint32_t n = 0; n < matches; n++) {
		uint32_t smr = rd(smmu + 0x800 + 4 * n), s2cr = rd(smmu + 0xc00 + 4 * n);
		if (!(wide ? s2cr & (1u << 10) : smr >> 31)) {
			free_matches++;
			continue;
		}
		uint32_t context = s2cr & 0xff, kind = (s2cr >> 16) & 3;
		if (kind == 0) {
			referenced[context] = true;
		}
		uint32_t stream = smr & sid_bits, mask = (smr >> 16) & sid_bits;
		if (((sid ^ stream) & ~(sid_mask | mask)) == 0) {
			conflicts++;
			printf("UMI %s: SMMU overlap SMR=%u sid=%#x mask=%#x kind=%u context=%u\n",
			    device, n, stream, mask, kind, context);
		}
	}
	for (uint32_t n = stage2; n < contexts; n++) {
		vm_offset_t cb = smmu + (pages + n) * page;
		if (!referenced[n] && (rd(cb) & 1u) == 0 && (rd(cb + 0x58) & 0xc00001feu) == 0) {
			available++;
		}
	}
	printf("UMI %s: SMMU SID=%#x mask=%#x overlaps=%u free_matches=%u idle_stage1_banks=%u unmatched=%s\n",
	    device, sid, sid_mask, conflicts, free_matches, available, scr0 & (1u << 10) ? "fault" : "untranslated");
out:
	lck_mtx_unlock(&hakios_smmu_lock);
	ml_io_unmap(smmu, size);
}

/* The CDSP probe owns its translation tables and argument/heap pages.
 * Keep them wired through PAS shutdown, including on timeout.
 */
#define CDSP_SMMU_PA 0x15000000u
#define CDSP_SMMU_BYTES 0x100000u
#define CDSP_RPC_SID 0x1001u
#define CDSP_RPC_SID_MASK 0x460u
#define CDSP_RPC_IOVA 0x80000000ull
#define CDSP_RPC_REMOTE_ADDR (CDSP_RPC_IOVA | (1ull << 32))
#define CDSP_RPC_CTX 0x100ull
#define CDSP_RPC_PAGE 4096u
#define CDSP_RPC_FSR 0xc00001feu

static const uint32_t cdsp_cb_offsets[] = { 0, 0x10, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38, 0x3c };
static struct {
	vm_offset_t memory, smmu, cb, cbar, cba2r, smr, s2cr;
	uint32_t bank, slot, old_smr, old_s2cr, old_cbar, old_cba2r;
	uint32_t saved[sizeof(cdsp_cb_offsets) / sizeof(cdsp_cb_offsets[0])];
	bool context_saved, route_touched;
} cdsp_dma;

static void
cdsp_dma_flush(vm_offset_t start, size_t size)
{
	for (vm_offset_t p = start; p < start + size; p += 64) {
		__asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
	}
	settle();
}

static bool
cdsp_dma_sync(void)
{
	wr(cdsp_dma.cb + 0x610, cdsp_dma.bank);
	wr(cdsp_dma.cb + 0x7f0, 0);
	settle();
	uint64_t deadline = now_us() + 1000;
	do {
		if (!(rd(cdsp_dma.cb + 0x7f4) & 1u)) {
			return true;
		}
	} while (now_us() < deadline);
	return false;
}

/* Called after the loader has stopped the peer CPUs. Do not take their lock. */
void hakios_thyme_cdsp_dma_restore(void);

void
hakios_thyme_cdsp_dma_restore(void)
{
	if (!cdsp_dma.context_saved) {
		return;
	}
	uint32_t fault = rd(cdsp_dma.cb + 0x58) & CDSP_RPC_FSR;
	if (fault) {
		hakios_tl("UMI cdsp: SMMU fault=%#x FAR=%#x:%08x syndrome=%#x\n", fault,
		    rd(cdsp_dma.cb + 0x64), rd(cdsp_dma.cb + 0x60), rd(cdsp_dma.cb + 0x68));
	}
	if (cdsp_dma.route_touched) {
		wr(cdsp_dma.smr, cdsp_dma.old_smr);
		settle();
		wr(cdsp_dma.s2cr, cdsp_dma.old_s2cr);
	}
	wr(cdsp_dma.cb, 0);
	settle();
	if (!cdsp_dma_sync()) {
		hakios_tl("UMI cdsp: SMMU teardown sync timed out; context remains disabled\n");
		return;
	}
	if (fault) {
		wr(cdsp_dma.cb + 0x58, fault);
	}
	for (unsigned i = 1; i < sizeof(cdsp_cb_offsets) / sizeof(cdsp_cb_offsets[0]); i++) {
		wr(cdsp_dma.cb + cdsp_cb_offsets[i], cdsp_dma.saved[i]);
	}
	wr(cdsp_dma.cbar, cdsp_dma.old_cbar);
	wr(cdsp_dma.cba2r, cdsp_dma.old_cba2r);
	wr(cdsp_dma.cb, cdsp_dma.saved[0]);
	settle();
	bool restored = rd(cdsp_dma.smr) == cdsp_dma.old_smr && rd(cdsp_dma.s2cr) == cdsp_dma.old_s2cr &&
	    rd(cdsp_dma.cbar) == cdsp_dma.old_cbar && rd(cdsp_dma.cba2r) == cdsp_dma.old_cba2r;
	for (unsigned i = 0; i < sizeof(cdsp_cb_offsets) / sizeof(cdsp_cb_offsets[0]); i++) {
		restored &= rd(cdsp_dma.cb + cdsp_cb_offsets[i]) == cdsp_dma.saved[i];
	}
	cdsp_dma.context_saved = false;
	hakios_tl("UMI cdsp: restored SMMU CB%u SMR%u readback=%d fault=%#x\n",
	    cdsp_dma.bank, cdsp_dma.slot, restored, fault);
}

/* Legacy stream-match mode is the mode observed on thyme. All selection
 * and programming is under the same lock as the camera and Wi-Fi clients.
 */
static bool
cdsp_dma_attach(uint64_t root_pa)
{
	vm_offset_t smmu = cdsp_dma.smmu;
	uint32_t scr0 = rd(smmu), idr0 = rd(smmu + 0x20), idr1 = rd(smmu + 0x24);
	unsigned matches = idr0 & 0xff, contexts = idr1 & 0xff, bank = (idr1 >> 16) & 0xff;
	unsigned pages = 2u << ((idr1 >> 28) & 7);
	if ((scr0 & 0x409) != 0x400 || (idr0 & 0x48000000) != 0x48000000 ||
	    (idr1 >> 31) || pages != 128 || contexts > pages || bank >= contexts) {
		return false;
	}

	bool occupied[256] = { false };
	unsigned slot = matches;
	for (unsigned i = 0; i < matches; i++) {
		uint32_t smr = rd(smmu + 0x800 + 4 * i), s2cr = rd(smmu + 0xc00 + 4 * i);
		if (!(smr >> 31)) {
			if (slot == matches) {
				slot = i;
			}
			continue;
		}
		if ((((smr & 0x7fff) ^ CDSP_RPC_SID) & ~((smr >> 16 & 0x7fff) | CDSP_RPC_SID_MASK)) == 0) {
			return false;
		}
		occupied[s2cr & 0xff] = true;
	}
	if (slot == matches) {
		return false;
	}
	vm_offset_t cb = 0;
	for (; bank < contexts; bank++) {
		cb = smmu + (pages + bank) * CDSP_RPC_PAGE;
		if (!occupied[bank] && !(rd(cb) & 1) && !(rd(cb + 0x58) & CDSP_RPC_FSR)) {
			break;
		}
	}
	if (bank == contexts) {
		return false;
	}

	cdsp_dma.cb = cb;
	cdsp_dma.bank = bank;
	cdsp_dma.slot = slot;
	cdsp_dma.cbar = smmu + CDSP_RPC_PAGE + bank * 4;
	cdsp_dma.cba2r = cdsp_dma.cbar + 0x800;
	cdsp_dma.smr = smmu + 0x800 + 4 * slot;
	cdsp_dma.s2cr = smmu + 0xc00 + 4 * slot;
	cdsp_dma.old_cbar = rd(cdsp_dma.cbar);
	cdsp_dma.old_cba2r = rd(cdsp_dma.cba2r);
	cdsp_dma.old_smr = rd(cdsp_dma.smr);
	cdsp_dma.old_s2cr = rd(cdsp_dma.s2cr);
	for (unsigned i = 0; i < sizeof(cdsp_cb_offsets) / sizeof(cdsp_cb_offsets[0]); i++) {
		cdsp_dma.saved[i] = rd(cb + cdsp_cb_offsets[i]);
	}
	cdsp_dma.context_saved = true;
	settle();

	uint64_t ttbr = root_pa | ((uint64_t)bank << 48);
	const uint32_t setup[] = {
		0, 1u | 1u << 4 | 7u << 15, (uint32_t)ttbr, (uint32_t)(ttbr >> 32), 0, 0,
		25u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23, 0xf404ff44, 0
	};
	wr(cdsp_dma.cba2r, 1);
	wr(cdsp_dma.cbar, 1u << 16 | 3u << 8 | 15u << 12);
	for (unsigned i = 0; i < sizeof(cdsp_cb_offsets) / sizeof(cdsp_cb_offsets[0]); i++) {
		wr(cb + cdsp_cb_offsets[i], setup[i]);
	}
	settle();
	if ((rd(cdsp_dma.cbar) & 0x30000) != (1u << 16) || !(rd(cdsp_dma.cba2r) & 1)) {
		return false;
	}
	for (unsigned i = 1; i < sizeof(cdsp_cb_offsets) / sizeof(cdsp_cb_offsets[0]); i++) {
		uint32_t mask = i == 1 ? 0x38017 : ~0u;
		if ((rd(cb + cdsp_cb_offsets[i]) & mask) != setup[i]) {
			return false;
		}
	}
	if (!cdsp_dma_sync()) {
		return false;
	}
	wr(cb, 1u | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12);
	settle();
	if (!(rd(cb) & 1)) {
		return false;
	}
	uint32_t match = 1u << 31 | CDSP_RPC_SID_MASK << 16 | CDSP_RPC_SID;
	cdsp_dma.route_touched = true;
	settle();
	wr(cdsp_dma.s2cr, bank | (3u << 8));
	settle();
	wr(cdsp_dma.smr, match);
	settle();
	uint32_t actual = rd(cdsp_dma.smr), route = rd(cdsp_dma.s2cr);
	printf("UMI cdsp: SMMU CB%u SMR%u match wanted=%#x actual=%#x route=%#x\n",
	    bank, slot, match, actual, route);
	return actual == match && (route & 0x300ff) == bank;
}

/* The DSP can use either advertised receive intent for a reply. The
 * FastRPC context selects the call; the GLINK intent selects the credit.
 */
struct cdsp_rpc_pending {
	uint64_t ctx;
	uint32_t tx_intent;
	int32_t result;
	bool sent, answered;
};

struct cdsp_rpc_queue {
	struct cdsp_rpc_pending call[2];
	uint32_t receive[2];
};

static bool
cdsp_rpc_complete(const struct cdsp_rpc_pending *call)
{
	return call->sent && call->answered;
}

static int
cdsp_rpc_poll(struct cdsp_rpc_queue *queue)
{
	uint32_t descriptor = cdsp_glink.descriptor;
	uint32_t head = smem_word(descriptor + GLINK_THEIR_HEAD);
	uint32_t tail = smem_word(descriptor + GLINK_THEIR_TAIL);
	if (!cdsp_glink_index_ok(head) || !cdsp_glink_index_ok(tail)) {
		return EPROTO;
	}
	if (rd(cdsp_dma.cb + 0x58) & CDSP_RPC_FSR) {
		return EFAULT;
	}
	unsigned span = (head + CDSP_GLINK_QUEUE_SIZE - tail) % CDSP_GLINK_QUEUE_SIZE;
	if (span == 0) {
		return 0;
	}
	settle();
	struct glink_message msg;
	if (!smem_peek(cdsp_glink.rx + tail, &msg, sizeof(msg)) ||
	    msg.param1 != cdsp_glink.fastrpc_remote_id) {
		return EPROTO;
	}
	int used = sizeof(msg);
	switch (msg.command) {
	case GLINK_DATA: {
		uint32_t *credit = queue->receive[0] == msg.param2 ? &queue->receive[0] :
		    queue->receive[1] == msg.param2 ? &queue->receive[1] : NULL;
		if (!msg.param2 || credit == NULL) {
			return EPROTO;
		}
		uint32_t sizes[2];
		if (span < used + sizeof(sizes)) {
			return 0;
		}
		uint32_t at = (tail + used) % CDSP_GLINK_QUEUE_SIZE;
		if (!smem_peek(cdsp_glink.rx + at, sizes, sizeof(sizes)) || sizes[1] != 0 ||
		    sizes[0] < 12 || sizes[0] > CDSP_FASTRPC_INTENT_SIZE) {
			return EPROTO;
		}
		used += sizeof(sizes);
		unsigned padded = (sizes[0] + 7) & ~7u;
		if (span < used + padded) {
			return 0;
		}
		uint32_t words[3];
		for (unsigned i = 0; i < 3; i++) {
			at = (tail + used + 4 * i) % CDSP_GLINK_QUEUE_SIZE;
			words[i] = smem_word(cdsp_glink.rx + at);
		}
		used += padded;
		uint64_t ctx = words[0] | ((uint64_t)words[1] << 32);
		struct cdsp_rpc_pending *call = queue->call[0].ctx == ctx ? &queue->call[0] :
		    queue->call[1].ctx == ctx ? &queue->call[1] : NULL;
		printf("UMI cdsp: FastRPC response ctx=%#llx retval=%d bytes=%u\n",
		    (unsigned long long)ctx, (int32_t)words[2], sizes[0]);
		if (!ctx || call == NULL || call->answered) {
			return EPROTO;
		}
		if (!cdsp_glink_send((struct glink_message){ GLINK_DONE, CDSP_FASTRPC_LOCAL_ID, msg.param2 }, NULL, 0)) {
			return EIO;
		}
		*credit = 0;
		call->result = (int32_t)words[2];
		call->answered = true;
		break;
	}
	case GLINK_INTENT:
		used = cdsp_glink_intents(msg, tail, span);
		if (used <= 0) {
			return used < 0 ? EPROTO : 0;
		}
		break;
	case GLINK_DONE:
	case GLINK_DONE_REUSE: {
		/* Reuse is negotiated off, even if firmware sends DONE_REUSE. */
		bool known = false;
		for (unsigned i = 0; i < 2; i++) {
			struct cdsp_rpc_pending *call = &queue->call[i];
			if (call->ctx && call->tx_intent == msg.param2 && !call->sent) {
				call->sent = true;
				known = true;
				break;
			}
		}
		if (!known && msg.param2 != cdsp_glink.remote_intent_id) {
			return EPROTO;
		}
		break;
	}
	case GLINK_INTENT_REQUEST_ACK:
		if (!msg.param2) {
			return EIO;
		}
		break;
	case GLINK_SIGNALS:
		break;
	default:
		printf("UMI cdsp: FastRPC unexpected GLINK cmd=%u channel=%u arg=%#x\n",
		    msg.command, msg.param1, msg.param2);
		return EPROTO;
	}
	settle();
	smem_poke(descriptor + GLINK_THEIR_TAIL, (tail + used) % CDSP_GLINK_QUEUE_SIZE);
	return 0;
}

static int
cdsp_rpc_send(struct cdsp_rpc_queue *queue, unsigned slot, uint32_t client, uint32_t tid,
    uint32_t handle, uint32_t scalars, uint64_t ctx, uint32_t offset, uint32_t bytes)
{
	struct cdsp_rpc_pending *call = &queue->call[slot];
	if ((call->ctx && !cdsp_rpc_complete(call)) || !cdsp_glink_intents_ready()) {
		return EBUSY;
	}
	uint32_t tx_intent = cdsp_glink.remote_intent_id;
	const struct cdsp_rpc_pending *other = &queue->call[1 - slot];
	if (other->ctx && !other->sent && other->tx_intent == tx_intent) {
		return EPROTO;
	}
	struct {
		uint32_t bytes, left;
		struct fastrpc_msg msg;
	} packet = { sizeof(struct fastrpc_msg), 0, { (int32_t)client, (int32_t)tid, ctx, handle, scalars,
	    CDSP_RPC_REMOTE_ADDR + offset, bytes } };
	if (!cdsp_glink_send((struct glink_message){ GLINK_DATA, CDSP_FASTRPC_LOCAL_ID, tx_intent },
	    (const char *)&packet, sizeof(packet))) {
		return EIO;
	}
	cdsp_glink.remote_intent_size = 0;
	*call = (struct cdsp_rpc_pending){ .ctx = ctx, .tx_intent = tx_intent };
	printf("UMI cdsp: sent FastRPC client=%u tid=%u handle=%u scalars=%#x ctx=%#llx intent=%u\n",
	    client, tid, handle, scalars, (unsigned long long)ctx, tx_intent);
	return 0;
}

/* A page stays owned by the DSP until both completions arrive. */
static int
cdsp_rpc_call(uint32_t client, uint32_t handle, uint32_t scalars, uint64_t ctx, uint32_t rx_intent,
    uint32_t bytes, unsigned timeout_ms)
{
	struct cdsp_rpc_queue queue = { .receive = { rx_intent } };
	int error = cdsp_rpc_send(&queue, 0, client, 1, handle, scalars, ctx, 0, bytes);
	if (error) {
		return error;
	}
	for (unsigned i = 0; i < timeout_ms; i++) {
		error = cdsp_rpc_poll(&queue);
		if (error) {
			return error;
		}
		if (cdsp_rpc_complete(&queue.call[0])) {
			return queue.call[0].result == 0 ? 0 : EIO;
		}
		sleep_ms(1);
	}
	return ETIMEDOUT;
}

static int
cdsp_rpc_reserve(struct cdsp_rpc_queue *queue, uint32_t rx_intent)
{
	uint32_t *credit = queue->receive[0] == 0 ? &queue->receive[0] :
	    queue->receive[1] == 0 ? &queue->receive[1] : NULL;
	if (credit == NULL || !rx_intent || queue->receive[0] == rx_intent || queue->receive[1] == rx_intent) {
		return EBUSY;
	}
	*credit = rx_intent;
	const uint32_t pair[] = { CDSP_FASTRPC_INTENT_SIZE, rx_intent };
	cdsp_glink.remote_intent_size = 0;
	if (!cdsp_glink_send((struct glink_message){ GLINK_INTENT, CDSP_FASTRPC_LOCAL_ID, 1 },
	    (const char *)pair, sizeof(pair)) ||
	    !cdsp_glink_send((struct glink_message){ GLINK_INTENT_REQUEST, CDSP_FASTRPC_LOCAL_ID,
	    CDSP_FASTRPC_INTENT_SIZE }, NULL, 0)) {
		return EIO;
	}
	for (unsigned i = 0; i < 500; i++) {
		int error = cdsp_rpc_poll(queue);
		if (error) {
			return error;
		}
		if (cdsp_glink_intents_ready()) {
			return 0;
		}
		sleep_ms(1);
	}
	return ETIMEDOUT;
}

static int
cdsp_rpc_new_intents(uint32_t rx_intent)
{
	struct cdsp_rpc_queue queue = { 0 };
	return cdsp_rpc_reserve(&queue, rx_intent);
}

static int
cdsp_rpc_guest_cycle(uint8_t *buf)
{
	uint32_t client = 1;
	const uint32_t length = sizeof(client);
	const void *source = &client;

	for (unsigned i = 0; i < 4; i++) {
		uint32_t rx_intent = i + 2;
		uint64_t ctx = (uint64_t)rx_intent << 8;
		bool release = (i & 1) != 0;
		int error = cdsp_rpc_new_intents(rx_intent);
		if (error == 0) {
			memset(buf, 0, CDSP_RPC_PAGE);
			if (fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 1, &length, &source) != CDSP_RPC_PAGE) {
				return EINVAL;
			}
			cdsp_dma_flush((vm_offset_t)buf, CDSP_RPC_PAGE);
			error = cdsp_rpc_call(0, 1, release ? 0x01010000 : 0x00010000, ctx, rx_intent, CDSP_RPC_PAGE, 500);
		}
		printf("UMI cdsp: guest client=%u %s cycle=%u result=%d\n",
		    client, release ? "INIT_RELEASE" : "INIT_ATTACH", 1 + i / 2, error);
		if (error) {
			return error;
		}
	}
	return 0;
}

static uint64_t
cdsp_dma_pa(vm_offset_t va)
{
	uint64_t pa = kvtophys(va);
	return pa < (1ull << 40) && !(pa & (CDSP_RPC_PAGE - 1)) ? pa : 0;
}

static int
cdsp_dma_window(uint32_t bytes, uint32_t executable_offset, uint8_t **data)
{
	unsigned pages = bytes / CDSP_RPC_PAGE;
	unsigned leaves = (pages + 511) / 512;
	vm_size_t tables = (2u + leaves) * CDSP_RPC_PAGE;
	vm_size_t allocation = round_page(tables + bytes);
	if (!pages || bytes % CDSP_RPC_PAGE || leaves > 6 ||
	    executable_offset > bytes || executable_offset % CDSP_RPC_PAGE) {
		return EINVAL;
	}
	if (kmem_alloc(kernel_map, &cdsp_dma.memory, allocation,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return ENOMEM;
	}
	uint64_t *l1 = (void *)cdsp_dma.memory;
	uint64_t *l2 = (void *)(cdsp_dma.memory + CDSP_RPC_PAGE);
	uint64_t root = cdsp_dma_pa((vm_offset_t)l1), next = cdsp_dma_pa((vm_offset_t)l2);
	if (!root || !next) {
		return EFAULT;
	}
	l1[CDSP_RPC_IOVA >> 30] = next | 3;
	*data = (uint8_t *)(cdsp_dma.memory + tables);
	for (unsigned i = 0; i < leaves; i++) {
		uint64_t *l3 = (void *)(cdsp_dma.memory + (2u + i) * CDSP_RPC_PAGE);
		uint64_t leaf = cdsp_dma_pa((vm_offset_t)l3);
		if (!leaf) {
			return EFAULT;
		}
		l2[i] = leaf | 3;
		unsigned count = MIN(512u, pages - 512u * i);
		for (unsigned j = 0; j < count; j++) {
			uint32_t offset = (512u * i + j) * CDSP_RPC_PAGE;
			uint64_t phys = cdsp_dma_pa((vm_offset_t)*data + offset);
			if (!phys) {
				return EFAULT;
			}
			/* Stock INIT_CREATE requests executable backing for the DSP
			 * process heap. The IPC payload and image staging remain XN.
			 */
			uint64_t xn = offset < executable_offset ? (3ull << 53) : 0;
			l3[j] = phys | 3ull | (1ull << 6) | (2ull << 8) | (1ull << 10) | (1ull << 11) | xn;
		}
	}
	cdsp_dma_flush(cdsp_dma.memory, tables + bytes);

	cdsp_dma.smmu = ml_io_map_unmappable(CDSP_SMMU_PA, CDSP_SMMU_BYTES, VM_WIMG_IO);
	if (!cdsp_dma.smmu) {
		return ENXIO;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	bool mapped = cdsp_dma_attach(root);
	if (!mapped) {
		hakios_thyme_cdsp_dma_restore();
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	return mapped ? 0 : EIO;
}

static int cdsp_ext_stock_shell(uint8_t **image, uint32_t *image_size);

static int
cdsp_rpc_user_exchange(uint8_t *buf, uint32_t client, uint32_t handle, uint32_t scalars,
    uint32_t size, uint32_t *next_intent, bool *page_idle)
{
	uint32_t intent = *next_intent;
	cdsp_dma_flush((vm_offset_t)buf, size);
	*page_idle = false;
	int error = cdsp_rpc_new_intents(intent);
	if (!error) {
		error = cdsp_rpc_call(client, handle, scalars, ((uint64_t)intent << 8) | 1, intent, size, 3000);
	}
	if (!error) {
		*page_idle = true;
		*next_intent = intent + 1;
		cdsp_dma_flush((vm_offset_t)buf, size);
	}
	return error;
}

/* Capture output offsets before handing the shared page to the DSP. */
static int
cdsp_rpc_user_open(uint8_t *buf, uint32_t client, uint32_t *next_intent, bool *page_idle,
    const char *name, uint32_t *handle)
{
	const uint32_t error_size = 128;
	const uint32_t name_size = (uint32_t)strlen(name) + 1;
	const uint32_t params[] = { name_size, error_size };
	const uint32_t lengths[] = { sizeof(params), name_size, 2 * sizeof(uint32_t), error_size };
	const void *sources[] = { params, name, NULL, NULL };

	memset(buf, 0, CDSP_RPC_PAGE);
	uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 4, lengths, sources);
	const struct fastrpc_remote_buf *args = (const void *)buf;
	uint32_t *result = (void *)(buf + (args[2].pv - CDSP_RPC_IOVA));
	result[1] = ~0u;
	int error = cdsp_rpc_user_exchange(buf, client, 0, 0x00020200, size, next_intent, page_idle);
	if (error) {
		return error;
	}
	*handle = result[0];
	printf("UMI cdsp: user remotectl_open %s handle=%#x dlret=%#x\n", name, *handle, result[1]);
	return result[1] || !*handle || *handle == ~0u ? ENOENT : 0;
}

static int
cdsp_rpc_user_close(uint8_t *buf, uint32_t client, uint32_t *next_intent, bool *page_idle, uint32_t handle)
{
	const uint32_t error_size = 128;
	const uint32_t params[] = { handle, error_size };
	const uint32_t lengths[] = { sizeof(params), sizeof(uint32_t), error_size };
	const void *sources[] = { params, NULL, NULL };

	memset(buf, 0, CDSP_RPC_PAGE);
	uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 3, lengths, sources);
	const struct fastrpc_remote_buf *args = (const void *)buf;
	uint32_t *result = (void *)(buf + (args[1].pv - CDSP_RPC_IOVA));
	*result = ~0u;
	int error = cdsp_rpc_user_exchange(buf, client, 0, 0x01010200, size, next_intent, page_idle);
	if (error) {
		return error;
	}
	printf("UMI cdsp: user remotectl_close handle=%#x dlret=%#x\n", handle, *result);
	return *result ? EIO : 0;
}

static int
cdsp_rpc_user_module(uint8_t *buf, uint32_t client, uint32_t *next_intent, bool *page_idle)
{
	uint32_t handle;
	int error = cdsp_rpc_user_open(buf, client, next_intent, page_idle, "adsp_current_process", &handle);
	if (error) {
		return error;
	}

	memset(buf, 0, CDSP_RPC_PAGE);
	const uint32_t asid_size = sizeof(uint32_t);
	const void *asid_source = NULL;
	uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 1, &asid_size, &asid_source);
	const struct fastrpc_remote_buf *args = (const void *)buf;
	uint32_t *asid_result = (void *)(buf + (args[0].pv - CDSP_RPC_IOVA));
	*asid_result = ~0u;
	error = cdsp_rpc_user_exchange(buf, client, handle, 0x03000100, size, next_intent, page_idle);
	if (error) {
		return error;
	}
	uint32_t asid = *asid_result;
	printf("UMI cdsp: user module getASID=%#x\n", asid);

	error = cdsp_rpc_user_close(buf, client, next_intent, page_idle, handle);
	return !error && asid == ~0u ? EIO : error;
}

static int
cdsp_rpc_user_listener(uint8_t *buf, uint32_t client, uint32_t *next_intent, bool *page_idle)
{
	memset(buf, 0, CDSP_RPC_PAGE);
	uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 0, NULL, NULL);
	int error = cdsp_rpc_user_exchange(buf, client, 3, 0x03000000, size, next_intent, page_idle);
	printf("UMI cdsp: user adsp_listener_init2 result=%d\n", error);
	if (error) {
		return error;
	}

	uint32_t handle;
	error = cdsp_rpc_user_open(buf, client, next_intent, page_idle, "adsp_default_listener", &handle);
	if (error) {
		return error;
	}

	memset(buf, 0, CDSP_RPC_PAGE);
	error = cdsp_rpc_user_exchange(buf, client, handle, 0, size, next_intent, page_idle);
	printf("UMI cdsp: user adsp_default_listener_register result=%d\n", error);
	if (error) {
		return error;
	}
	return cdsp_rpc_user_close(buf, client, next_intent, page_idle, handle);
}

#define CDSP_LISTENER_OFFSET CDSP_RPC_PAGE
#define CDSP_LISTENER_BYTES  (16u << 10)
#define CDSP_LISTENER_INPUT  2048u
#define CDSP_FILE_CHUNK      4096u

static const char cdsp_module_name[] = "libhakios_cdsp_probe_skel.so";
static const char cdsp_module_uri[] =
    "file:///libhakios_cdsp_probe_skel.so?hakios_cdsp_probe_skel_invoke";

struct cdsp_rpc_reverse {
	struct cdsp_rpc_queue queue;
	uint8_t *buf, *reply, *chunk, *input;
	uint32_t *numbers;
	uint32_t client, intent, context, result, reply_size, requests;
	const uint8_t *file;
	uint32_t file_size, pos, bytes_read;
	bool file_open;
};

static bool
cdsp_rpc_probe_name(const char *name)
{
	if (name == NULL) {
		return false;
	}
	const char *base = strrchr(name, '/');
	return strcmp(base ? base + 1 : name, cdsp_module_name) == 0;
}

/* Only the locally staged probe can be read through this listener. */
static int32_t
cdsp_rpc_reverse_serve(struct cdsp_rpc_reverse *listener, uint32_t handle, uint32_t sc, uint32_t length)
{
	struct fastrpc_io in[5] = { 0 };
	uint32_t lens[2] = { 0 }, result[2] = { 0 }, args[3] = { 0 };
	int count = fastrpc_decode(sc, listener->input, length, in, 5);
	int outputs = fastrpc_out_lens(sc, listener->input, length, lens, 2);
	if (count < 1 || outputs < 0 || in[0].size < sizeof(uint32_t) || (sc & 0xff)) {
		return (int32_t)AEE_EBADPARM;
	}
	memcpy(args, in[0].data, MIN(sizeof(args), in[0].size));
	struct fastrpc_io out[] = { { lens[0], (void *)result }, { lens[1], listener->chunk } };
	uint32_t kind = sc >> 24;
	if (handle == 0 && sc == 0x00020200 && lens[0] == sizeof(result) && lens[1] <= CDSP_FILE_CHUNK) {
		const char *name = fastrpc_string(&in[1]);
		if (name == NULL || strcmp(name, "apps_std") != 0) {
			return ENOENT;
		}
		result[0] = 1;
		memset(listener->chunk, 0, lens[1]);
	} else if (handle == 0 && sc == 0x01010200 && args[0] == 1 &&
	    lens[0] == sizeof(uint32_t) && lens[1] <= CDSP_FILE_CHUNK) {
		memset(listener->chunk, 0, lens[1]);
	} else if (handle == 1 || handle == UINT32_MAX) {
		switch (sc) {
		case 0x00030100: /* fopen */
		case 0x13050100: { /* fopen_with_env */
			unsigned name_idx = kind == 0 ? 1 : 3;
			const char *name = fastrpc_string(&in[name_idx]);
			const char *mode = fastrpc_string(&in[name_idx + 1]);
			printf("UMI cdsp: reverse file open probe=%d\n", cdsp_rpc_probe_name(name));
			if (!cdsp_rpc_probe_name(name) || !listener->file) {
				return ENOENT;
			}
			if (mode == NULL || (strcmp(mode, "r") != 0 && strcmp(mode, "rb") != 0) ||
			    lens[0] != 4 || listener->file_open) {
				return (int32_t)AEE_EBADPARM;
			}
			listener->file_open = true;
			listener->pos = 0;
			result[0] = 1;
			break;
		}
		case 0x04010200: { /* fread */
			if (!listener->file_open || args[0] != 1 || in[0].size < 8 ||
			    lens[0] != sizeof(result) || lens[1] != args[1] || lens[1] > CDSP_FILE_CHUNK) {
				return (int32_t)AEE_EBADPARM;
			}
			uint32_t bytes = MIN(lens[1], listener->file_size - listener->pos);
			memset(listener->chunk, 0, lens[1]);
			memcpy(listener->chunk, listener->file + listener->pos, bytes);
			listener->pos += bytes;
			listener->bytes_read += bytes;
			result[0] = bytes;
			result[1] = listener->pos >= listener->file_size;
			break;
		}
		case 0x09010000: { /* fseek */
			if (!listener->file_open || args[0] != 1 || in[0].size < sizeof(args) || args[2] > 2) {
				return (int32_t)AEE_EBADPARM;
			}
			int64_t base = args[2] == 0 ? 0 : args[2] == 1 ? listener->pos : listener->file_size;
			int64_t pos = base + (int32_t)args[1];
			if (pos < 0 || pos > listener->file_size) {
				return (int32_t)AEE_EBADPARM;
			}
			listener->pos = (uint32_t)pos;
			break;
		}
		case 0x08010100: /* ftell */
		case 0x0a010100: /* flen */
			if (!listener->file_open || args[0] != 1 || lens[0] != (kind == 8 ? 4 : 8)) {
				return (int32_t)AEE_EBADPARM;
			}
			result[0] = kind == 8 ? listener->pos : listener->file_size;
			break;
		case 0x03010000: /* fclose */
			if (!listener->file_open || args[0] != 1) {
				return (int32_t)AEE_EBADPARM;
			}
			listener->file_open = false;
			break;
		default:
			return (int32_t)AEE_EBADPARM;
		}
	} else {
		return (int32_t)AEE_EBADPARM;
	}
	if (outputs) {
		listener->reply_size = fastrpc_encode(out, outputs, listener->reply, CDSP_FILE_CHUNK + 64);
		if (!listener->reply_size) {
			return (int32_t)AEE_EBADPARM;
		}
	}
	return 0;
}

static int
cdsp_rpc_next2(struct cdsp_rpc_reverse *listener)
{
	const struct cdsp_rpc_pending *call = &listener->queue.call[1];
	if (call->ctx && !cdsp_rpc_complete(call)) {
		return EBUSY;
	}
	uint8_t *buf = listener->buf + CDSP_LISTENER_OFFSET;
	const uint64_t base = CDSP_RPC_IOVA + CDSP_LISTENER_OFFSET;
	const uint64_t physical = CDSP_RPC_REMOTE_ADDR + CDSP_LISTENER_OFFSET;
	uint32_t control[] = { listener->context, listener->result, listener->reply_size, CDSP_LISTENER_INPUT };
	const uint32_t lengths[] = { sizeof(control), listener->reply_size, 4 * sizeof(uint32_t), CDSP_LISTENER_INPUT };
	const void *sources[] = { control, listener->reply, NULL, NULL };

	memset(buf, 0, CDSP_LISTENER_BYTES);
	uint32_t bytes = fastrpc_build(buf, base, physical, 4, lengths, sources);
	const struct fastrpc_remote_buf *args = (const void *)buf;
	listener->numbers = (void *)(buf + args[2].pv - base);
	listener->input = buf + args[3].pv - base;
	cdsp_dma_flush((vm_offset_t)buf, bytes);
	uint32_t intent = listener->intent++;
	int error = cdsp_rpc_reserve(&listener->queue, intent);
	if (!error) {
		error = cdsp_rpc_send(&listener->queue, 1, listener->client, 2, 3, 0x04020200,
		    ((uint64_t)intent << 8) | 1, CDSP_LISTENER_OFFSET, bytes);
	}
	return error;
}

static int
cdsp_rpc_external_exchange(struct cdsp_rpc_reverse *listener, uint32_t client, uint32_t handle,
    uint32_t scalars, uint32_t size, bool release)
{
	uint32_t intent = listener->intent++;
	struct cdsp_rpc_queue *queue = &listener->queue;
	cdsp_dma_flush((vm_offset_t)listener->buf, size);
	int error = cdsp_rpc_reserve(queue, intent);
	if (!error) {
		error = cdsp_rpc_send(queue, 0, client, 1, handle, scalars, ((uint64_t)intent << 8) | 1, 0, size);
	}
	if (error) {
		return error;
	}
	uint64_t deadline = now_us() + 5000000;
	do {
		error = cdsp_rpc_poll(queue);
		if (error) {
			return error;
		}
		if (cdsp_rpc_complete(&queue->call[0])) {
			cdsp_dma_flush((vm_offset_t)listener->buf, size);
			return queue->call[0].result == 0 ? 0 : EIO;
		}
		if (!release && cdsp_rpc_complete(&queue->call[1])) {
			uint32_t retval = (uint32_t)queue->call[1].result;
			listener->reply_size = 0;
			if (retval == 0) {
				cdsp_dma_flush((vm_offset_t)listener->buf + CDSP_LISTENER_OFFSET, CDSP_LISTENER_BYTES);
				const uint32_t *numbers = listener->numbers;
				printf("UMI cdsp: reverse ctx=%#x handle=%#x sc=%#x bytes=%u\n",
				    numbers[0], numbers[1], numbers[2], numbers[3]);
				if (!numbers[0] || numbers[3] > CDSP_LISTENER_INPUT || ++listener->requests > 48) {
					return EPROTO;
				}
				listener->context = numbers[0];
				listener->result = (uint32_t)cdsp_rpc_reverse_serve(listener, numbers[1], numbers[2], numbers[3]);
				printf("UMI cdsp: reverse sc=%#x result=%#x reply=%u\n",
				    numbers[2], listener->result, listener->reply_size);
			} else if (retval == 0x80000434u) {
				listener->context = 0;
				listener->result = UINT32_MAX;
				sleep_ms(10);
			} else {
				return EIO;
			}
			error = cdsp_rpc_next2(listener);
			if (error) {
				return error;
			}
		}
		sleep_ms(1);
	} while (now_us() < deadline);
	return ETIMEDOUT;
}

static int
cdsp_rpc_external_run(struct cdsp_rpc_reverse *listener)
{
	uint8_t *buf = listener->buf;
	const uint32_t why_len = 128;
	const uint32_t open[] = { sizeof(cdsp_module_uri), why_len };
	const uint32_t open_lengths[] = { sizeof(open), sizeof(cdsp_module_uri), 2 * sizeof(uint32_t), why_len };
	const void *open_sources[] = { open, cdsp_module_uri, NULL, NULL };
	const struct fastrpc_remote_buf *args = (const void *)buf;

	int error = cdsp_rpc_next2(listener);
	if (error) {
		return error;
	}
	memset(buf, 0, CDSP_RPC_PAGE);
	uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 4, open_lengths, open_sources);
	uint32_t *open_result = (void *)(buf + args[2].pv - CDSP_RPC_IOVA);
	open_result[1] = UINT32_MAX;
	error = cdsp_rpc_external_exchange(listener, listener->client, 0, 0x00020200, size, false);
	if (error) {
		return error;
	}
	uint32_t handle = open_result[0];
	printf("UMI cdsp: external open handle=%#x dlret=%#x callbacks=%u bytes read=%u\n",
	    handle, open_result[1], listener->requests, listener->bytes_read);
	if (open_result[1] || !handle || handle == UINT32_MAX || !listener->bytes_read) {
		return ENOENT;
	}

	uint8_t left[128], right[128];
	for (unsigned i = 0; i < sizeof(left); ++i) {
		left[i] = (uint8_t)(i * 17 + 23);
		right[i] = (uint8_t)(i * 11 + 129);
	}
	const uint32_t lengths[] = { sizeof(left), sizeof(right), sizeof(left) };
	const void *sources[] = { left, right, NULL };
	memset(buf, 0, CDSP_RPC_PAGE);
	size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 3, lengths, sources);
	uint8_t *sum = buf + args[2].pv - CDSP_RPC_IOVA;
	memset(sum, 0xa5, sizeof(left));
	error = cdsp_rpc_external_exchange(listener, listener->client, handle, 0x00020100, size, false);
	if (error) {
		return error;
	}
	unsigned correct = 0;
	for (unsigned i = 0; i < sizeof(left); ++i) {
		correct += sum[i] == (uint8_t)(left[i] + right[i]);
	}
	printf("UMI cdsp: external module vector sum matched %u/%zu bytes\n", correct, sizeof(left));

	memset(buf, 0, CDSP_RPC_PAGE);
	const uint32_t close[] = { handle, why_len };
	const uint32_t close_lengths[] = { sizeof(close), sizeof(uint32_t), why_len };
	const void *close_sources[] = { close, NULL, NULL };
	size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 3, close_lengths, close_sources);
	uint32_t *close_result = (void *)(buf + args[1].pv - CDSP_RPC_IOVA);
	*close_result = UINT32_MAX;
	error = cdsp_rpc_external_exchange(listener, listener->client, 0, 0x01010200, size, false);
	if (error) {
		return error;
	}
	printf("UMI cdsp: external close handle=%#x dlret=%#x\n", handle, *close_result);
	return correct == sizeof(left) && *close_result == 0 ? 0 : EIO;
}

static int
cdsp_rpc_user_external(uint8_t *buf, uint32_t client, uint32_t intent)
{
	uint64_t image_size = 0;
	const uint8_t *file = hakios_image_file("share/cdsp-probe", cdsp_module_name, &image_size, NULL);
	/* ELF32, little-endian, ET_DYN, EM_HEXAGON. */
	static const uint8_t kind[] = { 3, 0, 164, 0 };
	bool valid = file && image_size >= 52 && image_size <= 65536 &&
	    memcmp(file, "\177ELF\001\001", 6) == 0 && memcmp(file + 16, kind, sizeof(kind)) == 0;
	printf("UMI cdsp: staged external module bytes=%u\n", valid ? (uint32_t)image_size : 0);

	struct cdsp_rpc_reverse listener = { .buf = buf, .client = client, .intent = intent, .result = UINT32_MAX };
	int error = ENOENT;
	if (file && !valid) {
		error = ENOEXEC;
	} else if (valid) {
		const uint32_t scratch_size = 2 * CDSP_FILE_CHUNK + 64;
		uint8_t *scratch = kalloc_data(scratch_size, Z_WAITOK | Z_ZERO);
		error = ENOMEM;
		if (scratch != NULL) {
			listener.reply = scratch;
			listener.chunk = scratch + CDSP_FILE_CHUNK + 64;
			listener.file = file;
			listener.file_size = (uint32_t)image_size;
			error = cdsp_rpc_external_run(&listener);
			kfree_data(scratch, scratch_size);
		}
	}
	/* Release requires ownership of the control page. Any pending listener
	 * output has its own DMA pages, which stay mapped through PAS shutdown.
	 */
	const struct cdsp_rpc_pending *control = &listener.queue.call[0];
	if (!control->ctx || cdsp_rpc_complete(control)) {
		memset(buf, 0, CDSP_RPC_PAGE);
		const uint32_t length = sizeof(client);
		const void *source = &client;
		uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 1, &length, &source);
		int release = cdsp_rpc_external_exchange(&listener, 0, 1, 0x01010000, size, true);
		printf("UMI cdsp: external process INIT_RELEASE result=%d\n", release);
		if (!error) {
			error = release;
		}
	}
	return error;
}

static int
cdsp_rpc_create(uint8_t *buf, uint32_t args_size, const uint8_t *image, uint32_t length, uint32_t heap_size,
    unsigned stage)
{
	static const char process[] = "hakios-cdsp";
	const uint32_t client = 2;
	const uint32_t init[] = { client, sizeof(process), length, 1, 0, 0 };
	const struct fastrpc_phy_page heap = { CDSP_RPC_REMOTE_ADDR + args_size, heap_size };
	const uint32_t lengths[] = { sizeof(init), sizeof(process), length, sizeof(heap) };
	const void *sources[] = { init, process, image, &heap };
	uint32_t size = fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 4, lengths, sources);
	if (size > args_size) {
		return EINVAL;
	}
	cdsp_dma_flush((vm_offset_t)buf, size);
	int error = cdsp_rpc_new_intents(2);
	if (error == 0) {
		error = cdsp_rpc_call(0, 1, 0x06040000, 0x201, 2, size, 5000);
	}
	printf("UMI cdsp: user client=%u INIT_CREATE shell=%u heap=%u result=%d\n", client, length, heap_size, error);
	if (error) {
		return error;
	}

	uint32_t next_intent = 3;
	int module_error = 0;
	if (stage >= 11) {
		bool page_idle = true;
		module_error = cdsp_rpc_user_module(buf, client, &next_intent, &page_idle);
		printf("UMI cdsp: user module probe result=%d\n", module_error);
		if (!module_error && stage >= 12) {
			module_error = cdsp_rpc_user_listener(buf, client, &next_intent, &page_idle);
			printf("UMI cdsp: user listener probe result=%d\n", module_error);
		}
		/* An uncompleted RPC may still own the page. PAS shutdown will
		 * stop the DSP before the DMA window is withdrawn.
		 */
		if (!page_idle) {
			return module_error;
		}
	}

	if (!module_error && stage >= 13) {
		return cdsp_rpc_user_external(buf, client, next_intent);
	}

	memset(buf, 0, CDSP_RPC_PAGE);
	const uint32_t release_length = sizeof(client);
	const void *release_arg = &client;
	if (fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 1, &release_length, &release_arg) != CDSP_RPC_PAGE) {
		return EINVAL;
	}
	cdsp_dma_flush((vm_offset_t)buf, CDSP_RPC_PAGE);
	error = cdsp_rpc_new_intents(next_intent);
	if (error == 0) {
		error = cdsp_rpc_call(0, 1, 0x01010000, ((uint64_t)next_intent << 8) | 1,
		    next_intent, CDSP_RPC_PAGE, 2000);
	}
	printf("UMI cdsp: user client=%u INIT_RELEASE result=%d\n", client, error);
	return module_error ? module_error : error;
}

int hakios_thyme_cdsp_capability_probe(unsigned stage);

int
hakios_thyme_cdsp_capability_probe(unsigned stage)
{
	if (cdsp_dma.memory || !cdsp_glink_intents_ready()) {
		return EBUSY;
	}
	uint8_t *image = NULL, *buf;
	uint32_t image_size = 0, args_size = CDSP_RPC_PAGE, heap_size = 0;
	int error;
	if (stage >= 10) {
		error = cdsp_ext_stock_shell(&image, &image_size);
		if (error) {
			return error;
		}
		args_size = (image_size + 2 * CDSP_RPC_PAGE - 1) & ~(CDSP_RPC_PAGE - 1);
		if (stage >= 13) {
			args_size = MAX(args_size, CDSP_LISTENER_OFFSET + CDSP_LISTENER_BYTES);
		}
		const uint32_t mib = 1024 * 1024;
		heap_size = (MAX(3u * mib, 4u * image_size) + mib - 1) & ~(mib - 1);
	}
	error = cdsp_dma_window(args_size + heap_size, args_size, &buf);
	if (error) {
		goto out;
	}
	uint32_t count = 255;
	uint32_t lengths[] = { sizeof(count), count * sizeof(uint32_t) };
	const void *sources[] = { &count, NULL };
	if (fastrpc_build(buf, CDSP_RPC_IOVA, CDSP_RPC_REMOTE_ADDR, 2, lengths, sources) != CDSP_RPC_PAGE) {
		error = EINVAL;
		goto out;
	}
	struct fastrpc_remote_buf *args = (struct fastrpc_remote_buf *)buf;
	uint32_t *output = (uint32_t *)(buf + (args[1].pv - CDSP_RPC_IOVA));
	memset(output, 0xa5, lengths[1]);
	cdsp_dma_flush((vm_offset_t)buf, CDSP_RPC_PAGE);
	error = cdsp_rpc_call(0, 2, 0x00010100, CDSP_RPC_CTX, 1, CDSP_RPC_PAGE, 500);
	if (error) {
		goto out;
	}
	cdsp_dma_flush((vm_offset_t)buf, CDSP_RPC_PAGE);
	unsigned changed = 0;
	for (unsigned n = 0; n < count; n++) {
		changed += output[n] != 0xa5a5a5a5u;
	}
	printf("UMI cdsp: FastRPC capability DMA wrote %u/%u words\n", changed, count);
	if (changed != count) {
		error = EIO;
	} else if (stage == 8) {
		error = cdsp_rpc_guest_cycle(buf);
	} else if (stage >= 10) {
		memset(buf, 0, args_size);
		error = cdsp_rpc_create(buf, args_size, image, image_size, heap_size, stage);
	}
out:
	if (image != NULL) {
		kfree_data(image, image_size);
	}
	return error;
}

/* The stock CDSP userspace is in dsp_a, mounted read-only by Android
 * as /vendor/dsp. Only extent-mapped directories and files are needed.
 */
struct cdsp_ext4 {
	uint64_t size;
	uint32_t blocks, block_size, inode_size, inodes_per_group, inode_count, desc_size;
	uint8_t *scratch;
};

static uint32_t
cdsp_ext32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint16_t
cdsp_ext16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static bool
cdsp_ext_read(const struct cdsp_ext4 *fs, uint64_t off, void *dst, uint32_t len)
{
	return off <= fs->size && len <= fs->size - off &&
	    hakios_ufs_read_partition("dsp_a", off, dst, len, NULL) == 0;
}

static bool
cdsp_ext_mount(struct cdsp_ext4 *fs)
{
	uint8_t sb[352];
	if (hakios_ufs_read_partition("dsp_a", 0, NULL, 0, &fs->size) ||
	    !cdsp_ext_read(fs, 1024, sb, sizeof(sb)) || cdsp_ext16(sb + 56) != 0xef53) {
		return false;
	}
	uint32_t log = cdsp_ext32(sb + 24), features = cdsp_ext32(sb + 96);
	printf("UMI cdsp: dsp_a ext4 block_shift=%u incompat=%#x\n", log, features);
	/* filetype, extents, 64bit, flex_bg, metadata checksum seed.
	 * The partition is used as shipped, with no journal recovery.
	 */
	if (log > 2 || !(features & 0x40) || (features & ~0x22c2u) || cdsp_ext32(sb + 336)) {
		return false;
	}
	fs->block_size = 1024u << log;
	fs->blocks = cdsp_ext32(sb + 4);
	fs->inode_count = cdsp_ext32(sb);
	fs->inodes_per_group = cdsp_ext32(sb + 40);
	fs->inode_size = cdsp_ext16(sb + 88);
	fs->desc_size = (features & 0x80) ? cdsp_ext16(sb + 254) : 32;
	if (!fs->blocks || !fs->inode_count || !fs->inodes_per_group || fs->inode_size < 128 ||
	    fs->inode_size > fs->block_size || fs->block_size % fs->inode_size ||
	    fs->desc_size < ((features & 0x80) ? 64u : 32u) || fs->desc_size > fs->block_size ||
	    fs->block_size % fs->desc_size || cdsp_ext32(sb + 20) != (log == 0) ||
	    (uint64_t)fs->blocks * fs->block_size > fs->size) {
		return false;
	}
	fs->size = (uint64_t)fs->blocks * fs->block_size;
	return true;
}

static bool
cdsp_ext_inode(const struct cdsp_ext4 *fs, uint32_t ino, uint8_t *out)
{
	if (ino == 0 || ino > fs->inode_count) {
		return false;
	}
	uint64_t group = (ino - 1) / fs->inodes_per_group;
	uint64_t desc = (fs->block_size == 1024 ? 2048 : fs->block_size) + group * fs->desc_size;
	uint8_t gd[64];
	if (!cdsp_ext_read(fs, desc, gd, fs->desc_size >= 64 ? 64 : 32)) {
		return false;
	}
	uint32_t table = cdsp_ext32(gd + 8);
	if (!table || table >= fs->blocks || (fs->desc_size >= 64 && cdsp_ext32(gd + 40))) {
		return false;
	}
	uint64_t offset = (uint64_t)table * fs->block_size +
	    (uint64_t)((ino - 1) % fs->inodes_per_group) * fs->inode_size;
	return cdsp_ext_read(fs, offset, out, 128);
}

static bool
cdsp_ext_block(const struct cdsp_ext4 *fs, const uint8_t *inode, uint32_t logical, void *out)
{
	const uint8_t *node = inode + 40;
	uint32_t bytes = 60;
	unsigned depth = cdsp_ext16(node + 6);
	if (!(cdsp_ext32(inode + 32) & 0x80000) || depth > 5) {
		return false;
	}
	for (;;) {
		unsigned count = cdsp_ext16(node + 2);
		if (cdsp_ext16(node) != 0xf30a || cdsp_ext16(node + 6) != depth ||
		    count == 0 || count > (bytes - 12) / 12) {
			return false;
		}
		const uint8_t *entry = node + 12;
		if (logical < cdsp_ext32(entry)) {
			return false;
		}
		for (unsigned i = 1; i < count && cdsp_ext32(entry + 12) <= logical; i++) {
			entry += 12;
		}
		uint32_t physical;
		if (depth != 0) {
			physical = cdsp_ext32(entry + 4);
			if (cdsp_ext16(entry + 8) || physical == 0 || physical >= fs->blocks ||
			    !cdsp_ext_read(fs, (uint64_t)physical * fs->block_size, fs->scratch, fs->block_size)) {
				return false;
			}
			node = fs->scratch;
			bytes = fs->block_size;
			depth--;
		} else {
			physical = cdsp_ext32(entry + 8);
			uint32_t delta = logical - cdsp_ext32(entry), len = cdsp_ext16(entry + 4);
			if (cdsp_ext16(entry + 6) || !physical || physical >= fs->blocks ||
			    len > 0x8000 || delta >= len || delta >= fs->blocks - physical) {
				return false;
			}
			return cdsp_ext_read(fs, (uint64_t)(physical + delta) * fs->block_size, out, fs->block_size);
		}
	}
}

static uint32_t
cdsp_ext_child(const struct cdsp_ext4 *fs, const uint8_t *inode, uint8_t *block, const char *name)
{
	uint32_t size = cdsp_ext32(inode + 4);
	size_t len = name != NULL ? strlen(name) : 0;
	if ((cdsp_ext16(inode) & 0xf000) != 0x4000 || size > 1024 * 1024 ||
	    size % fs->block_size || cdsp_ext32(inode + 108)) {
		return 0;
	}
	for (uint32_t i = 0; i < size / fs->block_size; i++) {
		if (!cdsp_ext_block(fs, inode, i, block)) {
			return 0;
		}
		for (uint32_t off = 0; off + 8 <= fs->block_size; ) {
			const uint8_t *d = block + off;
			uint32_t step = cdsp_ext16(d + 4), ino = cdsp_ext32(d);
			if (step < 8 || (step & 3) || step > fs->block_size - off || d[6] > step - 8) {
				return 0;
			}
			if (ino && name != NULL && d[6] == len && memcmp(d + 8, name, len) == 0) {
				return ino;
			}
			if (ino && name == NULL && d[6] >= 13 && memcmp(d + 8, "fastrpc_shell", 13) == 0) {
				printf("UMI cdsp: dsp_a/cdsp shell candidate %.*s\n", (int)d[6], d + 8);
			}
			off += step;
		}
	}
	return 0;
}

static int
cdsp_ext_stock_shell(uint8_t **image, uint32_t *image_size)
{
	uint8_t inode[128], *payload = NULL;
	uint32_t size = 0;
	uint8_t *bytes = kalloc_data(8192, Z_WAITOK);
	if (!bytes) {
		return ENOMEM;
	}
	struct cdsp_ext4 fs = { .scratch = bytes + 4096 };
	int error = ENOENT;
	if (!cdsp_ext_mount(&fs)) {
		printf("UMI cdsp: dsp_a ext4 geometry unavailable or unsupported\n");
		goto out;
	}
	uint32_t dir = 2;
	if (cdsp_ext_inode(&fs, dir, inode)) {
		dir = cdsp_ext_child(&fs, inode, bytes, "cdsp");
	}
	if (!cdsp_ext_inode(&fs, dir, inode)) {
		printf("UMI cdsp: stock CDSP directory unavailable on dsp_a\n");
		goto out;
	}
	const char *name = "fastrpc_shell_3";
	uint32_t ino = cdsp_ext_child(&fs, inode, bytes, name);
	if (!ino) {
		printf("UMI cdsp: signed shell %s absent from dsp_a/cdsp\n", name);
		(void)cdsp_ext_child(&fs, inode, bytes, NULL);
		goto out;
	}
	if (!cdsp_ext_inode(&fs, ino, inode)) {
		error = EIO;
		goto out;
	}
	size = cdsp_ext32(inode + 4);
	error = EINVAL;
	if ((cdsp_ext16(inode) & 0xf000) != 0x8000 || cdsp_ext32(inode + 108) ||
	    size < 52 || size > 2 * 1024 * 1024) {
		goto out;
	}
	if (image != NULL) {
		payload = kalloc_data(size, Z_WAITOK);
		if (!payload) {
			error = ENOMEM;
			goto out;
		}
	}
	uint64_t fnv = 0xcbf29ce484222325ull;
	for (uint32_t off = 0; off < size; off += fs.block_size) {
		if (!cdsp_ext_block(&fs, inode, off / fs.block_size, bytes)) {
			error = EIO;
			goto out;
		}
		if (off == 0 && (memcmp(bytes, "\177ELF\1\1\1", 7) || cdsp_ext16(bytes + 18) != 164)) {
			goto out;
		}
		uint32_t count = MIN(fs.block_size, size - off);
		if (payload != NULL) {
			memcpy(payload + off, bytes, count);
		}
		for (uint32_t j = 0; j < count; j++) {
			fnv = (fnv ^ bytes[j]) * 0x100000001b3ull;
		}
	}
	printf("UMI cdsp: stock dsp_a/cdsp/%s read bytes=%u ELF32 Hexagon FNV64=%#llx\n",
	    name, size, (unsigned long long)fnv);
	error = 0;
	if (image != NULL) {
		*image = payload;
		*image_size = size;
		payload = NULL;
	}
out:
	if (payload != NULL) {
		kfree_data(payload, size);
	}
	kfree_data(bytes, 8192);
	return error;
}

int hakios_thyme_cdsp_image_probe(void);

int
hakios_thyme_cdsp_image_probe(void)
{
	return cdsp_ext_stock_shell(NULL, NULL);
}

static vm_offset_t fastrpc_smmu_base;
static uint32_t fastrpc_smmu_index, fastrpc_smmu_old_smr, fastrpc_smmu_old_s2cr;
static bool fastrpc_smmu_programmed;

/*
 * Give the SLPI's FastRPC stream a context of its own, bypassing translation: the DSP is trusted
 * firmware, and a first bring-up only needs it to reach a buffer whose physical address the AP
 * puts in fastrpc_msg.addr. The old match register is saved and put back when the DSP stops.
 */
static bool
fastrpc_smmu_bypass(void)
{
	vm_offset_t smmu = ml_io_map(0x15000000, 0x100000);
	uint32_t scr0, idr0, idr1, matches, wide, n = 0, smr = 0, s2cr = 0;
	bool used = true;

	if (smmu == 0) {
		printf("slpi: fastrpc: the apps SMMU cannot be mapped for the bypass\n");
		return false;
	}
	scr0 = rd(smmu + 0x000);
	idr0 = rd(smmu + 0x020);
	idr1 = rd(smmu + 0x024);
	matches = idr0 & 0xff;
	wide = (scr0 & 1u << 3) != 0;
	lck_mtx_lock(&hakios_smmu_lock);
	for (n = 0; n < matches && 0x800 + 4 * n < 0xc00; n++) {
		smr = rd(smmu + 0x800 + 4 * n);
		s2cr = rd(smmu + 0xc00 + 4 * n);
		used = wide ? (s2cr & 1u << 10) != 0 : (smr >> 31) != 0;
		if (!used) {
			break;
		}
	}
	if (!(!used && n < matches && 0x800 + 4 * n < 0xc00)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		printf("slpi: fastrpc: no free match register for the SLPI's 0x541\n");
		return false;
	}
	fastrpc_smmu_old_smr = smr;
	fastrpc_smmu_old_s2cr = s2cr;
	if (wide) {
		wr(smmu + 0x800 + 4 * n, 0x541);
		wr(smmu + 0xc00 + 4 * n, (1u << 10) | (1u << 16));
	} else {
		wr(smmu + 0x800 + 4 * n, (1u << 31) | 0x541);
		wr(smmu + 0xc00 + 4 * n, 1u << 16);
	}
	settle();
	smr = rd(smmu + 0x800 + 4 * n);
	s2cr = rd(smmu + 0xc00 + 4 * n);
	printf("slpi: fastrpc: SMR %u for 0x541: smr %#x s2cr %#x (bypass); old %#x/%#x\n", n, smr, s2cr,
	    fastrpc_smmu_old_smr, fastrpc_smmu_old_s2cr);
	fastrpc_smmu_base = smmu;
	fastrpc_smmu_index = n;
	fastrpc_smmu_programmed = ((s2cr >> 16 & 3) == 1) && (wide ? (s2cr & 1u << 10) != 0 : (smr >> 31) != 0);
	lck_mtx_unlock(&hakios_smmu_lock);
	return fastrpc_smmu_programmed;
}

static void
fastrpc_smmu_restore(void)
{
	if (!fastrpc_smmu_programmed) {
		return;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	wr(fastrpc_smmu_base + 0x800 + 4 * fastrpc_smmu_index, fastrpc_smmu_old_smr);
	wr(fastrpc_smmu_base + 0xc00 + 4 * fastrpc_smmu_index, fastrpc_smmu_old_s2cr);
	settle();
	lck_mtx_unlock(&hakios_smmu_lock);
	printf("slpi: fastrpc: SMR %u put back to %#x/%#x\n", fastrpc_smmu_index, fastrpc_smmu_old_smr,
	    fastrpc_smmu_old_s2cr);
	fastrpc_smmu_programmed = false;
}

/* ---- APR: the sensor services' protocol, on the channel apr_audio_svc ------------------------------------- */

/*
 * What Android's audio drivers say to the DSP's sensor services (Linux: drivers/soc/qcom/apr.c,
 * include/linux/soc/qcom/apr.h; Android's q6core.c): a packet of a header of eight words -- a
 * word of kind, header length and version and the packet's length, who it is from and to (a
 * service, a domain, a port each: we are domain 5, the DSP 4), a token the answer carries back,
 * an opcode -- and what the opcode takes. The DSP's core service (3) answers whether the audio
 * services are up (AVCS_CMD_SLPI_EVENT_GET_STATE, which Android asks again and again after the DSP
 * has started, until the answer is 1) and which services it has and in which versions.
 */
#define APR_DOMAIN_SLPI                 4
#define APR_DOMAIN_APPS                 5
#define APR_SVC_SLPI_CORE               3
#define APR_MSG_TYPE_SEQ_CMD            2
#define APR_HDR_FIELD(type, bytes)      ((uint16_t)((type) << 8 | ((bytes) / 4) << 4))      /* version 0 */
#define APR_BASIC_RSP_RESULT            0x000110e8u
#define AVCS_GET_VERSIONS               0x00012905u
#define AVCS_GET_VERSIONS_RSP           0x00012906u
#define AVCS_CMD_SLPI_EVENT_GET_STATE   0x0001290cu
#define AVCS_CMDRSP_SLPI_EVENT_GET_STATE 0x0001290du

struct apr_header {
	uint16_t field, size;
	uint8_t from_service, from_domain;
	uint16_t from_port;
	uint8_t to_service, to_domain;
	uint16_t to_port;
	uint32_t token, opcode;
};

static struct {
	uint32_t opcode, token, length;
	uint32_t words[64];
	volatile bool there;
} apr_answer;
static uint32_t apr_in, apr_out, apr_next_token = 1;
static bool audio_up;                   /* the core service has said that the sensor services are up (step 11) */
static uint32_t apr_waited_for;         /* the token a question waits for the answer to; 0: none */
static hakios_apr_events_t apr_events; /* the sound's (hakios.sound.c): what nobody waits for */
static hakios_apr_events_t apr_events_second;  /* the microphones' (hakios.mic.c) */
static LCK_MTX_DECLARE(apr_lock, &slpi_lock_group);     /* one question at a time */

/* A packet from the DSP's sensor services. From the link's thread. */
static void
apr_input(const uint8_t *data, uint32_t length)
{
	struct apr_header header;
	uint32_t header_length, payload;

	if (length < sizeof(header)) {
		printf("slpi: apr: %u bytes, no APR packet\n", length);
		return;
	}
	memcpy(&header, data, sizeof(header));
	header_length = ((header.field >> 4) & 0xf) * 4;
	if (header_length < sizeof(header) || header_length > length) {
		printf("slpi: apr: a header of %u bytes in a packet of %u: dropped\n", header_length, length);
		return;
	}
	/*
	 * The packet's own size is the DSP's word: below the header it would make the payload wrap to about 4 GB, and the copies
	 * below would then read 256 bytes from beyond this packet. Such a packet is dropped.
	 */
	if ((header.size < length ? header.size : length) < header_length) {
		printf("slpi: apr: a packet of %u bytes with a header of %u: dropped\n", header.size < length ? header.size : length,
		    header_length);
		return;
	}
	payload = (header.size < length ? header.size : length) - header_length;
	apr_in++;
	if (header.token != apr_waited_for || apr_waited_for == 0) {
		hakios_apr_events_t events = apr_events;
		uint32_t words[64];

		bzero(words, sizeof(words));
		memcpy(words, data + header_length, payload < sizeof(words) ? payload : sizeof(words));
		if (events != NULL && events(header.from_service, header.from_port, header.opcode, header.token, words,
		    payload < sizeof(words) ? payload : sizeof(words))) {
			return;
		}
		events = apr_events_second;
		if (events != NULL && events(header.from_service, header.from_port, header.opcode, header.token, words,
		    payload < sizeof(words) ? payload : sizeof(words))) {
			return;
		}
	}
	if (apr_in <= 40) {
		uint32_t w[4] = { 0, 0, 0, 0 };

		memcpy(w, data + header_length, payload < sizeof(w) ? payload : sizeof(w));
		printf("slpi: apr: < from service %u of domain %u (port %u) to %u of %u (port %u): opcode %#x, token %u, %u bytes: %#x %#x "
		    "%#x %#x\n", header.from_service, header.from_domain, header.from_port, header.to_service, header.to_domain,
		    header.to_port, header.opcode, header.token, payload, w[0], w[1], w[2], w[3]);
	}
	bzero(apr_answer.words, sizeof(apr_answer.words));
	memcpy(apr_answer.words, data + header_length, payload < sizeof(apr_answer.words) ? payload : sizeof(apr_answer.words));
	apr_answer.length = payload;
	apr_answer.opcode = header.opcode;
	apr_answer.token = header.token;
	/* (released: the thread that waits must not see "there" before the words and the token above, as with battmgr's answers) */
	os_atomic_store(&apr_answer.there, true, release);
}

/*
 * A command to one of the DSP's services (and its answer waited for, with ms): true when it was
 * sent and, if waited for, answered; the answer is in apr_answer and, if asked for, in *answer.
 * The port is the service's own numbering of what the command is for (ASM: session << 8 | stream).
 */
bool
hakios_slpi_apr(uint8_t service, uint16_t port, uint32_t token, uint32_t opcode, const void *payload, uint32_t length,
    uint32_t ms, struct hakios_apr_answer *answer)
{
	uint8_t packet[sizeof(struct apr_header) + 256];
	struct apr_header *header = (struct apr_header *)packet;
	bool answered = false;
	int error;

	if (length > sizeof(packet) - sizeof(*header) || !glink.channel[CHANNEL_APR].open) {
		return false;
	}
	bzero(packet, sizeof(packet));
	header->field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD, sizeof(*header));
	header->size = (uint16_t)(sizeof(*header) + length);
	header->from_service = service;
	header->from_domain = APR_DOMAIN_APPS;
	header->from_port = port;
	header->to_service = service;
	header->to_domain = APR_DOMAIN_SLPI;
	header->to_port = port;
	header->opcode = opcode;
	if (length != 0) {
		memcpy(packet + sizeof(*header), payload, length);
	}
	if (ms == 0) {
		/* (sent and not waited for: what comes back is the events' handler's) */
		header->token = token;
		error = glink_send(&glink.channel[CHANNEL_APR], packet, (uint32_t)sizeof(*header) + length);
		apr_out += error == 0;
		return error == 0;
	}
	lck_mtx_lock(&apr_lock);
	if (token == 0) {
		token = apr_next_token++;
		if (apr_next_token >= 0x01000000u) {
			apr_next_token = 1;
		}
	}
	header->token = token;
	apr_answer.there = false;
	apr_waited_for = token;
	error = glink_send(&glink.channel[CHANNEL_APR], packet, (uint32_t)sizeof(*header) + length);
	if (error != 0) {
		printf("slpi: apr: > opcode %#x to service %u: NOT SENT (%d)\n", opcode, service, error);
	} else {
		apr_out++;
		for (uint32_t waited = 0; waited < ms && !answered; waited++) {
			if (os_atomic_load(&apr_answer.there, acquire) && apr_answer.token == token) {
				answered = true;
				if (answer != NULL) {
					answer->opcode = apr_answer.opcode;
					answer->token = apr_answer.token;
					answer->length = apr_answer.length;
					memcpy(answer->words, apr_answer.words, sizeof(answer->words));
				}
				break;
			}
			sleep_ms(1);
		}
	}
	apr_waited_for = 0;
	lck_mtx_unlock(&apr_lock);
	return answered;
}

void
hakios_slpi_apr_events(hakios_apr_events_t handler)
{
	apr_events = handler;
}

void
hakios_slpi_apr_events_second(hakios_apr_events_t handler)
{
	apr_events_second = handler;
}

/* A command to one of the DSP's services, and its answer waited for: true, and the answer in apr_answer, if it came. */
static bool
apr_ask(uint8_t service, uint32_t opcode, const void *payload, uint32_t length, uint32_t ms)
{
	return hakios_slpi_apr(service, 0, 0, opcode, payload, length, ms, NULL);
}

/* ---- the battery manager, on the channel PMIC_RTR_SLPI_APPS ------------------------------------------ */

/*
 * On this SoC the sensor DSP also runs the battery's and the charger's management -- the fuel gauge,
 * the charging -- and the operating system only asks it how things are: Android's
 * qti_battery_charger.c, Linux's qcom_battmgr.c over pmic_glink.c, on the channel PMIC_RTR_SLPI_APPS
 * that the DSP opens. A message is a header (owner 32778, the battery manager; type 1, request and
 * answer, or 2, a notice; an opcode) and its words; a property is asked for with opcode 0x30 (the
 * battery's) or 0x32 (the USB port's), the battery's number (0), the property's number and a word
 * that a get does not use, and is answered with the property's number, its value and a result (0:
 * good). Only gets are sent from here: nothing is set, no limit, no current, no notice asked for.
 * With slpi=1 (battmgr=0: not) it is asked every BATTMGR_SECONDS while the DSP runs, and what it says
 * goes to drivers/power/hakios.battery.c (hakios_battery_report()), and from there to the power source
 * that iOS reads (drivers/power/hakios.battery.cpp). battmgr=2: every property once, for the log.
 * Units: capacity in hundredths of a percent, voltage in uV, current in uA (more than 0 while the
 * battery takes charge), the temperature in hundredths of a degree, charges in uAh.
 * The properties' numbers are this phone's firmware's, read with battmgr=2 and checked against what
 * Android shows at the same moment (dumpsys battery, /sys/class/power_supply/battery): up to 9 they
 * are those of Linux's qcom_battmgr.c (sm8350), from there on one more property comes before the
 * temperature, so the temperature is 13, not 12, and the charge counter, the cycles, the designed and
 * the learnt full charge are 15 to 18.
 */
#define BATTMGR_OWNER           32778
#define BATTMGR_REQUEST         1
#define BATTMGR_NOTICE          2
#define BATTMGR_BATTERY_GET     0x30
#define BATTMGR_USB_GET         0x32
#define BATT_STATUS             0               /* Linux's POWER_SUPPLY_STATUS_*: 1 charging, 2 discharging, 3 not charging, 4 full */
#define BATT_HEALTH             1
#define BATT_PRESENT            2
#define BATT_CAPACITY           4
#define BATT_VOLT_NOW           7
#define BATT_CURR_NOW           9
#define BATT_TEMP               13              /* hundredths of a degree: 3900 when Android says 39.0 */
#define BATT_CHG_COUNTER        15              /* the charge in the battery now, uAh */
#define BATT_CYCLE_COUNT        16
#define BATT_CHG_FULL_DESIGN    17              /* 5000000 uAh */
#define BATT_CHG_FULL           18              /* the full charge as the fuel gauge has learnt it, uAh */
#define USB_VOLT_NOW            1               /* uV */
#define USB_CURR_NOW            3               /* uA, what the port gives */
#define USB_TYPE                6               /* Linux's POWER_SUPPLY_USB_TYPE_*: 1 here, a computer's port */
#define USB_ONLINE              0
#define BATTMGR_SECONDS         10

struct battmgr_message {
	uint32_t owner, type, opcode;
	uint32_t words[3];                      /* asked: battery, property, value; answered: property, value, result */
};

static struct {
	volatile uint32_t answers, notices;
	uint32_t opcode, property, value, result, length;
	bool wanted;
	volatile bool runs;
} battmgr;

static void
battmgr_input(const uint8_t *data, uint32_t length)
{
	struct battmgr_message m;

	bzero(&m, sizeof(m));
	memcpy(&m, data, length < sizeof(m) ? length : sizeof(m));
	if (m.owner != BATTMGR_OWNER || length < 12) {
		printf("slpi: battmgr: < %u bytes of owner %u, type %u, opcode %#x: not the battery manager's\n", length, m.owner,
		    m.type, m.opcode);
		return;
	}
	if (m.type == BATTMGR_NOTICE) {
		if (battmgr.notices++ < 8) {
			tell("slpi: battmgr: < a notice, opcode %#x, %u bytes (%#x %#x %#x)\n", m.opcode, length, m.words[0], m.words[1],
			    m.words[2]);
		}
		return;
	}
	battmgr.opcode = m.opcode;
	battmgr.property = m.words[0];
	battmgr.value = m.words[1];
	battmgr.result = m.words[2];
	battmgr.length = length;
	os_atomic_inc(&battmgr.answers, release);
}

/* One property asked for and its answer waited for (a second at most); one thread asks at a time (battmgr_thread). */
static bool
battmgr_get(uint32_t opcode, uint32_t property, uint32_t *value)
{
	struct battmgr_message q = { BATTMGR_OWNER, BATTMGR_REQUEST, opcode, { 0, property, 0 } };
	uint32_t before = os_atomic_load(&battmgr.answers, acquire);

	if (glink_send(&glink.channel[CHANNEL_PMIC], &q, sizeof(q)) != 0) {
		return false;
	}
	for (unsigned ms = 0; ms < 1000; ms++) {
		if (os_atomic_load(&battmgr.answers, acquire) != before) {
			if (battmgr.opcode != opcode || battmgr.property != property || battmgr.length < sizeof(struct battmgr_message)) {
				before = battmgr.answers;       /* (somebody else's answer: wait on) */
				continue;
			}
			if (battmgr.result != 0) {
				return false;
			}
			*value = battmgr.value;
			return true;
		}
		sleep_ms(1);
	}
	return false;
}

static void
battmgr_thread(__unused void *parameter, __unused wait_result_t result)
{
	battmgr.runs = true;
	for (unsigned ms = 0; ms < 15000 && battmgr.wanted && !glink.channel[CHANNEL_PMIC].open; ms += 10) {
		sleep_ms(10);
	}
	if (!glink.channel[CHANNEL_PMIC].open) {
		tell("slpi: battmgr: the DSP has not opened PMIC_RTR_SLPI_APPS: nothing is asked\n");
		battmgr.runs = false;
		thread_terminate(current_thread());
	}
	{
		/* boot-arg battmgr=2: every property once, for the log (which number is which on this phone's firmware) */
		uint32_t mode = 1;

		PE_parse_boot_argn("battmgr", &mode, sizeof(mode));
		for (uint32_t p = 0; mode == 2 && p < 32; p++) {
			uint32_t v = 0;
			bool ok = battmgr_get(BATTMGR_BATTERY_GET, p, &v);

			tell("slpi: battmgr: battery property %u: %s %u (%d)\n", p, ok ? "" : "NO ANSWER", v, (int)v);
		}
		for (uint32_t p = 0; mode == 2 && p < 12; p++) {
			uint32_t v = 0;
			bool ok = battmgr_get(BATTMGR_USB_GET, p, &v);

			tell("slpi: battmgr: USB property %u: %s %u (%d)\n", p, ok ? "" : "NO ANSWER", v, (int)v);
		}
	}
	for (unsigned round = 0; battmgr.wanted && glink.up && glink.channel[CHANNEL_PMIC].open; round++) {
		struct hakios_battery_state b = { .size = sizeof(b) };
		uint32_t capacity = 0, status = 0, present = 0, volt = 0, curr = 0, temp = 0, usb = 0;
		uint32_t usb_type = 0, usb_volt = 0, usb_curr = 0, charge = 0;
		static uint32_t full, design, cycles;
		bool good = battmgr_get(BATTMGR_BATTERY_GET, BATT_CAPACITY, &capacity) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_STATUS, &status) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_PRESENT, &present) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_VOLT_NOW, &volt) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_CURR_NOW, &curr) &&
		    battmgr_get(BATTMGR_BATTERY_GET, BATT_TEMP, &temp) &&
		    battmgr_get(BATTMGR_USB_GET, USB_ONLINE, &usb);

		if (good) {
			/* (what may be missing without harm, and the capacities and the cycles only now and then: they hardly change) */
			(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CHG_COUNTER, &charge);
			if (usb) {
				(void)battmgr_get(BATTMGR_USB_GET, USB_TYPE, &usb_type);
				(void)battmgr_get(BATTMGR_USB_GET, USB_VOLT_NOW, &usb_volt);
				(void)battmgr_get(BATTMGR_USB_GET, USB_CURR_NOW, &usb_curr);
			}
			if (round % 30 == 0 || full == 0) {
				(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CHG_FULL, &full);
				(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CHG_FULL_DESIGN, &design);
				(void)battmgr_get(BATTMGR_BATTERY_GET, BATT_CYCLE_COUNT, &cycles);
			}
			b.percent_hundredths = (int32_t)capacity;
			b.voltage_uv = (int32_t)volt;
			b.current_ua = (int32_t)curr;
			b.temperature_hundredths = (int32_t)temp;
			b.present = present != 0;
			b.external = usb != 0;
			b.status = (int32_t)status;
			b.charge_uah = (int32_t)charge;
			b.full_uah = (int32_t)full;
			b.design_uah = (int32_t)design;
			b.cycles = (int32_t)cycles;
			b.usb_type = (int32_t)usb_type;
			b.usb_voltage_uv = (int32_t)usb_volt;
			b.usb_current_ua = (int32_t)usb_curr;
			hakios_battery_report(&b);
		}
		if (round < 3 || round % 6 == 0 || !good) {
			tell("slpi: battmgr: %s capacity %u (hundredths of a percent), status %u, present %u, %d uV, %d uA, temperature %d "
			    "(hundredths of a degree), charge %u uAh, USB online %u (type %u, %u uV, %u uA)\n",
			    good ? "the DSP says:" : "NO ANSWER to all of", capacity, status, present, (int)volt, (int)curr, (int)temp,
			    charge, usb, usb_type, usb_volt, usb_curr);
			if (round % 30 == 0 && good) {
				tell("slpi: battmgr: full charge %u uAh, as designed %u uAh, %u cycles\n", full, design, cycles);
			}
		}
		for (unsigned ms = 0; ms < BATTMGR_SECONDS * 1000 && battmgr.wanted && glink.up; ms += 50) {
			sleep_ms(50);
		}
	}
	battmgr.runs = false;
	thread_terminate(current_thread());
}

static void
battmgr_start(void)
{
	thread_t thread;

	uint32_t wanted = 1;            /* (on with slpi=1 unless battmgr=0) */

	PE_parse_boot_argn("battmgr", &wanted, sizeof(wanted));
	if (wanted == 0 || battmgr.runs) {
		return;
	}
	if (option("battery")) {
		/* (the loader's way, through Qualcomm's UEFI charger drivers: one way to the battery at a time) */
		tell("slpi: battmgr: not with battery=1: the battery is asked about the loader's way\n");
		return;
	}
	battmgr.wanted = true;
	if (kernel_thread_start(battmgr_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

static void
battmgr_stop(void)
{
	battmgr.wanted = false;
	for (unsigned ms = 0; ms < 2000 && battmgr.runs; ms++) {
		sleep_ms(1);
	}
}

/* ---- the link's thread ----------------------------------------------------------------------------- */

static uint32_t diag_packets;
/* Counted for the teardown summary: the boot log keeps its first 256 KB
 * and its last 1 MB, and the DIAG lines fall between them in a long run. */
static uint32_t diag_asks;
static uint8_t diag_first[32];
static uint32_t diag_first_len;

/* Whatever the DSP's diag router sends on "DIAG": hex and text, the first handful of packets only. */
static void
diag_input(const uint8_t *data, uint32_t length)
{
	if (diag_packets == 0 && length != 0) {
		diag_first_len = length < sizeof(diag_first) ? length : sizeof(diag_first);
		memcpy(diag_first, data, diag_first_len);
	}
	if (diag_packets >= 60) {
		return;
	}
	diag_packets++;
	printf("slpi: diag: %u bytes:", length);
	for (uint32_t i = 0; i < length && i < 64; i++) {
		printf(" %02x", data[i]);
	}
	printf(" |");
	for (uint32_t i = 0; i < length && i < 64; i++) {
		uint8_t c = data[i];

		printf("%c", c >= 0x20 && c < 0x7f ? c : '.');
	}
	printf("|\n");
}

/* ---- asking the DSP's diag router for the sensor framework's own log ----------------- */

/*
 * "DIAG" is open both ways and the DSP has never sent a byte on it: its router forwards
 * the DSP's logs only for the equipment IDs a client has asked for, and the ask is the
 * control message diagchar sends to a peripheral, whose layout is the msm kernels':
 * struct diag_ctrl_log_mask (diagfwd_cntl.h) with LOG_MASK_CTRL_HEADER_LEN 11 and
 * DIAG_CTRL_MASK_VALID 3 (diag_masks.h):
 *
 *   u32 pkt_id = 9 (DIAG_CTRL_MSG_EQUIP_LOG_MASK)
 *   u32 len    = 11 + mask size (what follows these eight bytes)
 *   u8  stream_id = 1
 *   u8  status    = 3 (a valid mask)
 *   u8  equip_id  = 0, then 1
 *   u32 num_items = the equipment's last log code (0x0, then 0x1DB2)
 *   u32 log_mask_size = (last code + 1 + 7) / 8, so 1 byte and then 951
 *   ...mask, one bit a log code, all 0xFF (every log of the range)
 *
 * The DSP's own strings for this path are in the firmware ("Assertion equip_id <=
 * LOG_EQUIP_ID_MAX", "diag_ctrl_update_log_mask: update log mask - mask_len ... stream_id
 * ... status ... equip_id ...", "Invalid stream_id %d"), so this is the message it parses.
 * Before each mask goes the TX-mode message diagchar sends first (struct
 * diag_ctrl_peripheral_tx_mode, pkt_id 17: version 1, stream_id, tx_mode 0 =
 * DIAG_BUFFERING_MODE_STREAMING), since a router in buffering mode would hold the logs
 * back.  Both are sent again every few seconds -- a protection domain that restarts comes
 * back without either -- with stream 1 and 0 and equipment 0 and 1 in turn, because the
 * firmware says "Invalid stream_id" exists and this router's valid one is not known.
 * Every packet the router sends back is printed by diag_input().  Boot-arg diag_mask=1
 * (default 0: nothing is sent).
 */
static uint32_t diag_mask_ask;
static uint32_t diag_mask_tries;
static uint64_t diag_asked_at;
#define DIAG_ASK_MS     5000                    /* re-asserted: a PD restart forgets the mask */
#define DIAG_LOG_MASK_HEADER 19                 /* pkt_id..log_mask_size, packed */
/* Each equipment's last log code (the msm kernels' include/linux/diagchar.h, log_code_last_tbl):
 * a mask must name the last code it covers, and equipment 1 -- the one the sensor framework
 * logs on -- goes to 0x1DB2, so 64 bytes of mask would leave its logs above 511 disabled. */
static const struct {
	uint32_t id, last_code;
} diag_equips[] = {
	{ 0, 0x0 },
	{ 1, 0x1db2 },
};

static void
diag_store32(uint8_t *at, uint32_t value)
{
	memcpy(at, &value, sizeof(value));
}

static void
diag_ask_mask(void)
{
	uint8_t tx_mode[14];                            /* pkt_id..tx_mode, packed */
	static uint8_t ask[DIAG_LOG_MASK_HEADER + (0x1db2 + 1 + 7) / 8];
	uint32_t stream = (diag_mask_tries & 1) != 0 ? 0 : 1;
	uint32_t which = ((diag_mask_tries >> 1) % (sizeof(diag_equips) / sizeof(diag_equips[0])));
	uint32_t equip = diag_equips[which].id;
	uint32_t size = (diag_equips[which].last_code + 1 + 7) / 8;
	uint32_t length = DIAG_LOG_MASK_HEADER + size;

	bzero(tx_mode, sizeof(tx_mode));
	diag_store32(tx_mode + 0, 17);                  /* DIAG_CTRL_MSG_CONFIG_PERIPHERAL_TX_MODE */
	diag_store32(tx_mode + 4, 6);                   /* version, stream_id and tx_mode follow */
	diag_store32(tx_mode + 8, 1);                   /* version 1 */
	tx_mode[12] = (uint8_t)stream;
	tx_mode[13] = 0;                                /* DIAG_BUFFERING_MODE_STREAMING */
	if (glink_send(&glink.channel[CHANNEL_DIAG], tx_mode, sizeof(tx_mode)) != 0) {
		printf("slpi: diag: the channel did not take the TX-mode ask (stream %u)\n", stream);
	}

	bzero(ask, length);
	diag_store32(ask + 0, 9);                       /* DIAG_CTRL_MSG_EQUIP_LOG_MASK */
	diag_store32(ask + 4, 11 + size);               /* LOG_MASK_CTRL_HEADER_LEN + mask */
	ask[8] = (uint8_t)stream;
	ask[9] = 3;                                     /* DIAG_CTRL_MASK_VALID */
	ask[10] = (uint8_t)equip;
	diag_store32(ask + 11, diag_equips[which].last_code); /* num_items: the last log code */
	diag_store32(ask + 15, size);                   /* log_mask_size */
	memset(ask + DIAG_LOG_MASK_HEADER, 0xff, size); /* every log of the range */
	if (glink_send(&glink.channel[CHANNEL_DIAG], ask, length) != 0) {
		printf("slpi: diag: the channel did not take the log mask ask (equipment %u, stream %u)\n", equip,
		    stream);
	} else {
		printf("slpi: diag: asked for logs 0..%u of equipment %u on stream %u (%u bytes)\n",
		    diag_equips[which].last_code, equip, stream, length);
	}
	diag_mask_tries++;
	diag_asks++;
	diag_asked_at = now_us();
}

static void
link_thread(__unused void *parameter, __unused wait_result_t result)
{
	struct smp2p words, last;
	struct glink_packet *packet;
	bool gave_up = false;

	bzero(&last, sizeof(last));
	dsp_words(&last);
	while (link_wanted) {
		sleep_us(fastrpc_early && fastrpc_registered_us == 0 ? 200 : 1000);
		doorbells();
		if (dsp_words(&words) && memcmp(&words, &last, sizeof(words)) != 0) {
			last = words;
			dsp_listen(&words);
			if ((dsp_state(&words) & DSP_FATAL) && !gave_up) {
				gave_up = true;
				printf("slpi: link: THE SENSOR DSP SAYS IT HAS GIVEN UP (\"slave-kernel\" = %#x)\n", dsp_state(&words));
				show_crash_reason();
			}
		}
		for (;;) {
			unsigned from = CHANNELS;

			lck_mtx_lock(&glink_lock);
			glink_pump();
			packet = NULL;
			for (unsigned c = 0; c < CHANNELS && packet == NULL; c++) {
				struct glink_channel *channel = &glink.channel[c];

				if ((packet = channel->first) != NULL) {
					channel->first = packet->next;
					channel->last = channel->first == NULL ? NULL : channel->last;
					from = c;
				}
			}
			lck_mtx_unlock(&glink_lock);
			if (packet == NULL) {
				break;
			}
			if (from == CHANNEL_QRTR) {
				qrtr_input(packet->data, packet->length);
			} else if (from == CHANNEL_PMIC) {
				battmgr_input(packet->data, packet->length);
			} else if (from == CHANNEL_FASTRPC) {
				fastrpc_input(packet->data, packet->length);
			} else if (from == CHANNEL_DIAG) {
				diag_input(packet->data, packet->length);
			} else {
				apr_input(packet->data, packet->length);
			}
			kfree_data(packet, sizeof(*packet) + packet->length);
		}
		if (diag_mask_ask != 0 && glink.channel[CHANNEL_DIAG].open &&
		    (diag_mask_tries == 0 || now_us() - diag_asked_at >= (uint64_t)DIAG_ASK_MS * 1000)) {
			diag_ask_mask();
		}
	}
	link_runs = false;
	thread_terminate(current_thread());
}

static void
link_stop(void)
{
	struct glink_packet *packet;

	fastrpc_listener_wanted = false;
	if (link_runs) {
		link_wanted = false;
		for (unsigned ms = 0; ms < 2000 && link_runs; ms++) {
			sleep_ms(1);
		}
		printf("slpi: link: %s; GLINK said %u and heard %u messages, QRTR sent %u and received %u datagrams, APR %u and %u "
		    "packets; its doorbells heard: GLINK %u, SMP2P %u\n", link_runs ? "THE THREAD DOES NOT END" : "down", glink.said,
		    glink.heard, qrtr_out, qrtr_in, apr_out, apr_in, doorbell.glink, doorbell.smp2p);
		printf("slpi: diag: %u asks, %u replies, the channel was %s; glink agreed %d, DIAG asked %d ack %d theirs %u; "
		    "sent ver %u vack %u open %u oack %u, heard ver %u vack %u open %u oack %u; the DSP opened \"%s\" "
		    "\"%s\" \"%s\" \"%s\"", diag_asks, diag_packets,
		    glink.channel[CHANNEL_DIAG].open ? "open" : "closed", glink.agreed,
		    glink.channel[CHANNEL_DIAG].asked, glink.channel[CHANNEL_DIAG].acknowledged,
		    glink.channel[CHANNEL_DIAG].theirs, glink.sent[GLINK_VERSION], glink.sent[GLINK_VERSION_ACK],
		    glink.sent[GLINK_OPEN], glink.sent[GLINK_OPEN_ACK], glink.seen[GLINK_VERSION],
		    glink.seen[GLINK_VERSION_ACK], glink.seen[GLINK_OPEN], glink.seen[GLINK_OPEN_ACK],
		    glink.others[0], glink.others[1], glink.others[2], glink.others[3]);
		if (diag_first_len != 0) {
			printf("; first reply (%u bytes):", diag_first_len);
			for (uint32_t i = 0; i < diag_first_len; i++) {
				printf(" %02x", diag_first[i]);
			}
		}
		printf("\n");
		printf("slpi: sns: %u responses with result 0, %u with another (last %u); registry %u of %u written\n",
		    sns_ok_count, sns_bad_count, sns_last_result, sns_registry_written, sns_registry_total);
		{
			struct hakios_sensor_state snap;

			lck_mtx_lock(&sensor_state_lock);
			snap = sensor_state;
			lck_mtx_unlock(&sensor_state_lock);
			printf("slpi: sensors: flags=%#x accel(suid=%d seq=%llu mm/s^2=%d,%d,%d) gyro(suid=%d seq=%llu mrad/s=%d,%d,%d) mag(suid=%d seq=%llu muT=%d,%d,%d) als(suid=%d seq=%llu mlux=%d raw=%d) press(suid=%d seq=%llu mhPa=%d) rear_als(suid=%d seq=%llu mlux=%d raw=%d) pedo(suid=%d seq=%llu steps=%u) orient(suid=%d seq=%llu st=%d)\n",
			    snap.flags, sns_have_suid, snap.accel_seq, snap.accel_mmps2[0], snap.accel_mmps2[1], snap.accel_mmps2[2],
			    sns_have_gyro, snap.gyro_seq, snap.gyro_mradps[0], snap.gyro_mradps[1], snap.gyro_mradps[2],
			    sns_have_mag, snap.mag_seq, snap.mag_mut[0], snap.mag_mut[1], snap.mag_mut[2],
			    sns_have_als, snap.als_seq, snap.als_mlux, snap.als_raw,
			    sns_have_press, snap.pressure_seq, snap.pressure_mhpa,
			    sns_have_rear_als, snap.rear_als_seq, snap.rear_als_mlux, snap.rear_als_raw,
			    sns_have_pedo, snap.step_seq, snap.step_count,
			    sns_have_orient, snap.orient_seq, snap.orient_state);
		}
		if (sns_cm_result_seen) {
			printf("slpi: sns: sns_cm write result %u\n", sns_cm_result);
		} else {
			printf("slpi: sns: sns_cm write was not answered\n");
		}
		if (sns_cm_sns_seen) {
			printf("slpi: sns: sns_cm SNS result %u\n", sns_cm_sns_result);
		} else {
			printf("slpi: sns: sns_cm SNS layer: no answer\n");
		}
		if (sns_first_bad_result != 0) {
			printf("slpi: sns: the first refusal: QMI %u answered %u for SUID "
			    "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
			    sns_first_bad_msg, sns_first_bad_result, sns_first_bad_suid[0], sns_first_bad_suid[1],
			    sns_first_bad_suid[2], sns_first_bad_suid[3], sns_first_bad_suid[4], sns_first_bad_suid[5],
			    sns_first_bad_suid[6], sns_first_bad_suid[7], sns_first_bad_suid[8], sns_first_bad_suid[9],
			    sns_first_bad_suid[10], sns_first_bad_suid[11], sns_first_bad_suid[12], sns_first_bad_suid[13],
			    sns_first_bad_suid[14], sns_first_bad_suid[15]);
			if (sns_first_bad_group[0] != 0) {
				printf("slpi: sns: ... while writing the group \"%s\"\n", sns_first_bad_group);
			}
		}
		printf("slpi: sns: message 1 %s, the config %s\n",
		    sns_msg1_seen ? (sns_msg1_result == 0 ? "answered 0" : "was refused") : "was not answered",
		    sns_conf_seen ? (sns_conf_result == 0 ? "answered 0" : "was refused") : "was not sent");
		if (sns_msg1_seen) {
			printf("slpi: sns: message 1 result %u; config ", sns_msg1_result);
			if (sns_conf_seen) {
				printf("result %u\n", sns_conf_result);
			} else {
				printf("not sent\n");
			}
		}
		if (sns_client_bad_result != 0) {
			printf("slpi: sns: the first SNS refusal: QMI %u result %u for SUID "
			    "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x (%u in all)\n",
			    sns_client_bad_msg, sns_client_bad_result, sns_client_bad_suid[0], sns_client_bad_suid[1],
			    sns_client_bad_suid[2], sns_client_bad_suid[3], sns_client_bad_suid[4], sns_client_bad_suid[5],
			    sns_client_bad_suid[6], sns_client_bad_suid[7], sns_client_bad_suid[8], sns_client_bad_suid[9],
			    sns_client_bad_suid[10], sns_client_bad_suid[11], sns_client_bad_suid[12], sns_client_bad_suid[13],
			    sns_client_bad_suid[14], sns_client_bad_suid[15], sns_client_bad);
		}
		for (uint32_t i = 0; i < sns_bad_records_count; i++) {
			struct sns_bad_record *r = &sns_bad_records[i];

			printf("slpi: sns: refusal %u: QMI %u result %u group \"%s\" SUID "
			    "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
			    i + 1, r->msg, r->result, r->group, r->suid[0], r->suid[1], r->suid[2], r->suid[3],
			    r->suid[4], r->suid[5], r->suid[6], r->suid[7], r->suid[8], r->suid[9], r->suid[10],
			    r->suid[11], r->suid[12], r->suid[13], r->suid[14], r->suid[15]);
		}
		uint32_t count = fastrpc_file_notes_total < FASTRPC_FILE_NOTES ? fastrpc_file_notes_total : FASTRPC_FILE_NOTES;
		uint32_t first = (fastrpc_file_notes_at + FASTRPC_FILE_NOTES - count) % FASTRPC_FILE_NOTES;

		printf("slpi: fastrpc: registered at +%llu.%03llu ms; %u module opens (last \"%s\"), %u apps_std calls\n",
		    fastrpc_registered_us / 1000, fastrpc_registered_us % 1000, fastrpc_module_opens,
		    fastrpc_last_module, fastrpc_apps_std_calls);
		printf("slpi: fastrpc: %u file requests, %u failed; the last %u:\n", fastrpc_file_notes_total,
		    fastrpc_file_fails, count);
		for (uint32_t i = 0; i < count; i++) {
			struct fastrpc_file_note *n = &fastrpc_file_notes[(first + i) % FASTRPC_FILE_NOTES];

			printf("slpi: fastrpc: %s %s (%u bytes)\n", n->ok ? "read" : "FAILED", n->path, n->size);
		}
	}
	lck_mtx_lock(&glink_lock);
	glink.up = false;
	for (unsigned c = 0; c < CHANNELS; c++) {
		struct glink_channel *channel = &glink.channel[c];

		channel->open = false;
		while ((packet = channel->first) != NULL) {
			channel->first = packet->next;
			kfree_data(packet, sizeof(*packet) + packet->length);
		}
		channel->last = NULL;
		/*
		 * The buffers we offered the DSP are given back too, so that they do not stay allocated for good: only
		 * glink_pump() uses them, under this lock, and it does nothing while glink.up is false.
		 */
		for (unsigned i = 0; i < sizeof(channel->our_intents) / sizeof(channel->our_intents[0]); i++) {
			if (channel->our_intents[i].data != NULL) {
				kfree_data(channel->our_intents[i].data, channel->our_intents[i].size);
				channel->our_intents[i].data = NULL;
			}
			channel->our_intents[i].size = channel->our_intents[i].fill = 0;
		}
		channel->our_intent_count = 0;
	}
	lck_mtx_unlock(&glink_lock);
	bzero(qrtr_servers, sizeof(qrtr_servers));
	qrtr_peer = 0;
}

/* ---- step 8: GLINK's queues, looked at -------------------------------------------------------------- */

static bool
step_queues(void)
{
	struct glink_message message;
	uint32_t head, tail;

	announce("find GLINK's descriptor and the two queues, and read what the sensor DSP has put into its own");
	if (!glink_find()) {
		printf("slpi: %u: GLINK's items are not all there, or not of a shape this knows (descriptor %#x, ours %#x of %u bytes, "
		    "the DSP's %#x of %u)\n", step, glink.descriptor, glink.ours, glink.ours_size, glink.theirs, glink.theirs_size);
		return false;
	}
	head = smem_word(glink.descriptor + GLINK_THEIR_HEAD);
	tail = smem_word(glink.descriptor + GLINK_THEIR_TAIL);
	printf("slpi: %u: our queue: %u bytes at %#lx, written to %#x, read by the DSP to %#x; the DSP's: %u bytes at %#lx, written "
	    "to %#x, read by us to %#x\n", step, glink.ours_size, SMEM_PHYS + glink.ours, smem_word(glink.descriptor + GLINK_OUR_HEAD),
	    smem_word(glink.descriptor + GLINK_OUR_TAIL), glink.theirs_size, SMEM_PHYS + glink.theirs, head, tail);
	for (uint32_t at = 0, shown = 0; at + sizeof(message) <= head && head < glink.theirs_size && tail == 0 && shown < 8; shown++) {
		char name[33] = "";
		uint32_t length = sizeof(message);

		glink_peek(&message, at, sizeof(message));
		if (message.command == GLINK_OPEN) {
			glink_peek(name, at + 8, message.param2 < 32 ? message.param2 : 32);
			length += message.param2;
		}
		printf("slpi: %u:   in the DSP's queue at %#x: %s %u %#x %s\n", step, at, glink_name(message.command), message.param1,
		    message.param2, name);
		if (message.command != GLINK_VERSION && message.command != GLINK_OPEN) {
			break;
		}
		at += (length + 7) & ~7u;
	}
	return true;
}

/* ---- step 9: GLINK, spoken -------------------------------------------------------------------------- */

static bool
step_link(void)
{
	thread_t thread;
	uint64_t began;

	if (!dsp_started || glink.descriptor == 0) {
		return false;
	}
	announce("take up GLINK with the sensor DSP: our version, then whatever its messages call for; a thread of ours listens "
	    "from here on, every millisecond");
	snprintf(last_write, sizeof(last_write), "step %u took up GLINK", step);
	lck_mtx_lock(&glink_lock);
	glink.features = GLINK_INTENT_REUSE;
	glink.agreed = glink.broken = false;
	glink.said = glink.heard = 0;
	for (unsigned c = 0; c < CHANNELS; c++) {
		struct glink_channel *channel = &glink.channel[c];

		channel->asked = channel->acknowledged = channel->open = false;
		channel->theirs = channel->our_intent_count = 0;
		bzero(channel->their_intents, sizeof(channel->their_intents));
	}
	apr_in = apr_out = 0;
	audio_up = false;
	bzero(glink.others, sizeof(glink.others));
	glink.trace = 60;
	glink.up = true;
	qrtr_hellos = qrtr_in = qrtr_out = qrtr_lookups = 0;
	doorbell.since = began = now_us();
	glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
	lck_mtx_unlock(&glink_lock);
	link_wanted = link_runs = true;
	if (kernel_thread_start(link_thread, NULL, &thread) != KERN_SUCCESS) {
		link_wanted = link_runs = false;
		printf("slpi: %u: no thread\n", step);
		return false;
	}
	thread_deallocate(thread);
	for (unsigned tick = 0; tick < 25000 && !(fastrpc_early ? glink.channel[CHANNEL_FASTRPC].open : glink.channel[CHANNEL_QRTR].open) && !glink.broken; tick++) {
		sleep_us(fastrpc_early ? 200 : 1000);
	}
	if (!fastrpc_early) {
		sleep_ms(50);
	}
	printf("slpi: %u: %llu ms after our version: versions %s (features %#x); the channel \"IPCRTR\" is %s, \"apr_audio_svc\" %s; "
	    "the DSP also opened \"%s\" \"%s\" \"%s\" \"%s\"\n", step, (now_us() - began) / 1000, glink.agreed ? "agreed" :
	    "NOT AGREED", glink.features, glink.channel[CHANNEL_QRTR].open ? "OPEN" : "NOT OPEN",
	    glink.channel[CHANNEL_APR].open ? "OPEN" : "NOT OPEN", glink.others[0], glink.others[1], glink.others[2], glink.others[3]);
	return fastrpc_early ? glink.channel[CHANNEL_FASTRPC].open : glink.channel[CHANNEL_QRTR].open;
}

/* ---- step 10: QRTR ---------------------------------------------------------------------------------- */

static bool keep;                       /* the DSP and the link stay up while the system runs (slpi_keep, slpi=1) */

static bool
step_qrtr(void)
{
	unsigned services = 0;

	if (!glink.channel[CHANNEL_QRTR].open && !(fastrpc_early && glink.channel[CHANNEL_FASTRPC].open)) {
		return false;
	}
	uint32_t sns_on = keep ? 1u : 0u, fastrpc_smmu = keep ? 2u : 0u, fastrpc_call = keep ? 9u : 0u;
	uint32_t servreg_on = keep ? 1u : 0u, dump_item = 0, dump_hex = 0;

	if (keep) {
		fastrpc_early = 1;
		fastrpc_phone = 2;
		fastrpc_pd = 2;
		sns_start_delay = 8;
	}

	PE_parse_boot_argn("sns", &sns_on, sizeof(sns_on));
	PE_parse_boot_argn("sns_accel_direct", &sns_accel_direct, sizeof(sns_accel_direct));
	PE_parse_boot_argn("sns_ask_name", sns_ask_name, sizeof(sns_ask_name));
	PE_parse_boot_argn("slpi_phase", &slpi_phase, sizeof(slpi_phase));
	/* a name longer than the buffer arrives truncated; say so rather than ask
	 * for the wrong name */
	{
		char check[64] = { 0 };

		if (PE_parse_boot_argn("sns_ask_name", check, sizeof(check)) && strcmp(check, sns_ask_name) != 0) {
			printf("slpi: sns: sns_ask_name \"%s\" is too long; asking for \"%s\"\n", check, sns_ask_name);
		}
	}
	PE_parse_boot_argn("sns_gyro_direct", &sns_gyro_direct, sizeof(sns_gyro_direct));
	PE_parse_boot_argn("sns_registry_probe", &sns_registry_probe, sizeof(sns_registry_probe));
	PE_parse_boot_argn("sns_registry_write", &sns_registry_write, sizeof(sns_registry_write));
	PE_parse_boot_argn("sns_write_tries", &sns_write_tries, sizeof(sns_write_tries));
	PE_parse_boot_argn("slpi_smem_dump", &slpi_smem_dump, sizeof(slpi_smem_dump));
	PE_parse_boot_argn("sns_quiet", &sns_quiet, sizeof(sns_quiet));
	PE_parse_boot_argn("diag_mask", &diag_mask_ask, sizeof(diag_mask_ask));
	PE_parse_boot_argn("slpi_watch_item", &slpi_watch_item, sizeof(slpi_watch_item));
	PE_parse_boot_argn("slpi_sleep", &slpi_sleep, sizeof(slpi_sleep));
	PE_parse_boot_argn("slpi_sleep_value", &slpi_sleep_value, sizeof(slpi_sleep_value));
	PE_parse_boot_argn("sns_registry_upload", &sns_registry_upload, sizeof(sns_registry_upload));
	PE_parse_boot_argn("sns_raw", &sns_raw, sizeof(sns_raw));
	PE_parse_boot_argn("sns_client_probe", &sns_client_probe, sizeof(sns_client_probe));
	PE_parse_boot_argn("sns_client_tries", &sns_client_tries, sizeof(sns_client_tries));
	PE_parse_boot_argn("sns_registry_client", &sns_registry_client, sizeof(sns_registry_client));
	PE_parse_boot_argn("sns_start_delay", &sns_start_delay, sizeof(sns_start_delay));
	PE_parse_boot_argn("sns_upload_rounds", &sns_upload_rounds, sizeof(sns_upload_rounds));
	PE_parse_boot_argn("servreg", &servreg_on, sizeof(servreg_on));
	PE_parse_boot_argn("slpi_dump_item", &dump_item, sizeof(dump_item));
	PE_parse_boot_argn("slpi_dump_hex", &dump_hex, sizeof(dump_hex));
	PE_parse_boot_argn("fastrpc_smmu", &fastrpc_smmu, sizeof(fastrpc_smmu));
	PE_parse_boot_argn("fastrpc_call", &fastrpc_call, sizeof(fastrpc_call));
	PE_parse_boot_argn("fastrpc_pd", &fastrpc_pd, sizeof(fastrpc_pd));
	PE_parse_boot_argn("fastrpc_debug", &fastrpc_debug, sizeof(fastrpc_debug));
	PE_parse_boot_argn("fastrpc_lhandle", &fastrpc_lhandle, sizeof(fastrpc_lhandle));
	PE_parse_boot_argn("fastrpc_attach_late", &fastrpc_attach_late, sizeof(fastrpc_attach_late));
	PE_parse_boot_argn("fastrpc_restart", &fastrpc_restart, sizeof(fastrpc_restart));
	PE_parse_boot_argn("fastrpc_delay", &fastrpc_delay, sizeof(fastrpc_delay));
	PE_parse_boot_argn("fastrpc_wait", &fastrpc_wait, sizeof(fastrpc_wait));
	PE_parse_boot_argn("fastrpc_listener1", &fastrpc_listener1, sizeof(fastrpc_listener1));
	PE_parse_boot_argn("fastrpc_bare", &fastrpc_bare, sizeof(fastrpc_bare));
	PE_parse_boot_argn("fastrpc_attach_mid", &fastrpc_attach_mid, sizeof(fastrpc_attach_mid));
	PE_parse_boot_argn("fastrpc_attach0", &fastrpc_attach0, sizeof(fastrpc_attach0));
	PE_parse_boot_argn("fastrpc_static_open", &fastrpc_static_open, sizeof(fastrpc_static_open));
	PE_parse_boot_argn("fastrpc_open_wait", &fastrpc_open_wait, sizeof(fastrpc_open_wait));
	PE_parse_boot_argn("fastrpc_open_async", &fastrpc_open_async, sizeof(fastrpc_open_async));
	PE_parse_boot_argn("fastrpc_create", &fastrpc_create, sizeof(fastrpc_create));
	PE_parse_boot_argn("fastrpc_create_pd", &fastrpc_create_pd, sizeof(fastrpc_create_pd));
	PE_parse_boot_argn("fastrpc_heap_mb", &fastrpc_heap_mb, sizeof(fastrpc_heap_mb));
	PE_parse_boot_argn("fastrpc_heap_smem", &fastrpc_heap_smem, sizeof(fastrpc_heap_smem));
	PE_parse_boot_argn("fastrpc_assign", &fastrpc_assign, sizeof(fastrpc_assign));
	PE_parse_boot_argn("fastrpc_open_after", &fastrpc_open_after, sizeof(fastrpc_open_after));
	PE_parse_boot_argn("fastrpc_open_pd", &fastrpc_open_pd, sizeof(fastrpc_open_pd));
	PE_parse_boot_argn("fastrpc_attach_client", &fastrpc_attach_client, sizeof(fastrpc_attach_client));
	PE_parse_boot_argn("fastrpc_attach_tid", &fastrpc_attach_tid, sizeof(fastrpc_attach_tid));
	PE_parse_boot_argn("fastrpc_close", &fastrpc_close, sizeof(fastrpc_close));
	PE_parse_boot_argn("fastrpc_phone", &fastrpc_phone, sizeof(fastrpc_phone));
	PE_parse_boot_argn("fastrpc_open_registry", &fastrpc_open_registry, sizeof(fastrpc_open_registry));
	PE_parse_boot_argn("fastrpc_client", &fastrpc_client, sizeof(fastrpc_client));
	PE_parse_boot_argn("fastrpc_listener_tid", &fastrpc_listener_tid, sizeof(fastrpc_listener_tid));
	PE_parse_boot_argn("fastrpc_tid", &fastrpc_call_tid, sizeof(fastrpc_call_tid));
	PE_parse_boot_argn("fastrpc_attach_delay", &fastrpc_attach_delay, sizeof(fastrpc_attach_delay));
	PE_parse_boot_argn("fastrpc_grow_kb", &fastrpc_grow_kb, sizeof(fastrpc_grow_kb));
	PE_parse_boot_argn("fastrpc_grow_after", &fastrpc_grow_after, sizeof(fastrpc_grow_after));
	PE_parse_boot_argn("fastrpc_grow_ddr", &fastrpc_grow_ddr, sizeof(fastrpc_grow_ddr));
	PE_parse_boot_argn("fastrpc_create_probe", &fastrpc_create_probe, sizeof(fastrpc_create_probe));
	PE_parse_boot_argn("fastrpc_early", &fastrpc_early, sizeof(fastrpc_early));
	PE_parse_boot_argn("slpi_listen", &listen_seconds, sizeof(listen_seconds));
	announce("listen to QRTR on the channel: the DSP's hello (answered from the link's thread), and the services it tells of");
	if (fastrpc_early) {
		/*
		 * The sensor process starts with the DSP and reads its registry once, when its PD
		 * starts: waiting for QRTR/advertising or reading SMMU debug state adds milliseconds
		 * to the critical path before adsp_default_listener_register completes, so register
		 * the listener first as the FastRPC channel opens.
		 */
		for (unsigned ms = 0; ms < 5000 && !glink.channel[CHANNEL_FASTRPC].open; ms++) {
			sleep_ms(1);
		}
		printf("slpi: %u: FastRPC early: the channel is %s; the listener comes before the listen\n", step,
		    glink.channel[CHANNEL_FASTRPC].open ? "open" : "NOT OPEN");
		if (fastrpc_smmu >= 2) {
			fastrpc_smmu_bypass();
		}
		if (fastrpc_call && fastrpc_smmu >= 2) {
			fastrpc_first_calls(fastrpc_call);
		}
		for (unsigned ms = 0; ms < 5000 && !glink.channel[CHANNEL_QRTR].open && !glink.broken; ms++) {
			sleep_ms(1);
		}
		if (!glink.channel[CHANNEL_QRTR].open) {
			return false;
		}
	}
	if (sns_on) {
		sns_reg_advertise();
	}
	servreg_loc_advertise();
	for (unsigned ms = 0; ms < listen_seconds * 1000; ms++) {
		sleep_ms(1);
	}
	if (sns_on) {
		sns_reg_advertise();
	}
	servreg_loc_advertise();
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		services += qrtr_servers[i].there;
	}
	printf("slpi: %u: after %u s: %s; the DSP is node %u and has told of %u services; it looked for %u of ours; QRTR received %u "
	    "and sent %u datagrams\n", step, listen_seconds, qrtr_hellos ? "HELLO BOTH WAYS" : "NO HELLO FROM THE DSP", qrtr_peer,
	    services, qrtr_lookups, qrtr_in, qrtr_out);
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		if (qrtr_servers[i].there) {
			printf("slpi: %u: service %u (instance %u) at node %u port %u\n", step, qrtr_servers[i].service,
			    qrtr_servers[i].instance, qrtr_servers[i].node, qrtr_servers[i].port);
		}
	}
	if (dump_item != 0) {
		dump_smem_item(dump_item);
	}
	if (servreg_on) {
		servreg_start();
	}
	if (fastrpc_smmu) {
		fastrpc_smmu_look();
	}
	if (fastrpc_smmu >= 2) {
		fastrpc_smmu_bypass();
	}
	if (fastrpc_call && fastrpc_smmu >= 2 && (!fastrpc_early || fastrpc_listener_count == 0)) {
		fastrpc_first_calls(fastrpc_call);
	}
	if (sns_on) {
		sns_start();
	}
	if (dump_item != 0) {
		/* again, now that the SNS client has run: the DSP's own words about it */
		dump_smem_item(dump_item);
	}
	if (dump_hex != 0) {
		/* the crash item holds more than its first line: registers and a stack, as bytes */
		dump_smem_hex(dump_hex);
	}
	if (slpi_watch_item != 0) {
		thread_t watch;

		if (kernel_thread_start(watch_item_thread, NULL, &watch) == KERN_SUCCESS) {
			thread_deallocate(watch);
			printf("slpi: %u: item %u is read every 20 s from here on\n", step, slpi_watch_item);
		}
	}
	return qrtr_hellos != 0;
}

/* ---- step 11: APR ---------------------------------------------------------------------------------- */

static bool
step_apr(void)
{
	uint32_t wait_seconds = 10, asked = 0, state = 0;
	uint64_t began = now_us();

	PE_parse_boot_argn("slpi_apr_wait", &wait_seconds, sizeof(wait_seconds));
	announce("ask the sensor DSP's core service over APR whether the sensor services are up (again and again, as Android "
	    "does), then which services it has");
	for (unsigned ms = 0; ms < 3000 && !glink.channel[CHANNEL_APR].open; ms++) {
		sleep_ms(1);
	}
	if (!glink.channel[CHANNEL_APR].open) {
		printf("slpi: %u: the channel \"apr_audio_svc\" is not open: the DSP has not opened it\n", step);
		return false;
	}
	while (now_us() - began < wait_seconds * 1000000ull) {
		asked++;
		if (apr_ask(APR_SVC_SLPI_CORE, AVCS_CMD_SLPI_EVENT_GET_STATE, NULL, 0, 500) &&
		    apr_answer.opcode == AVCS_CMDRSP_SLPI_EVENT_GET_STATE) {
			state = apr_answer.words[0];
			if (state == 1) {
				break;
			}
		}
		sleep_ms(200);
	}
	audio_up = state == 1;
	printf("slpi: %u: %s after %llu ms and %u questions (the last answer: opcode %#x, %u bytes, %#x)\n", step, state == 1 ?
	    "THE AUDIO SERVICES ARE UP" : "THE AUDIO SERVICES DO NOT SAY THEY ARE UP", (now_us() - began) / 1000, asked,
	    apr_answer.opcode, apr_answer.length, apr_answer.words[0]);
	if (apr_ask(APR_SVC_SLPI_CORE, AVCS_GET_VERSIONS, NULL, 0, 1000)) {
		char line[400];
		int at = 0;

		for (uint32_t i = 0; i < apr_answer.length / 4 && i < 64 && at < (int)sizeof(line) - 12; i++) {
			at += snprintf(line + at, sizeof(line) - (size_t)at, " %#x", apr_answer.words[i]);
		}
		printf("slpi: %u: the services and their versions (opcode %#x, %u bytes):%s\n", step, apr_answer.opcode,
		    apr_answer.length, line);
	} else {
		printf("slpi: %u: no answer to the question of the services' versions\n", step);
	}
	return state == 1;
}

/* ---- the steps, and their end ----------------------------------------------------------------------- */

static bool (*const steps[STEPS])(void) = {
	step_survey, step_firmware, step_mailbox, step_header, step_image, step_our_item, step_start, step_queues, step_link,
	step_qrtr,
};

static void
steps_over(uint32_t done)
{
	lck_mtx_lock(&dsp_lock);
	if (dsp_started && done == last_step && keep) {
		printf("slpi: THE SENSOR DSP STAYS ON while the system runs%s\n", link_runs ? ", and the link with it" : "");
	} else if (dsp_started) {
		dsp_shutdown("the steps are over");
	}
	lck_mtx_unlock(&dsp_lock);
}

/* When the run ends in order: a DSP that runs is shut down, for the next kernel to start again. */
void
hakios_slpi_stop(void)
{
	lck_mtx_lock(&dsp_lock);
	if (dsp_started) {
		unsigned services = 0;
		uint32_t node = qrtr_peer;
		bool down;

		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			services += qrtr_servers[i].there;
		}
		down = dsp_shutdown("the run is about to end");
		/* (said again at the end: a long run's log keeps its beginning and its end, and the middle may be gone) */
		tell("slpi: the sensor DSP is off: it had been up%s (node %u, %u services), it %s, and TrustZone %s\n",
		    node ? " and linked" : ", NOT LINKED", node, services, stopped_by_its_word ?
		    "stopped when asked" : "DID NOT SAY IT HAD STOPPED", down ? "has shut it down" : "DID NOT SHUT IT DOWN");
	}
	lck_mtx_unlock(&dsp_lock);
}

/* The same on a panic's way back to the loader: one processor, interrupts off, no lock, no sleep. */
void
hakios_slpi_quiesce(void)
{
		if (!dsp_started) {
		return;
	}
	leaving = true;
	new_from = ~0u;
	dsp_shutdown("the kernel is on its way back to the loader");
}

static void
run_steps(void)
{
	uint32_t done = 0;

	for (step = 1; step <= last_step; step++) {
		if (!steps[step - 1]()) {
			printf("slpi: step %u: FAILED; the steps after it are not attempted\n", step);
			break;
		}
		printf("slpi: step %u: done\n", step);
		done = step;
	}
	step = done;
	new_from = STEPS + 1;
	steps_over(done);
	printf("slpi: over after step %u; %s\n", done, last_write);
}

/*
 * The steps with slpi_step=N do not run on the kernel's start thread: a step
 * that never returns (an SMC into TrustZone, a wait the DSP never answers)
 * used to hang the whole boot at the Apple logo, with the loader's USB gone
 * and no log to read. On a thread of their own they may hang; the system
 * still starts, and the kernel's log says which step it was.
 */
static void
step_thread(__unused void *parameter, __unused wait_result_t result)
{
	/*
	 * slpi_delay=S: let the system start first. The loader fetches this log
	 * every few seconds while the kernel runs, so a step that hangs leaves
	 * the steps up to it in the .live file — the only way to see where a
	 * hard stall happens.
	 */
	for (unsigned ms = 0; ms < slpi_delay * 1000; ms += 200) {
		sleep_ms(200);
	}
	if (slpi_delay != 0) {
		printf("slpi: the steps begin %u s after the kernel, on their thread\n", slpi_delay);
	}
	run_steps();
	if (option("slpi_return")) {
		printf("slpi: back to the loader (slpi_return)\n");
		loader_return();
	}
	printf("slpi: the steps' thread is done (last step %u, %s)\n", step, last_write);
	thread_terminate(current_thread());
}

static void
whole_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t began = now_us();
	unsigned services = 0;

	/* (the firmware may be on the root file system, which is not mounted yet when this begins: a minute at most) */
	for (unsigned waited = 0; waited < 300 && rootvnode == NULLVP; waited++) {
		sleep_ms(200);
	}
	for (unsigned attempt = 0; attempt < 2; attempt++) {
		run_steps();
		if (attempt == 0 && step == STEPS && dsp_started) {
			uint32_t sflags = 0;

			lck_mtx_lock(&sensor_state_lock);
			sflags = sensor_state.flags;
			lck_mtx_unlock(&sensor_state_lock);
			if (sflags == 0 && fastrpc_file_notes_total < 50) {
				tell("slpi: fastrpc missed registry window (+%llu ms, calls=%u files=%u/%u); restarting SLPI once\n",
				    (unsigned long long)(fastrpc_registered_us / 1000), fastrpc_apps_std_calls,
				    fastrpc_file_notes_total - fastrpc_file_fails, fastrpc_file_notes_total);
				lck_mtx_lock(&dsp_lock);
				dsp_shutdown("fastrpc missed registry window");
				lck_mtx_unlock(&dsp_lock);
				fastrpc_registered_us = 0;
				fastrpc_apps_std_calls = 0;
				fastrpc_file_notes_total = 0;
				fastrpc_file_fails = 0;
				fastrpc_file_notes_at = 0;
				fastrpc_listener_count = 0;
				qrtr_hellos = 0;
				qrtr_peer = 0;
				memset(qrtr_servers, 0, sizeof(qrtr_servers));
				sns_ok_count = 0;
				sns_client_bad = 0;
				sns_have_registry = sns_have_suid = sns_have_gyro = sns_have_mag = false;
				sns_have_als = sns_have_press = sns_have_rear_als = sns_have_pedo = false;
				sns_have_orient = sns_have_prox = false;
				sleep_ms(300);
				continue;
			}
		}
		break;
	}
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		services += qrtr_servers[i].there;
	}
	if (step == STEPS && dsp_started) {
		uint32_t sflags = 0, sn_node = 0, sn_port = 0;
		bool has_sns = sns_server(&sn_node, &sn_port);

		lck_mtx_lock(&sensor_state_lock);
		sflags = sensor_state.flags;
		lck_mtx_unlock(&sensor_state_lock);
		tell("slpi: THE SENSOR DSP IS UP AND LINKED, %llu ms after the kernel began on it (the "
		    "root's waited for included): node %u, %u services, sns=%u(%u:%u) flags=%#x; it stays on\n",
		    (now_us() - began) / 1000, qrtr_peer, services, has_sns ? 1u : 0u, sn_node, sn_port, sflags);
	} else {
		tell("slpi: THE SENSOR DSP DID NOT COME UP: step %u failed (%s); see the kernel's own log for the steps\n", step + 1,
		    last_write);
	}
	thread_terminate(current_thread());
}

/* Called while the system starts (drivers/input/hakios.input.c), after the Wi-Fi's start has been set going. */
void
hakios_slpi_init(void)
{
	uint32_t on = 0;
	thread_t thread;

	PE_parse_boot_argn("slpi_step", &last_step, sizeof(last_step));
	if (last_step == 0 && (!PE_parse_boot_argn("slpi", &on, sizeof(on)) || on != 1)) {
		return;
	}
	if (pe_arm_get_soc_base_phys() != HAKIOS_SOC_BASE) {
		printf("slpi: slpi=1 and slpi_step=N are for the phone's sensor DSP, and this is not the phone\n");
		return;
	}
	if (last_step == 0) {
		/* Production defaults for slpi=1 (overrideable via boot-args below). */
		fastrpc_grow_kb = 4096;
		fastrpc_grow_after = 1;
		fastrpc_early = 1;
	}
	/* the grow_ddr heap is taken now, while the memory below 4 GB is still in large pieces */
	(void)PE_parse_boot_argn("fastrpc_grow_kb", &fastrpc_grow_kb, sizeof(fastrpc_grow_kb));
	(void)PE_parse_boot_argn("fastrpc_grow_after", &fastrpc_grow_after, sizeof(fastrpc_grow_after));
	(void)PE_parse_boot_argn("fastrpc_grow_ddr", &fastrpc_grow_ddr, sizeof(fastrpc_grow_ddr));
	(void)PE_parse_boot_argn("fastrpc_early", &fastrpc_early, sizeof(fastrpc_early));
	fastrpc_heap_reserve();
	if (last_step == 0) {
		/* all of it, on a thread of its own, and left up */
		last_step = STEPS;
		keep = true;
		quiet = true;
		pause_ms = 0;
		listen_seconds = 1;
		new_from = STEPS + 1;
		if (kernel_thread_start(whole_thread, NULL, &thread) != KERN_SUCCESS) {
			printf("slpi: no thread: the sensor DSP is not brought up\n");
			return;
		}
		thread_deallocate(thread);
		tell("slpi: the sensor DSP is being brought up beside the system's start (slpi=1)\n");
		return;
	}
	if (last_step > STEPS) {
		last_step = STEPS;
	}
	keep = option("slpi_keep");
	new_from = last_step;
	PE_parse_boot_argn("slpi_new", &new_from, sizeof(new_from));
	PE_parse_boot_argn("slpi_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("slpi_delay", &slpi_delay, sizeof(slpi_delay));
	printf("slpi: steps up to %u; those from %u on are new and wait %u ms after each announcement; they run on a thread\n",
	    last_step, new_from, pause_ms);
	if (kernel_thread_start(step_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("slpi: no thread: the steps run here, and a hang takes the boot with it\n");
		run_steps();
	} else {
		thread_deallocate(thread);
	}
	printf("slpi: the system goes on starting\n");
}
