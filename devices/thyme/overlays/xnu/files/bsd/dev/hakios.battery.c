/*
 * Battery monitor for Xiaomi redwood (POCO X5 Pro).
 *
 * The phone selects PM7325B and qcom,battery-charger over PMIC GLINK/ADSP, not
 * the local PM7250B/QG layout.  The resident UEFI contains the matching
 * Qualcomm charger drivers.  xnuloader owns that firmware context on core 0,
 * polls it, and publishes a read-only cache; XNU only consumes that cache.
 * Charger limits and JEITA protection therefore remain firmware-owned.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <sys/hakios.input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define LOADER_BATTERY_MAGIC            0x2154544142574452ULL
#define LOADER_BATTERY_VERSION          1
#define LOADER_BATTERY_VALID            (1u << 0)
#define LOADER_BATTERY_PRESENT          (1u << 1)
#define LOADER_BATTERY_CHARGER_PRESENT  (1u << 2)
#define LOADER_BATTERY_VOLTAGE_VALID    (1u << 3)
#define LOADER_BATTERY_CHARGING         (1u << 4)
#define LOADER_BATTERY_SOC_ESTIMATED    (1u << 5)
#define LOADER_PAGE_SIZE                0x4000UL

struct loader_battery {
	uint64_t magic;
	uint32_t version, size;
	volatile uint32_t sequence;
	uint32_t flags;
	int32_t soc_percent, voltage_mv, current_ma, temperature_c;
	uint32_t charger_action, polls, failures, reserved;
};

static volatile struct loader_battery *shared_battery;
static int battery_soc_percent = -1, battery_voltage_mv = -1, battery_current_ma;
static int battery_temperature_c = -273, battery_present, battery_charger_present;
static int battery_charging, battery_soc_estimated, battery_charger_action = -1;
static uint64_t battery_updates, battery_failures;

/* for others in the kernel (the flashlight's thermal guard): -273 while it is not known */
int
hakios_battery_temperature(void)
{
	return battery_temperature_c;
}

void
hakios_battery_guard_state(int *soc, int *present, int *charger, int *charging)
{
	if (soc != NULL) *soc = battery_soc_percent;
	if (present != NULL) *present = battery_present;
	if (charger != NULL) *charger = battery_charger_present;
	if (charging != NULL) *charging = battery_charging;
}

SYSCTL_NODE(_kern, OID_AUTO, hakios, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "redwood phone bits");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_soc, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soc_percent, 0, "battery state of charge, 0..100 percent, or -1 if unknown");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_voltage_mv, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_voltage_mv, 0, "battery voltage in millivolts, or -1 if unknown");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_current_ma, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_current_ma, 0, "battery current reported by Qualcomm firmware, in milliamps");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_temperature_c, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_temperature_c, 0, "battery temperature reported by Qualcomm firmware, in Celsius");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_present, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_present, 0, "1 if Qualcomm firmware reports a battery");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_charger_present, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charger_present, 0, "1 if Qualcomm firmware reports an attached charger");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_charging, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charging, 0, "1 while an attached charger is charging a non-full battery");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_soc_estimated, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soc_estimated, 0, "1 only when SOC had to be estimated from voltage");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_charger_action, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charger_action, 0, "last Qualcomm charger action, for diagnostics");

static bool
battery_snapshot(struct loader_battery *out)
{
	uint32_t before, after;

	for (unsigned retry = 0; retry < 4; retry++) {
		before = shared_battery->sequence;
		if (before & 1) continue;
		__asm__ volatile ("dmb ishld" ::: "memory");
		memcpy(out, (const void *)(uintptr_t)shared_battery, sizeof(*out));
		__asm__ volatile ("dmb ishld" ::: "memory");
		after = shared_battery->sequence;
		if (before == after && !(after & 1)) return true;
	}
	return false;
}

static void
battery_poll(void)
{
	struct loader_battery sample;

	if (!battery_snapshot(&sample) || sample.magic != LOADER_BATTERY_MAGIC ||
	    sample.version != LOADER_BATTERY_VERSION || sample.size < sizeof(sample) ||
	    !(sample.flags & LOADER_BATTERY_VALID) || sample.soc_percent < 0 || sample.soc_percent > 100) {
		battery_failures++;
		return;
	}
	battery_soc_percent = sample.soc_percent;
	battery_voltage_mv = (sample.flags & LOADER_BATTERY_VOLTAGE_VALID) ? sample.voltage_mv : -1;
	battery_current_ma = sample.current_ma;
	battery_temperature_c = sample.temperature_c;
	battery_present = (sample.flags & LOADER_BATTERY_PRESENT) != 0;
	battery_charger_present = (sample.flags & LOADER_BATTERY_CHARGER_PRESENT) != 0;
	battery_charging = (sample.flags & LOADER_BATTERY_CHARGING) != 0;
	battery_soc_estimated = (sample.flags & LOADER_BATTERY_SOC_ESTIMATED) != 0;
	battery_charger_action = (int)sample.charger_action;
	battery_updates++;
}

/*
 * What the audio DSP's battery manager says (bsd/dev/hakios.adsp.c, with adsp=1 unless battmgr=0):
 * the values that Android shows, from where Android takes them. They are kept here for the sysctls
 * and passed on to the power source that iOS reads (iokit/Kernel/hakios.battery.cpp).
 */
static int battery_full_uah, battery_design_uah, battery_cycles, battery_source_dsp;

SYSCTL_INT(_kern_hakios, OID_AUTO, battery_full_uah, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_full_uah, 0, "the battery's full charge as the fuel gauge has learnt it, in uAh (0 if unknown)");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_design_uah, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_design_uah, 0, "the battery's charge as designed, in uAh (0 if unknown)");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_cycles, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_cycles, 0, "the battery's charge cycles (0 if unknown)");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_from_dsp, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_source_dsp, 0, "1 when the values come from the audio DSP's battery manager");

extern void HakiosBatteryReport(const void *state, unsigned size);     /* iokit/Kernel/hakios.battery.cpp */

static void
battery_report(const struct hakios_battery_state *b, bool from_dsp)
{
	int percent = (b->percent_hundredths + 50) / 100;

	battery_soc_percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
	battery_voltage_mv = b->voltage_uv / 1000;
	battery_current_ma = b->current_ua / 1000;
	battery_temperature_c = (b->temperature_hundredths + 50) / 100;
	battery_present = b->present != 0;
	battery_charger_present = b->external != 0;
	battery_charging = b->status == 1;      /* POWER_SUPPLY_STATUS_CHARGING */
	battery_soc_estimated = 0;
	battery_charger_action = b->status;
	if (b->full_uah > 0) {
		battery_full_uah = b->full_uah;
	}
	if (b->design_uah > 0) {
		battery_design_uah = b->design_uah;
	}
	if (b->cycles > 0) {
		battery_cycles = b->cycles;
	}
	battery_source_dsp = from_dsp;
	battery_updates++;
	HakiosBatteryReport(b, sizeof(*b));
}

void
hakios_battery_report(const struct hakios_battery_state *b)
{
	battery_report(b, true);
}

static void
battery_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (unsigned tick = 0;; tick++) {
		battery_poll();
		if (tick % 12 == 0) {
			printf("battery: SOC=%d%%%s, V=%d mV, I=%d mA, T=%d C, battery=%d charger=%d charging=%d "
			    "action=%d (%llu reads, %llu failed)\n", battery_soc_percent,
			    battery_soc_estimated ? " (voltage estimate)" : "", battery_voltage_mv,
			    battery_current_ma, battery_temperature_c, battery_present, battery_charger_present,
			    battery_charging, battery_charger_action, battery_updates, battery_failures);
		}
		delay_for_interval(5000, NSEC_PER_MSEC);
	}
}

/* Thyme FG Gen4 observer path, from printlndarling/hakios-thyme:
 * drivers/power/hakios.pmic.c. Gauge telemetry only, no charger controls.
 */
extern void hakios_tl(const char *, ...) __printflike(1, 2);

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

/* the arbiter, as drivers/input/hakios.buttons.c maps it */
#define ARB_CORE_PHYS           0x0c440000UL
#define ARB_CORE_SIZE           0x1100UL
#define ARB_OBSERVER_PHYS       0x0e600000UL
#define ARB_OBSERVER_SIZE       0x10000UL
#define ARB_SYSTEM              0
#define ARB_VERSION             0x000
#define ARB_VERSION_5           0x50000000u
#define ARB_VERSION_7           0x70000000u
#define ARB_FEATURES            0x004
#define ARB_CHANNEL(n)          (0x900 + 4 * (n))               /* [19:8] slave and peripheral */
#define ARB_MAX_CHANNELS        512
#define OBSERVER_COMMAND        0x00
#define OBSERVER_STATUS         0x08
#define OBSERVER_DATA0          0x18
#define OBSERVER_DATA1          0x1c
#define STATUS_DONE             0x1
#define STATUS_FAILURE          0x2
#define STATUS_DENIED           0x4
#define STATUS_DROPPED          0x8
#define COMMAND_READ            (1u << 27)
#define READ_TIMEOUT_US         2000

static vm_offset_t arb_core, arb_observer;

static bool
pmic_mapped(void)
{
	if (arb_core == 0) {
		arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
	}
	if (arb_observer == 0) {
		arb_observer = ml_io_map(ARB_OBSERVER_PHYS, ARB_OBSERVER_SIZE);
	}
	return arb_core != 0 && arb_observer != 0;
}

/* Read `count` (1 to 8) registers of the peripheral at channel `channel`, from register `reg`; NULL, or what went wrong. */
static const char *
spmi_read(uint32_t channel, uint16_t reg, uint8_t *bytes, uint32_t count)
{
	vm_offset_t ch = arb_observer + 0x10000UL * ARB_SYSTEM + 0x80UL * channel;
	uint64_t start = mach_absolute_time(), now, interval;
	uint32_t status, data[2];

	nanoseconds_to_absolutetime(READ_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	hakios_spmi_lock();
	wr(ch + OBSERVER_COMMAND, COMMAND_READ | (uint32_t)reg << 4 | (count - 1));
	do {
		status = rd(ch + OBSERVER_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	data[0] = (status == STATUS_DONE) ? rd(ch + OBSERVER_DATA0) : 0;
	data[1] = (status == STATUS_DONE && count > 4) ? rd(ch + OBSERVER_DATA1) : 0;
	hakios_spmi_unlock();

	if (!(status & STATUS_DONE)) {
		return "no answer";
	} else if (status & STATUS_DENIED) {
		return "denied";
	} else if (status & STATUS_FAILURE) {
		return "failed";
	} else if (status & STATUS_DROPPED) {
		return "dropped";
	}
	for (uint32_t i = 0; i < count; i++) {
		bytes[i] = (uint8_t)(data[i / 4] >> (8 * (i % 4)));
	}
	return NULL;
}

#define REG_TYPE                0x04
#define CHARGER_TYPE            0x02
#define CHARGER_SUBTYPE         0x80

/* The arbiter's channel for slave 2's peripheral at `base` (ppid = slave << 8 | base >> 8);
 * ARB_MAX_CHANNELS when the table has none. */
static uint32_t
peripheral_channel(uint16_t ppid)
{
	uint32_t channels = rd(arb_core + ARB_FEATURES) & 0x7ff;

	if (channels == 0 || channels > ARB_MAX_CHANNELS) {
		channels = ARB_MAX_CHANNELS;
	}
	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = rd(arb_core + ARB_CHANNEL(n));

		if (map != 0 && (uint16_t)((map >> 8) & 0xfff) == ppid) {
			return n;
		}
	}
	return ARB_MAX_CHANNELS;
}

/*
 * Thyme's PM8150B has FG Gen4 on slave 2 (MiCode alioth-r-oss: fg-reg.h,
 * fg-util.c). Voltage/current and SOC have shadow copies to detect updates
 * during a transfer. The RRADC temperature is read separately; Xiaomi's
 * Android driver gets temperature via SRAM, so retain both raw RRADC bytes
 * for comparison against that path. These reads use only the observer.
 */
#define FG_SOC_REG              0x4009
#define FG_SOC_RT_REG           0x4010
#define FG_SOC_READY            (1u << 1)
#define FG_VOLT_CURRENT_REG     0x41a0
#define FG_VOLT_CURRENT_COPY    0x41a6
#define FG_RRADC_TEMP_REG       0x4288
#define SMB5_PHASE_REG          0x1006
#define SMB5_BATIF_RT_REG       0x1210
#define SMB5_BATTERY_MISSING    ((1u << 4) | (1u << 5))
#define SMB5_USBIN_RT_REG       0x1310
#define SMB5_DCIN_RT_REG        0x1410

struct pmic_fg_channels {
	uint32_t soc, info, rradc, charger, batif, usbin, dcin;
};

static bool
pmic_peripheral_is(uint32_t channel, uint8_t type, uint8_t subtype)
{
	uint8_t actual[2];

	return channel != ARB_MAX_CHANNELS && spmi_read(channel, REG_TYPE, actual, sizeof(actual)) == NULL &&
	       actual[0] == type && actual[1] == subtype;
}

static bool
pmic_fg_channels(struct pmic_fg_channels *ch)
{
	ch->soc = peripheral_channel(0x240);
	ch->rradc = peripheral_channel(0x242);
	ch->batif = peripheral_channel(0x212);
	if (!pmic_peripheral_is(ch->soc, 0x0d, 0x10) || !pmic_peripheral_is(ch->rradc, 0x0d, 0x13) ||
	    ch->batif == ARB_MAX_CHANNELS) {
		return false;
	}
	ch->info = peripheral_channel(0x241);
	if (!pmic_peripheral_is(ch->info, 0x0d, 0x11)) {
		ch->info = ARB_MAX_CHANNELS;
	}
	ch->charger = peripheral_channel(0x210);
	ch->usbin = peripheral_channel(0x213);
	ch->dcin = peripheral_channel(0x214);
	return ch->info != ARB_MAX_CHANNELS &&
	       pmic_peripheral_is(ch->charger, CHARGER_TYPE, CHARGER_SUBTYPE) &&
	       ch->usbin != ARB_MAX_CHANNELS && ch->dcin != ARB_MAX_CHANNELS;
}

struct pmic_fg_sample {
	int soc, voltage_mv, current_ma;
	uint8_t temperature[2], soc_rt, phase, batif, usbin, dcin;
};

static const char *
pmic_fg_read_vi(uint32_t info, int *voltage_mv, int *current_ma)
{
	uint8_t vi[4], copy[4];
	const char *error;

	if (info == ARB_MAX_CHANNELS) {
		return "battery info peripheral unavailable";
	}
	for (unsigned attempt = 0; attempt < 3; attempt++) {
		if ((error = spmi_read(info, FG_VOLT_CURRENT_REG, vi, sizeof(vi))) != NULL ||
		    (error = spmi_read(info, FG_VOLT_CURRENT_COPY, copy, sizeof(copy))) != NULL) {
			return error;
		}
		if (memcmp(vi, copy, sizeof(vi)) == 0) {
			int16_t i = (int16_t)(vi[2] | ((uint16_t)vi[3] << 8));

			if (voltage_mv != NULL) {
				uint16_t v = vi[0] | ((uint16_t)vi[1] << 8);

				*voltage_mv = (int)((uint64_t)v * 122070 / 1000000);
			}
			*current_ma = (int)((int64_t)i * 488281 / 1000000);
			return NULL;
		}
	}
	return "voltage/current shadow registers disagree";
}

static const char *
pmic_fg_read_soc(uint32_t channel, int *percent)
{
	uint8_t soc[2];

	for (unsigned attempt = 0; attempt < 3; attempt++) {
		const char *error = spmi_read(channel, FG_SOC_REG, soc, sizeof(soc));

		if (error != NULL) {
			return error;
		}
		if (soc[0] == soc[1]) {
			*percent = (soc[0] * 100 + 127) / 255;
			return NULL;
		}
	}
	return "SOC shadow registers disagree";
}

static const char *
pmic_fg_read(const struct pmic_fg_channels *ch, struct pmic_fg_sample *sample)
{
	const char *error;

	if ((error = pmic_fg_read_soc(ch->soc, &sample->soc)) != NULL ||
	    (error = pmic_fg_read_vi(ch->info, &sample->voltage_mv, &sample->current_ma)) != NULL ||
	    (error = spmi_read(ch->rradc, FG_RRADC_TEMP_REG, sample->temperature, 2)) != NULL ||
	    (error = spmi_read(ch->soc, FG_SOC_RT_REG, &sample->soc_rt, 1)) != NULL ||
	    (error = spmi_read(ch->charger, SMB5_PHASE_REG, &sample->phase, 1)) != NULL ||
	    (error = spmi_read(ch->batif, SMB5_BATIF_RT_REG, &sample->batif, 1)) != NULL ||
	    (error = spmi_read(ch->usbin, SMB5_USBIN_RT_REG, &sample->usbin, 1)) != NULL ||
	    (error = spmi_read(ch->dcin, SMB5_DCIN_RT_REG, &sample->dcin, 1)) != NULL) {
		return error;
	}
	return NULL;
}

static const char *
pmic_fg_check_battery(const struct pmic_fg_channels *ch)
{
	uint8_t ready, batif;
	const char *error;

	if ((error = spmi_read(ch->soc, FG_SOC_RT_REG, &ready, 1)) != NULL ||
	    (error = spmi_read(ch->batif, SMB5_BATIF_RT_REG, &batif, 1)) != NULL) {
		return error;
	}
	return (ready & FG_SOC_READY) && !(batif & SMB5_BATTERY_MISSING) ? NULL : "gauge not ready or battery absent";
}

static const char *
pmic_fg_read_temperature(uint32_t channel, int *degrees)
{
	uint8_t raw;
	const char *error = spmi_read(channel, FG_RRADC_TEMP_REG, &raw, 1);

	if (error != NULL) {
		return error;
	}
	/* The Qualcomm FG Gen4 RRADC register reports signed whole degrees C. */
	*degrees = (int8_t)raw;
	return *degrees >= -40 && *degrees <= 100 ? NULL : "temperature out of range";
}


static void
thyme_fg_thread(void *arg, __unused wait_result_t result)
{
	const struct pmic_fg_channels *channels = arg;
	unsigned failures = 0;

	for (;;) {
		struct pmic_fg_sample sample;
		int temperature = 0;
		const char *error = pmic_fg_check_battery(channels);
		if (error == NULL) {
			error = pmic_fg_read(channels, &sample);
		}
		if (error == NULL) {
			error = pmic_fg_read_temperature(channels->rradc, &temperature);
		}
		if (error == NULL && (sample.voltage_mv < 2500 || sample.voltage_mv > 4800 ||
		    sample.current_ma < -10000 || sample.current_ma > 10000)) {
			error = "voltage or current out of range";
		}
		if (error == NULL && (sample.soc_rt & FG_SOC_READY) &&
		    !(sample.batif & SMB5_BATTERY_MISSING)) {
			const bool attached = (sample.usbin & (1u << 4)) != 0;
			/* Native FG sign is positive on discharge. IOPMPowerSource uses the opposite. */
			struct hakios_battery_state state = {
				.size = sizeof(state),
				.percent_hundredths = sample.soc * 100,
				.voltage_uv = sample.voltage_mv * 1000,
				.current_ua = -sample.current_ma * 1000,
				.temperature_hundredths = temperature * 100,
				.present = 1,
				.external = attached,
				.status = attached && sample.current_ma < -20 ? 1 :
				    !attached || sample.current_ma > 20 ? 2 : sample.soc == 100 ? 4 : 3,
			};
			battery_report(&state, false);
			hakios_tl("thyme fg: SOC=%d%% V=%d mV I=%d mA (positive=discharge) T=%d C USB=%u phase=%u failures=%u\n",
			    sample.soc, sample.voltage_mv, sample.current_ma, temperature, attached, sample.phase & 7u, failures);
		} else {
			hakios_tl("thyme fg: %s (%u failed)\n", error != NULL ? error : "gauge no longer ready", ++failures);
		}
		delay_for_interval(5000, NSEC_PER_MSEC);
	}
}

static void
thyme_fg_init(void)
{
	static struct pmic_fg_channels channels;
	thread_t thread;
	DTEntry chosen;
	const void *board;
	unsigned size;
	uint32_t enabled = 0, adsp = 0, battmgr = 1;

	if (!PE_parse_boot_argn("pmic_fg", &enabled, sizeof(enabled)) || enabled != 1) {
		return;
	}
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, "hakios-board", &board, &size) != kSuccess ||
	    size != sizeof("thyme") || memcmp(board, "thyme", sizeof("thyme")) != 0) {
		return;
	}
	/* Keep the established DSP source when a caller explicitly enables it. */
	PE_parse_boot_argn("adsp", &adsp, sizeof(adsp));
	PE_parse_boot_argn("battmgr", &battmgr, sizeof(battmgr));
	if (adsp != 0 && battmgr != 0) {
		return;
	}
	if (!pmic_mapped() || rd(arb_core + ARB_VERSION) < ARB_VERSION_5 ||
	    rd(arb_core + ARB_VERSION) >= ARB_VERSION_7 || !pmic_fg_channels(&channels)) {
		hakios_tl("thyme fg: PM8150B FG Gen4 identification failed\n");
		return;
	}
	if (kernel_thread_start(thyme_fg_thread, &channels, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
hakios_battery_init(void)
{
	uint32_t enabled = 0;
	uint64_t shared_pa = 0;
	vm_offset_t page;
	thread_t thread;

	thyme_fg_init();
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) return;
	if (!PE_parse_boot_argn("battery_shared_pa", &shared_pa, sizeof(shared_pa)) || shared_pa == 0) {
		printf("battery: xnuloader did not provide battery_shared_pa\n");
		return;
	}
	page = ml_io_map((vm_offset_t)(shared_pa & ~(LOADER_PAGE_SIZE - 1)), LOADER_PAGE_SIZE);
	shared_battery = (volatile struct loader_battery *)(page + (shared_pa & (LOADER_PAGE_SIZE - 1)));
	if (shared_battery->magic != LOADER_BATTERY_MAGIC || shared_battery->version != LOADER_BATTERY_VERSION ||
	    shared_battery->size < sizeof(struct loader_battery)) {
		printf("battery: bad xnuloader cache at %#llx (magic %#llx version %u size %u)\n", shared_pa,
		    shared_battery->magic, shared_battery->version, shared_battery->size);
		return;
	}
	printf("battery: Qualcomm UEFI cache at pa %#llx; polling every 5 seconds\n", shared_pa);
	if (kernel_thread_start(battery_thread, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
