/*
 * THYME DSI backlight control.
 *
 * The panel selected by the boot firmware is Xiaomi's "42 02 0a" command-mode
 * AMOLED panel. Its device tree says bl_ctrl_dcs and a 12-bit brightness range
 * (0 through 0xfff), so this driver sends DCS 0x51 through the DSI command DMA
 * path the firmware left enabled.
 *
 * The bootloader already powers the panel and its clocks. This driver only
 * verifies that the display block and its register bus are alive, maps DSI0,
 * and keeps the programmed brightness in kern.hakios.brightness. The userspace
 * CoreBrightness hooks translate iOS slider changes into writes to that sysctl.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <mach/mach_types.h>
#include <os/atomic_private.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <console/video_console.h>
#include <machine/machine_routines.h>
#include <sys/hakios.board.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>

extern struct vc_info vinfo;
extern uint64_t kvtophys(vm_offset_t);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern lck_mtx_t hakios_smmu_lock;
extern void loader_log_putc(char c);

#define GCC_PHYS                   hakios_board_addr("gcc", 0x00100000UL)
#define DISPCC_PHYS                hakios_board_addr("dispcc", 0x0af00000UL)
#define DSI0_PHYS                  hakios_board_addr("dsi0", 0x0ae94000UL)
#define INTF1_PHYS                 hakios_board_addr("intf", 0x0ae6b800UL)

#define INTF_TIMING_ENGINE_EN      0x000
#define INTF_TEAR_MDP_VSYNC_SEL    0x280
#define INTF_TEAR_TEAR_CHECK_EN    0x284
#define INTF_TEAR_SYNC_CONFIG_VSYNC 0x288
#define INTF_TEAR_SYNC_CONFIG_HEIGHT 0x28c
#define INTF_TEAR_SYNC_WRCOUNT     0x290
#define INTF_TEAR_VSYNC_INIT_VAL   0x294
#define INTF_TEAR_INT_COUNT_VAL    0x298
#define INTF_TEAR_SYNC_THRESH      0x29c
#define INTF_TEAR_START_POS        0x2a0
#define INTF_TEAR_OUT_LINE_COUNT   0x2ac
#define INTF_TEAR_LINE_COUNT       0x2b0
#define INTF_TEAR_AUTOREFRESH_CFG  0x2b4

#define GCC_DISP_AHB_CBCR          0x0b00c
#define DISPCC_MDSS_CORE_GDSCR     0x3000
#define DISPCC_MDSS_AHB_CBCR       0x2080

#define DSI_CTRL                   0x0004
#define DSI_STATUS                 0x0008
#define DSI_CMD_DMA_CTRL           0x0038
#define DSI_CMD_DMA_CTRL_LOW_POWER (1u << 26)   /* the device tree's dsi_lp_mode for the timing switch */
#define DSI_COMMAND_MODE_DMA_CTRL  0x003c
#define DSI_DMA_CMD_LENGTH         0x004c
#define DSI_TRIG_CTRL              0x0084
#define DSI_CMD_MODE_DMA_SW_TRIGGER 0x0090
#define DSI_INT_CTRL               0x0110
#define DSI_TEST_PATTERN_GEN_CTRL  0x015c
#define DSI_TEST_PATTERN_GEN_CMD_DMA_INIT_VAL 0x017c
#define DSI_TPG_DMA_FIFO_RESET     0x01ec

#define DSI_CTRL_ENABLE            (1u << 0)
#define DSI_CTRL_CMD_MODE_EN       (1u << 2)
#define DSI_STATUS_CMD_BUSY        ((1u << 1) | (1u << 2))
#define DSI_INT_CMD_DMA_DONE       (1u << 0)
#define DSI_INT_CMD_DMA_DONE_MASK  (1u << 24)

#define CBCR_ENABLE                (1u << 0)
#define CBCR_OFF                   (1u << 31)
#define GDSC_POWER_ON              (1u << 31)

#define THYME_BL_MIN_LEVEL         80u
#define THYME_BL_MAX_LEVEL         4095u
#define THYME_BL_DEFAULT_PERMILLE  600
#define THYME_BL_ANDROID_MAX       2047u

struct hakios_display_scan {
	int ok;
	uint32_t lines;
	uint32_t shown;
	uint32_t millihz;
	uint64_t line_ns, frame_ns;
};

static vm_offset_t gcc_map, dispcc_map, dsi0, intf1;
static struct hakios_display_scan te_scan;
static bool te_command_mode;
static uint32_t te_initial, te_idle_start;
static bool brightness_ready;
static int brightness_permille = THYME_BL_DEFAULT_PERMILLE;
static int backlight_factor = 1000;
static uint32_t brightness_last_level = ~0u;
static unsigned brightness_logs;

/*
 * The rate the framebuffer may use. It stays 60 until the full panel timing
 * sequence has actually been accepted: pacing at 90 into a panel that did not
 * switch produces the late-swap ghosting seen in the seq=1 runs.
 */
int hakios_panel_refresh_hz = 60;

/*
 * The framebuffer starts before this driver and announces the 60 Hz it sees
 * then. It offers this so that the new rate is announced after the panel has
 * actually switched. A framebuffer without it (another phone) leaves the weak
 * symbol undefined.
 */
/* Refresh rate is published directly via hakios_display_scan_start() before publishModes(). */

static LCK_GRP_DECLARE(brightness_lck_grp, "hakios-brightness");
static LCK_MTX_DECLARE(brightness_mtx, &brightness_lck_grp);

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

static inline uint32_t
rd(vm_offset_t base, uint32_t offset)
{
	return *(volatile uint32_t *)(base + offset);
}

static inline void
wr(vm_offset_t base, uint32_t offset, uint32_t value)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + offset) = value;
	__asm__ volatile("dsb osh" ::: "memory");
}

/*
 * A read of a clocked block while its clock is off can hang the interconnect.
 * Check GCC first, then DISPCC's power and AHB clock, before touching DSI.
 */
static bool
display_regs_alive(void)
{
	uint32_t value;

	if (gcc_map == 0 || dispcc_map == 0) {
		return false;
	}
	value = rd(gcc_map, GCC_DISP_AHB_CBCR & 0xfffu);
	if (value == ~0u || !(value & CBCR_ENABLE) || (value & CBCR_OFF)) {
		return false;
	}
	value = rd(dispcc_map, DISPCC_MDSS_CORE_GDSCR);
	if (value == ~0u || !(value & GDSC_POWER_ON)) {
		return false;
	}
	value = rd(dispcc_map, DISPCC_MDSS_AHB_CBCR);
	return value != ~0u && (value & CBCR_ENABLE) && !(value & CBCR_OFF);
}

static bool
clock_on(vm_offset_t base, uint32_t cbcr, const char *name)
{
	uint32_t value = rd(base, cbcr);

	if (value == ~0u) {
		return false;
	}
	if (!(value & CBCR_ENABLE) || (value & CBCR_OFF)) {
		wr(base, cbcr, value | CBCR_ENABLE);
		delay_for_interval(10, NSEC_PER_MSEC);
		value = rd(base, cbcr);
	}
	if (!(value & CBCR_ENABLE) || (value & CBCR_OFF)) {
		tell("display: the %s clock does not take (%#x): brightness unavailable\n", name, value);
		return false;
	}
	return true;
}

static uint32_t
permille_to_level(int permille)
{
	if (permille <= 0) {
		return THYME_BL_MIN_LEVEL;
	}
	if (permille >= 1000) {
		return THYME_BL_MAX_LEVEL;
	}
	return THYME_BL_MIN_LEVEL +
	    ((THYME_BL_MAX_LEVEL - THYME_BL_MIN_LEVEL) * (uint32_t)permille + 500u) / 1000u;
}

/*
 * Send a run of 32-bit words through the DSI command DMA path the firmware
 * left enabled. The first word is the packet header (0xc0, the 0x39
 * long-write data type and the payload length); the words after it are the
 * payload four bytes each, least significant byte first. The controller's DMA
 * and trigger state is restored whether the transfer finishes or not.
 */
static bool dsi_lp_command;      /* the panel's timing switch is a dsi_lp_mode command set */

static bool
dsi_send_words(const uint32_t *words, unsigned count)
{
	uint32_t old_dma_ctrl, old_trig, old_cmd_dma = 0;
	bool done = false;

	if (count == 0 || count > 9) {
		return false;
	}
	if (!brightness_ready || dsi0 == 0 || !display_regs_alive()) {
		return false;
	}
	if ((rd(dsi0, DSI_CTRL) & (DSI_CTRL_ENABLE | DSI_CTRL_CMD_MODE_EN)) !=
	    (DSI_CTRL_ENABLE | DSI_CTRL_CMD_MODE_EN)) {
		return false;
	}
	for (unsigned i = 0; i < 40; i++) {
		if (!display_regs_alive()) {
			return false;
		}
		if ((rd(dsi0, DSI_STATUS) & DSI_STATUS_CMD_BUSY) == 0) {
			break;
		}
		if (i == 39) {
			return false;
		}
		delay_for_interval(50, NSEC_PER_USEC);
	}

	old_dma_ctrl = rd(dsi0, DSI_COMMAND_MODE_DMA_CTRL);
	old_trig = rd(dsi0, DSI_TRIG_CTRL);
	if (dsi_lp_command) {
		old_cmd_dma = rd(dsi0, DSI_CMD_DMA_CTRL);
		wr(dsi0, DSI_CMD_DMA_CTRL, old_cmd_dma | DSI_CMD_DMA_CTRL_LOW_POWER);
	}
	wr(dsi0, DSI_INT_CTRL,
	    (rd(dsi0, DSI_INT_CTRL) & ~DSI_INT_CMD_DMA_DONE_MASK) | DSI_INT_CMD_DMA_DONE);
	if ((old_trig & 0xfu) != 0x4u) {
		wr(dsi0, DSI_TRIG_CTRL, (old_trig & ~0xfu) | 0x4u);
	}
	wr(dsi0, DSI_TEST_PATTERN_GEN_CTRL, 0x00030006u);
	for (unsigned i = 0; i < count; i++) {
		wr(dsi0, DSI_TEST_PATTERN_GEN_CMD_DMA_INIT_VAL, words[i]);
	}
	wr(dsi0, DSI_COMMAND_MODE_DMA_CTRL, (old_dma_ctrl & ~0xc0000000u) | 0x14000000u);
	wr(dsi0, DSI_DMA_CMD_LENGTH, count * 4u);
	wr(dsi0, DSI_CMD_MODE_DMA_SW_TRIGGER, 1u);
	for (unsigned i = 0; i < 100; i++) {
		if (rd(dsi0, DSI_INT_CTRL) & DSI_INT_CMD_DMA_DONE) {
			wr(dsi0, DSI_INT_CTRL,
			    (rd(dsi0, DSI_INT_CTRL) & ~DSI_INT_CMD_DMA_DONE_MASK) | DSI_INT_CMD_DMA_DONE);
			done = true;
			break;
		}
		delay_for_interval(50, NSEC_PER_USEC);
	}
	wr(dsi0, DSI_TEST_PATTERN_GEN_CTRL, 0u);
	wr(dsi0, DSI_TPG_DMA_FIFO_RESET, 1u);
	delay_for_interval(2, NSEC_PER_USEC);
	wr(dsi0, DSI_TPG_DMA_FIFO_RESET, 0u);
	wr(dsi0, DSI_COMMAND_MODE_DMA_CTRL, old_dma_ctrl);
	if ((old_trig & 0xfu) != 0x4u) {
		wr(dsi0, DSI_TRIG_CTRL, old_trig);
	}
	if (dsi_lp_command) {
		wr(dsi0, DSI_CMD_DMA_CTRL, old_cmd_dma);
	}
	return done;
}

/* One DCS long write: the command byte and its parameters, up to 32 bytes. */
static bool
dsi_send_long(const uint8_t *payload, unsigned length)
{
	uint32_t words[1 + 8];
	unsigned count = 1 + (length + 3) / 4;

	if (length == 0 || length > 32) {
		return false;
	}
	words[0] = 0xc0390000u | length;
	for (unsigned i = 1; i < count; i++) {
		words[i] = 0;
	}
	for (unsigned i = 0; i < length; i++) {
		words[1 + i / 4] |= (uint32_t)payload[i] << (8 * (i % 4));
	}
	return dsi_send_words(words, count);
}

/*
 * One DCS short write: data type 0x15 and one or two parameters. The panel's
 * timing-switch commands (0x2f and 0x26) use this form in the device tree;
 * sending them as long writes wedges the command DMA and every later
 * brightness command is skipped (logs/190626-run.log).
 */
static bool
dsi_send_short(const uint8_t *payload, unsigned length)
{
	uint32_t dt, word;

	if (length == 0 || length > 2) {
		return false;
	}
	/* MSM DSI command DMA short packet: 1 word = [cmd, param, dt, 0x80 (LAST, !LONG)] */
	dt = length == 2 ? 0x15u : 0x05u;
	word = 0x80000000u | (dt << 16) |
	    ((length == 2 ? (uint32_t)payload[1] : 0u) << 8) |
	    (uint32_t)payload[0];
	return dsi_send_words(&word, 1);
}

static void wait_dma_idle_brief(void);

static bool
send_backlight(uint32_t level)
{
	uint8_t payload[3];

	if (level > THYME_BL_MAX_LEVEL) {
		level = THYME_BL_MAX_LEVEL;
	}
	payload[0] = 0x51;
	payload[1] = (level >> 8) & 0xff;
	payload[2] = level & 0xff;
	wait_dma_idle_brief();
	return dsi_send_long(payload, sizeof(payload));
}

/*
 * The panel's own timing switch, from the live device tree's J2 panel node
 * (timing@0 60 Hz, timing@1 90 Hz): the vendor page F0, the B4 timing table
 * for the mode, then DCS 0x2f (the rate) and 0x26. The framebuffer must make
 * frames at the same rate (fb_hz=90); switching only the panel would leave a
 * 90 Hz scan behind 60 Hz content.
 */
static const uint8_t panel_page_f0[] = {
	0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
};
static const uint8_t panel_b4_60[] = {
	0xb4, 0xcb, 0xbb, 0xbb, 0xaa, 0x99, 0x77, 0x66, 0x00, 0x00,
	0x00, 0xb4, 0xd0, 0xd0, 0xd0, 0xd0, 0xd0, 0x86, 0x86, 0x3c,
	0x3c, 0xf2, 0xf2, 0xa8, 0xa8, 0x36, 0x36, 0x36, 0x36, 0x0a,
};
static const uint8_t panel_b4_90[] = {
	0xb4, 0x98, 0x88, 0x88, 0x77, 0x66, 0x55, 0x44, 0x00, 0x00,
	0x00, 0x60, 0xb8, 0xb8, 0xb8, 0xb8, 0xb8, 0xc8, 0xc8, 0xd8,
	0xd8, 0xe8, 0xe8, 0xf8, 0xf8, 0x48, 0x48, 0x48, 0x48, 0x0a,
};

/*
 * Panel 0A (qcom,mdss_dsi_j2s_mp_42_02_0a_dsc_cmd, primary on thyme):
 *   F0 page 0, B4 table, DCS 0x2f (0x01/0x04), DCS 0x26 (0x01/0x02).
 * Panel 0B (qcom,mdss_dsi_j2s_mp_42_02_0b_dsc_cmd):
 *   60 Hz -> DCS 0x2f 0x01; 90 Hz -> DCS 0x2f 0x02.
 *
 * NOTE: On SM8250 DSI TPG command-DMA FIFO, 1-word short packets (dsi_send_short)
 * are silently ignored by the panel, whereas 2-word DCS long writes (0x39,
 * dsi_send_long) reliably reach the panel (verified live via INTF_1 TE readout).
 * Wait for the DMA-idle window before each packet so command DMA never collides
 * with MDP autorefresh.
 *
 * sequence=0: Panel 0A full sequence via dsi_send_long (F0, B4, 2f 04/01, 26 02/01)
 * sequence=1: Panel 0B fallback via dsi_send_long (2f 02/01)
 */
static void
wait_dma_idle_brief(void)
{
	if (intf1 == 0 || !display_regs_alive()) {
		return;
	}
	for (unsigned w = 0; w < 200; w++) {
		if ((rd(intf1, INTF_TEAR_LINE_COUNT) & 0xffffu) >= 2340u) {
			return;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
}

static bool
send_panel_timing_cmd(uint32_t hz, uint32_t sequence)
{
	if (sequence == 1) {
		uint8_t rate_0b[2] = { 0x2f, hz >= 90 ? 0x02 : 0x01 };
		tell("display: THYME panel timing (0B long): 2f %#x\n", rate_0b[1]);
		wait_dma_idle_brief();
		return dsi_send_long(rate_0b, sizeof(rate_0b));
	}
	const uint8_t *b4 = hz >= 90 ? panel_b4_90 : panel_b4_60;
	uint8_t rate[2] = { 0x2f, hz >= 90 ? 0x04 : 0x01 };
	uint8_t mode[2] = { 0x26, hz >= 90 ? 0x02 : 0x01 };
	tell("display: THYME panel timing (0A long): F0 + B4 + 2f %#x + 26 %#x\n", rate[1], mode[1]);
	wait_dma_idle_brief();
	if (!dsi_send_long(panel_page_f0, sizeof(panel_page_f0))) return false;
	if (!dsi_send_long(b4, 30)) return false;
	if (!dsi_send_long(rate, sizeof(rate))) return false;
	return dsi_send_long(mode, sizeof(mode));
}

static bool
send_panel_timing(uint32_t hz, uint32_t sequence)
{
	bool ok;

	/* the device tree marks the timing-switch command as "dsi_lp_mode" */
	dsi_lp_command = true;
	ok = send_panel_timing_cmd(hz, sequence);
	dsi_lp_command = false;
	return ok;
}

SYSCTL_DECL(_kern_hakios);

/*
 * panel_dsi_probe=1: sample the DSI controller's status and TE registers after
 * the panel timing sequence. The INTF block is not readable on THYME
 * (display_probe hangs before user space), so the DSI controller is the only
 * live display block that can tell us where the panel's TE is.
 */
/*
 * panel_te_rate=1: count the edges of the panel's TE line (the device tree's platform-te-gpio,
 * pin 66) for about a second. A TE pulse starts every scan, so the count is the panel's real
 * refresh rate: neither the DSI status bits nor the INTF frame counter (not readable on THYME)
 * show it. A pin that never moves reads 0 edges.
 */
/*
 * panel_te_probe=1: count the edges of the panel's TE line itself. TE is the
 * panel's own "I am about to scan" pulse, so its rate is the panel's real
 * refresh rate — the only direct readout on THYME (the INTF block is unsafe
 * and the DSI status bits say nothing about the scan). The device tree's
 * platform-te-gpio is pin 66; the pad's IO register bit 0 is the level
 * whatever function the pin is muxed to. DCS 0x35 (set tear on) is sent
 * first because the panel may only drive TE once asked.
 */
static void
panel_te_count(const char *label)
{
	vm_offset_t tlmm = ml_io_map(0x0f100000, 0x100000);
	uint64_t began = 0, now = 0;
	unsigned edges = 0;
	uint32_t previous;

	if (tlmm == 0) {
		tell("display: TE %s: TLMM is not mapped\n", label);
		return;
	}
	previous = rd(tlmm, 0x1000 * 66 + 4) & 1u;
	absolutetime_to_nanoseconds(mach_absolute_time(), &began);
	do {
		for (unsigned n = 0; n < 20000; n++) {
			uint32_t level = rd(tlmm, 0x1000 * 66 + 4) & 1u;

			if (level != previous) {
				edges++;
				previous = level;
			}
		}
		absolutetime_to_nanoseconds(mach_absolute_time(), &now);
	} while (now - began < NSEC_PER_SEC);
	tell("display: TE %s: pin 66 config %#x, %u edges in %llu ms\n",
	    label, rd(tlmm, 0x1000 * 66), edges, (now - began) / NSEC_PER_MSEC);
}

static void
panel_te_probe(void)
{
	uint8_t te_on[2] = { 0x35, 0x00 };
	uint8_t te_on_both[2] = { 0x35, 0x02 };
	uint32_t dcs = 0, rate_gpio = 0;
	vm_offset_t tlmm;

	/* the read-only count: what the TE line does as the loader left it */
	panel_te_count("default");
	tlmm = ml_io_map(0x0f100000, 0x100000);
	if (tlmm != 0) {
		tell("display: TE probe: pin 50 (disp-rate) config %#x, level %u\n",
		    rd(tlmm, 0x1000 * 50), rd(tlmm, 0x1000 * 50 + 4) & 1u);
	}
	/*
	 * Both steps below change panel or pad state and are opt-in: a run that
	 * also re-muxed pin 66 hung the kernel (2026-11-09), so each is isolated
	 * and tested on its own.
	 */
	if (PE_parse_boot_argn("panel_te_dcs", &dcs, sizeof(dcs)) && dcs) {
		if (dsi_send_short(te_on, sizeof(te_on))) {
			delay_for_interval(20, NSEC_PER_MSEC);
			panel_te_count("after 0x35 00");
		}
		if (dsi_send_short(te_on_both, sizeof(te_on_both))) {
			delay_for_interval(20, NSEC_PER_MSEC);
			panel_te_count("after 0x35 02");
		}
	}
	/*
	 * The vendor display driver holds GPIO 50 (mi,mdss-dsi-panel-disp-rate-gpio)
	 * high as an output for the whole session; the loader leaves it
	 * unconfigured and low. Raise it and see whether the panel starts
	 * scanning the way the DSI switch asked.
	 */
	if (PE_parse_boot_argn("panel_rate_gpio", &rate_gpio, sizeof(rate_gpio)) && rate_gpio && tlmm != 0) {
		uint32_t config = rd(tlmm, 0x1000 * 50);

		wr(tlmm, 0x1000 * 50, (config & ~0x3cu) | (1u << 9) | (7u << 6));
		wr(tlmm, 0x1000 * 50 + 4, 2u);
		delay_for_interval(20, NSEC_PER_MSEC);
		tell("display: TE probe: pin 50 now config %#x, level %u\n",
		    rd(tlmm, 0x1000 * 50), rd(tlmm, 0x1000 * 50 + 4) & 1u);
		panel_te_count("after disp-rate gpio high");
	}
}

static void
panel_te_rate(void)
{
	vm_offset_t tlmm = ml_io_map(0x0f100000, 0x100000);
	const uint32_t pin = 66;
	uint32_t previous, bit0 = 0, bit2 = 0;
	uint64_t began = 0, now = 0, ns;

	if (tlmm != 0) {
		tell("display: TE pin %u: config %#x, level %u\n", pin, rd(tlmm, 0x1000 * pin),
		    rd(tlmm, 0x1000 * pin + 4) & 1);
	}
	if (!brightness_ready || dsi0 == 0 || !display_regs_alive()) {
		tell("display: TE rate: the DSI controller is not ready\n");
		return;
	}
	/*
	 * The DSI status bits 0 and 2 move with the command DMA. Their rate over a second, measured
	 * with the kernel's clock and no sleeps in the loop, says how often the panel's memory is
	 * pushed: the rate the panel really scans at.
	 */
	previous = rd(dsi0, DSI_STATUS);
	absolutetime_to_nanoseconds(mach_absolute_time(), &began);
	do {
		for (unsigned n = 0; n < 1000; n++) {
			uint32_t status = rd(dsi0, DSI_STATUS);
			uint32_t changed = status ^ previous;

			if (changed & 1u) {
				bit0++;
			}
			if (changed & 4u) {
				bit2++;
			}
			previous = status;
		}
		absolutetime_to_nanoseconds(mach_absolute_time(), &now);
	} while (now - began < NSEC_PER_SEC);
	ns = now - began;
	tell("display: DSI status over %llu ms: bit 0 changed %u times, bit 2 %u\n", ns / NSEC_PER_MSEC, bit0, bit2);
}

static void
dsi_probe(void)
{
	uint32_t transitions[32] = { 0 };
	uint32_t previous, te_ctl, te_start, te_end, te_cnt, trig, dma, int0, int1;

	if (!brightness_ready || dsi0 == 0 || !display_regs_alive()) {
		return;
	}
	delay_for_interval(200, NSEC_PER_MSEC);
	te_ctl = rd(dsi0, 0x00ac);
	te_start = rd(dsi0, 0x00b0);
	te_end = rd(dsi0, 0x00b4);
	te_cnt = rd(dsi0, 0x00b8);
	trig = rd(dsi0, DSI_TRIG_CTRL);
	dma = rd(dsi0, DSI_COMMAND_MODE_DMA_CTRL);
	int0 = rd(dsi0, DSI_INT_CTRL);
	previous = rd(dsi0, DSI_STATUS);
	for (unsigned n = 0; n < 1000; n++) {
		uint32_t status, changed;

		delay_for_interval(100, NSEC_PER_USEC);
		status = rd(dsi0, DSI_STATUS);
		changed = status ^ previous;
		for (unsigned bit = 0; bit < 32; bit++) {
			if (changed & (1u << bit)) {
				transitions[bit]++;
			}
		}
		previous = status;
	}
	int1 = rd(dsi0, DSI_INT_CTRL);
	tell("display: DSI probe: te_ctl=%#x start=%#x end=%#x cnt=%#x trig=%#x dma=%#x int0=%#x int1=%#x status=%#x\n",
	    te_ctl, te_start, te_end, te_cnt, trig, dma, int0, int1, previous);
	for (unsigned bit = 0; bit < 32; bit++) {
		if (transitions[bit] >= 3) {
			tell("display: DSI probe: status bit %u changed %u times in 100 ms\n", bit, transitions[bit]);
		}
	}
}

static void
apply_backlight_locked(const char *tag)
{
	uint32_t level;

	if (backlight_factor <= 0) {
		level = 0;
	} else {
		int eff = (brightness_permille * backlight_factor + 500) / 1000;
		level = permille_to_level(eff);
	}
	uint32_t last_level = os_atomic_load(&brightness_last_level, relaxed);
	if (level != last_level) {
		bool ok = false;
		for (unsigned attempt = 0; attempt < 3 && !ok; attempt++) {
			if (attempt != 0) {
				delay_for_interval(5, NSEC_PER_MSEC);
			}
			ok = send_backlight(level);
		}
		bool was_zero = (last_level == 0);
		if (ok) {
			os_atomic_store(&brightness_last_level, level, relaxed);
		}
		if (brightness_logs < 48 || !ok || level == 0 || was_zero) {
			brightness_logs++;
			tell("display: THYME backlight %s bright=%d factor=%d -> DCS 0x51 level %u (%s)\n",
			    tag, brightness_permille, backlight_factor, level, ok ? "ok" : "skipped");
		}
	}
}

static int
sysctl_brightness(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int value = brightness_permille, error;

	error = sysctl_io_number(req, value, sizeof(value), &value, NULL);
	if (error != 0 || req->newptr == 0) {
		return error;
	}
	if (value < 0) {
		value = 0;
	}
	if (value > 1000) {
		value = 1000;
	}
	lck_mtx_lock(&brightness_mtx);
	brightness_permille = value;
	apply_backlight_locked("slider");
	lck_mtx_unlock(&brightness_mtx);
	return 0;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, brightness,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, NULL, 0,
    sysctl_brightness, "I", "display brightness in permille (0..1000)");

static int
sysctl_backlight_factor(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int value = backlight_factor, error;

	error = sysctl_io_number(req, value, sizeof(value), &value, NULL);
	if (error != 0 || req->newptr == 0) {
		return error;
	}
	if (value < 0) {
		value = 0;
	}
	if (value > 1000) {
		value = 1000;
	}
	lck_mtx_lock(&brightness_mtx);
	backlight_factor = value;
	apply_backlight_locked("factor");
	lck_mtx_unlock(&brightness_mtx);
	return 0;
}

/* SLPI's under-OLED ALS reads Android's backlight scale. Use the last level
 * accepted by DSI so the panel floor and blanking are reflected in that value. */
int hakios_display_backlight_level_2047(void);
int
hakios_display_backlight_level_2047(void)
{
	uint32_t level = os_atomic_load(&brightness_last_level, relaxed);

	if (level == ~0u) {
		level = permille_to_level(THYME_BL_DEFAULT_PERMILLE);
	}
	return (level * THYME_BL_ANDROID_MAX + THYME_BL_MAX_LEVEL / 2) / THYME_BL_MAX_LEVEL;
}


/*
 * SM8250 DPU 6.0 command-mode TE synchronization (INTF_1 at 0x0ae6b800).
 * Reads only — never modifies bootloader DPU pipe/autorefresh registers.
 * Allows MiniIOMobileFramebuffer to lock VSync to the real panel TE and copy
 * the staging buffer strictly inside the DMA-idle window (zero tearing/ghosting).
 */
int
hakios_display_command_mode(void)
{
	return __atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE) && te_command_mode;
}

const struct hakios_display_scan *
hakios_display_scan(void)
{
	return __atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE) ? &te_scan : NULL;
}

uint32_t
hakios_display_line(uint32_t *frame)
{
	uint32_t raw, line;

	if (intf1 == 0 || !__atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE)) {
		return 0;
	}
	if (!display_regs_alive()) {
		tell("display: TE clock/power dropped; disabling TE sync\n");
		__atomic_store_n(&te_scan.ok, 0, __ATOMIC_RELEASE);
		intf1 = 0;
		return 0;
	}
	raw = rd(intf1, INTF_TEAR_INT_COUNT_VAL) & 0xffffu;
	if (frame != NULL) {
		*frame = 0;
	}
	line = raw >= te_initial ? raw - te_initial : 0;
	return line < te_scan.lines ? line : te_scan.lines - 1;
}

uint64_t
hakios_display_next_frame_ns(void)
{
	uint32_t line;

	if (!__atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE)) {
		return 0;
	}
	line = hakios_display_line(NULL);
	if (!__atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE)) {
		return 0;
	}
	return (uint64_t)(te_scan.lines - line) * te_scan.line_ns;
}

int
hakios_display_wait_copy(uint64_t copy_ns, uint64_t limit_ns)
{
	uint64_t start = mach_absolute_time(), elapsed;
	uint64_t budget;

	if (!hakios_display_command_mode()) {
		return 0;
	}
	if (copy_ns < 200000ULL) {
		copy_ns = 800000ULL;
	}
	uint64_t idle_ns = (uint64_t)(te_scan.lines > te_idle_start ? te_scan.lines - te_idle_start : 0) * te_scan.line_ns;
	if (te_scan.frame_ns < 13000000ULL) {
		budget = copy_ns + 150000ULL;
		if (idle_ns > 700000ULL && budget > idle_ns - 500000ULL) {
			budget = idle_ns - 500000ULL;
		}
	} else {
		budget = copy_ns + copy_ns / 4 + 400000ULL;
	}
	uint32_t early_check = te_idle_start > 16u ? te_idle_start - 16u : te_idle_start;
	for (;;) {
		uint32_t before = hakios_display_line(NULL);
		if (!__atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE)) {
			return 0;
		}
		uint32_t written = rd(intf1, INTF_TEAR_LINE_COUNT) & 0xffffu;
		uint32_t phase = hakios_display_line(NULL);
		if (!__atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE)) {
			return 0;
		}
		uint64_t used = (uint64_t)phase * te_scan.line_ns;
		if (phase >= before && phase >= early_check && written >= te_scan.shown &&
		    used < te_scan.frame_ns && budget < te_scan.frame_ns - used) {
			return 1;
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - start, &elapsed);
		if (elapsed >= limit_ns) {
			return 0;
		}
		uint64_t ahead = 0;
		if (phase < te_idle_start) {
			ahead = (uint64_t)(te_idle_start - phase) * te_scan.line_ns;
		} else if (used >= te_scan.frame_ns || budget >= te_scan.frame_ns - used) {
			ahead = (used < te_scan.frame_ns ? te_scan.frame_ns - used : 0) +
			    (uint64_t)te_idle_start * te_scan.line_ns;
		}
		/* Sleep coarsely until ~900 us before the DMA-idle window to absorb XNU
		 * timer jitter, then step in tightly with delay(10) so 90 Hz frames never
		 * overshoot the ~2.5 ms command-mode idle window.
		 */
		if (ahead > 1200000ULL) {
			uint64_t nap = ahead - 900000ULL;
			if (nap > limit_ns - elapsed) {
				nap = limit_ns - elapsed;
			}
			delay_for_interval((uint32_t)((nap + 999ULL) / 1000ULL), NSEC_PER_USEC);
		} else if (ahead > 300000ULL) {
			uint64_t nap = 100000ULL;
			if (nap > limit_ns - elapsed) {
				nap = limit_ns - elapsed;
			}
			delay_for_interval((uint32_t)((nap + 999ULL) / 1000ULL), NSEC_PER_USEC);
		} else {
			delay(10);
		}
	}
}

static bool
thyme_command_te_calibrate(const char *tag, bool publish)
{
	if (intf1 == 0 || !display_regs_alive()) {
		return false;
	}
	uint32_t eng = rd(intf1, INTF_TIMING_ENGINE_EN);
	uint32_t vsel = rd(intf1, INTF_TEAR_MDP_VSYNC_SEL);
	uint32_t ten = rd(intf1, INTF_TEAR_TEAR_CHECK_EN);
	uint32_t cfg = rd(intf1, INTF_TEAR_SYNC_CONFIG_VSYNC);
	uint32_t hgt = rd(intf1, INTF_TEAR_SYNC_CONFIG_HEIGHT);
	uint32_t wrc = rd(intf1, INTF_TEAR_SYNC_WRCOUNT);
	uint32_t ini = rd(intf1, INTF_TEAR_VSYNC_INIT_VAL);
	uint32_t thr = rd(intf1, INTF_TEAR_SYNC_THRESH);
	uint32_t pos = rd(intf1, INTF_TEAR_START_POS);
	uint32_t aut = rd(intf1, INTF_TEAR_AUTOREFRESH_CFG);

	tell("display: INTF1[%s] eng=%#x vsel=%#x ten=%#x cfg=%#x hgt=%#x wrc=%#x ini=%#x thr=%#x pos=%#x auto=%#x\n",
	    tag, eng, vsel, ten, cfg, hgt, wrc, ini, thr, pos, aut);

	if ((eng & 1u) || !(ten & 1u) || !(aut & 0x80000000u)) {
		tell("display: INTF1[%s]: not in command autorefresh mode\n", tag);
		return false;
	}
	uint32_t base_init = ini & 0xffffu;
	if (base_init < 500u || base_init > 4096u) {
		tell("display: INTF1[%s]: unexpected init_val=%u\n", tag, base_init);
		return false;
	}

	uint64_t start = mach_absolute_time(), prev_t = start, first_wrap = 0, last_wrap = 0;
	uint64_t line_time = 0, line_count = 0, elapsed = 0;
	uint32_t prev_raw = rd(intf1, INTF_TEAR_INT_COUNT_VAL) & 0xffffu;
	uint32_t raw_min = prev_raw, raw_max = prev_raw, busy_last = 0;
	unsigned wraps = 0, busy_samples = 0, idle_samples = 0;

	while (wraps < 6) {
		delay_for_interval(50, NSEC_PER_USEC);
		uint32_t raw = rd(intf1, INTF_TEAR_INT_COUNT_VAL) & 0xffffu;
		uint32_t written = rd(intf1, INTF_TEAR_LINE_COUNT) & 0xffffu;
		uint64_t now = mach_absolute_time(), interval;
		absolutetime_to_nanoseconds(now - start, &elapsed);
		if (elapsed > 220000000ULL) {
			break;
		}
		if ((rd(intf1, INTF_TEAR_INT_COUNT_VAL) & 0xffffu) < raw) {
			continue;
		}
		if (raw < raw_min) raw_min = raw;
		if (raw > raw_max) raw_max = raw;
		if (raw < prev_raw) {
			if (wraps++ == 0) {
				first_wrap = now;
			}
			last_wrap = now;
		} else if (raw > prev_raw) {
			absolutetime_to_nanoseconds(now - prev_t, &interval);
			line_time += interval;
			line_count += (raw - prev_raw);
		}
		uint32_t phase = raw >= base_init ? raw - base_init : 0;
		if (written > 0 && written < base_init) {
			if (phase > busy_last) busy_last = phase;
			busy_samples++;
		} else if (written >= base_init) {
			idle_samples++;
		}
		prev_raw = raw;
		prev_t = now;
	}

	if (wraps < 2 || line_count == 0 || busy_samples == 0 || idle_samples == 0) {
		tell("display: INTF1[%s]: calibration incomplete (wraps=%u raw=%u..%u busy=%u idle=%u)\n",
		    tag, wraps, raw_min, raw_max, busy_samples, idle_samples);
		return false;
	}
	absolutetime_to_nanoseconds(last_wrap - first_wrap, &elapsed);
	uint64_t frame_ns = elapsed / (wraps - 1);
	uint64_t line_ns = line_time / line_count;
	if (line_ns == 0 || frame_ns < NSEC_PER_SEC / 140 || frame_ns > NSEC_PER_SEC / 30) {
		tell("display: INTF1[%s]: implausible frame_ns=%llu line_ns=%llu\n", tag, frame_ns, line_ns);
		return false;
	}
	uint32_t lines = (uint32_t)(frame_ns / line_ns);
	uint32_t idle_start = busy_last + (frame_ns < 13000000ULL ? 8u : 24u);
	uint32_t millihz = (uint32_t)(1000000000000ULL / frame_ns);
	tell("display: THYME command TE[%s]: %u.%03u Hz, %llu ns/line, %u phase lines (raw %u..%u); DMA idle after %u (busy=%u idle=%u)\n",
	    tag, millihz / 1000u, millihz % 1000u, line_ns, lines, raw_min, raw_max, idle_start, busy_samples, idle_samples);

	if (publish && lines >= 800u && lines <= 8192u && idle_start < lines) {
		te_initial = base_init;
		te_idle_start = idle_start;
		te_scan.lines = lines;
		te_scan.shown = base_init;
		te_scan.millihz = millihz;
		te_scan.line_ns = line_ns;
		te_scan.frame_ns = frame_ns;
		te_command_mode = true;
		__atomic_store_n(&te_scan.ok, 1, __ATOMIC_RELEASE);
		return true;
	}
	return false;
}

/*
 * Strict read-only SM8250 DPU 6.0 topology probe (zero writes).
 * Every sub-block offset below is verified against thyme's device-tree.dtb
 * (qcom,mdss_mdp@ae00000, reg = <0x0ae00000 0x84208>):
 *   MDP_TOP: +0x1000 (size 0x494)
 *   CTL_0..5: +0x2000 + i*0x200 (size 0x1dc)
 *   VIG0..3: +0x5000, +0x7000, +0x9000, +0xb000 (size 0x1f8; qseedv3lite at +0xa00)
 *   DMA0..3: +0x25000, +0x27000, +0x29000, +0x2b000 (size 0x1f8)
 *   LM_0..1: +0x45000, +0x46000 (size 0x320)
 *   PP_0..1: +0x71000, +0x71800 (size 0xd4)
 *   DSC_0..1: +0x81000, +0x81400 (size 0x140)
 */
static void
thyme_dpu_readonly_probe(void)
{
	static const struct { const char *name; uint32_t off; bool vig; } pipes[] = {
		{ "VIG0", 0x05000, true  }, { "VIG1", 0x07000, true  },
		{ "VIG2", 0x09000, true  }, { "VIG3", 0x0b000, true  },
		{ "DMA0", 0x25000, false }, { "DMA1", 0x27000, false },
		{ "DMA2", 0x29000, false }, { "DMA3", 0x2b000, false },
	};
	vm_offset_t mdp, smmu;
	uint64_t vphys;

	if (!display_regs_alive()) {
		return;
	}
	vphys = vinfo.v_baseaddr ? kvtophys(vinfo.v_baseaddr) : 0;
	tell("display: DPU6 vinfo va=%#lx phys=%#llx %ux%u rowbytes=%u depth=%u\n",
	    (unsigned long)vinfo.v_baseaddr, (unsigned long long)vphys,
	    (unsigned)vinfo.v_width, (unsigned)vinfo.v_height,
	    (unsigned)vinfo.v_rowbytes, (unsigned)vinfo.v_depth);

	mdp = ml_io_map(0x0ae00000UL, 0x84000UL);
	if (mdp == 0) {
		tell("display: DPU6 map failed\n");
		return;
	}
	tell("display: DPU6 TOP mdss_ver=%#x mdp_ver=%#x clk_ctrl=%#x/%#x/%#x clk_st=%#x/%#x/%#x split=%#x\n",
	    rd(mdp, 0x0000), rd(mdp, 0x1000),
	    rd(mdp, 0x12ac), rd(mdp, 0x12b4), rd(mdp, 0x12bc),
	    rd(mdp, 0x12b0), rd(mdp, 0x12b8), rd(mdp, 0x12c0),
	    rd(mdp, 0x12f4));

	for (unsigned c = 0; c < 2; c++) {
		uint32_t base = 0x2000u + c * 0x200u;
		char buf[220];
		int n = snprintf(buf, sizeof(buf), "display: DPU6 CTL%u:", c);
		bool any = false;
		for (uint32_t off = 0; off <= 0x160u; off += 4u) {
			uint32_t v = rd(mdp, base + off);
			if (v == 0) {
				continue;
			}
			any = true;
			if (n > (int)sizeof(buf) - 28) {
				tell("%s\n", buf);
				n = snprintf(buf, sizeof(buf), "display: DPU6 CTL%u+:", c);
			}
			n += snprintf(buf + n, sizeof(buf) - (size_t)n, " %#x=%#x", off, v);
		}
		if (any) {
			tell("%s\n", buf);
		}
	}

	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		uint32_t b = pipes[i].off;
		uint32_t src_sz = rd(mdp, b + 0x00), img_sz = rd(mdp, b + 0x04);
		uint32_t src_xy = rd(mdp, b + 0x08), out_sz = rd(mdp, b + 0x0c);
		uint32_t out_xy = rd(mdp, b + 0x10), addr0  = rd(mdp, b + 0x14);
		uint32_t stride = rd(mdp, b + 0x24), fmt    = rd(mdp, b + 0x30);
		uint32_t unpack = rd(mdp, b + 0x34), op     = rd(mdp, b + 0x38);
		uint32_t cur0   = rd(mdp, b + 0x50);
		uint32_t qseed  = pipes[i].vig ? rd(mdp, b + 0xa00) : 0;
		if (src_sz || out_sz || addr0 || cur0) {
			tell("display: DPU6 %s(@%#x) src=%#x img=%#x sxy=%#x out=%#x oxy=%#x addr0=%#x cur0=%#x stride=%u fmt=%#x unp=%#x op=%#x qs=%#x\n",
			    pipes[i].name, b, src_sz, img_sz, src_xy, out_sz, out_xy,
			    addr0, cur0, stride, fmt, unpack, op, qseed);
		}
	}

	for (unsigned m = 0; m < 2; m++) {
		uint32_t b = 0x45000u + m * 0x1000u;
		uint32_t op = rd(mdp, b + 0x00), out_sz = rd(mdp, b + 0x04);
		if (op || out_sz) {
			tell("display: DPU6 LM%u op=%#x out=%#x\n", m, op, out_sz);
		}
	}
	for (unsigned p = 0; p < 2; p++) {
		uint32_t b = 0x71000u + p * 0x800u;
		uint32_t te = rd(mdp, b + 0x00), ar = rd(mdp, b + 0x30), dsc = rd(mdp, b + 0xa0);
		if (te || ar || dsc) {
			tell("display: DPU6 PP%u te=%#x auto=%#x dsc=%#x\n", p, te, ar, dsc);
		}
	}
	for (unsigned d = 0; d < 2; d++) {
		uint32_t b = 0x81000u + d * 0x400u;
		uint32_t cm = rd(mdp, b + 0x00), enc = rd(mdp, b + 0x04);
		if (cm || enc) {
			tell("display: DPU6 DSC%u common=%#x enc=%#x\n", d, cm, enc);
		}
	}

	smmu = ml_io_map(0x15000000UL, 0x2000UL);
	if (smmu != 0) {
		uint32_t idr0 = rd(smmu, 0x20);
		unsigned nsmr = idr0 == ~0u ? 0 : (idr0 & 0xffu);
		for (unsigned i = 0; i < nsmr && i < 128; i++) {
			uint32_t smr = rd(smmu, 0x800u + 4u * i);
			if (!(smr & (1u << 31))) {
				continue;
			}
			uint32_t sid = smr & 0x7fffu;
			/* SM8250 MDSS SIDs are 0x820 / 0x800..0x8ff or 0x400..0x4ff */
			if ((sid & 0xf00u) == 0x800u || (sid & 0xf00u) == 0x400u || sid < 0x100u) {
				tell("display: DPU6 SMMU SMR%u=%#x S2CR%u=%#x\n",
				    i, smr, i, rd(smmu, 0xc00u + 4u * i));
			}
		}
	}
}

/*
 * SM8250 DPU 6.0 Triple-Buffered Hardware Zero-Copy Page-Flipping on VIG0.
 *
 * Live Stage 1 hardware telemetry on thyme confirmed:
 *   - UEFI configures single pipe VIG0 (@+0x5000) -> LM0 (@+0x45000) -> DSC0 -> PP0 -> INTF1
 *   - Active scanout size in VIG0_SRC_SIZE / VIG0_OUT_SIZE / LM0_OUT_SIZE / INTF1 is
 *     1080 x 2340 (0x09240438), whereas UEFI GOP reported 1080 x 2400 (cropping 60 rows!)
 *   - CTL0 (@+0x2000) has CTL_TOP (+0x14) = 0x20000 (command mode) and CTL_FLUSH (+0x18),
 *     where BIT(0) latches VIG0 shadow registers atomically on the next TE autorefresh pulse
 *   - Display Reserved carveout at 0x9c000000 is 36 MB (cont_splash_region is 35 MB), easily
 *     holding 3 x 10 MB (0x00a00000, 2 MB aligned) scanout banks:
 *       Bank 0: 0x9c000000 (boot FB)
 *       Bank 1: 0x9ca00000
 *       Bank 2: 0x9d400000 (ends at 0x9de00000, < 0x9e300000)
 */
#define DPU_FLIP_BANKS          3u
#define DPU_FLIP_BASE_PHYS      0x9c000000u
#define DPU_FLIP_BANK_STRIDE    0x00a00000UL    /* 10 MB (2 MB block-aligned; > 1080*2400*4) */
#define DPU_FLIP_MAP_BYTES      0x02400000UL    /* 36 MB Display Reserved */
#define DPU_CTL0_FLUSH          0x02018u
#define DPU_CTL0_FLUSH_VIG0     (1u << 0)
#define DPU_VIG0_SRC0_ADDR      0x05014u
#define DPU_SMMU_FSR_FAULT      0xc00001feu

static vm_offset_t dpu_mdp_map;
static uint32_t dpu_panel_w, dpu_panel_h;
static uint32_t dpu_bank_phys[DPU_FLIP_BANKS];
static uint8_t *dpu_bank_va[DPU_FLIP_BANKS];
static unsigned dpu_active_bank, dpu_pending_bank;
static uint32_t dpu_flips_total;
static bool dpu_flip_ready;

/* Optional SMMU context bank override if UEFI's CB4 only mapped 10 MB instead of 36 MB */
static struct {
	vm_offset_t smmu, gr1, cb, tables;
	vm_size_t tables_size;
	unsigned smr_slot, cb_index;
	uint32_t old_s2cr, old_cbar, old_cba2r, old_cb[9];
	bool active;
} dpu_smmu_ext;
static const unsigned dpu_cb_regs[9] = { 0x00, 0x10, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38, 0x3c };

SYSCTL_UINT(_kern_hakios, OID_AUTO, dpu_flip_count,
    CTLFLAG_RD | CTLFLAG_ANYBODY, &dpu_flips_total, 0,
    "Number of DPU 6.0 hardware VIG0 zero-copy page flips");

static void
dpu_clean_dcache(vm_offset_t va, vm_size_t size)
{
	for (vm_size_t off = 0; off < size; off += 64) {
		__asm__ volatile("dc cvac, %0" :: "r"(va + off) : "memory");
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

static bool
dpu_smmu_install_36mb_identity(vm_offset_t smmu, unsigned smr_slot, uint32_t old_s2cr)
{
	uint32_t idr0 = rd(smmu, 0x20), idr1 = rd(smmu, 0x24);
	if (idr0 == ~0u || idr1 == ~0u) {
		return false;
	}
	unsigned nsmr = idr0 & 0xffu;
	unsigned contexts = idr1 & 0xffu;
	vm_size_t page = (idr1 & (1u << 31)) ? 0x10000UL : 0x1000UL;
	unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
	vm_offset_t gr1 = ml_io_map(0x15000000UL + page, 0x1000UL);
	if (gr1 == 0 || contexts == 0 || contexts > 128) {
		return false;
	}

	bool used[128] = { false };
	for (unsigned i = 0; i < nsmr && i < 128; i++) {
		uint32_t smr = rd(smmu, 0x800u + 4u * i);
		uint32_t s2cr = rd(smmu, 0xc00u + 4u * i);
		if ((smr & (1u << 31)) && ((s2cr >> 16) & 3u) == 0 && (s2cr & 0xffu) < 128) {
			used[s2cr & 0xffu] = true;
		}
	}

	vm_offset_t cb_map = 0;
	unsigned cb = contexts;
	for (unsigned c = 0; c < contexts; c++) {
		if (used[c]) {
			continue;
		}
		vm_offset_t m = ml_io_map(0x15000000UL + (vm_offset_t)(pages + c) * page, 0x1000UL);
		if (m == 0) {
			continue;
		}
		if (!(rd(m, 0x00) & 1u) && !(rd(m, 0x58) & DPU_SMMU_FSR_FAULT)) {
			cb_map = m;
			cb = c;
			break;
		}
	}
	if (cb == contexts || cb_map == 0) {
		return false;
	}

	/* 36 MB = eighteen 2 MB L3 tables (4 KB granule, identical to hakios.thyme_camera_dma.c) */
	const unsigned chunks = (unsigned)(DPU_FLIP_MAP_BYTES >> 21); /* 18 */
	vm_size_t tables_sz = round_page(8192UL + 4096UL * chunks);
	vm_offset_t tables = 0;
	if (kmem_alloc(kernel_map, &tables, tables_sz,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	uint64_t *l1 = (uint64_t *)tables;
	uint64_t *l2 = (uint64_t *)(tables + 4096UL);
	l1[(DPU_FLIP_BASE_PHYS >> 30) & 511u] = kvtophys((vm_offset_t)l2) | 3ULL;
	for (unsigned c = 0; c < chunks; c++) {
		uint64_t *l3 = (uint64_t *)(tables + 8192UL + 4096UL * c);
		uint64_t chunk_pa = (uint64_t)DPU_FLIP_BASE_PHYS + ((uint64_t)c << 21);
		l2[(chunk_pa >> 21) & 511u] = kvtophys((vm_offset_t)l3) | 3ULL;
		for (unsigned p = 0; p < 512u; p++) {
			uint64_t pa = chunk_pa + ((uint64_t)p << 12);
			l3[p] = pa | 3ULL | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11);
		}
	}
	dpu_clean_dcache(tables, tables_sz);

	dpu_smmu_ext.smmu = smmu;
	dpu_smmu_ext.gr1 = gr1;
	dpu_smmu_ext.cb = cb_map;
	dpu_smmu_ext.tables = tables;
	dpu_smmu_ext.tables_size = tables_sz;
	dpu_smmu_ext.smr_slot = smr_slot;
	dpu_smmu_ext.cb_index = cb;
	dpu_smmu_ext.old_s2cr = old_s2cr;
	dpu_smmu_ext.old_cbar = rd(gr1, 4u * cb);
	dpu_smmu_ext.old_cba2r = rd(gr1, 0x800u + 4u * cb);
	for (unsigned i = 0; i < 9; i++) {
		dpu_smmu_ext.old_cb[i] = rd(cb_map, dpu_cb_regs[i]);
	}

	wr(cb_map, 0x00, 0);
	wr(gr1, 0x800u + 4u * cb, 1u);
	wr(gr1, 4u * cb, (1u << 16) | (3u << 8) | (15u << 12));
	wr(cb_map, 0x10, 1u | (1u << 4) | (7u << 15));
	wr(cb_map, 0x30, 25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23));
	uint64_t ttbr = kvtophys(tables) | ((uint64_t)cb << 48);
	wr(cb_map, 0x20, (uint32_t)ttbr);
	wr(cb_map, 0x24, (uint32_t)(ttbr >> 32));
	wr(cb_map, 0x28, 0);
	wr(cb_map, 0x2c, 0);
	wr(cb_map, 0x38, 0xf404ff44u);
	wr(cb_map, 0x3c, 0);
	wr(cb_map, 0x70, 0);
	wr(cb_map, 0x74, 0);
	for (unsigned w = 0; w < 1000 && (rd(cb_map, 0x78) & 1u); w++) {
		delay(1);
	}
	wr(cb_map, 0x00, 1u | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 8) | (1u << 12));
	if (!(rd(cb_map, 0x00) & 1u)) {
		return false;
	}

	/* Switch SMR4's S2CR atomically during DMA-idle; 0x9c000000 is mapped in both CBs. */
	wait_dma_idle_brief();
	wr(smmu, 0xc00u + 4u * smr_slot, (old_s2cr & ~0x300ffu) | cb);
	dpu_smmu_ext.active = true;
	tell("display: DPU6 SMMU extended SMR%u -> CB%u (36 MB 1:1 at 0x9c000000)\n", smr_slot, cb);
	return true;
}

static void
dpu_smmu_restore_locked(void)
{
	if (!dpu_smmu_ext.active) {
		return;
	}
	wr(dpu_smmu_ext.smmu, 0xc00u + 4u * dpu_smmu_ext.smr_slot, dpu_smmu_ext.old_s2cr);
	uint32_t fault = rd(dpu_smmu_ext.cb, 0x58) & DPU_SMMU_FSR_FAULT;
	wr(dpu_smmu_ext.cb, 0x00, 0);
	if (fault) {
		wr(dpu_smmu_ext.cb, 0x58, fault);
	}
	for (unsigned i = 1; i < 9; i++) {
		wr(dpu_smmu_ext.cb, dpu_cb_regs[i], dpu_smmu_ext.old_cb[i]);
	}
	wr(dpu_smmu_ext.gr1, 4u * dpu_smmu_ext.cb_index, dpu_smmu_ext.old_cbar);
	wr(dpu_smmu_ext.gr1, 0x800u + 4u * dpu_smmu_ext.cb_index, dpu_smmu_ext.old_cba2r);
	wr(dpu_smmu_ext.cb, 0x00, dpu_smmu_ext.old_cb[0]);
	dpu_smmu_ext.active = false;
}

static bool
dpu_flip_test_bank2(vm_offset_t check_cb)
{
	bool latched = false;

	wr(dpu_mdp_map, DPU_VIG0_SRC0_ADDR, dpu_bank_phys[2]);
	wr(dpu_mdp_map, DPU_CTL0_FLUSH, DPU_CTL0_FLUSH_VIG0);
	for (unsigned i = 0; i < 350; i++) {
		if ((rd(dpu_mdp_map, DPU_CTL0_FLUSH) & DPU_CTL0_FLUSH_VIG0) == 0) {
			latched = true;
			break;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	/* Let one full refresh scan all 2340 rows from Bank 2 (0x9d400000) */
	delay_for_interval(14, NSEC_PER_MSEC);
	uint32_t fsr = check_cb != 0 ? (rd(check_cb, 0x58) & DPU_SMMU_FSR_FAULT) : 0;
	uint32_t far_lo = (check_cb != 0 && fsr != 0) ? rd(check_cb, 0x60) : 0;

	/* Restore Bank 0 before returning */
	wr(dpu_mdp_map, DPU_VIG0_SRC0_ADDR, dpu_bank_phys[0]);
	wr(dpu_mdp_map, DPU_CTL0_FLUSH, DPU_CTL0_FLUSH_VIG0);
	for (unsigned i = 0; i < 350; i++) {
		if ((rd(dpu_mdp_map, DPU_CTL0_FLUSH) & DPU_CTL0_FLUSH_VIG0) == 0) {
			break;
		}
		delay_for_interval(100, NSEC_PER_USEC);
	}
	if (fsr != 0 && check_cb != 0) {
		wr(check_cb, 0x58, fsr);
		tell("display: DPU6 flip test bank2 (%#x) faulted FSR=%#x FAR=%#x\n",
		    dpu_bank_phys[2], fsr, far_lo);
		return false;
	}
	return latched;
}

static void
thyme_dpu_flip_init(void)
{
	uint32_t fb_flip = 1;
	(void)PE_parse_boot_argn("fb_flip", &fb_flip, sizeof(fb_flip));

	if (!display_regs_alive() || vinfo.v_baseaddr == 0) {
		return;
	}
	dpu_mdp_map = ml_io_map(0x0ae00000UL, 0x84000UL);
	if (dpu_mdp_map == 0) {
		return;
	}

	/* Detect real active panel resolution from live VIG0_OUT_SIZE (1080 x 2340 on thyme) */
	uint32_t vig0_src  = rd(dpu_mdp_map, 0x5000);
	uint32_t vig0_out  = rd(dpu_mdp_map, 0x500c);
	uint32_t vig0_addr = rd(dpu_mdp_map, DPU_VIG0_SRC0_ADDR);
	uint32_t ctl0_lm0  = rd(dpu_mdp_map, 0x2000);
	uint32_t ctl0_top  = rd(dpu_mdp_map, 0x2014);
	uint32_t hw_w = vig0_out & 0xffffu;
	uint32_t hw_h = (vig0_out >> 16) & 0xffffu;
	if (hw_w == vinfo.v_width && hw_h >= 1800u && hw_h <= vinfo.v_height) {
		dpu_panel_w = hw_w;
		dpu_panel_h = hw_h;
		if (hw_h != vinfo.v_height) {
			tell("display: DPU6 active panel height %u (UEFI GOP reported %u; unclipping %u bottom rows)\n",
			    hw_h, (unsigned)vinfo.v_height, (unsigned)(vinfo.v_height - hw_h));
		}
	}

	if (fb_flip == 0) {
		tell("display: DPU6 hardware page-flipping disabled by fb_flip=0\n");
		return;
	}
	uint64_t vphys = kvtophys(vinfo.v_baseaddr);
	uint32_t eff_h = dpu_panel_h != 0 ? dpu_panel_h : (uint32_t)vinfo.v_height;
	size_t frame_bytes = (size_t)vinfo.v_rowbytes * eff_h;
	if (vphys != DPU_FLIP_BASE_PHYS || vig0_addr != DPU_FLIP_BASE_PHYS ||
	    vig0_src != vig0_out || (ctl0_lm0 & 7u) == 0 || !(ctl0_top & (1u << 17)) ||
	    frame_bytes == 0 || frame_bytes > DPU_FLIP_BANK_STRIDE) {
		tell("display: DPU6 flip skipped (vphys=%#llx addr=%#x src=%#x out=%#x lm0=%#x top=%#x bytes=%zu)\n",
		    (unsigned long long)vphys, vig0_addr, vig0_src, vig0_out, ctl0_lm0, ctl0_top, frame_bytes);
		return;
	}

	/* Locate MDSS SMMU stream (SID 0x820) to verify CB4 fault status during self-test */
	vm_offset_t smmu = ml_io_map(0x15000000UL, 0x2000UL);
	vm_offset_t uefi_cb = 0;
	unsigned mdp_slot = ~0u;
	uint32_t mdp_s2cr = 0;
	if (smmu != 0) {
		uint32_t idr0 = rd(smmu, 0x20), idr1 = rd(smmu, 0x24);
		unsigned nsmr = idr0 == ~0u ? 0 : (idr0 & 0xffu);
		vm_size_t page = (idr1 & (1u << 31)) ? 0x10000UL : 0x1000UL;
		unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
		for (unsigned i = 0; i < nsmr && i < 128; i++) {
			uint32_t smr = rd(smmu, 0x800u + 4u * i);
			if (!(smr & (1u << 31))) continue;
			uint32_t sid = smr & 0x7fffu, mask = (smr >> 16) & 0x7fffu;
			if (((sid ^ 0x820u) & ~mask) == 0) {
				mdp_slot = i;
				mdp_s2cr = rd(smmu, 0xc00u + 4u * i);
				if (((mdp_s2cr >> 16) & 3u) == 0) {
					unsigned cb_idx = mdp_s2cr & 0xffu;
					uefi_cb = ml_io_map(0x15000000UL + (vm_offset_t)(pages + cb_idx) * page, 0x1000UL);
					if (uefi_cb != 0) {
						tell("display: DPU6 UEFI CB%u SCTLR=%#x TTBR0=%#x:%08x FSR=%#x\n",
						    cb_idx, rd(uefi_cb, 0x00), rd(uefi_cb, 0x24), rd(uefi_cb, 0x20), rd(uefi_cb, 0x58));
					}
				}
				break;
			}
		}
	}
	if (uefi_cb != 0 && (rd(uefi_cb, 0x58) & DPU_SMMU_FSR_FAULT) != 0) {
		tell("display: DPU6 UEFI CB already has fault %#x; keeping TE-copy fallback\n", rd(uefi_cb, 0x58));
		return;
	}

	dpu_bank_phys[0] = DPU_FLIP_BASE_PHYS;
	dpu_bank_va[0]   = (uint8_t *)vinfo.v_baseaddr;
	for (unsigned b = 1; b < DPU_FLIP_BANKS; b++) {
		dpu_bank_phys[b] = DPU_FLIP_BASE_PHYS + (uint32_t)(b * DPU_FLIP_BANK_STRIDE);
		vm_offset_t va = ml_io_map_wcomb((vm_offset_t)dpu_bank_phys[b], DPU_FLIP_BANK_STRIDE);
		if (va == 0) {
			tell("display: DPU6 failed to map flip bank %u at %#x\n", b, dpu_bank_phys[b]);
			return;
		}
		dpu_bank_va[b] = (uint8_t *)va;
		memcpy(dpu_bank_va[b], dpu_bank_va[0], frame_bytes);
	}
	__asm__ volatile("dsb sy" ::: "memory");

	bool ok = dpu_flip_test_bank2(uefi_cb);
	if (!ok && smmu != 0 && mdp_slot != ~0u) {
		lck_mtx_lock(&hakios_smmu_lock);
		bool ext = dpu_smmu_install_36mb_identity(smmu, mdp_slot, mdp_s2cr);
		lck_mtx_unlock(&hakios_smmu_lock);
		if (ext) {
			ok = dpu_flip_test_bank2(dpu_smmu_ext.cb);
			if (!ok) {
				lck_mtx_lock(&hakios_smmu_lock);
				dpu_smmu_restore_locked();
				lck_mtx_unlock(&hakios_smmu_lock);
			}
		}
	}
	if (!ok) {
		tell("display: DPU6 flip verification failed; falling back to TE-idle copy\n");
		return;
	}

	dpu_active_bank = 0;
	dpu_pending_bank = 0;
	dpu_flip_ready = true;
	tell("display: DPU6 triple-buffered zero-copy page-flipping ENABLED (%u banks: %#x / %#x / %#x, %ux%u)\n",
	    DPU_FLIP_BANKS, dpu_bank_phys[0], dpu_bank_phys[1], dpu_bank_phys[2],
	    (unsigned)vinfo.v_width, eff_h);
}

void hakios_display_panel_size(uint32_t *width, uint32_t *height);
void
hakios_display_panel_size(uint32_t *width, uint32_t *height)
{
	if (width != NULL) *width = dpu_panel_w;
	if (height != NULL) *height = dpu_panel_h;
}

int hakios_display_flip_enabled(void);
int
hakios_display_flip_enabled(void)
{
	return dpu_flip_ready ? 1 : 0;
}

uint8_t *hakios_display_flip_back_buffer(unsigned *out_bank, uint8_t **out_front_va);
uint8_t *
hakios_display_flip_back_buffer(unsigned *out_bank, uint8_t **out_front_va)
{
	if (!dpu_flip_ready || dpu_mdp_map == 0) {
		return NULL;
	}
	if (display_regs_alive() && (rd(dpu_mdp_map, DPU_CTL0_FLUSH) & DPU_CTL0_FLUSH_VIG0) == 0) {
		dpu_active_bank = dpu_pending_bank;
	}
	unsigned next = (dpu_pending_bank + 1u) % DPU_FLIP_BANKS;
	if (out_bank != NULL) *out_bank = next;
	if (out_front_va != NULL) *out_front_va = dpu_bank_va[dpu_pending_bank];
	return dpu_bank_va[next];
}

int hakios_display_flip_commit(unsigned bank, uint64_t *out_wait_ns);
int
hakios_display_flip_commit(unsigned bank, uint64_t *out_wait_ns)
{
	uint64_t start = mach_absolute_time(), elapsed = 0;

	if (!dpu_flip_ready || dpu_mdp_map == 0 || bank >= DPU_FLIP_BANKS || !display_regs_alive()) {
		return 0;
	}
	/*
	 * If a previous flip is already queued in VIG0's shadow register and awaiting TE,
	 * wait until that TE latches it so 90 fps animations pace smoothly at 1 frame/refresh
	 * without overwriting an unshown frame.
	 */
	if ((rd(dpu_mdp_map, DPU_CTL0_FLUSH) & DPU_CTL0_FLUSH_VIG0) != 0) {
		const uint64_t limit_ns = te_scan.frame_ns != 0 ? te_scan.frame_ns * 3 / 2 : 20000000ULL;
		while ((rd(dpu_mdp_map, DPU_CTL0_FLUSH) & DPU_CTL0_FLUSH_VIG0) != 0) {
			absolutetime_to_nanoseconds(mach_absolute_time() - start, &elapsed);
			if (elapsed >= limit_ns || !display_regs_alive()) {
				if (out_wait_ns != NULL) *out_wait_ns = elapsed;
				return 0;
			}
			uint64_t ahead = hakios_display_next_frame_ns();
			if (ahead > 900000ULL) {
				uint64_t nap = ahead - 650000ULL;
				if (nap > limit_ns - elapsed) nap = limit_ns - elapsed;
				delay_for_interval((uint32_t)((nap + 999ULL) / 1000ULL), NSEC_PER_USEC);
			} else if (ahead > 200000ULL) {
				delay_for_interval(80, NSEC_PER_USEC);
			} else {
				delay(10);
			}
		}
		dpu_active_bank = dpu_pending_bank;
		/* Step 30 us clear of the TE latch edge before programming the next shadow address */
		delay(30);
	} else {
		dpu_active_bank = dpu_pending_bank;
	}

	wr(dpu_mdp_map, DPU_VIG0_SRC0_ADDR, dpu_bank_phys[bank]);
	wr(dpu_mdp_map, DPU_CTL0_FLUSH, DPU_CTL0_FLUSH_VIG0);
	dpu_pending_bank = bank;
	dpu_flips_total++;

	absolutetime_to_nanoseconds(mach_absolute_time() - start, &elapsed);
	if (out_wait_ns != NULL) {
		*out_wait_ns = elapsed;
	}
	return 1;
}

void hakios_display_quiesce(void);
void
hakios_display_quiesce(void)
{
	if (!dpu_flip_ready || dpu_mdp_map == 0) {
		return;
	}
	dpu_flip_ready = false;
	if (display_regs_alive()) {
		unsigned shown = dpu_pending_bank;
		uint32_t eff_h = dpu_panel_h != 0 ? dpu_panel_h : (uint32_t)vinfo.v_height;
		size_t bytes = (size_t)vinfo.v_rowbytes * eff_h;
		if (shown != 0 && shown < DPU_FLIP_BANKS && dpu_bank_va[0] != NULL && dpu_bank_va[shown] != NULL) {
			memcpy(dpu_bank_va[0], dpu_bank_va[shown], bytes);
			__asm__ volatile("dsb sy" ::: "memory");
		}
		wr(dpu_mdp_map, DPU_VIG0_SRC0_ADDR, DPU_FLIP_BASE_PHYS);
		wr(dpu_mdp_map, DPU_CTL0_FLUSH, DPU_CTL0_FLUSH_VIG0);
		for (unsigned i = 0; i < 250 && (rd(dpu_mdp_map, DPU_CTL0_FLUSH) & DPU_CTL0_FLUSH_VIG0); i++) {
			delay(100);
		}
	}
	if (dpu_smmu_ext.active) {
		const bool lock = ml_get_interrupts_enabled() != FALSE;
		if (lock) lck_mtx_lock(&hakios_smmu_lock);
		dpu_smmu_restore_locked();
		if (lock) lck_mtx_unlock(&hakios_smmu_lock);
	}
	tell("display: DPU6 flip quiesced to 0x9c000000 (%u flips shown)\n", dpu_flips_total);
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, backlight_factor,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, NULL, 0,
    sysctl_backlight_factor, "I", "display backlight factor in permille (0=off..1000=full)");

void
hakios_brightness_init(void)
{
	DTEntry chosen;
	const void *board;
	unsigned size;
	uint32_t control;

	if (brightness_ready) {
		return;
	}
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, "hakios-board", &board, &size) != kSuccess ||
	    size != 6 || memcmp(board, "thyme", 5) != 0) {
		tell("display: brightness board mismatch\n");
		return;
	}

	gcc_map = ml_io_map(GCC_PHYS + (GCC_DISP_AHB_CBCR & 0xfffu), 0x1000);
	if (gcc_map == 0 ||
	    !clock_on(gcc_map, GCC_DISP_AHB_CBCR & 0xfffu, "display controller bus")) {
		return;
	}
	dispcc_map = ml_io_map(DISPCC_PHYS, 0x4000);
	if (dispcc_map == 0 ||
	    !(rd(dispcc_map, DISPCC_MDSS_CORE_GDSCR) & GDSC_POWER_ON) ||
	    !clock_on(dispcc_map, DISPCC_MDSS_AHB_CBCR, "display registers bus")) {
		tell("display: brightness unavailable: display block is not powered\n");
		return;
	}
	dsi0 = ml_io_map(DSI0_PHYS, 0x1000);
	if (dsi0 == 0 || !display_regs_alive()) {
		tell("display: brightness unavailable: DSI0 is not mapped or alive\n");
		return;
	}
	control = rd(dsi0, DSI_CTRL);
	if ((control & (DSI_CTRL_ENABLE | DSI_CTRL_CMD_MODE_EN)) !=
	    (DSI_CTRL_ENABLE | DSI_CTRL_CMD_MODE_EN)) {
		tell("display: brightness unavailable: DSI_CTRL=%#x is not command mode\n", control);
		return;
	}

	brightness_ready = true;
	{
		uint32_t dpu_probe = 1;
		(void)PE_parse_boot_argn("dpu_probe", &dpu_probe, sizeof(dpu_probe));
		if (dpu_probe != 0) {
			thyme_dpu_readonly_probe();
		}
	}
	{
		/* Map SM8250 DPU INTF_1 (0x0ae6b800) using 16 KB page alignment */
		vm_offset_t intf_page = ml_io_map((vm_offset_t)(INTF1_PHYS & ~0x3fffUL), 0x4000);
		if (intf_page != 0) {
			intf1 = intf_page + (vm_offset_t)(INTF1_PHYS & 0x3fffUL);
		}
	}
	uint32_t te_sync = 1;
	(void)PE_parse_boot_argn("fb_te_sync", &te_sync, sizeof(te_sync));
	if (intf1 != 0) {
		(void)thyme_command_te_calibrate("before", false);
	}
	uint32_t fb_hz = 0;
	/* the thyme panel's hardware is 90 Hz at most (the device tree's 0x78 entry is not this panel's) */
	if (PE_parse_boot_argn("fb_hz", &fb_hz, sizeof(fb_hz)) && (fb_hz == 60 || fb_hz == 90)) {
		uint32_t forced_seq = 99;
		(void)PE_parse_boot_argn("panel_seq", &forced_seq, sizeof(forced_seq));
		bool switched = false;
		bool te_ok = false;
		uint32_t used_seq = 0;

		/* Auto-try Panel 0A long (seq 0) and Panel 0B long fallback (seq 1) until TE confirms 90 Hz */
		uint32_t first_seq = forced_seq <= 1 ? forced_seq : 0;
		uint32_t last_seq = forced_seq <= 1 ? forced_seq : (fb_hz >= 90 ? 1 : 0);
		for (uint32_t seq = first_seq; seq <= last_seq; seq++) {
			bool sent = false;
			for (unsigned attempt = 0; attempt < 5 && !sent; attempt++) {
				if (attempt != 0) delay_for_interval(20, NSEC_PER_MSEC);
				sent = send_panel_timing(fb_hz, seq);
			}
			used_seq = seq;
			if (sent) switched = true;
			delay_for_interval(80, NSEC_PER_MSEC);
			if (intf1 != 0 && te_sync != 0) {
				char tag[24];
				snprintf(tag, sizeof(tag), "after-s%u", seq);
				te_ok = thyme_command_te_calibrate(tag, true);
				if (te_ok && (fb_hz < 90 || te_scan.millihz >= 80000u)) {
					break;
				}
				/* If Panel 0B fallback lowered a 0A panel below 58 Hz (e.g. 55 Hz), restore 60 Hz */
				if (seq == 1 && te_ok && te_scan.millihz < 58000u) {
					(void)send_panel_timing(60, 0);
					delay_for_interval(80, NSEC_PER_MSEC);
					te_ok = thyme_command_te_calibrate("restore-60", true);
				}
			} else if (sent) {
				break;
			}
		}
		if (te_ok) {
			/* Lock framebuffer refresh rate to the REAL measured hardware TE rate */
			uint32_t measured_hz = (te_scan.millihz + 500u) / 1000u;
			/* Round 59.4..60.4 -> 60, 89.0..90.5 -> 90 for clean CoreAnimation cadence */
			if (measured_hz >= 87u && measured_hz <= 92u) measured_hz = 90u;
			else if (measured_hz >= 58u && measured_hz <= 62u) measured_hz = 60u;
			hakios_panel_refresh_hz = (int)measured_hz;
		} else if (switched && fb_hz >= 90) {
			hakios_panel_refresh_hz = (int)fb_hz;
		}
		tell("display: THYME panel timing %u Hz seq=%u (%s), TE=%s (%u.%03u Hz), framebuffer rate %d Hz\n",
		    fb_hz, used_seq, switched ? "ok" : "skipped", te_ok ? "synced" : "off",
		    te_scan.millihz / 1000u, te_scan.millihz % 1000u, hakios_panel_refresh_hz);
	} else if (intf1 != 0 && te_sync != 0) {
		if (thyme_command_te_calibrate("default", true)) {
			hakios_panel_refresh_hz = (int)((te_scan.millihz + 500u) / 1000u);
		}
	}
	uint32_t level = permille_to_level(brightness_permille);
	bool ok = false;
	for (unsigned attempt = 0; attempt < 5 && !ok; attempt++) {
		if (attempt != 0) {
			delay_for_interval(10, NSEC_PER_MSEC);
		}
		ok = send_backlight(level);
	}
	if (ok) {
		os_atomic_store(&brightness_last_level, level, relaxed);
	}
	tell("display: THYME brightness ready: DSI_CTRL=%#x, %d permille -> level %u (%s)\n",
	    control, brightness_permille, level, ok ? "ok" : "skipped");
	thyme_dpu_flip_init();
	uint32_t dsi_probe_enabled = 0;
	if (PE_parse_boot_argn("panel_dsi_probe", &dsi_probe_enabled, sizeof(dsi_probe_enabled)) &&
	    dsi_probe_enabled) {
		dsi_probe();
	}
	uint32_t te_probe_enabled = 0;
	if (PE_parse_boot_argn("panel_te_probe", &te_probe_enabled, sizeof(te_probe_enabled)) && te_probe_enabled) {
		panel_te_probe();
	}
	uint32_t te_rate_enabled = 0;
	if (PE_parse_boot_argn("panel_te_rate", &te_rate_enabled, sizeof(te_rate_enabled)) && te_rate_enabled) {
		panel_te_rate();
	}
}
/* Compatibility shims for MiniIOMobileFramebuffer.cpp */
int hakios_display_scan_start(void);
int
hakios_display_scan_start(void)
{
	if (!brightness_ready) {
		hakios_brightness_init();
	}
	return __atomic_load_n(&te_scan.ok, __ATOMIC_ACQUIRE);
}

int hakios_display_wait_lines(uint32_t first, uint32_t last, uint64_t limit_ns);
int
hakios_display_wait_lines(uint32_t first, uint32_t last, uint64_t limit_ns)
{
	(void)first;
	(void)last;
	return hakios_display_wait_copy(0, limit_ns);
}
