/*
 * simavr hardware-in-the-loop testbench for the Two-Channel RC Servo Mixer
 * Supports both ATtiny45 (build/attiny45/servo_mixer.elf) and
 * ATtiny2313 (build/attiny2313/servo_mixer.elf) at 8 MHz (5.0 V VCC).
 *
 * Features:
 *   - Runs the exact compiled AVR firmware at 8 MHz on simavr
 *   - Virtual 50 Hz RC receiver driving CH1 (Elevator) & CH2 (Aileron) in both
 *     staggered (PPM/FM) and simultaneous (2.4 GHz) modes, plus glitch & stuck-HIGH
 *     fault injection
 *   - Cycle-accurate (0.125 us resolution) pulse-width, period, and jitter
 *     measurement on hardware timer outputs OUT1 (OC0A/OC1A) and OUT2 (OC0B/OC1B),
 *     plus status LED analyzer
 *   - 6 automated verification scenarios covering startup, mixing truth table,
 *     simultaneous-edge jitter, glitch rejection, failsafe, and dynamic flight
 *   - Optional CSV telemetry export and GTKWave VCD waveform capture
 */

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim_avr.h"
#include "sim_cycle_timers.h"
#include "sim_elf.h"
#include "sim_irq.h"
#include "sim_vcd_file.h"
#include "avr_extint.h"
#include "avr_ioport.h"
#include "avr_timer.h"

#define F_CPU_HZ         8000000U
#define VCC_MV           5000U
#define CYCLES_PER_US    8U

/* ATtiny45 TCCR0A data-space address (_SFR_IO8(0x2A) -> 0x4A) */
#define T45_TCCR0A_ADDR  0x4AU

/* Fast no-op sleep so SLEEP_MODE_IDLE runs at maximum host speed */
static void fast_sleep(avr_t *avr, avr_cycle_count_t how_long)
{
	(void)avr;
	(void)how_long;
}

/* Suppress verbose simavr startup chatter unless errors occur */
static void quiet_logger(avr_t *avr, const int level, const char *format, va_list ap)
{
	(void)avr;
	if (level <= LOG_ERROR) {
		vfprintf(stderr, format, ap);
	}
}

typedef struct {
	const char *mcu_name;
	int is_attiny45;
	char ch1_port;
	uint8_t ch1_pin;
	char ch2_port;
	uint8_t ch2_pin;
	char out_timer;
	char led_port;
	uint8_t led_pin;
	double expected_frame_us;
	double simult_tol_us;
} mcu_pinmap_t;

static int get_pinmap(const char *mcu, mcu_pinmap_t *pm)
{
	if (strcmp(mcu, "attiny45") == 0) {
		pm->mcu_name          = "attiny45";
		pm->is_attiny45       = 1;
		pm->ch1_port          = 'B'; pm->ch1_pin = 3U; /* PB3 (PCINT3) */
		pm->ch2_port          = 'B'; pm->ch2_pin = 4U; /* PB4 (PCINT4) */
		pm->out_timer         = '0';                   /* Timer0 OC0A/OC0B (PB0/PB1) */
		pm->led_port          = 'B'; pm->led_pin = 2U; /* PB2 */
		pm->expected_frame_us = 19968.0;               /* 78 * 256 us */
		pm->simult_tol_us     = 4.0;                   /* Shared PCINT captures both at once */
		return 0;
	}
	if (strcmp(mcu, "attiny2313") == 0) {
		pm->mcu_name          = "attiny2313";
		pm->is_attiny45       = 0;
		pm->ch1_port          = 'D'; pm->ch1_pin = 2U; /* PD2 (INT0) */
		pm->ch2_port          = 'D'; pm->ch2_pin = 3U; /* PD3 (INT1) */
		pm->out_timer         = '1';                   /* Timer1 OC1A/OC1B (PB3/PB4) */
		pm->led_port          = 'B'; pm->led_pin = 0U; /* PB0 */
		pm->expected_frame_us = 20000.0;               /* ICR1 = 19999 */
		pm->simult_tol_us     = 10.0;                  /* Separate INT0/INT1 vectors (~6 us skew) */
		return 0;
	}
	return -1;
}

typedef struct {
	uint8_t state;
	uint64_t rise_cycle;
	uint64_t prev_rise_cycle;
	uint8_t has_rise;
	uint8_t has_prev_rise;
	uint64_t pulse_count;
	double last_width_us;
	double last_period_us;
	/* Window statistics (resettable) */
	uint64_t win_count;
	double win_min_us;
	double win_max_us;
	double win_sum_us;
} pwm_capture_t;

typedef struct {
	avr_t *avr;
	mcu_pinmap_t pinmap;

	/* Input pin IRQs (plus EXTINT relay IRQs on ATtiny2313) */
	avr_irq_t *ch1_irq;
	avr_irq_t *ch2_irq;
	avr_irq_t *ch1_ext_irq;
	avr_irq_t *ch2_ext_irq;

	/* Hardware timer compare output IRQs & status LED IRQ */
	avr_irq_t *out1_comp_irq;
	avr_irq_t *out2_comp_irq;
	avr_irq_t *led_irq;

	/* Clean reconstructed output IRQs for VCD trace export */
	avr_irq_t *vcd_out_irqs;

	/* Virtual RC receiver generator configuration */
	uint32_t rx_frame_us;
	uint32_t ch2_offset_us;  /* 0 = simultaneous (2.4 GHz), >0 = staggered (PPM) */
	uint8_t ch1_enable;
	uint8_t ch2_enable;
	uint8_t ch1_stuck_high;
	uint8_t ch2_stuck_high;
	uint32_t ch1_width_us;
	uint32_t ch2_width_us;

	/* Captured firmware outputs */
	pwm_capture_t out1;
	pwm_capture_t out2;

	/* Status LED tracking */
	uint8_t led_state;
	uint64_t led_rising_edges;
	uint64_t led_high_cycles;
	uint64_t led_last_change_cycle;

	uint8_t wdt_reset_seen;

	/* Optional CSV & VCD logging */
	FILE *csv_fp;
	avr_vcd_t vcd;
	int vcd_active;
} sim_ctx_t;

static double sim_time_s(const sim_ctx_t *ctx)
{
	return (double)ctx->avr->cycle / (double)F_CPU_HZ;
}

static void capture_reset_window(pwm_capture_t *cap)
{
	cap->win_count  = 0U;
	cap->win_min_us = 1e9;
	cap->win_max_us = 0.0;
	cap->win_sum_us = 0.0;
}

static void capture_on_edge(pwm_capture_t *cap, uint8_t next, uint64_t now)
{
	if (next == cap->state) {
		return;
	}
	cap->state = next;

	if (next) {
		if (cap->has_rise) {
			cap->last_period_us = (double)(now - cap->rise_cycle) / (double)CYCLES_PER_US;
			cap->has_prev_rise = 1U;
		}
		cap->prev_rise_cycle = cap->rise_cycle;
		cap->rise_cycle = now;
		cap->has_rise = 1U;
	} else if (cap->has_rise) {
		double width_us = (double)(now - cap->rise_cycle) / (double)CYCLES_PER_US;
		cap->last_width_us = width_us;
		cap->pulse_count++;
		cap->win_count++;
		cap->win_sum_us += width_us;
		if (width_us < cap->win_min_us) {
			cap->win_min_us = width_us;
		}
		if (width_us > cap->win_max_us) {
			cap->win_max_us = width_us;
		}
	}
}

/*
 * Reconstruct true AVR hardware OCx output latch state:
 *   - On ATtiny2313 (Timer1 Fast PWM Mode 14), simavr's TIMER_IRQ_OUT_COMP
 *     already delivers exact rising/falling OC1A/OC1B edges (unlike IOPORT,
 *     which gets clobbered when main() writes PORTB for the LED).
 *   - On ATtiny45 (Timer0 Normal mode, non-PWM Table 11-2), simavr's avr_timer
 *     erroneously clears OC0x on every 256 us overflow when COM0x == 11 (Set).
 *     Real silicon only sets OC0x on match when COM0x == 11 and only clears
 *     OC0x on match when COM0x == 10, so filtering by COM0x yields exact
 *     hardware pin timing.
 */
static int filter_comp_edge(const sim_ctx_t *ctx, int is_ch_b, uint8_t next)
{
	if (!ctx->pinmap.is_attiny45) {
		return 1;
	}
	uint8_t tccr0a = ctx->avr->data[T45_TCCR0A_ADDR];
	uint8_t com = is_ch_b ? (uint8_t)((tccr0a >> 4) & 0x03U)
	                      : (uint8_t)((tccr0a >> 6) & 0x03U);
	if (com == 3U) {
		return (next == 1U);
	}
	if (com == 2U) {
		return (next == 0U);
	}
	return 0;
}

static void on_out1_comp(avr_irq_t *irq, uint32_t value, void *param)
{
	(void)irq;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	uint8_t next = value ? 1U : 0U;
	if (!filter_comp_edge(ctx, 0, next)) {
		return;
	}
	uint8_t prev = ctx->out1.state;
	capture_on_edge(&ctx->out1, next, ctx->avr->cycle);
	if (next != prev && ctx->vcd_out_irqs) {
		avr_raise_irq(ctx->vcd_out_irqs + 0, next);
	}

	/* Log CSV row once per OUT1 falling edge (once per servo frame) */
	if (prev && !next && ctx->csv_fp && ctx->out1.pulse_count > 0U) {
		fprintf(ctx->csv_fp, "%.4f,%u,%u,%.2f,%.2f,%.2f,%.2f,%u\n",
		        sim_time_s(ctx),
		        ctx->ch1_enable ? ctx->ch1_width_us : 0U,
		        ctx->ch2_enable ? ctx->ch2_width_us : 0U,
		        ctx->out1.last_width_us,
		        ctx->out2.last_width_us,
		        ctx->out1.last_period_us,
		        ctx->out2.last_period_us,
		        ctx->led_state);
	}
}

static void on_out2_comp(avr_irq_t *irq, uint32_t value, void *param)
{
	(void)irq;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	uint8_t next = value ? 1U : 0U;
	if (!filter_comp_edge(ctx, 1, next)) {
		return;
	}
	uint8_t prev = ctx->out2.state;
	capture_on_edge(&ctx->out2, next, ctx->avr->cycle);
	if (next != prev && ctx->vcd_out_irqs) {
		avr_raise_irq(ctx->vcd_out_irqs + 1, next);
	}
}

static void on_led_change(avr_irq_t *irq, uint32_t value, void *param)
{
	(void)irq;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	uint8_t next = value ? 1U : 0U;
	uint64_t now = ctx->avr->cycle;

	if (ctx->led_state) {
		ctx->led_high_cycles += (now - ctx->led_last_change_cycle);
	}
	if (!ctx->led_state && next) {
		ctx->led_rising_edges++;
	}
	ctx->led_state = next;
	ctx->led_last_change_cycle = now;
}

/* Drive virtual RC receiver pin (IOPORT PINx + EXTINT relay when used) */
static void drive_ch1(sim_ctx_t *ctx, uint32_t level)
{
	avr_raise_irq(ctx->ch1_irq, level);
	if (ctx->ch1_ext_irq) {
		avr_raise_irq(ctx->ch1_ext_irq, level);
	}
}

static void drive_ch2(sim_ctx_t *ctx, uint32_t level)
{
	avr_raise_irq(ctx->ch2_irq, level);
	if (ctx->ch2_ext_irq) {
		avr_raise_irq(ctx->ch2_ext_irq, level);
	}
}

static avr_cycle_count_t on_ch1_fall(avr_t *avr, avr_cycle_count_t when, void *param)
{
	(void)avr;
	(void)when;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	if (!ctx->ch1_stuck_high) {
		drive_ch1(ctx, 0U);
	}
	return 0;
}

static avr_cycle_count_t on_ch2_fall(avr_t *avr, avr_cycle_count_t when, void *param)
{
	(void)avr;
	(void)when;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	if (!ctx->ch2_stuck_high) {
		drive_ch2(ctx, 0U);
	}
	return 0;
}

static avr_cycle_count_t on_ch2_rise(avr_t *avr, avr_cycle_count_t when, void *param)
{
	(void)when;
	sim_ctx_t *ctx = (sim_ctx_t *)param;
	if (ctx->ch2_stuck_high) {
		drive_ch2(ctx, 1U);
	} else if (ctx->ch2_enable && ctx->ch2_width_us > 0U) {
		drive_ch2(ctx, 1U);
		avr_cycle_timer_register(avr, (uint64_t)ctx->ch2_width_us * CYCLES_PER_US,
		                         on_ch2_fall, ctx);
	} else {
		drive_ch2(ctx, 0U);
	}
	return 0;
}

/* Periodic 50 Hz virtual RC receiver frame tick */
static avr_cycle_count_t on_rx_frame(avr_t *avr, avr_cycle_count_t when, void *param)
{
	sim_ctx_t *ctx = (sim_ctx_t *)param;

	/* Channel 1 */
	if (ctx->ch1_stuck_high) {
		drive_ch1(ctx, 1U);
	} else if (ctx->ch1_enable && ctx->ch1_width_us > 0U) {
		drive_ch1(ctx, 1U);
		avr_cycle_timer_register(avr, (uint64_t)ctx->ch1_width_us * CYCLES_PER_US,
		                         on_ch1_fall, ctx);
	} else {
		drive_ch1(ctx, 0U);
	}

	/* Channel 2: simultaneous (offset == 0) or staggered (offset > 0) */
	if (ctx->ch2_offset_us == 0U) {
		if (ctx->ch2_stuck_high) {
			drive_ch2(ctx, 1U);
		} else if (ctx->ch2_enable && ctx->ch2_width_us > 0U) {
			drive_ch2(ctx, 1U);
			avr_cycle_timer_register(avr, (uint64_t)ctx->ch2_width_us * CYCLES_PER_US,
			                         on_ch2_fall, ctx);
		} else {
			drive_ch2(ctx, 0U);
		}
	} else {
		avr_cycle_timer_register(avr, (uint64_t)ctx->ch2_offset_us * CYCLES_PER_US,
		                         on_ch2_rise, ctx);
	}

	return when + (avr_cycle_count_t)((uint64_t)ctx->rx_frame_us * CYCLES_PER_US);
}

/*
 * Work around a simavr attiny2313 core quirk (sim_tiny2313.c):
 *   timer1.wgm_op[14] (Fast PWM, TOP = ICR1) is declared as AVR_TIMER_WGM_ICPWM
 *   (kind = avr_timer_wgm_pwm) instead of AVR_TIMER_WGM_ICFASTPWM
 *   (kind = avr_timer_wgm_fast_pwm), which causes simavr's OCR1x write handler
 *   to skip recomputing comp_cycles on runtime OCR1A/OCR1B updates.
 */
static void patch_simavr_attiny2313_timer1(avr_t *avr)
{
	for (avr_io_t *io = avr->io_port; io != NULL; io = io->next) {
		if (strcmp(io->kind, "timer") == 0) {
			avr_timer_t *t = (avr_timer_t *)io;
			if (t->name == '1' && t->wgm_op[14].kind == avr_timer_wgm_pwm) {
				t->wgm_op[14] = (avr_timer_wgm_t)AVR_TIMER_WGM_ICFASTPWM();
			}
		}
	}
}

static int sim_init(sim_ctx_t *ctx, const char *mcu, const char *elf_path,
                    const char *csv_path, const char *vcd_path)
{
	memset(ctx, 0, sizeof(*ctx));
	if (get_pinmap(mcu, &ctx->pinmap) != 0) {
		fprintf(stderr, "ERROR: Unsupported MCU '%s' (expected attiny45 or attiny2313)\n", mcu);
		return -1;
	}

	ctx->rx_frame_us   = 20000U;
	ctx->ch2_offset_us = 2500U; /* Default staggered PPM-style receiver */
	ctx->ch1_width_us  = 1500U;
	ctx->ch2_width_us  = 1500U;

	elf_firmware_t f;
	memset(&f, 0, sizeof(f));
	if (elf_read_firmware(elf_path, &f) != 0) {
		fprintf(stderr, "ERROR: Failed to read ELF firmware '%s'\n", elf_path);
		return -1;
	}
	f.frequency = F_CPU_HZ;

	avr_global_logger_set(quiet_logger);
	avr_t *avr = avr_make_mcu_by_name(ctx->pinmap.mcu_name);
	if (!avr) {
		fprintf(stderr, "ERROR: simavr does not support MCU '%s'\n", ctx->pinmap.mcu_name);
		return -1;
	}

	avr->frequency = F_CPU_HZ;
	avr_init(avr);
	if (!ctx->pinmap.is_attiny45) {
		patch_simavr_attiny2313_timer1(avr);
	}

	avr->vcc   = VCC_MV;
	avr->avcc  = VCC_MV;
	avr->aref  = VCC_MV;
	avr->sleep = fast_sleep;
	avr_load_firmware(avr, &f);
	avr->frequency = F_CPU_HZ;

	ctx->avr = avr;

	const mcu_pinmap_t *pm = &ctx->pinmap;
	ctx->ch1_irq       = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(pm->ch1_port), IOPORT_IRQ_PIN0 + pm->ch1_pin);
	ctx->ch2_irq       = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(pm->ch2_port), IOPORT_IRQ_PIN0 + pm->ch2_pin);
	ctx->out1_comp_irq = avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ(pm->out_timer), TIMER_IRQ_OUT_COMP + AVR_TIMER_COMPA);
	ctx->out2_comp_irq = avr_io_getirq(avr, AVR_IOCTL_TIMER_GETIRQ(pm->out_timer), TIMER_IRQ_OUT_COMP + AVR_TIMER_COMPB);
	ctx->led_irq       = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(pm->led_port), IOPORT_IRQ_PIN0 + pm->led_pin);

	if (!pm->is_attiny45) {
		ctx->ch1_ext_irq = avr_io_getirq(avr, AVR_IOCTL_EXTINT_GETIRQ(), EXTINT_IRQ_OUT_INT0);
		ctx->ch2_ext_irq = avr_io_getirq(avr, AVR_IOCTL_EXTINT_GETIRQ(), EXTINT_IRQ_OUT_INT1);
	}

	if (!ctx->ch1_irq || !ctx->ch2_irq || !ctx->out1_comp_irq ||
	    !ctx->out2_comp_irq || !ctx->led_irq) {
		fprintf(stderr, "ERROR: Failed to bind simavr peripheral IRQs for %s\n", pm->mcu_name);
		avr_terminate(avr);
		return -1;
	}

	avr_irq_register_notify(ctx->out1_comp_irq, on_out1_comp,  ctx);
	avr_irq_register_notify(ctx->out2_comp_irq, on_out2_comp,  ctx);
	avr_irq_register_notify(ctx->led_irq,       on_led_change, ctx);

	/* Start with receiver inputs cleanly LOW */
	drive_ch1(ctx, 0U);
	drive_ch2(ctx, 0U);

	/* Schedule first virtual RC frame 5 ms after MCU boot */
	avr_cycle_timer_register(avr, 5000ULL * CYCLES_PER_US, on_rx_frame, ctx);

	if (csv_path) {
		ctx->csv_fp = fopen(csv_path, "w");
		if (!ctx->csv_fp) {
			perror("fopen csv");
			avr_terminate(avr);
			return -1;
		}
		fprintf(ctx->csv_fp,
		        "time_s,ch1_in_us,ch2_in_us,out1_us,out2_us,out1_period_us,out2_period_us,led\n");
	}

	if (vcd_path) {
		static const char *out_names[2] = { "OUT1_PWM", "OUT2_PWM" };
		ctx->vcd_out_irqs = avr_alloc_irq(&avr->irq_pool, 0, 2, out_names);
		if (avr_vcd_init(avr, vcd_path, &ctx->vcd, 10000) == 0) {
			avr_vcd_add_signal(&ctx->vcd, ctx->ch1_irq,          1, "CH1_IN");
			avr_vcd_add_signal(&ctx->vcd, ctx->ch2_irq,          1, "CH2_IN");
			avr_vcd_add_signal(&ctx->vcd, ctx->vcd_out_irqs + 0, 1, "OUT1_PWM");
			avr_vcd_add_signal(&ctx->vcd, ctx->vcd_out_irqs + 1, 1, "OUT2_PWM");
			avr_vcd_add_signal(&ctx->vcd, ctx->led_irq,          1, "STATUS_LED");
			avr_vcd_start(&ctx->vcd);
			ctx->vcd_active = 1;
		} else {
			fprintf(stderr, "WARNING: Could not open VCD output '%s'\n", vcd_path);
		}
	}

	capture_reset_window(&ctx->out1);
	capture_reset_window(&ctx->out2);
	return 0;
}

static void sim_deinit(sim_ctx_t *ctx)
{
	if (ctx->vcd_active) {
		avr_vcd_stop(&ctx->vcd);
		avr_vcd_close(&ctx->vcd);
		ctx->vcd_active = 0;
	}
	if (ctx->vcd_out_irqs) {
		avr_free_irq(ctx->vcd_out_irqs, 2);
		ctx->vcd_out_irqs = NULL;
	}
	if (ctx->csv_fp) {
		fclose(ctx->csv_fp);
		ctx->csv_fp = NULL;
	}
	if (ctx->avr) {
		avr_terminate(ctx->avr);
		ctx->avr = NULL;
	}
}

static int sim_run_for(sim_ctx_t *ctx, double duration_s)
{
	avr_cycle_count_t target = ctx->avr->cycle + (avr_cycle_count_t)(duration_s * (double)F_CPU_HZ);
	while (ctx->avr->cycle < target) {
		int state = avr_run(ctx->avr);
		if (state == cpu_Crashed) {
			ctx->wdt_reset_seen = 1U;
			fprintf(stderr, "  [FAIL] CPU crashed / watchdog reset at t=%.3fs\n", sim_time_s(ctx));
			return -1;
		}
		if (state == cpu_Done) {
			break;
		}
	}
	return 0;
}

typedef struct {
	uint64_t rising_edges;
	double duty_cycle;
} led_stats_t;

static led_stats_t measure_led(sim_ctx_t *ctx, double window_s)
{
	uint64_t start_cycle = ctx->avr->cycle;
	uint64_t start_edges = ctx->led_rising_edges;

	if (ctx->led_state) {
		ctx->led_high_cycles += (start_cycle - ctx->led_last_change_cycle);
	}
	ctx->led_last_change_cycle = start_cycle;
	uint64_t start_high = ctx->led_high_cycles;

	sim_run_for(ctx, window_s);

	uint64_t end_cycle = ctx->avr->cycle;
	if (ctx->led_state) {
		ctx->led_high_cycles += (end_cycle - ctx->led_last_change_cycle);
	}
	ctx->led_last_change_cycle = end_cycle;

	led_stats_t st;
	st.rising_edges = ctx->led_rising_edges - start_edges;
	st.duty_cycle = (double)(ctx->led_high_cycles - start_high) / (double)(end_cycle - start_cycle);
	return st;
}

#define CHECK(cond, fmt, ...)                                                   \
	do {                                                                        \
		if (!(cond)) {                                                          \
			fprintf(stderr, "  [FAIL] " fmt "\n", ##__VA_ARGS__);               \
			ok = 0;                                                             \
		}                                                                       \
	} while (0)

/* --------------------------------------------------------------------------
 * Scenario 1: Startup reset blink & immediate neutral 50 Hz servo outputs
 * -------------------------------------------------------------------------- */
static int scenario_startup(const char *mcu, const char *elf_path,
                            const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 1: startup (%s — reset blink + neutral 50 Hz outputs) ===\n", mcu);
	sim_ctx_t ctx;
	if (sim_init(&ctx, mcu, elf_path, csv_path, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.ch1_enable = 0U;
	ctx.ch2_enable = 0U;

	/* First 0.34 s: 16 frames -> 4 fast reset flashes while 50 Hz pulses run */
	led_stats_t boot_led = measure_led(&ctx, 0.34);
	printf("  Boot 0.34s:     LED flashes=%llu (duty=%.2f), OUT1=%.2f us (n=%llu, T=%.1f us), OUT2=%.2f us (n=%llu)\n",
	       (unsigned long long)boot_led.rising_edges, boot_led.duty_cycle,
	       ctx.out1.last_width_us, (unsigned long long)ctx.out1.pulse_count,
	       ctx.out1.last_period_us,
	       ctx.out2.last_width_us, (unsigned long long)ctx.out2.pulse_count);

	CHECK(boot_led.rising_edges == 4U, "Expected 4 startup reset flashes, got %llu",
	      (unsigned long long)boot_led.rising_edges);
	CHECK(ctx.out1.pulse_count >= 14U && ctx.out2.pulse_count >= 14U,
	      "Expected active 50 Hz servo pulses during startup (n1=%llu, n2=%llu)",
	      (unsigned long long)ctx.out1.pulse_count, (unsigned long long)ctx.out2.pulse_count);
	CHECK(fabs(ctx.out1.last_width_us - 1500.0) <= 2.0,
	      "Expected OUT1=1500 us neutral at boot, got %.2f us", ctx.out1.last_width_us);
	CHECK(fabs(ctx.out2.last_width_us - 1500.0) <= 2.0,
	      "Expected OUT2=1500 us neutral at boot, got %.2f us", ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_period_us - ctx.pinmap.expected_frame_us) <= 20.0,
	      "Expected frame period ~%.0f us, got %.2f us",
	      ctx.pinmap.expected_frame_us, ctx.out1.last_period_us);

	/* Next 2.6 s with no signal -> slow failsafe blink (~0.64 s ON / ~0.64 s OFF) */
	led_stats_t fs_led = measure_led(&ctx, 2.60);
	printf("  No-signal 2.6s: LED edges=%llu (duty=%.2f), OUT1=%.2f us, OUT2=%.2f us\n",
	       (unsigned long long)fs_led.rising_edges, fs_led.duty_cycle,
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fs_led.rising_edges >= 1U && fs_led.rising_edges <= 3U &&
	      fs_led.duty_cycle > 0.35 && fs_led.duty_cycle < 0.65,
	      "Expected slow ~0.78 Hz failsafe blink, got edges=%llu duty=%.2f",
	      (unsigned long long)fs_led.rising_edges, fs_led.duty_cycle);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 2: Full elevon / V-tail mixing truth table & endpoint saturation
 * -------------------------------------------------------------------------- */
static int scenario_mixing(const char *mcu, const char *elf_path,
                           const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 2: mixing (%s — elevon/V-tail truth table & clamping) ===\n", mcu);
	sim_ctx_t ctx;
	if (sim_init(&ctx, mcu, elf_path, csv_path, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.ch1_enable    = 1U;
	ctx.ch2_enable    = 1U;
	ctx.ch2_offset_us = 2500U; /* Classic staggered PPM receiver */

	/* Let reset blink finish and lock onto receiver */
	sim_run_for(&ctx, 0.40);

	static const struct {
		const char *name;
		uint32_t ch1_us;
		uint32_t ch2_us;
		double exp_out1_us;
		double exp_out2_us;
	} cases[] = {
		{ "Neutral center",     1500U, 1500U, 1500.0, 1500.0 },
		{ "Full UP elevator",   2000U, 1500U, 2000.0, 2000.0 },
		{ "Full DOWN elevator", 1000U, 1500U, 1000.0, 1000.0 },
		{ "Full RIGHT aileron", 1500U, 2000U, 2000.0, 1000.0 },
		{ "Full LEFT aileron",  1500U, 1000U, 1000.0, 2000.0 },
		{ "Corner UP + RIGHT",  2000U, 2000U, 2000.0, 1500.0 },
		{ "Corner UP + LEFT",   2000U, 1000U, 1500.0, 2000.0 },
		{ "Corner DOWN + RIGHT",1000U, 2000U, 1500.0, 1000.0 },
		{ "Corner DOWN + LEFT", 1000U, 1000U, 1000.0, 1500.0 },
		{ "Asymmetric mix A",   1750U, 1600U, 1850.0, 1650.0 },
		{ "Asymmetric mix B",   1250U, 1300U, 1050.0, 1450.0 },
		{ "Fine 1 us step",     1513U, 1489U, 1502.0, 1524.0 },
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		ctx.ch1_width_us = cases[i].ch1_us;
		ctx.ch2_width_us = cases[i].ch2_us;
		sim_run_for(&ctx, 0.08);

		printf("  %-20s CH1=%4u CH2=%4u -> OUT1=%7.2f (exp %6.1f)  OUT2=%7.2f (exp %6.1f)\n",
		       cases[i].name, cases[i].ch1_us, cases[i].ch2_us,
		       ctx.out1.last_width_us, cases[i].exp_out1_us,
		       ctx.out2.last_width_us, cases[i].exp_out2_us);

		CHECK(fabs(ctx.out1.last_width_us - cases[i].exp_out1_us) <= 3.0,
		      "%s: OUT1=%.2f us, expected %.1f us (+/-3 us)",
		      cases[i].name, ctx.out1.last_width_us, cases[i].exp_out1_us);
		CHECK(fabs(ctx.out2.last_width_us - cases[i].exp_out2_us) <= 3.0,
		      "%s: OUT2=%.2f us, expected %.1f us (+/-3 us)",
		      cases[i].name, ctx.out2.last_width_us, cases[i].exp_out2_us);
	}

	/* Verify status LED is solid ON with both channels locked */
	led_stats_t ok_led = measure_led(&ctx, 0.50);
	CHECK(ok_led.duty_cycle > 0.99, "Expected solid ON LED when both channels locked, got duty=%.2f",
	      ok_led.duty_cycle);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 3: Simultaneous 2.4 GHz receiver edges & zero-jitter verification
 * -------------------------------------------------------------------------- */
static int scenario_simultaneous(const char *mcu, const char *elf_path,
                                 const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 3: simultaneous (%s — 2.4 GHz simultaneous inputs & jitter) ===\n", mcu);
	sim_ctx_t ctx;
	if (sim_init(&ctx, mcu, elf_path, csv_path, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.ch1_enable    = 1U;
	ctx.ch2_enable    = 1U;
	ctx.ch2_offset_us = 0U; /* Simultaneous rising edges! */

	/* Equal pulse widths: simultaneous rising AND simultaneous falling edges */
	ctx.ch1_width_us = 1720U;
	ctx.ch2_width_us = 1720U;
	sim_run_for(&ctx, 0.12);

	capture_reset_window(&ctx.out1);
	capture_reset_window(&ctx.out2);
	sim_run_for(&ctx, 0.40); /* 20 frames */

	double j1   = ctx.out1.win_max_us - ctx.out1.win_min_us;
	double j2   = ctx.out2.win_max_us - ctx.out2.win_min_us;
	double avg1 = ctx.out1.win_sum_us / (double)ctx.out1.win_count;
	double avg2 = ctx.out2.win_sum_us / (double)ctx.out2.win_count;
	printf("  Simultaneous equal (1720/1720): OUT1=%.2f us (jitter=%.2f us), OUT2=%.2f us (jitter=%.2f us)\n",
	       avg1, j1, avg2, j2);
	CHECK(fabs(avg1 - 1940.0) <= 4.0, "Expected OUT1~1940 us, got %.2f us", avg1);
	CHECK(fabs(avg2 - 1500.0) <= 4.0, "Expected OUT2~1500 us, got %.2f us", avg2);
	CHECK(j1 <= 6.0 && j2 <= 6.0, "Expected <=6 us output jitter, got j1=%.2f j2=%.2f", j1, j2);

	/*
	 * Asynchronous RX frame period (20,317 us) sweeps input interrupts directly
	 * across the MCU's output pulse edges — verifies hardware compare outputs
	 * remain low-jitter even during overlapping interrupts.
	 */
	ctx.rx_frame_us  = 20317U;
	ctx.ch1_width_us = 1350U;
	ctx.ch2_width_us = 1800U; /* Nominal: OUT1 = 1650, OUT2 = 1050 */
	sim_run_for(&ctx, 0.10);

	capture_reset_window(&ctx.out1);
	capture_reset_window(&ctx.out2);
	sim_run_for(&ctx, 1.00); /* 50 frames sweeping across full phase */

	j1   = ctx.out1.win_max_us - ctx.out1.win_min_us;
	j2   = ctx.out2.win_max_us - ctx.out2.win_min_us;
	avg1 = ctx.out1.win_sum_us / (double)ctx.out1.win_count;
	avg2 = ctx.out2.win_sum_us / (double)ctx.out2.win_count;
	printf("  Async phase-walk (1350/1800):   OUT1=%.2f us (min=%.2f max=%.2f jitter=%.2f us)\n",
	       avg1, ctx.out1.win_min_us, ctx.out1.win_max_us, j1);
	printf("                                  OUT2=%.2f us (min=%.2f max=%.2f jitter=%.2f us)\n",
	       avg2, ctx.out2.win_min_us, ctx.out2.win_max_us, j2);
	CHECK(fabs(avg1 - 1650.0) <= ctx.pinmap.simult_tol_us,
	      "Expected OUT1~1650 us (+/-%.0f us), got %.2f us", ctx.pinmap.simult_tol_us, avg1);
	CHECK(fabs(avg2 - 1050.0) <= ctx.pinmap.simult_tol_us,
	      "Expected OUT2~1050 us (+/-%.0f us), got %.2f us", ctx.pinmap.simult_tol_us, avg2);
	CHECK(j1 <= 8.0 && j2 <= 8.0,
	      "Excessive jitter during async phase walk: j1=%.2f us, j2=%.2f us", j1, j2);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 4: Glitch rejection, extended EPA clamping & stuck-HIGH immunity
 * -------------------------------------------------------------------------- */
static int scenario_glitch_rejection(const char *mcu, const char *elf_path,
                                     const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 4: glitch_rejection (%s — noise, out-of-range & stuck-HIGH) ===\n", mcu);
	sim_ctx_t ctx;
	if (sim_init(&ctx, mcu, elf_path, csv_path, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.ch1_enable   = 1U;
	ctx.ch2_enable   = 1U;
	ctx.ch1_width_us = 1700U;
	ctx.ch2_width_us = 1400U; /* Expected: OUT1 = 1600, OUT2 = 1800 */
	sim_run_for(&ctx, 0.45);

	CHECK(fabs(ctx.out1.last_width_us - 1600.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1800.0) <= 3.0,
	      "Baseline lock failed: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);

	/* 1) Short 200 us noise spikes on CH1 for 160 ms -> ignored, outputs hold steady */
	ctx.ch1_width_us = 200U;
	sim_run_for(&ctx, 0.16);
	printf("  After 200 us glitches (160ms):  OUT1=%.2f us, OUT2=%.2f us (held 1600/1800)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 1600.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1800.0) <= 3.0,
	      "Short 200 us glitch corrupted outputs: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);

	/* 2) Long 5000 us invalid pulses on CH1 for 160 ms -> ignored, outputs hold steady */
	ctx.ch1_width_us = 5000U;
	sim_run_for(&ctx, 0.16);
	printf("  After 5000 us glitches (160ms): OUT1=%.2f us, OUT2=%.2f us (held 1600/1800)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 1600.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1800.0) <= 3.0,
	      "Long 5000 us glitch corrupted outputs: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);

	/* 3) Extended EPA trim (850 us / 2150 us) -> accepted and safely clamped to 1000 / 2000 */
	ctx.ch1_width_us = 850U;
	ctx.ch2_width_us = 2150U; /* Clamped to 1000 & 2000 -> OUT1 = 1500, OUT2 = 1000 */
	sim_run_for(&ctx, 0.10);
	printf("  Extended EPA (850 / 2150 us):   OUT1=%.2f us, OUT2=%.2f us (exp 1500/1000)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 1500.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1000.0) <= 3.0,
	      "Extended EPA clamping failed: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);

	/* 4) Stuck-HIGH fault on CH2 for > 600 ms -> triggers CH2 failsafe (CH2 -> 1500 us) */
	ctx.ch1_width_us   = 1800U;
	ctx.ch2_stuck_high = 1U;
	sim_run_for(&ctx, 0.65);
	printf("  Stuck-HIGH on CH2 (650ms):      OUT1=%.2f us, OUT2=%.2f us (exp 1800/1800)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 1800.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1800.0) <= 3.0,
	      "Stuck-HIGH on CH2 did not failsafe to neutral: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 5: Per-channel failsafe timeout, LED patterns & clean recovery
 * -------------------------------------------------------------------------- */
static int scenario_failsafe(const char *mcu, const char *elf_path,
                             const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 5: failsafe (%s — single-channel, full loss & recovery) ===\n", mcu);
	sim_ctx_t ctx;
	if (sim_init(&ctx, mcu, elf_path, csv_path, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.ch1_enable   = 1U;
	ctx.ch2_enable   = 1U;
	ctx.ch1_width_us = 1850U;
	ctx.ch2_width_us = 1750U; /* OUT1 = 2000 (clamped), OUT2 = 1600 */
	sim_run_for(&ctx, 0.45);

	led_stats_t lock_led = measure_led(&ctx, 0.40);
	printf("  [Locked]        OUT1=%.2f us, OUT2=%.2f us, LED duty=%.2f\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us, lock_led.duty_cycle);
	CHECK(fabs(ctx.out1.last_width_us - 2000.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1600.0) <= 3.0,
	      "Locked outputs wrong: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(lock_led.duty_cycle > 0.99, "Locked LED should be solid ON (duty=%.2f)",
	      lock_led.duty_cycle);

	/* Drop CH2 only -> after ~500 ms CH2 returns to 1500, CH1 stays active, LED fast blinks */
	ctx.ch2_enable = 0U;
	sim_run_for(&ctx, 0.30); /* Before 500 ms timeout -> still holding last CH2 */
	CHECK(fabs(ctx.out2.last_width_us - 1600.0) <= 3.0,
	      "CH2 timed out too early at 300 ms: OUT2=%.2f", ctx.out2.last_width_us);

	sim_run_for(&ctx, 0.30); /* Now 600 ms -> CH2 must be neutral 1500 */
	led_stats_t part_led = measure_led(&ctx, 0.80);
	printf("  [CH2 lost]      OUT1=%.2f us, OUT2=%.2f us, LED edges=%llu (duty=%.2f)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us,
	       (unsigned long long)part_led.rising_edges, part_led.duty_cycle);
	CHECK(fabs(ctx.out1.last_width_us - 1850.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1850.0) <= 3.0,
	      "Partial failsafe outputs wrong: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(part_led.rising_edges >= 4U && part_led.rising_edges <= 7U,
	      "Expected fast ~6.25 Hz partial LED blink in 0.8s, got edges=%llu",
	      (unsigned long long)part_led.rising_edges);

	/* Drop CH1 too -> after ~500 ms both outputs center at 1500 us, LED slow blinks */
	ctx.ch1_enable = 0U;
	sim_run_for(&ctx, 0.60);
	led_stats_t none_led = measure_led(&ctx, 2.60);
	printf("  [Both lost]     OUT1=%.2f us, OUT2=%.2f us, LED edges=%llu (duty=%.2f)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us,
	       (unsigned long long)none_led.rising_edges, none_led.duty_cycle);
	CHECK(fabs(ctx.out1.last_width_us - 1500.0) <= 2.0 &&
	      fabs(ctx.out2.last_width_us - 1500.0) <= 2.0,
	      "Full failsafe outputs not centered: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(none_led.rising_edges >= 1U && none_led.rising_edges <= 3U,
	      "Expected slow ~0.78 Hz failsafe blink in 2.6s, got edges=%llu",
	      (unsigned long long)none_led.rising_edges);

	/* Recover both channels -> immediate re-lock within 2 frames */
	ctx.ch1_enable   = 1U;
	ctx.ch2_enable   = 1U;
	ctx.ch1_width_us = 1300U;
	ctx.ch2_width_us = 1700U; /* OUT1 = 1500, OUT2 = 1100 */
	sim_run_for(&ctx, 0.10);
	led_stats_t rec_led = measure_led(&ctx, 0.40);
	printf("  [Recovered]     OUT1=%.2f us, OUT2=%.2f us, LED duty=%.2f\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us, rec_led.duty_cycle);
	CHECK(fabs(ctx.out1.last_width_us - 1500.0) <= 3.0 &&
	      fabs(ctx.out2.last_width_us - 1100.0) <= 3.0,
	      "Recovery outputs wrong: OUT1=%.2f OUT2=%.2f",
	      ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(rec_led.duty_cycle > 0.99, "Recovered LED should return to solid ON (duty=%.2f)",
	      rec_led.duty_cycle);
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

/* --------------------------------------------------------------------------
 * Scenario 6: Dynamic RC flight maneuver profile (ideal for CSV / GTKWave VCD)
 * -------------------------------------------------------------------------- */
static int scenario_flight_profile(const char *mcu, const char *elf_path,
                                   const char *csv_path, const char *vcd_path)
{
	printf("=== Scenario 6: flight_profile (%s — dynamic RC flight maneuvers) ===\n", mcu);
	sim_ctx_t ctx;
	if (sim_init(&ctx, mcu, elf_path, csv_path, vcd_path) != 0) {
		return 1;
	}

	int ok = 1;
	ctx.ch1_enable    = 1U;
	ctx.ch2_enable    = 1U;
	ctx.ch2_offset_us = 0U; /* Modern 2.4 GHz receiver */

	/* Phase 1: Neutral trim on runway */
	ctx.ch1_width_us = 1500U;
	ctx.ch2_width_us = 1500U;
	sim_run_for(&ctx, 0.40);

	/* Phase 2: Smooth takeoff climb (ramp elevator 1500 -> 1850 us) */
	for (uint32_t e = 1500U; e <= 1850U; e += 35U) {
		ctx.ch1_width_us = e;
		sim_run_for(&ctx, 0.04);
	}
	sim_run_for(&ctx, 0.06);
	printf("  [Takeoff climb]     CH1=1850 CH2=1500 -> OUT1=%.2f us, OUT2=%.2f us\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 1850.0) <= ctx.pinmap.simult_tol_us &&
	      fabs(ctx.out2.last_width_us - 1850.0) <= ctx.pinmap.simult_tol_us,
	      "Takeoff climb mismatch");

	/* Phase 3: Banked right climbing turn (elev=1700, ail=1900 -> 2000/1300) */
	ctx.ch1_width_us = 1700U;
	ctx.ch2_width_us = 1900U;
	sim_run_for(&ctx, 0.25);
	printf("  [Banked right turn] CH1=1700 CH2=1900 -> OUT1=%.2f us, OUT2=%.2f us\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 2000.0) <= ctx.pinmap.simult_tol_us &&
	      fabs(ctx.out2.last_width_us - 1300.0) <= ctx.pinmap.simult_tol_us,
	      "Banked right turn mismatch");

	/* Phase 4: Brief 200 ms RF dropout (< 500 ms) must hold command smoothly */
	ctx.ch1_enable = 0U;
	ctx.ch2_enable = 0U;
	sim_run_for(&ctx, 0.20);
	printf("  [200ms RF fade]     held              -> OUT1=%.2f us, OUT2=%.2f us\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 2000.0) <= ctx.pinmap.simult_tol_us &&
	      fabs(ctx.out2.last_width_us - 1300.0) <= ctx.pinmap.simult_tol_us,
	      "Brief 200 ms RF fade should not trigger failsafe");

	/* Phase 5: Signal returns -> banked left dive (elev=1200, ail=1100 -> 1000/1600) */
	ctx.ch1_enable   = 1U;
	ctx.ch2_enable   = 1U;
	ctx.ch1_width_us = 1200U;
	ctx.ch2_width_us = 1100U;
	sim_run_for(&ctx, 0.25);
	printf("  [Banked left dive]  CH1=1200 CH2=1100 -> OUT1=%.2f us, OUT2=%.2f us\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us);
	CHECK(fabs(ctx.out1.last_width_us - 1000.0) <= ctx.pinmap.simult_tol_us &&
	      fabs(ctx.out2.last_width_us - 1600.0) <= ctx.pinmap.simult_tol_us,
	      "Banked left dive mismatch");

	/* Phase 6: Final landing flare -> neutral */
	ctx.ch1_width_us = 1650U;
	ctx.ch2_width_us = 1500U;
	sim_run_for(&ctx, 0.20);
	ctx.ch1_width_us = 1500U;
	ctx.ch2_width_us = 1500U;
	sim_run_for(&ctx, 0.20);
	printf("  [Landing neutral]   CH1=1500 CH2=1500 -> OUT1=%.2f us, OUT2=%.2f us (t=%.2fs)\n",
	       ctx.out1.last_width_us, ctx.out2.last_width_us, sim_time_s(&ctx));
	CHECK(fabs(ctx.out1.last_width_us - 1500.0) <= 4.0 &&
	      fabs(ctx.out2.last_width_us - 1500.0) <= 4.0,
	      "Landing neutral mismatch");
	CHECK(!ctx.wdt_reset_seen, "Unexpected watchdog reset");

	sim_deinit(&ctx);
	printf("  Result: %s\n\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}

static void print_usage(const char *prog)
{
	printf("Usage: %s [options]\n\n", prog);
	printf("Options:\n");
	printf("  --mcu <name>       Target MCU: attiny45 (default) or attiny2313\n");
	printf("  --elf <path>       Path to firmware ELF (default: build/<mcu>/servo_mixer.elf)\n");
	printf("  --scenario <name>  Scenario to run: all (default), startup, mixing,\n");
	printf("                     simultaneous, glitch_rejection, failsafe, flight_profile\n");
	printf("  --csv <path>       Export per-frame CSV telemetry (single --scenario only)\n");
	printf("  --vcd <path>       Export GTKWave VCD waveform (single --scenario only)\n");
	printf("  --list             List available scenarios\n");
	printf("  -h, --help         Show this help\n");
}

int main(int argc, char **argv)
{
	const char *mcu      = "attiny45";
	const char *elf_path = NULL;
	const char *scenario = "all";
	const char *csv_path = NULL;
	const char *vcd_path = NULL;
	char default_elf[128];

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--mcu") == 0 && i + 1 < argc) {
			mcu = argv[++i];
		} else if (strcmp(argv[i], "--elf") == 0 && i + 1 < argc) {
			elf_path = argv[++i];
		} else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
			scenario = argv[++i];
		} else if (strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
			csv_path = argv[++i];
		} else if (strcmp(argv[i], "--vcd") == 0 && i + 1 < argc) {
			vcd_path = argv[++i];
		} else if (strcmp(argv[i], "--list") == 0) {
			printf("Available scenarios:\n");
			printf("  startup          - Reset blink sequence & immediate neutral 50 Hz outputs\n");
			printf("  mixing           - Full elevon/V-tail truth table & endpoint saturation\n");
			printf("  simultaneous     - Simultaneous 2.4 GHz inputs & async phase-walk jitter\n");
			printf("  glitch_rejection - Short/long noise rejection, EPA clamping & stuck-HIGH\n");
			printf("  failsafe         - Partial loss, full loss, LED patterns & clean recovery\n");
			printf("  flight_profile   - Dynamic RC flight maneuver sequence (for CSV/VCD)\n");
			return 0;
		} else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
			print_usage(argv[0]);
			return 0;
		} else {
			fprintf(stderr, "Unknown option: %s\n", argv[i]);
			print_usage(argv[0]);
			return 2;
		}
	}

	if (!elf_path) {
		snprintf(default_elf, sizeof(default_elf), "build/%s/servo_mixer.elf", mcu);
		elf_path = default_elf;
	}

	if (strcmp(scenario, "all") == 0 && (csv_path || vcd_path)) {
		fprintf(stderr, "ERROR: --csv and --vcd require selecting a single --scenario\n");
		return 2;
	}

	int failures = 0;
	int ran = 0;

	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "startup") == 0) {
		failures += scenario_startup(mcu, elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "mixing") == 0) {
		failures += scenario_mixing(mcu, elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "simultaneous") == 0) {
		failures += scenario_simultaneous(mcu, elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "glitch_rejection") == 0) {
		failures += scenario_glitch_rejection(mcu, elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "failsafe") == 0) {
		failures += scenario_failsafe(mcu, elf_path, csv_path, vcd_path);
		ran++;
	}
	if (strcmp(scenario, "all") == 0 || strcmp(scenario, "flight_profile") == 0) {
		failures += scenario_flight_profile(mcu, elf_path, csv_path, vcd_path);
		ran++;
	}

	if (ran == 0) {
		fprintf(stderr, "ERROR: Unknown scenario '%s'\n", scenario);
		print_usage(argv[0]);
		return 2;
	}

	printf("Summary (%s): %d/%d scenarios passed.\n", mcu, ran - failures, ran);
	return failures ? 1 : 0;
}
