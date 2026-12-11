/*
 * Two-Channel RC Servo Mixer (Elevon / V-Tail)
 * Targets: ATtiny45 and ATtiny2313 @ 8 MHz internal RC oscillator
 *
 * Mixes two standard 1000..2000 us (50 Hz) RC receiver channels:
 *   CH1 (Elevator / Pitch) and CH2 (Aileron / Roll)
 * into two hardware-timed, jitter-free 1000..2000 us servo outputs:
 *   OUT1 = clamp(1500 + (CH1 - 1500) + (CH2 - 1500), 1000..2000)
 *   OUT2 = clamp(1500 + (CH1 - 1500) - (CH2 - 1500), 1000..2000)
 */

#ifndef F_CPU
#define F_CPU 8000000UL /* Internal calibrated 8 MHz RC oscillator (CKDIV8 = 1) */
#endif

#if F_CPU != 8000000UL
#error "This firmware requires F_CPU = 8000000UL for 1 us timer ticks (prescaler /8)."
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/power.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <stdint.h>

#include "mixer_core.h"

/* Shared ISR -> main() state */
static volatile uint16_t ch1_pulse_us = SERVO_CENTER_US;
static volatile uint16_t ch2_pulse_us = SERVO_CENTER_US;
static volatile uint8_t  ch1_fresh = 0U;
static volatile uint8_t  ch2_fresh = 0U;
static volatile uint8_t  ch1_active = 0U;
static volatile uint8_t  ch2_active = 0U;
static volatile uint8_t  ch1_high_frames = 0U;
static volatile uint8_t  ch2_high_frames = 0U;
static volatile uint8_t  input_dirty = 0U;
static volatile uint8_t  frame_tick = 0U;

/* ============================================================================
 * Target HAL: ATtiny45
 *   PB0 (OC0A)   : Servo OUT1 (hardware output compare, zero jitter)
 *   PB1 (OC0B)   : Servo OUT2 (hardware output compare, zero jitter)
 *   PB2          : Status LED (active HIGH)
 *   PB3 (PCINT3) : RC CH1 Input (Elevator)
 *   PB4 (PCINT4) : RC CH2 Input (Aileron)
 *   PB5 (RESET)  : ISP Reset
 *
 * Timer0 runs in Normal mode at 8 MHz / 8 = 1 MHz (1 us/tick, 256 us overflow).
 * 78 overflows = 19,968 us (~50.08 Hz frame rate).
 * Rising edges are set by hardware at TCNT0 = 128 on frame_ovf = 0; falling
 * edges are cleared by hardware at the exact target tick with >= 113 us setup
 * margin before every compare match.
 * ============================================================================ */
#if defined(__AVR_ATtiny45__)

#define OUT1_PIN          PB0
#define OUT2_PIN          PB1
#define LED_PIN           PB2
#define CH1_PIN           PB3
#define CH2_PIN           PB4

#define PULSE_START_TICKS 128U
#define FRAME_OVFS        78U   /* 78 * 256 us = 19,968 us (~50.08 Hz) */

/* Precomputed next-frame compare schedule (written atomically by hal_set_outputs) */
static volatile uint8_t next1_end_ovf = (uint8_t)((PULSE_START_TICKS + SERVO_CENTER_US) >> 8);
static volatile uint8_t next1_end_rem = (uint8_t)((PULSE_START_TICKS + SERVO_CENTER_US) & 0xFFU);
static volatile uint8_t next2_end_ovf = (uint8_t)((PULSE_START_TICKS + SERVO_CENTER_US) >> 8);
static volatile uint8_t next2_end_rem = (uint8_t)((PULSE_START_TICKS + SERVO_CENTER_US) & 0xFFU);
static volatile uint8_t t0_ovf_lo = 0U;

static uint8_t  frame_ovf = 0U;
static uint8_t  out1_end_ovf = 0U;
static uint8_t  out1_end_rem = 0U;
static uint8_t  out2_end_ovf = 0U;
static uint8_t  out2_end_rem = 0U;
static uint8_t  prev_pinb = 0U;
static uint16_t ch1_rise = 0U;
static uint16_t ch2_rise = 0U;

ISR(TIMER0_OVF_vect)
{
	/*
	 * Increment overflow counter first, then re-enable interrupts so PCINT0_vect
	 * can preempt the rest of this ISR with ~1-2 us latency. Safe because:
	 *   - Next Timer0 overflow is 256 us away (cannot re-enter).
	 *   - COMPA/COMPB only fire at TCNT0 == 128 (~128 us away).
	 *   - PCINT0_vect only reads t0_ovf_lo and touches no Timer0/frame state.
	 */
	t0_ovf_lo++;
	__asm__ __volatile__ ("" ::: "memory");
	sei();

	uint8_t ovf = frame_ovf;
	if (ovf <= 9U) {
		if (ovf == 0U) {
			/* Latch precomputed 8-bit compare schedule for this ~20 ms frame */
			out1_end_ovf = next1_end_ovf;
			out1_end_rem = next1_end_rem;
			out2_end_ovf = next2_end_ovf;
			out2_end_rem = next2_end_rem;

			/* Write OCR0x first, then arm Set-on-match (COM0x = 11) for rising edges */
			OCR0A = PULSE_START_TICKS;
			OCR0B = PULSE_START_TICKS;
			TCCR0A = _BV(COM0A1) | _BV(COM0A0) | _BV(COM0B1) | _BV(COM0B0);
		} else {
			/* Schedule OC0A (OUT1) falling edge with >= 128 us hardware lead time */
			if (out1_end_rem >= 128U) {
				if (ovf == out1_end_ovf) {
					OCR0A = out1_end_rem;
					TCCR0A = (uint8_t)((TCCR0A & (uint8_t)~_BV(COM0A0)) | _BV(COM0A1));
				}
			} else if (ovf == (uint8_t)(out1_end_ovf - 1U)) {
				TIFR = _BV(OCF0A);
				TIMSK |= _BV(OCIE0A);
			}

			/* Schedule OC0B (OUT2) falling edge with >= 128 us hardware lead time */
			if (out2_end_rem >= 128U) {
				if (ovf == out2_end_ovf) {
					OCR0B = out2_end_rem;
					TCCR0A = (uint8_t)((TCCR0A & (uint8_t)~_BV(COM0B0)) | _BV(COM0B1));
				}
			} else if (ovf == (uint8_t)(out2_end_ovf - 1U)) {
				TIFR = _BV(OCF0B);
				TIMSK |= _BV(OCIE0B);
			}
		}
	}

	if (++ovf >= FRAME_OVFS) {
		ovf = 0U;
		frame_tick = 1U;
	}
	frame_ovf = ovf;
}

ISR(TIMER0_COMPA_vect)
{
	TIMSK &= (uint8_t)~_BV(OCIE0A);
	OCR0A = out1_end_rem;
	TCCR0A = (uint8_t)((TCCR0A & (uint8_t)~_BV(COM0A0)) | _BV(COM0A1));
}

ISR(TIMER0_COMPB_vect)
{
	TIMSK &= (uint8_t)~_BV(OCIE0B);
	OCR0B = out2_end_rem;
	TCCR0A = (uint8_t)((TCCR0A & (uint8_t)~_BV(COM0B0)) | _BV(COM0B1));
}

ISR(PCINT0_vect)
{
	uint8_t pins = PINB;
	uint8_t tcnt = TCNT0;
	uint8_t ovf  = t0_ovf_lo;

	/* Compensate if Timer0 overflowed just before PCINT0_vect ran */
	if ((TIFR & _BV(TOV0)) && (tcnt < 128U)) {
		ovf++;
	}

	uint16_t now = (uint16_t)(((uint16_t)ovf << 8) | tcnt);
	uint8_t changed = (uint8_t)(pins ^ prev_pinb);
	prev_pinb = pins;

	if (changed & _BV(CH1_PIN)) {
		if (pins & _BV(CH1_PIN)) {
			ch1_rise = now;
			ch1_active = 1U;
			ch1_high_frames = 0U;
		} else if (ch1_active) {
			ch1_active = 0U;
			uint16_t width = (uint16_t)(now - ch1_rise);
			if (mixer_pulse_is_valid(width)) {
				ch1_pulse_us = width;
				ch1_fresh = 1U;
				input_dirty = 1U;
			}
		}
	}

	if (changed & _BV(CH2_PIN)) {
		if (pins & _BV(CH2_PIN)) {
			ch2_rise = now;
			ch2_active = 1U;
			ch2_high_frames = 0U;
		} else if (ch2_active) {
			ch2_active = 0U;
			uint16_t width = (uint16_t)(now - ch2_rise);
			if (mixer_pulse_is_valid(width)) {
				ch2_pulse_us = width;
				ch2_fresh = 1U;
				input_dirty = 1U;
			}
		}
	}
}

static inline void hal_set_led(uint8_t on)
{
	if (on) {
		PORTB |= _BV(LED_PIN);
	} else {
		PORTB &= (uint8_t)~_BV(LED_PIN);
	}
}

static inline void hal_set_outputs(uint16_t out1_us, uint16_t out2_us)
{
	uint16_t end1 = (uint16_t)(PULSE_START_TICKS + out1_us);
	uint16_t end2 = (uint16_t)(PULSE_START_TICKS + out2_us);
	uint8_t o1_ovf = (uint8_t)(end1 >> 8);
	uint8_t o1_rem = (uint8_t)(end1 & 0xFFU);
	uint8_t o2_ovf = (uint8_t)(end2 >> 8);
	uint8_t o2_rem = (uint8_t)(end2 & 0xFFU);

	cli();
	next1_end_ovf = o1_ovf;
	next1_end_rem = o1_rem;
	next2_end_ovf = o2_ovf;
	next2_end_rem = o2_rem;
	sei();
}

static void hal_init(void)
{
	/* Disable unused peripherals (ADC, USI, Timer1, Analog Comparator) */
	ACSR |= _BV(ACD);
	power_all_disable();
	power_timer0_enable();

	/*
	 * PB0 (OC0A), PB1 (OC0B): servo outputs, start LOW
	 * PB2:                    status LED output, start OFF
	 * PB3 (PCINT3), PB4 (PCINT4): RC inputs (no pull-up for 3.3 V / 5 V compatibility)
	 * PB5 (RESET):            internal pull-up enabled
	 */
	PORTB = _BV(PB5);
	DDRB  = _BV(OUT1_PIN) | _BV(OUT2_PIN) | _BV(LED_PIN);

	/* Force OC0A and OC0B latches LOW before starting Timer0 */
	TCCR0A = _BV(COM0A1) | _BV(COM0B1);
	TCCR0B = _BV(FOC0A) | _BV(FOC0B);

	TCNT0 = 0U;
	frame_ovf = 0U;
	TIFR  = _BV(TOV0) | _BV(OCF0A) | _BV(OCF0B);
	TIMSK = _BV(TOIE0);

	/* Start Timer0: Normal mode, prescaler /8 -> 1 us/tick */
	TCCR0B = _BV(CS01);

	/* Enable Pin Change Interrupt on PB3 (CH1) and PB4 (CH2) */
	prev_pinb = PINB;
	PCMSK = _BV(PCINT3) | _BV(PCINT4);
	GIFR  = _BV(PCIF);
	GIMSK = _BV(PCIE);
}

/* ============================================================================
 * Target HAL: ATtiny2313
 *   PB0          : Status LED (active HIGH)
 *   PB3 (OC1A)   : Servo OUT1 (16-bit Timer1 Fast PWM, zero jitter)
 *   PB4 (OC1B)   : Servo OUT2 (16-bit Timer1 Fast PWM, zero jitter)
 *   PD2 (INT0)   : RC CH1 Input (Elevator)
 *   PD3 (INT1)   : RC CH2 Input (Aileron)
 *   PA2 (RESET)  : ISP Reset
 *   Other pins   : Unused inputs with internal pull-ups enabled
 *
 * Timer1 runs in Fast PWM Mode 14 (TOP = ICR1 = 19999) at 8 MHz / 8 = 1 MHz
 * (1 us/tick, exact 20.000 ms / 50.00 Hz frame period). OCR1A/OCR1B are
 * double-buffered for glitch-free updates, and TCNT1 directly timestamps
 * INT0/INT1 edges with 1 us resolution.
 * ============================================================================ */
#elif defined(__AVR_ATtiny2313__)

#define LED_PIN   PB0
#define OUT1_PIN  PB3
#define OUT2_PIN  PB4
#define CH1_PIN   PD2
#define CH2_PIN   PD3

static uint16_t ch1_rise = 0U;
static uint16_t ch2_rise = 0U;

ISR(TIMER1_OVF_vect)
{
	frame_tick = 1U;
}

ISR(INT0_vect)
{
	uint16_t now = TCNT1;

	if (PIND & _BV(CH1_PIN)) {
		ch1_rise = now;
		ch1_active = 1U;
		ch1_high_frames = 0U;
	} else if (ch1_active) {
		ch1_active = 0U;
		uint16_t width = (now >= ch1_rise)
		                 ? (uint16_t)(now - ch1_rise)
		                 : (uint16_t)(SERVO_FRAME_US - ch1_rise + now);
		if (mixer_pulse_is_valid(width)) {
			ch1_pulse_us = width;
			ch1_fresh = 1U;
			input_dirty = 1U;
		}
	}
}

ISR(INT1_vect)
{
	uint16_t now = TCNT1;

	if (PIND & _BV(CH2_PIN)) {
		ch2_rise = now;
		ch2_active = 1U;
		ch2_high_frames = 0U;
	} else if (ch2_active) {
		ch2_active = 0U;
		uint16_t width = (now >= ch2_rise)
		                 ? (uint16_t)(now - ch2_rise)
		                 : (uint16_t)(SERVO_FRAME_US - ch2_rise + now);
		if (mixer_pulse_is_valid(width)) {
			ch2_pulse_us = width;
			ch2_fresh = 1U;
			input_dirty = 1U;
		}
	}
}

static inline void hal_set_led(uint8_t on)
{
	if (on) {
		PORTB |= _BV(LED_PIN);
	} else {
		PORTB &= (uint8_t)~_BV(LED_PIN);
	}
}

static inline void hal_set_outputs(uint16_t out1_us, uint16_t out2_us)
{
	/* Atomic write protects shared 16-bit Timer1 TEMP register from INT0/INT1 ISRs */
	cli();
	OCR1A = out1_us - 1U;
	OCR1B = out2_us - 1U;
	sei();
}

static void hal_init(void)
{
	/* Disable Analog Comparator to save power */
	ACSR |= _BV(ACD);

	/*
	 * Unused pins configured as inputs with internal pull-ups enabled.
	 * PB0 (LED), PB3 (OC1A), PB4 (OC1B): outputs, start LOW.
	 * PD2 (INT0), PD3 (INT1): RC inputs, no pull-ups for 3.3 V / 5 V compatibility.
	 */
	DDRA  = 0U;
	PORTA = _BV(PA0) | _BV(PA1) | _BV(PA2);

	PORTB = _BV(PB1) | _BV(PB2) | _BV(PB5) | _BV(PB6) | _BV(PB7);
	DDRB  = _BV(LED_PIN) | _BV(OUT1_PIN) | _BV(OUT2_PIN);

	DDRD  = 0U;
	PORTD = _BV(PD0) | _BV(PD1) | _BV(PD4) | _BV(PD5) | _BV(PD6);

	/*
	 * Timer1: Fast PWM Mode 14 (TOP = ICR1 = 19999), non-inverting OC1A/OC1B,
	 * prescaler /8 -> 1 us/tick, exact 20.000 ms (50.00 Hz) servo frame period.
	 */
	ICR1   = SERVO_FRAME_US - 1U;
	OCR1A  = SERVO_CENTER_US - 1U;
	OCR1B  = SERVO_CENTER_US - 1U;
	TCNT1  = 0U;
	TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
	TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
	TIFR   = _BV(TOV1);
	TIMSK  = _BV(TOIE1);

	/* INT0 (PD2) and INT1 (PD3): trigger on any logical change (both edges) */
	MCUCR = _BV(ISC00) | _BV(ISC10);
	EIFR  = _BV(INTF0) | _BV(INTF1);
	GIMSK = _BV(INT0) | _BV(INT1);
}

#else
#error "Unsupported MCU target. Supported targets: attiny45, attiny2313."
#endif

/* ============================================================================
 * Main Control Loop (MCU-independent)
 * ============================================================================ */
int main(void)
{
	struct mixer_state mixer;
	uint8_t frame_counter = 0U;
	uint8_t reset_blink_frames = RESET_BLINK_FRAMES;

	/* Clear reset flags (including WDRF) and enable 500 ms hardware watchdog */
	MCUSR = 0U;
	wdt_enable(WDTO_500MS);

	/* Ensure full 8 MHz CPU clock even if factory CKDIV8 fuse is still programmed */
	clock_prescale_set(clock_div_1);

	mixer_state_init(&mixer);
	hal_init();
	set_sleep_mode(SLEEP_MODE_IDLE);

	sei();

	while (1) {
		/* Race-free idle sleep until new RC pulse or ~20 ms frame tick */
		cli();
		while (!frame_tick && !input_dirty) {
			sleep_enable();
			sei();
			sleep_cpu();
			sleep_disable();
			cli();
		}
		uint8_t do_frame = frame_tick;
		uint8_t do_input = input_dirty;
		frame_tick = 0U;
		input_dirty = 0U;

		uint8_t got_ch1 = 0U;
		uint8_t got_ch2 = 0U;
		uint16_t raw_ch1 = 0U;
		uint16_t raw_ch2 = 0U;

		if (do_input) {
			if (ch1_fresh) {
				raw_ch1 = ch1_pulse_us;
				ch1_fresh = 0U;
				got_ch1 = 1U;
			}
			if (ch2_fresh) {
				raw_ch2 = ch2_pulse_us;
				ch2_fresh = 0U;
				got_ch2 = 1U;
			}
		}

		/* Invalidate any input stuck HIGH across > 1 frame (> 20 ms) */
		if (do_frame) {
			if (ch1_active && ++ch1_high_frames >= 2U) {
				ch1_active = 0U;
				ch1_high_frames = 0U;
			}
			if (ch2_active && ++ch2_high_frames >= 2U) {
				ch2_active = 0U;
				ch2_high_frames = 0U;
			}
		}
		sei();

		uint8_t outputs_dirty = 0U;

		if (got_ch1 && mixer_channel_feed(&mixer.elev, raw_ch1)) {
			outputs_dirty = 1U;
		}
		if (got_ch2 && mixer_channel_feed(&mixer.ail, raw_ch2)) {
			outputs_dirty = 1U;
		}

		if (do_frame) {
			wdt_reset();

			if (mixer_channel_age_frame(&mixer.elev)) {
				outputs_dirty = 1U;
			}
			if (mixer_channel_age_frame(&mixer.ail)) {
				outputs_dirty = 1U;
			}

			frame_counter++;
			hal_set_led(mixer_led_state(mixer_get_status(&mixer),
			                            frame_counter,
			                            &reset_blink_frames));
		}

		if (outputs_dirty) {
			mixer_update_outputs(&mixer);
			hal_set_outputs(mixer.out1_us, mixer.out2_us);
		}
	}

	return 0;
}
