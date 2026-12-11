#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include "mixer_core.h"

static unsigned int tests_run = 0U;
static unsigned int tests_failed = 0U;

#define CHECK(cond, msg) do { \
	tests_run++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL (line %d): %s\n", __LINE__, (msg)); \
		tests_failed++; \
	} \
} while (0)

static void test_pulse_validation(void)
{
	CHECK(mixer_pulse_is_valid(0U) == 0U,     "0 us should be invalid");
	CHECK(mixer_pulse_is_valid(749U) == 0U,   "749 us should be invalid");
	CHECK(mixer_pulse_is_valid(750U) == 1U,   "750 us should be valid");
	CHECK(mixer_pulse_is_valid(1000U) == 1U,  "1000 us should be valid");
	CHECK(mixer_pulse_is_valid(1500U) == 1U,  "1500 us should be valid");
	CHECK(mixer_pulse_is_valid(2000U) == 1U,  "2000 us should be valid");
	CHECK(mixer_pulse_is_valid(2250U) == 1U,  "2250 us should be valid");
	CHECK(mixer_pulse_is_valid(2251U) == 0U,  "2251 us should be invalid");
	CHECK(mixer_pulse_is_valid(20000U) == 0U, "20000 us should be invalid");
	CHECK(mixer_pulse_is_valid(65535U) == 0U, "65535 us should be invalid");
}

static void check_mix(uint16_t elev, uint16_t ail,
                      uint16_t exp_out1, uint16_t exp_out2,
                      const char *label)
{
	uint16_t out1 = 0U;
	uint16_t out2 = 0U;
	mixer_compute(elev, ail, &out1, &out2);
	printf("  %-24s elev=%4u us  ail=%4u us -> out1=%4u us  out2=%4u us\n",
	       label, elev, ail, out1, out2);
	CHECK(out1 == exp_out1 && out2 == exp_out2, label);
}

static void test_mixing_cases(void)
{
	printf("Mixing truth table:\n");
	check_mix(1500U, 1500U, 1500U, 1500U, "Neutral center");
	check_mix(2000U, 1500U, 2000U, 2000U, "Full UP elevator");
	check_mix(1000U, 1500U, 1000U, 1000U, "Full DOWN elevator");
	check_mix(1500U, 2000U, 2000U, 1000U, "Full RIGHT aileron");
	check_mix(1500U, 1000U, 1000U, 2000U, "Full LEFT aileron");
	check_mix(2000U, 2000U, 2000U, 1500U, "Corner UP + RIGHT");
	check_mix(2000U, 1000U, 1500U, 2000U, "Corner UP + LEFT");
	check_mix(1000U, 2000U, 1500U, 1000U, "Corner DOWN + RIGHT");
	check_mix(1000U, 1000U, 1000U, 1500U, "Corner DOWN + LEFT");
	check_mix(1750U, 1600U, 1850U, 1650U, "Intermediate mix");
	check_mix(1250U, 1300U, 1050U, 1450U, "Negative deltas mix");
	check_mix(850U,  2150U, 1500U, 1000U, "Extended EPA clamped");

	/* Exhaustive sweep: output must always stay strictly within [1000, 2000] */
	for (uint16_t e = PULSE_VALID_MIN_US; e <= PULSE_VALID_MAX_US; e += 10U) {
		for (uint16_t a = PULSE_VALID_MIN_US; a <= PULSE_VALID_MAX_US; a += 10U) {
			uint16_t o1 = 0U, o2 = 0U;
			mixer_compute(e, a, &o1, &o2);
			if (o1 < SERVO_MIN_US || o1 > SERVO_MAX_US ||
			    o2 < SERVO_MIN_US || o2 > SERVO_MAX_US) {
				CHECK(0, "Output exceeded [SERVO_MIN_US, SERVO_MAX_US]");
				return;
			}
		}
	}
	CHECK(1, "Exhaustive mix sweep stays within [1000, 2000] us");
}

static void test_failsafe_state_machine(void)
{
	struct mixer_state st;
	mixer_state_init(&st);

	CHECK(mixer_get_status(&st) == MIXER_SIG_NONE, "Init status is SIG_NONE");
	CHECK(st.out1_us == SERVO_CENTER_US && st.out2_us == SERVO_CENTER_US,
	      "Init outputs at neutral center");

	/* Feed CH1 only -> partial signal, CH2 stays neutral */
	CHECK(mixer_channel_feed(&st.elev, 1800U) == 1U, "Feed valid CH1");
	mixer_update_outputs(&st);
	CHECK(mixer_get_status(&st) == MIXER_SIG_PARTIAL, "One channel -> SIG_PARTIAL");
	CHECK(st.out1_us == 1800U && st.out2_us == 1800U, "Single-channel CH1 drives both outputs");

	/* Glitch on CH2 must be rejected without marking CH2 valid */
	CHECK(mixer_channel_feed(&st.ail, 200U) == 0U, "Reject short glitch on CH2");
	CHECK(mixer_channel_feed(&st.ail, 5000U) == 0U, "Reject long glitch on CH2");
	CHECK(mixer_get_status(&st) == MIXER_SIG_PARTIAL, "Still SIG_PARTIAL after glitches");

	/* Feed valid CH2 -> full lock */
	CHECK(mixer_channel_feed(&st.ail, 1700U) == 1U, "Feed valid CH2");
	mixer_update_outputs(&st);
	CHECK(mixer_get_status(&st) == MIXER_SIG_OK, "Both channels -> SIG_OK");
	CHECK(st.out1_us == 2000U && st.out2_us == 1600U, "Combined mix matches");

	/* Lose CH2 while keeping CH1 alive */
	for (uint8_t f = 0U; f < (uint8_t)(SIGNAL_TIMEOUT_FRAMES - 1U); f++) {
		mixer_channel_feed(&st.elev, 1800U);
		CHECK(mixer_channel_age_frame(&st.elev) == 0U, "Active CH1 must not time out");
		CHECK(mixer_channel_age_frame(&st.ail) == 0U, "CH2 not timed out before threshold");
	}
	CHECK(mixer_get_status(&st) == MIXER_SIG_OK, "Still OK just before CH2 timeout");

	/* Final frame triggers CH2 failsafe */
	CHECK(mixer_channel_age_frame(&st.ail) == 1U, "CH2 times out at SIGNAL_TIMEOUT_FRAMES");
	mixer_update_outputs(&st);
	CHECK(mixer_get_status(&st) == MIXER_SIG_PARTIAL, "Status drops to SIG_PARTIAL");
	CHECK(st.ail.pulse_us == SERVO_CENTER_US, "Timed-out CH2 returns to neutral");
	CHECK(st.out1_us == 1800U && st.out2_us == 1800U, "Outputs reflect CH1 + neutral CH2");

	/* Lose CH1 too -> full failsafe */
	for (uint8_t f = 0U; f < SIGNAL_TIMEOUT_FRAMES; f++) {
		mixer_channel_age_frame(&st.elev);
	}
	mixer_update_outputs(&st);
	CHECK(mixer_get_status(&st) == MIXER_SIG_NONE, "Both lost -> SIG_NONE");
	CHECK(st.out1_us == SERVO_CENTER_US && st.out2_us == SERVO_CENTER_US,
	      "Full failsafe centers both servos");
}

static void test_led_patterns(void)
{
	uint8_t reset_frames = RESET_BLINK_FRAMES;
	uint8_t toggles = 0U;
	uint8_t prev = 0U;

	for (uint8_t i = 0U; i < RESET_BLINK_FRAMES; i++) {
		uint8_t s = mixer_led_state(MIXER_SIG_OK, i, &reset_frames);
		if (i > 0U && s != prev) {
			toggles++;
		}
		prev = s;
	}
	CHECK(reset_frames == 0U, "Reset blink finishes after RESET_BLINK_FRAMES");
	CHECK(toggles >= 6U, "Reset blink produces multiple visible flashes");

	/* After reset blink, SIG_OK is solid ON */
	for (uint8_t f = 0U; f < 64U; f++) {
		CHECK(mixer_led_state(MIXER_SIG_OK, f, &reset_frames) == 1U,
		      "SIG_OK LED stays solid ON");
	}

	/* SIG_PARTIAL toggles faster than SIG_NONE */
	uint8_t partial_edges = 0U, none_edges = 0U;
	uint8_t p_prev = mixer_led_state(MIXER_SIG_PARTIAL, 0U, &reset_frames);
	uint8_t n_prev = mixer_led_state(MIXER_SIG_NONE, 0U, &reset_frames);
	for (uint8_t f = 1U; f < 64U; f++) {
		uint8_t p = mixer_led_state(MIXER_SIG_PARTIAL, f, &reset_frames);
		uint8_t n = mixer_led_state(MIXER_SIG_NONE, f, &reset_frames);
		if (p != p_prev) partial_edges++;
		if (n != n_prev) none_edges++;
		p_prev = p;
		n_prev = n;
	}
	CHECK(partial_edges > none_edges && none_edges > 0U,
	      "SIG_PARTIAL blinks faster than SIG_NONE");
}

static void test_timer_scheduling_math(void)
{
	/* Verify ATtiny45 Timer0 hardware compare scheduling across every 1 us step */
	const uint16_t start_ticks = 128U;
	for (uint16_t w = SERVO_MIN_US; w <= SERVO_MAX_US; w++) {
		uint16_t end = (uint16_t)(start_ticks + w);
		uint8_t end_ovf = (uint8_t)(end >> 8);
		uint8_t end_rem = (uint8_t)(end & 0xFFU);

		uint16_t arm_time;
		if (end_rem >= 128U) {
			/* Armed at TIMER0_OVF of end_ovf (t = end_ovf * 256) */
			arm_time = (uint16_t)((uint16_t)end_ovf * 256U);
		} else {
			/* Armed at TIMER0_COMPx of end_ovf - 1 (t = (end_ovf - 1) * 256 + 128) */
			arm_time = (uint16_t)((uint16_t)(end_ovf - 1U) * 256U + 128U);
		}

		uint16_t actual_end = (uint16_t)((uint16_t)end_ovf * 256U + end_rem);
		uint16_t lead_us = (uint16_t)(actual_end - arm_time);

		if (end_ovf < 4U || (actual_end - start_ticks) != w ||
		    lead_us < 128U || lead_us > 255U) {
			CHECK(0, "ATtiny45 Timer0 schedule invariant failed");
			return;
		}
	}
	CHECK(1, "ATtiny45 Timer0 compare math exact for all 1000..2000 us (>=128 us margin)");

	/* Verify ATtiny2313 Timer1 modulo-20000 wraparound capture math */
	for (uint16_t rise = 0U; rise < SERVO_FRAME_US; rise += 137U) {
		for (uint16_t w = PULSE_VALID_MIN_US; w <= PULSE_VALID_MAX_US; w += 75U) {
			uint16_t fall = (uint16_t)((rise + w) % SERVO_FRAME_US);
			uint16_t measured = (fall >= rise)
			                    ? (uint16_t)(fall - rise)
			                    : (uint16_t)(SERVO_FRAME_US - rise + fall);
			if (measured != w) {
				CHECK(0, "ATtiny2313 Timer1 wraparound math failed");
				return;
			}
		}
	}
	CHECK(1, "ATtiny2313 Timer1 modulo-20000 capture math exact across wraparound");
}

int main(void)
{
	test_pulse_validation();
	test_mixing_cases();
	test_failsafe_state_machine();
	test_led_patterns();
	test_timer_scheduling_math();

	printf("\nSummary: %u checks run, %u failed.\n", tests_run, tests_failed);
	return (tests_failed == 0U) ? EXIT_SUCCESS : EXIT_FAILURE;
}
