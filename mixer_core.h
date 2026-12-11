#ifndef MIXER_CORE_H
#define MIXER_CORE_H

#include <stdint.h>

/*
 * Standard RC servo PWM timing constants (in microseconds).
 * Normal RC range is 1000..2000 us with 1500 us neutral center at 50 Hz (20 ms).
 */
#define SERVO_MIN_US           1000U
#define SERVO_CENTER_US        1500U
#define SERVO_MAX_US           2000U
#define SERVO_FRAME_US         20000U

/*
 * Input pulse validity window (us).
 * Accepts typical receiver trim / extended endpoints (~750..2250 us) while
 * rejecting short noise spikes and long missed-edge / low-period artifacts.
 */
#define PULSE_VALID_MIN_US     750U
#define PULSE_VALID_MAX_US     2250U

/*
 * Failsafe timeout: number of 20 ms frames without a valid pulse before a
 * channel returns to neutral center (25 frames ~= 500 ms).
 */
#define SIGNAL_TIMEOUT_FRAMES  25U

/* Non-blocking startup LED indication: 4 fast flashes (~0.32 s at 50 Hz) */
#define RESET_BLINK_FRAMES     16U

enum mixer_signal_status {
	MIXER_SIG_NONE = 0,
	MIXER_SIG_PARTIAL,
	MIXER_SIG_OK
};

struct mixer_channel {
	uint16_t pulse_us;
	uint8_t age_frames;
	uint8_t valid;
};

struct mixer_state {
	struct mixer_channel elev; /* CH1: Elevator (pitch) */
	struct mixer_channel ail;  /* CH2: Aileron  (roll)  */
	uint16_t out1_us;          /* Mixed output 1 (elev + ail) */
	uint16_t out2_us;          /* Mixed output 2 (elev - ail) */
};

static inline uint8_t mixer_pulse_is_valid(uint16_t width_us)
{
	return (width_us >= PULSE_VALID_MIN_US && width_us <= PULSE_VALID_MAX_US) ? 1U : 0U;
}

static inline uint16_t mixer_clamp_us(int16_t value_us)
{
	if (value_us < (int16_t)SERVO_MIN_US) {
		return SERVO_MIN_US;
	}
	if (value_us > (int16_t)SERVO_MAX_US) {
		return SERVO_MAX_US;
	}
	return (uint16_t)value_us;
}

/*
 * Elevon / V-tail 2-channel mixing in microseconds:
 *   elev_delta = clamp(elev_us, 1000..2000) - 1500   (-500..+500)
 *   ail_delta  = clamp(ail_us,  1000..2000) - 1500   (-500..+500)
 *   out1_us    = clamp(1500 + elev_delta + ail_delta, 1000..2000)
 *   out2_us    = clamp(1500 + elev_delta - ail_delta, 1000..2000)
 */
static inline void mixer_compute(uint16_t elev_us, uint16_t ail_us,
                                 uint16_t *out1_us, uint16_t *out2_us)
{
	uint16_t elev_clamped = mixer_clamp_us((int16_t)elev_us);
	uint16_t ail_clamped  = mixer_clamp_us((int16_t)ail_us);

	int16_t elev_delta = (int16_t)elev_clamped - (int16_t)SERVO_CENTER_US;
	int16_t ail_delta  = (int16_t)ail_clamped  - (int16_t)SERVO_CENTER_US;

	*out1_us = mixer_clamp_us((int16_t)SERVO_CENTER_US + elev_delta + ail_delta);
	*out2_us = mixer_clamp_us((int16_t)SERVO_CENTER_US + elev_delta - ail_delta);
}

static inline void mixer_state_init(struct mixer_state *st)
{
	st->elev.pulse_us   = SERVO_CENTER_US;
	st->elev.age_frames = SIGNAL_TIMEOUT_FRAMES;
	st->elev.valid      = 0U;

	st->ail.pulse_us    = SERVO_CENTER_US;
	st->ail.age_frames  = SIGNAL_TIMEOUT_FRAMES;
	st->ail.valid       = 0U;

	st->out1_us         = SERVO_CENTER_US;
	st->out2_us         = SERVO_CENTER_US;
}

static inline uint8_t mixer_channel_feed(struct mixer_channel *ch, uint16_t pulse_us)
{
	if (!mixer_pulse_is_valid(pulse_us)) {
		return 0U;
	}
	ch->pulse_us   = pulse_us;
	ch->age_frames = 0U;
	ch->valid      = 1U;
	return 1U;
}

/*
 * Advance per-channel failsafe timer by one ~20 ms frame.
 * Returns 1 if the channel transitioned to failsafe (neutral center), 0 otherwise.
 */
static inline uint8_t mixer_channel_age_frame(struct mixer_channel *ch)
{
	if (!ch->valid) {
		return 0U;
	}
	if (++ch->age_frames >= SIGNAL_TIMEOUT_FRAMES) {
		ch->valid    = 0U;
		ch->pulse_us = SERVO_CENTER_US;
		return 1U;
	}
	return 0U;
}

static inline void mixer_update_outputs(struct mixer_state *st)
{
	mixer_compute(st->elev.pulse_us, st->ail.pulse_us, &st->out1_us, &st->out2_us);
}

static inline enum mixer_signal_status mixer_get_status(const struct mixer_state *st)
{
	if (st->elev.valid && st->ail.valid) {
		return MIXER_SIG_OK;
	}
	if (st->elev.valid || st->ail.valid) {
		return MIXER_SIG_PARTIAL;
	}
	return MIXER_SIG_NONE;
}

/*
 * Compute status LED state (1 = ON, 0 = OFF) on each 50 Hz frame tick:
 *   - Startup reset indication: 4 quick flashes (~0.32 s, non-blocking)
 *   - MIXER_SIG_OK:             Solid ON (both channels locked)
 *   - MIXER_SIG_PARTIAL:        Fast blink (~80 ms ON / ~80 ms OFF, one channel missing)
 *   - MIXER_SIG_NONE:           Slow blink (~0.64 s ON / ~0.64 s OFF, failsafe)
 */
static inline uint8_t mixer_led_state(enum mixer_signal_status status,
                                      uint8_t frame_counter,
                                      uint8_t *reset_blink_frames)
{
	if (*reset_blink_frames > 0U) {
		(*reset_blink_frames)--;
		return (*reset_blink_frames & 0x02U) ? 1U : 0U;
	}

	switch (status) {
		case MIXER_SIG_OK:
			return 1U;

		case MIXER_SIG_PARTIAL:
			return (frame_counter & 0x04U) ? 1U : 0U;

		case MIXER_SIG_NONE:
		default:
			return (frame_counter & 0x20U) ? 1U : 0U;
	}
}

#endif /* MIXER_CORE_H */
