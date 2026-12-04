/*
 * Antenna diversity measurement policy.
 *
 * SPDX-License-Identifier: MIT
 */
#include "antenna_div_policy.h"

#include <string.h>

static int16_t ema_step(int16_t current_q3, int16_t sample_q3)
{
	int16_t delta = (int16_t)(sample_q3 - current_q3);
	int16_t step;

	if (delta >= 0) {
		step = (int16_t)((delta + (1 << (ANTENNA_DIV_EMA_SHIFT - 1))) >>
				 ANTENNA_DIV_EMA_SHIFT);
	} else {
		/* Division rounds toward zero: -8..-4 -> -1, -3..0 -> 0. */
		step = (int16_t)((delta - (1 << (ANTENNA_DIV_EMA_SHIFT - 1))) /
				 (1 << ANTENNA_DIV_EMA_SHIFT));
	}

	return (int16_t)(current_q3 + step);
}

static void saturate_inc(uint16_t *value)
{
	if (*value != UINT16_MAX) {
		(*value)++;
	}
}

void antenna_div_policy_reset(struct antenna_div_stats *stats)
{
	if (stats == NULL) {
		return;
	}

	memset(stats, 0, sizeof(*stats));
}

uint8_t antenna_div_policy_pick(enum antenna_div_mode mode, uint32_t rotation)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_LOCK_ANT2:
		return 1U;
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		return (uint8_t)(rotation & 1U);
	case ANTENNA_DIV_MODE_OFF:
	case ANTENNA_DIV_MODE_LOCK_ANT1:
	default:
		return 0U;
	}
}

void antenna_div_policy_note_rx(struct antenna_div_stats *stats, uint8_t tracker_id,
				uint8_t ant, int8_t rssi)
{
	struct antenna_div_tracker *tracker;
	int16_t sample_q3;

	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS || ant >= ANTENNA_DIV_ANT_COUNT) {
		return;
	}

	tracker = &stats->tracker[tracker_id];
	sample_q3 = (int16_t)((int16_t)rssi * 8);

	if (tracker->samples[ant] == 0U) {
		tracker->ema_q3[ant] = sample_q3;
	} else {
		tracker->ema_q3[ant] = ema_step(tracker->ema_q3[ant], sample_q3);
	}

	saturate_inc(&tracker->samples[ant]);
	tracker->last_rssi[ant] = rssi;
	tracker->active_ant = ant;
	tracker->seen = true;
}

void antenna_div_policy_note_loss(struct antenna_div_stats *stats, uint8_t tracker_id,
				  uint8_t ant)
{
	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS || ant >= ANTENNA_DIV_ANT_COUNT) {
		return;
	}

	saturate_inc(&stats->tracker[tracker_id].losses[ant]);
}

void antenna_div_policy_note_loss_ambiguous(struct antenna_div_stats *stats, uint8_t tracker_id)
{
	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS) {
		return;
	}

	saturate_inc(&stats->tracker[tracker_id].losses_amb);
}

uint8_t antenna_div_policy_last_ant(const struct antenna_div_stats *stats, uint8_t tracker_id)
{
	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS) {
		return 0U;
	}

	return stats->tracker[tracker_id].active_ant;
}

int16_t antenna_div_policy_ema_q3(const struct antenna_div_tracker *tracker, uint8_t ant)
{
	if (tracker == NULL || ant >= ANTENNA_DIV_ANT_COUNT) {
		return 0;
	}

	return tracker->ema_q3[ant];
}

const char *antenna_div_mode_name(enum antenna_div_mode mode)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_OFF:
		return "off";
	case ANTENNA_DIV_MODE_LOCK_ANT1:
		return "ant1";
	case ANTENNA_DIV_MODE_LOCK_ANT2:
		return "ant2";
	case ANTENNA_DIV_MODE_WINDOW:
		return "window";
	case ANTENNA_DIV_MODE_ALT:
		return "alt";
	default:
		return "unknown";
	}
}
