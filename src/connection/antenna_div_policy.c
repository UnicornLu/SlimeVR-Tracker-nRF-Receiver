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

static void saturate_inc(uint32_t *value)
{
	if (*value != UINT32_MAX) {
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
	case ANTENNA_DIV_MODE_AUTO:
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

	if (tracker->round_samples[ant] == 0U) {
		tracker->round_ema_q3[ant] = sample_q3;
	} else {
		tracker->round_ema_q3[ant] = ema_step(tracker->round_ema_q3[ant], sample_q3);
	}

	saturate_inc(&tracker->round_samples[ant]);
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

	struct antenna_div_tracker *tracker = &stats->tracker[tracker_id];

	saturate_inc(&tracker->losses[ant]);
	saturate_inc(&tracker->round_losses[ant]);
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
	case ANTENNA_DIV_MODE_AUTO:
		return "adaptive";
	case ANTENNA_DIV_MODE_WINDOW:
		return "window";
	case ANTENNA_DIV_MODE_ALT:
		return "alt";
	default:
		return "unknown";
	}
}

void antenna_div_policy_begin_round(struct antenna_div_stats *stats)
{
	if (stats == NULL) {
		return;
	}

	for (uint8_t i = 0U; i < ANTENNA_DIV_TRACKERS; i++) {
		struct antenna_div_tracker *tracker = &stats->tracker[i];

		memset(tracker->round_ema_q3, 0, sizeof(tracker->round_ema_q3));
		memset(tracker->round_samples, 0, sizeof(tracker->round_samples));
		memset(tracker->round_losses, 0, sizeof(tracker->round_losses));
	}
}

/* Rounded dB difference of one finished round, positive when ANT1 is stronger. */
static int16_t round_delta_db(const struct antenna_div_tracker *tracker)
{
	int32_t delta_q3 = (int32_t)tracker->round_ema_q3[0] -
			   (int32_t)tracker->round_ema_q3[1];
	const int32_t half = 1 << (ANTENNA_DIV_EMA_SHIFT - 1);

	if (delta_q3 >= 0) {
		return (int16_t)((delta_q3 + half) / (1 << ANTENNA_DIV_EMA_SHIFT));
	}

	return (int16_t)((delta_q3 - half) / (1 << ANTENNA_DIV_EMA_SHIFT));
}

/* True when loss_x/samples_x is not worse than loss_y/samples_y (cross product). */
static bool loss_rate_not_worse(uint32_t loss_x, uint32_t samples_x, uint32_t loss_y,
				uint32_t samples_y)
{
	return (uint64_t)loss_x * (uint64_t)samples_y <=
	       (uint64_t)loss_y * (uint64_t)samples_x;
}

void antenna_div_policy_decide(const struct antenna_div_stats *stats, uint8_t current_ant,
			       uint16_t min_samples, uint8_t hysteresis_db,
			       uint8_t majority_pct, struct antenna_div_decision *out)
{
	int16_t deltas[ANTENNA_DIV_TRACKERS];
	uint32_t weight_ant1 = 0U;
	uint32_t weight_ant2 = 0U;
	uint32_t weight_total = 0U;
	uint32_t silent_ant1 = 0U;
	uint32_t silent_ant2 = 0U;
	uint8_t silent = 0U;
	uint16_t silent_floor;
	uint8_t valid = 0U;
	uint8_t candidate;
	uint32_t winner_weight;
	int16_t median;
	bool tie;

	if (out == NULL) {
		return;
	}

	memset(out, 0, sizeof(*out));
	if (stats == NULL) {
		return;
	}

	if (min_samples == 0U) {
		min_samples = 1U;
	}

	silent_floor = (uint16_t)(min_samples / 4U);
	if (silent_floor == 0U) {
		silent_floor = 1U;
	}

	for (uint8_t i = 0U; i < ANTENNA_DIV_TRACKERS; i++) {
		const struct antenna_div_tracker *tracker = &stats->tracker[i];
		int16_t delta_db;
		uint32_t weight;

		if (!tracker->seen) {
			continue;
		}

		if (tracker->round_samples[0] < min_samples ||
		    tracker->round_samples[1] < min_samples) {
			/*
			 * A dead or blocked antenna hears almost nothing while the other
			 * one keeps receiving. That is far stronger evidence than any dB
			 * delta, and the delta path cannot express it because the silent
			 * port has no meaningful EMA.
			 */
			if (tracker->round_samples[0] >= min_samples &&
			    tracker->round_samples[1] < silent_floor) {
				silent_ant1 += tracker->round_samples[0];
				silent++;
			} else if (tracker->round_samples[1] >= min_samples &&
				   tracker->round_samples[0] < silent_floor) {
				silent_ant2 += tracker->round_samples[1];
				silent++;
			}
			continue;
		}

		delta_db = round_delta_db(tracker);
		weight = (tracker->round_samples[0] < tracker->round_samples[1])
				 ? tracker->round_samples[0]
				 : tracker->round_samples[1];

		deltas[valid] = delta_db;
		valid++;
		weight_total += (uint32_t)weight;

		if (delta_db >= (int16_t)hysteresis_db &&
		    loss_rate_not_worse(tracker->round_losses[0], tracker->round_samples[0],
					tracker->round_losses[1], tracker->round_samples[1])) {
			weight_ant1 += (uint32_t)weight;
		} else if (delta_db <= -(int16_t)hysteresis_db &&
			   loss_rate_not_worse(tracker->round_losses[1], tracker->round_samples[1],
					       tracker->round_losses[0], tracker->round_samples[0])) {
			weight_ant2 += (uint32_t)weight;
		}
	}

	out->valid_trackers = valid;

	/*
	 * One-sided silence outranks the delta vote: switching away from a dead
	 * antenna is what keeps the link alive, and it only needs a weight
	 * majority of the trackers that actually heard something on one port.
	 */
	if (silent > 0U) {
		uint32_t silent_total = silent_ant1 + silent_ant2;

		out->valid_trackers = (uint8_t)(valid + silent);
		if (silent_total > 0U && silent_ant1 != silent_ant2) {
			uint32_t silent_winner =
				(silent_ant1 > silent_ant2) ? silent_ant1 : silent_ant2;

			out->support_pct = (uint8_t)((silent_winner * 100U) / silent_total);
			if (out->support_pct >= majority_pct) {
				out->winner = (silent_ant1 > silent_ant2) ? 1U : 2U;
			}
		}
		return;
	}

	if (valid == 0U || weight_total == 0U) {
		return;
	}

	tie = (weight_ant1 == weight_ant2);

	if (!tie && weight_ant1 > weight_ant2) {
		candidate = 1U;
		winner_weight = weight_ant1;
	} else if (!tie) {
		candidate = 2U;
		winner_weight = weight_ant2;
	} else {
		/* A tie never justifies a switch: keep the incumbent. */
		candidate = (uint8_t)((current_ant == 0U) ? 1U : 2U);
		winner_weight = weight_ant1;
	}

	out->support_pct = (uint8_t)((winner_weight * 100U) / weight_total);

	/* Insertion sort keeps the median exact without pulling in qsort. */
	for (uint8_t i = 1U; i < valid; i++) {
		int16_t key = deltas[i];
		uint8_t j = i;

		while (j > 0U && deltas[j - 1U] > key) {
			deltas[j] = deltas[j - 1U];
			j--;
		}
		deltas[j] = key;
	}

	if ((valid & 1U) != 0U) {
		median = deltas[valid / 2U];
	} else {
		/* Even count: average the two middle values. Taking the upper one
		 * would make the sign gate one-sided (mirrored evidence would not
		 * cancel), so the median must sit between the two. */
		median = (int16_t)(((int32_t)deltas[valid / 2U - 1U] +
				    (int32_t)deltas[valid / 2U]) /
				   2);
	}
	out->median_delta_db = median;

	/* A dead heat is never a reason to move the switch, even when the
	 * configured majority is 50%: keep the reported split for the status
	 * line and stop here. */
	if (tie) {
		return;
	}

	/* Report the median even when the round is inconclusive; the status line
	 * uses it to show how far apart the two ports actually were. */
	if (out->support_pct < majority_pct) {
		return;
	}

	/*
	 * One heavily weighted tracker must not hijack the single global ANT_SEL:
	 * the median tracker has to point the same way as the vote.
	 */
	if (candidate == 1U) {
		if (median >= (int16_t)hysteresis_db) {
			out->winner = 1U;
		}
	} else if (median <= -(int16_t)hysteresis_db) {
		out->winner = 2U;
	}
}
