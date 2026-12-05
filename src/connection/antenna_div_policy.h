/*
 * Antenna diversity measurement policy.
 *
 * Pure integer logic with no Zephyr dependencies so it can be exercised by
 * host tests. Tracks per-tracker, per-antenna RSSI statistics for the
 * SE2431L ANT_SEL measurement build.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef ANTENNA_DIV_POLICY_H_
#define ANTENNA_DIV_POLICY_H_

#include <stdbool.h>
#include <stdint.h>

#define ANTENNA_DIV_TRACKERS 16
#define ANTENNA_DIV_ANT_COUNT 2
#define ANTENNA_DIV_EMA_SHIFT 3

enum antenna_div_mode {
	ANTENNA_DIV_MODE_OFF = 0,
	ANTENNA_DIV_MODE_LOCK_ANT1,
	ANTENNA_DIV_MODE_LOCK_ANT2,
	ANTENNA_DIV_MODE_AUTO,
	ANTENNA_DIV_MODE_WINDOW,
	ANTENNA_DIV_MODE_ALT,
};

struct antenna_div_tracker {
	/* Exponential moving average in dBm * 8, alpha = 1/8. */
	int16_t ema_q3[ANTENNA_DIV_ANT_COUNT];
	int8_t last_rssi[ANTENNA_DIV_ANT_COUNT];
	/*
	 * uint32_t: the loss window subtracts snapshots taken 2 s apart, so a
	 * 16-bit counter would saturate after ~11 minutes and the window would
	 * then read 100% loss forever.
	 */
	uint32_t samples[ANTENNA_DIV_ANT_COUNT];
	uint32_t losses[ANTENNA_DIV_ANT_COUNT];
	/* Gaps that straddled an antenna switch: no port can own them. */
	uint32_t losses_amb;
	/*
	 * Accumulators for the current adaptive measurement round. They are
	 * cleared by antenna_div_policy_begin_round() so a verdict only ever
	 * looks at traffic received during its own A/B dwells.
	 */
	int16_t round_ema_q3[ANTENNA_DIV_ANT_COUNT];
	uint32_t round_samples[ANTENNA_DIV_ANT_COUNT];
	uint32_t round_losses[ANTENNA_DIV_ANT_COUNT];
	uint8_t active_ant;
	bool seen;
};

struct antenna_div_stats {
	struct antenna_div_tracker tracker[ANTENNA_DIV_TRACKERS];
};

void antenna_div_policy_reset(struct antenna_div_stats *stats);

/* Antenna selected by the given rotation counter: 0 = ANT1, 1 = ANT2. */
uint8_t antenna_div_policy_pick(enum antenna_div_mode mode, uint32_t rotation);

void antenna_div_policy_note_rx(struct antenna_div_stats *stats, uint8_t tracker_id,
				uint8_t ant, int8_t rssi);
void antenna_div_policy_note_loss(struct antenna_div_stats *stats, uint8_t tracker_id,
				  uint8_t ant);
void antenna_div_policy_note_loss_ambiguous(struct antenna_div_stats *stats, uint8_t tracker_id);

/* Antenna of the tracker's last successful reception, 0 before the first one. */
uint8_t antenna_div_policy_last_ant(const struct antenna_div_stats *stats, uint8_t tracker_id);

/* dBm * 8 EMA for one antenna, 0 when the antenna has no sample yet. */
int16_t antenna_div_policy_ema_q3(const struct antenna_div_tracker *tracker, uint8_t ant);

/*
 * Verdict of one adaptive A/B measurement round.
 * winner is 1 for ANT1, 2 for ANT2, and 0 when the round is inconclusive.
 */
struct antenna_div_decision {
	uint8_t winner;
	uint8_t valid_trackers;
	uint8_t support_pct;
	int16_t median_delta_db;
};

/* Clear the per-round accumulators just before the A dwell starts. */
void antenna_div_policy_begin_round(struct antenna_div_stats *stats);

/*
 * Compare the finished A dwell against the B dwell and return the antenna the
 * trackers agree on. Pure integer arithmetic, no Zephyr, no hardware.
 */
void antenna_div_policy_decide(const struct antenna_div_stats *stats, uint8_t current_ant,
			       uint16_t min_samples, uint8_t hysteresis_db,
			       uint8_t majority_pct, struct antenna_div_decision *out);

const char *antenna_div_mode_name(enum antenna_div_mode mode);

#endif /* ANTENNA_DIV_POLICY_H_ */
