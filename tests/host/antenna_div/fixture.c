/*
 * Host tests for the antenna diversity measurement policy.
 *
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                              \
	do {                                                                     \
		if (!(cond)) {                                                   \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
			failures++;                                              \
		}                                                                \
	} while (0)

static void test_reset(void)
{
	struct antenna_div_stats stats;

	memset(&stats, 0xFF, sizeof(stats));
	antenna_div_policy_reset(&stats);
	CHECK(stats.tracker[0].seen == false);
	CHECK(stats.tracker[0].ema_q3[0] == 0);
	CHECK(stats.tracker[15].samples[1] == 0);
	antenna_div_policy_reset(NULL);
}

static void test_pick(void)
{
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_OFF, 0) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_OFF, 7) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_LOCK_ANT1, 3) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_LOCK_ANT2, 3) == 1);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 0) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 1) == 1);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 2) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_ALT, 0) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_ALT, 1) == 1);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_ALT, 2) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_AUTO, 0) == 0);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_AUTO, 1) == 1);
	CHECK(antenna_div_policy_pick(ANTENNA_DIV_MODE_AUTO, 6) == 0);
}

static void test_first_sample(void)
{
	struct antenna_div_stats stats;

	antenna_div_policy_reset(&stats);
	antenna_div_policy_note_rx(&stats, 3, 0, -60);

	const struct antenna_div_tracker *t = &stats.tracker[3];

	CHECK(t->seen);
	CHECK(t->samples[0] == 1);
	CHECK(t->samples[1] == 0);
	CHECK(t->last_rssi[0] == -60);
	CHECK(t->ema_q3[0] == -480);
	CHECK(t->active_ant == 0);
}

static void test_ema_step(void)
{
	struct antenna_div_stats stats;

	antenna_div_policy_reset(&stats);
	antenna_div_policy_note_rx(&stats, 0, 0, -60);
	/* sample -44 dBm = -352 q3; delta = 128 q3; step = 16 q3. */
	antenna_div_policy_note_rx(&stats, 0, 0, -44);
	CHECK(stats.tracker[0].ema_q3[0] == -464);
	CHECK(stats.tracker[0].samples[0] == 2);
	CHECK(stats.tracker[0].last_rssi[0] == -44);
}

static void test_ema_converges(void)
{
	struct antenna_div_stats stats;

	antenna_div_policy_reset(&stats);
	for (int i = 0; i < 20; i++) {
		antenna_div_policy_note_rx(&stats, 1, 1, -60);
	}
	for (int i = 0; i < 20; i++) {
		antenna_div_policy_note_rx(&stats, 1, 1, -40);
	}
	/* -40 dBm = -320 q3; residual after 20 steps is about 11 q3. */
	int16_t ema = stats.tracker[1].ema_q3[1];

	CHECK(ema > -352);
	CHECK(ema < -300);
	CHECK(stats.tracker[1].samples[1] == 40);
}

static void test_antennas_independent(void)
{
	struct antenna_div_stats stats;

	antenna_div_policy_reset(&stats);
	antenna_div_policy_note_rx(&stats, 2, 0, -50);
	antenna_div_policy_note_rx(&stats, 2, 1, -70);
	CHECK(stats.tracker[2].ema_q3[0] == -400);
	CHECK(stats.tracker[2].ema_q3[1] == -560);
	CHECK(stats.tracker[2].samples[0] == 1);
	CHECK(stats.tracker[2].samples[1] == 1);
	CHECK(stats.tracker[2].active_ant == 1);
}

static void test_saturation(void)
{
	struct antenna_div_stats stats;

	antenna_div_policy_reset(&stats);
	stats.tracker[0].samples[0] = UINT32_MAX;
	stats.tracker[0].losses[0] = UINT32_MAX;
	stats.tracker[0].seen = true;
	antenna_div_policy_note_rx(&stats, 0, 0, -50);
	antenna_div_policy_note_loss(&stats, 0, 0);
	CHECK(stats.tracker[0].samples[0] == UINT32_MAX);
	CHECK(stats.tracker[0].losses[0] == UINT32_MAX);
}

static void test_invalid_input(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_stats before;

	antenna_div_policy_reset(&stats);
	memcpy(&before, &stats, sizeof(stats));
	antenna_div_policy_note_rx(&stats, 16, 0, -50);
	antenna_div_policy_note_rx(&stats, 255, 1, -50);
	antenna_div_policy_note_rx(&stats, 0, 2, -50);
	antenna_div_policy_note_loss(&stats, 16, 0);
	antenna_div_policy_note_loss(&stats, 0, 2);
	CHECK(memcmp(&before, &stats, sizeof(stats)) == 0);
	antenna_div_policy_note_rx(NULL, 0, 0, -50);
	antenna_div_policy_note_loss(NULL, 0, 0);
	CHECK(antenna_div_policy_ema_q3(NULL, 0) == 0);
	CHECK(antenna_div_policy_ema_q3(&stats.tracker[0], 2) == 0);
}

static void test_losses(void)
{
	struct antenna_div_stats stats;

	antenna_div_policy_reset(&stats);
	antenna_div_policy_note_loss(&stats, 4, 0);
	antenna_div_policy_note_loss(&stats, 4, 0);
	antenna_div_policy_note_loss(&stats, 4, 1);
	CHECK(stats.tracker[4].losses[0] == 2);
	CHECK(stats.tracker[4].losses[1] == 1);
	CHECK(stats.tracker[4].seen == false);
}

static void test_mode_names(void)
{
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_OFF), "off") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_LOCK_ANT1), "ant1") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_LOCK_ANT2), "ant2") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_WINDOW), "window") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_ALT), "alt") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_AUTO), "adaptive") == 0);
	CHECK(antenna_div_mode_name((enum antenna_div_mode)99) != NULL);
}

static void feed(struct antenna_div_stats *stats, uint8_t id, uint8_t ant, int8_t rssi, int n)
{
	for (int i = 0; i < n; i++) {
		antenna_div_policy_note_rx(stats, id, ant, rssi);
	}
}

static void round_setup(struct antenna_div_stats *stats)
{
	memset(stats, 0, sizeof(*stats));
	antenna_div_policy_begin_round(stats);
}

static struct antenna_div_decision decide(const struct antenna_div_stats *stats,
					  uint8_t current_ant)
{
	struct antenna_div_decision d;

	antenna_div_policy_decide(stats, current_ant, 16, 3, 60, &d);

	return d;
}

static void test_decide_switches(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	round_setup(&stats);
	feed(&stats, 0, 0, -70, 20);
	feed(&stats, 0, 1, -60, 20);
	d = decide(&stats, 0);
	CHECK(d.winner == 2);
	CHECK(d.valid_trackers == 1);
	CHECK(d.support_pct == 100);
	CHECK(d.median_delta_db == -10);
}

static void test_decide_hysteresis(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* A 2 dB difference is inside the 3 dB hysteresis: no switch. */
	round_setup(&stats);
	feed(&stats, 0, 0, -62, 20);
	feed(&stats, 0, 1, -60, 20);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 1);
	CHECK(d.median_delta_db == -2);
	CHECK(d.winner == 0);
}

static void test_decide_min_samples(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* 8 frames per dwell is below the 16 frame floor: no vote. */
	round_setup(&stats);
	feed(&stats, 0, 0, -70, 8);
	feed(&stats, 0, 1, -60, 8);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 0);
	CHECK(d.winner == 0);
}

static void test_decide_majority(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* Two trackers prefer ANT2 by 10 dB, one prefers ANT1 by 15 dB. */
	round_setup(&stats);
	feed(&stats, 0, 0, -70, 20);
	feed(&stats, 0, 1, -60, 20);
	feed(&stats, 1, 0, -70, 20);
	feed(&stats, 1, 1, -60, 20);
	feed(&stats, 2, 0, -55, 20);
	feed(&stats, 2, 1, -70, 20);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 3);
	CHECK(d.support_pct == 66);
	CHECK(d.median_delta_db == -10);
	CHECK(d.winner == 2);
}

static void test_decide_support_too_low(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* ANT2 holds 30 of 70 weight, so ANT1 leads with 57% of the vote: it
	 * wins the count but misses the 60% majority, so nothing is adopted. */
	round_setup(&stats);
	feed(&stats, 0, 0, -70, 30);
	feed(&stats, 0, 1, -60, 30);
	feed(&stats, 1, 0, -55, 20);
	feed(&stats, 1, 1, -70, 20);
	feed(&stats, 2, 0, -55, 20);
	feed(&stats, 2, 1, -70, 20);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 3);
	CHECK(d.support_pct == 57);
	CHECK(d.winner == 0);
}

static void test_decide_loss_veto(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* ANT1 is 10 dB stronger but drops half its frames: no vote for it. */
	round_setup(&stats);
	feed(&stats, 0, 0, -60, 20);
	feed(&stats, 0, 1, -70, 20);
	for (int i = 0; i < 10; i++) {
		antenna_div_policy_note_loss(&stats, 0, 0);
	}
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 1);
	CHECK(d.winner == 0);
}

static void test_decide_keeps_incumbent_on_tie(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	round_setup(&stats);
	feed(&stats, 0, 0, -60, 20);
	feed(&stats, 0, 1, -70, 20);
	feed(&stats, 1, 0, -70, 20);
	feed(&stats, 1, 1, -60, 20);
	d = decide(&stats, 1);
	CHECK(d.valid_trackers == 2);
	CHECK(d.support_pct == 50);
	CHECK(d.winner == 0);
}
static void test_decide_even_median_rejects_mirrored_evidence(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* Two trackers: +3 dB with weight 60 votes ANT1, -25 dB with weight 20
	 * votes ANT2. ANT1 carries 75% of the vote, but the two middle deltas
	 * average -11 dB, so the signed median contradicts the count. */
	round_setup(&stats);
	feed(&stats, 0, 0, -70, 60);
	feed(&stats, 0, 1, -73, 60);
	feed(&stats, 1, 0, -90, 20);
	feed(&stats, 1, 1, -65, 20);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 2);
	CHECK(d.support_pct == 75);
	CHECK(d.median_delta_db == -11);
	CHECK(d.winner == 0);
}

static void test_decide_even_median_mirror(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* Mirrored evidence: ANT2 wins the count with 75%, but the median is
	 * +11 dB, so the switch must not move in either direction. */
	round_setup(&stats);
	feed(&stats, 0, 0, -73, 60);
	feed(&stats, 0, 1, -70, 60);
	feed(&stats, 1, 0, -65, 20);
	feed(&stats, 1, 1, -90, 20);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 2);
	CHECK(d.support_pct == 75);
	CHECK(d.median_delta_db == 11);
	CHECK(d.winner == 0);
}

static void test_decide_tie_never_switches_at_50pct_majority(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	round_setup(&stats);
	feed(&stats, 0, 0, -60, 20);
	feed(&stats, 0, 1, -70, 20);
	feed(&stats, 1, 0, -70, 20);
	feed(&stats, 1, 1, -60, 20);
	antenna_div_policy_decide(&stats, 1, 16, 3, 50, &d);
	CHECK(d.support_pct == 50);
	CHECK(d.winner == 0);
}

static void test_decide_silent_port_votes_for_the_live_one(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* ANT1 hears nothing at all while ANT2 gets a full dwell: vote ANT2. */
	round_setup(&stats);
	feed(&stats, 0, 1, -60, 40);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 1);
	CHECK(d.support_pct == 100);
	CHECK(d.median_delta_db == 0);
	CHECK(d.winner == 2);
}

static void test_decide_weak_port_below_minimum_is_one_sided(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* Ten frames on a shadowed port is below the minimum but still far less
	 * than the live port collected: treat it as one-sided evidence.
	 */
	round_setup(&stats);
	feed(&stats, 0, 0, -78, 10);
	feed(&stats, 0, 1, -60, 40);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 1);
	CHECK(d.winner == 2);
	CHECK(d.support_pct == 100);
}

static void test_decide_silent_port_mirror(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* Mirror image: a deaf ANT2 must move the vote to ANT1. */
	round_setup(&stats);
	feed(&stats, 0, 0, -60, 40);
	d = decide(&stats, 1);
	CHECK(d.valid_trackers == 1);
	CHECK(d.winner == 1);
}

static void test_decide_leak_on_silent_port_still_counts_as_silent(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* A dead port still leaks the odd packet; two frames are not evidence. */
	round_setup(&stats);
	feed(&stats, 0, 0, -80, 2);
	feed(&stats, 0, 1, -60, 40);
	d = decide(&stats, 0);
	CHECK(d.winner == 2);
	CHECK(d.support_pct == 100);
}

static void test_decide_split_silence_keeps_the_incumbent(void)
{
	struct antenna_div_stats stats;
	struct antenna_div_decision d;

	/* Each tracker is deaf on a different port: no majority, no switch. */
	round_setup(&stats);
	feed(&stats, 0, 1, -60, 40);
	feed(&stats, 1, 0, -60, 40);
	d = decide(&stats, 0);
	CHECK(d.valid_trackers == 2);
	CHECK(d.winner == 0);
}

int main(void)
{
	test_reset();
	test_pick();
	test_first_sample();
	test_ema_step();
	test_ema_converges();
	test_antennas_independent();
	test_saturation();
	test_invalid_input();
	test_losses();
	test_decide_switches();
	test_decide_hysteresis();
	test_decide_min_samples();
	test_decide_majority();
	test_decide_support_too_low();
	test_decide_loss_veto();
	test_decide_keeps_incumbent_on_tie();
	test_decide_even_median_rejects_mirrored_evidence();
	test_decide_even_median_mirror();
	test_decide_tie_never_switches_at_50pct_majority();
	test_decide_silent_port_votes_for_the_live_one();
	test_decide_weak_port_below_minimum_is_one_sided();
	test_decide_silent_port_mirror();
	test_decide_leak_on_silent_port_still_counts_as_silent();
	test_decide_split_silence_keeps_the_incumbent();
	test_mode_names();

	if (failures != 0) {
		printf("antenna_div policy: %d failure(s)\n", failures);
		return 1;
	}

	printf("antenna_div policy: all tests passed\n");
	return 0;
}
