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
	stats.tracker[0].samples[0] = UINT16_MAX;
	stats.tracker[0].losses[0] = UINT16_MAX;
	stats.tracker[0].seen = true;
	antenna_div_policy_note_rx(&stats, 0, 0, -50);
	antenna_div_policy_note_loss(&stats, 0, 0);
	CHECK(stats.tracker[0].samples[0] == UINT16_MAX);
	CHECK(stats.tracker[0].losses[0] == UINT16_MAX);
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
	CHECK(antenna_div_mode_name((enum antenna_div_mode)99) != NULL);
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
	test_mode_names();

	if (failures != 0) {
		printf("antenna_div policy: %d failure(s)\n", failures);
		return 1;
	}

	printf("antenna_div policy: all tests passed\n");
	return 0;
}
