/*
 * policy_sim.c -- drives the REAL src/connection/antenna_div_policy.c with a
 * synthetic ESB TDMA fleet.
 *
 * Model:
 *   - 10 trackers, each offering one 1 ms slot per 10 ms round (100 Hz),
 *     so the receiver sees 1000 accepted-frame slots per second
 *   - per tracker/per antenna fixed mean RSSI, 0..6 dB apart
 *   - log-normal shadowing, sigma = 2 dB
 *   - 1 % isolated losses plus random 3..12 frame bursts
 *   - antenna timeline advanced exactly like antenna_div.c does it:
 *     record on the current antenna, then WINDOW (2000 ms) or ALT (32 frames)
 *
 * Build/run: python tests/host/antenna_div/sim/run.py
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "antenna_div_policy.h"

#define FLEET 10
#define WINDOW_MS 2000u
#define ALT_PACKETS 32u
#define SIGMA_Q3 16.0 /* 2 dB of shadowing, in q3 units */
#define P_ISOLATED 0.01
#define P_BURST_START 0.001
#define NO_RESET 0xFFFFFFFFu
#define PI 3.14159265358979323846

static const uint8_t k_ids[FLEET] = {0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 14u, 15u};
static const double k_base_db[FLEET] = {-58.0, -62.0, -55.0, -60.0, -57.0,
					-63.0, -59.0, -56.0, -61.0, -54.0};
/* k_gain_db[tracker][ant], ant 0 = ANT1 */
static const double k_gain_db[FLEET][2] = {{0.0, 3.0}, {3.0, 0.0}, {0.0, 6.0},
					   {6.0, 0.0}, {0.0, 0.0}, {4.0, 0.0},
					   {0.0, 4.0}, {5.0, 0.0}, {0.0, 2.0},
					   {2.0, 0.0}};

struct tracker_truth {
	uint32_t accepted;
	uint32_t dropped;
	uint32_t gap_events;
	uint32_t lost_frames;
	uint32_t last_drop_ant;
	uint32_t drop_ant_mask;
	uint32_t gap_judged;
	uint32_t gap_mismatch;
	uint32_t gap_amb;
	unsigned int n_sample[2];
	double sum_true_q3[2];
};

static struct antenna_div_stats g_stats;
static double g_ref_q3[FLEET][2]; /* exact 1/8 EMA over the same samples */
static int g_ref_valid[FLEET][2];
static uint32_t g_rotations;
static uint32_t g_final_ant;

static int g_checks;
static int g_failures;
static int g_findings;

static void check_impl(int ok, const char *expr, int line)
{
	g_checks++;
	if (!ok) {
		g_failures++;
		printf("  FAIL policy_sim.c:%d: %s\n", line, expr);
	}
}

#define CHECK(expr) check_impl((expr) ? 1 : 0, #expr, __LINE__)

static void check_eq_impl(long got, long want, const char *what, int line)
{
	g_checks++;
	if (got != want) {
		g_failures++;
		printf("  FAIL policy_sim.c:%d: %s (got %ld, want %ld)\n", line, what, got,
		       want);
	}
}

#define CHECK_EQ(got, want, what) check_eq_impl((long)(got), (long)(want), what, __LINE__)

/* ------------------------------------------------------------------ */
/* deterministic noise                                                */
/* ------------------------------------------------------------------ */

static uint64_t g_rng;
static int g_spare_valid;
static double g_spare;

static uint32_t rng_u32(void)
{
	g_rng += 0x9E3779B97F4A7C15ull;

	uint64_t z = g_rng;

	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	z ^= z >> 31;

	return (uint32_t)(z >> 32);
}

static double rng_unit(void)
{
	return ((double)(rng_u32() >> 8) + 0.5) / 16777216.0;
}

static double rng_gauss(void)
{
	if (g_spare_valid) {
		g_spare_valid = 0;
		return g_spare;
	}

	double u = rng_unit();
	double v = rng_unit();
	double r = sqrt(-2.0 * log(u));

	g_spare = r * sin(2.0 * PI * v);
	g_spare_valid = 1;

	return r * cos(2.0 * PI * v);
}

static int round_i(double x)
{
	return (int)(x >= 0.0 ? x + 0.5 : x - 0.5);
}

/* ------------------------------------------------------------------ */
/* fleet                                                              */
/* ------------------------------------------------------------------ */

static void run_fleet(enum antenna_div_mode mode, uint32_t duration_ms, uint64_t seed,
		      uint32_t reset_at, struct tracker_truth truth[FLEET])
{
	uint32_t seq[FLEET];
	uint32_t last[FLEET];
	unsigned int have[FLEET];
	int burst[FLEET];
	uint32_t ant = 0u;
	uint32_t win_start = 0u;
	uint32_t pkt = 0u;
	uint32_t rot = 0u;
	uint32_t last_rot[FLEET];
	uint8_t last_ant[FLEET];

	memset(truth, 0, sizeof(struct tracker_truth) * FLEET);
	memset(seq, 0, sizeof(seq));
	memset(last, 0, sizeof(last));
	memset(have, 0, sizeof(have));
	memset(burst, 0, sizeof(burst));
	memset(last_rot, 0, sizeof(last_rot));
	memset(last_ant, 0, sizeof(last_ant));
	memset(g_ref_q3, 0, sizeof(g_ref_q3));
	memset(g_ref_valid, 0, sizeof(g_ref_valid));

	g_rng = seed;
	g_spare_valid = 0;
	antenna_div_policy_reset(&g_stats);

	for (uint32_t t = 0; t < duration_ms; t++) {
		if (t == reset_at) {
			antenna_div_policy_reset(&g_stats);
			memset(truth, 0, sizeof(struct tracker_truth) * FLEET);
			memset(seq, 0, sizeof(seq));
			memset(last, 0, sizeof(last));
			memset(have, 0, sizeof(have));
			memset(last_rot, 0, sizeof(last_rot));
			memset(last_ant, 0, sizeof(last_ant));
			memset(g_ref_q3, 0, sizeof(g_ref_q3));
			memset(g_ref_valid, 0, sizeof(g_ref_valid));
			ant = 0u;
			win_start = t;
			pkt = 0u;
			rot = 0u;
		}

		unsigned int ti = (unsigned int)(t % FLEET);
		uint32_t s = seq[ti]++;
		int drop;

		if (burst[ti] > 0) {
			burst[ti]--;
			drop = 1;
		} else if (rng_unit() < P_BURST_START) {
			burst[ti] = 3 + (int)(rng_u32() % 10u);
			drop = 1;
		} else {
			drop = rng_unit() < P_ISOLATED;
		}

		if (drop) {
			truth[ti].dropped++;
			truth[ti].last_drop_ant = ant;
			truth[ti].drop_ant_mask |= 1u << ant;
			continue;
		}

		int gap = have[ti] && s > last[ti] + 1u;
		uint32_t rot_at_last = last_rot[ti];
		uint8_t lost_ant = last_ant[ti];
		double mu = (k_base_db[ti] + k_gain_db[ti][ant]) * 8.0;
		double x = mu + SIGMA_Q3 * rng_gauss(); /* q3 */
		int rssi = round_i(x / 8.0);

		if (rssi < -128) {
			rssi = -128;
		}
		if (rssi > 127) {
			rssi = 127;
		}

		antenna_div_policy_note_rx(&g_stats, k_ids[ti], (uint8_t)ant, (int8_t)rssi);
		last_rot[ti] = rot;
		last_ant[ti] = (uint8_t)ant;
		truth[ti].accepted++;
		truth[ti].n_sample[ant]++;
		truth[ti].sum_true_q3[ant] += mu;

		if (!g_ref_valid[ti][ant]) {
			g_ref_q3[ti][ant] = (double)rssi * 8.0;
			g_ref_valid[ti][ant] = 1;
		} else {
			g_ref_q3[ti][ant] += ((double)rssi * 8.0 - g_ref_q3[ti][ant]) / 8.0;
		}

		if (gap) {
			uint32_t lost = s - last[ti] - 1u;

			truth[ti].gap_events++;
			truth[ti].lost_frames += lost;
			if (rot_at_last != rot) {
				/* the antenna rotated between the last accepted packet
				 * and this recovery packet: no port can own the loss
				 */
				truth[ti].gap_amb++;
				antenna_div_policy_note_loss_ambiguous(&g_stats, k_ids[ti]);
			} else {
				truth[ti].gap_judged++;
				if (truth[ti].last_drop_ant != lost_ant) {
					truth[ti].gap_mismatch++;
				}
				antenna_div_policy_note_loss(&g_stats, k_ids[ti], lost_ant);
			}
			truth[ti].drop_ant_mask = 0u;
		}

		truth[ti].drop_ant_mask = 0u;
		last[ti] = s;
		have[ti] = 1u;

		if (mode == ANTENNA_DIV_MODE_WINDOW) {
			if ((uint32_t)(t - win_start) >= WINDOW_MS) {
				win_start = t;
				rot++;
				ant ^= 1u;
			}
		} else if (mode == ANTENNA_DIV_MODE_ALT) {
			pkt++;
			if (pkt >= ALT_PACKETS) {
				pkt = 0u;
				rot++;
				ant ^= 1u;
			}
		}
	}

	g_rotations = rot;
	g_final_ant = ant;
}

static void report_fleet(const char *label, enum antenna_div_mode mode,
			 struct tracker_truth truth[FLEET])
{
	uint32_t accepted = 0u;
	uint32_t gaps = 0u;
	uint32_t lost = 0u;
	uint32_t judged = 0u;
	uint32_t mismatch = 0u;
	uint32_t amb = 0u;
	double worst = 0.0;
	double sum_err = 0.0;
	double sum_ref = 0.0;
	unsigned int n_err = 0u;

	printf("  trk ANT  n      ema      truth    err   loss\n");

	for (unsigned int i = 0; i < FLEET; i++) {
		const struct antenna_div_tracker *tr = &g_stats.tracker[k_ids[i]];

		accepted += truth[i].accepted;
		gaps += truth[i].gap_events;
		lost += truth[i].lost_frames;
		judged += truth[i].gap_judged;
		mismatch += truth[i].gap_mismatch;
		amb += truth[i].gap_amb;

		CHECK(tr->seen);
		CHECK_EQ((unsigned int)tr->samples[0] + (unsigned int)tr->samples[1],
			 truth[i].accepted, "samples == accepted frames");
		CHECK_EQ((unsigned int)tr->losses[0] + (unsigned int)tr->losses[1] +
			 (unsigned int)tr->losses_amb,
			 truth[i].gap_events, "losses + ambiguous == gap events");

		for (unsigned int a = 0u; a < 2u; a++) {
			if (truth[i].n_sample[a] == 0u) {
				continue;
			}

			double truth_db = truth[i].sum_true_q3[a] / (double)truth[i].n_sample[a] / 8.0;
			int16_t q3 = antenna_div_policy_ema_q3(tr, (uint8_t)a);
			double ema_db = (double)q3 / 8.0;
			double err = ema_db - truth_db;

			CHECK_EQ(tr->samples[a], truth[i].n_sample[a], "sample split per antenna");
			if (err < 0.0) {
				err = -err;
			}
			if (err > worst) {
				worst = err;
			}
			sum_err += (double)q3 / 8.0 - truth_db;
			sum_ref += (double)q3 / 8.0 - g_ref_q3[i][a] / 8.0;
			n_err++;

			printf("  %3u ANT%u %5u  %7.2f  %7.2f  %+5.2f  %3u\n",
			       (unsigned int)k_ids[i], a + 1u,
			       (unsigned int)tr->samples[a], ema_db, truth_db,
			       (double)q3 / 8.0 - truth_db, (unsigned int)tr->losses[a]);
		}
	}

	printf("  %s: frames=%u gaps=%u lost_frames=%u (%.1f per gap), rotations=%u\n",
	       label, (unsigned int)accepted, (unsigned int)gaps, (unsigned int)lost,
	       gaps != 0u ? (double)lost / (double)gaps : 0.0, (unsigned int)g_rotations);
	printf("  ema: max |err| %.2f dB, mean signed err %+.3f dB over %u measurements\n",
	       worst, n_err != 0u ? sum_err / (double)n_err : 0.0, n_err);
	printf("  ema vs an exact 1/8 EMA fed the same samples: mean %+.3f dB\n",
	       n_err != 0u ? sum_ref / (double)n_err : 0.0);
	printf("  gap attribution: judged=%u mismatched=%u ambiguous=%u\n",
	       (unsigned int)judged, (unsigned int)mismatch, (unsigned int)amb);

	CHECK(worst <= 2.0);

	if (mode == ANTENNA_DIV_MODE_WINDOW) {
		CHECK(mismatch * 20u <= judged); /* < 5 % */
		CHECK(g_rotations >= 58u && g_rotations <= 60u);
	} else {
		CHECK_EQ(g_rotations, accepted / ALT_PACKETS, "one ALT block per 32 frames");
		CHECK_EQ(mismatch, 0, "no unambiguous gap lost to the wrong antenna");
	}
}

/* ------------------------------------------------------------------ */
/* targeted policy tests                                              */
/* ------------------------------------------------------------------ */

static void test_pick(void)
{
	printf("\n[pick] mode/rotation table\n");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_OFF, 1u), 0, "OFF -> ANT1");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_LOCK_ANT1, 1u), 0, "LOCK_ANT1");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_LOCK_ANT2, 0u), 1, "LOCK_ANT2");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 0u), 0, "WINDOW rot 0");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 1u), 1, "WINDOW rot 1");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 2u), 0, "WINDOW rot 2");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_ALT, 0u), 0, "ALT rot 0");
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_ALT, 0xFFFFFFFFu), 1, "ALT rot max");

	/* every reset/set_mode restarts at rotation 0, so the first antenna is
	 * always ANT1 for WINDOW/ALT/OFF
	 */
	CHECK_EQ(antenna_div_policy_pick(ANTENNA_DIV_MODE_WINDOW, 0u), 0, "restart determinism");
}

static void test_ema_rule(void)
{
	struct antenna_div_stats s;
	const struct antenna_div_tracker *tr = &s.tracker[0];
	int16_t before;
	int16_t after;

	printf("\n[ema] step rule, positive side\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_rx(&s, 0u, 0u, -60); /* seed: -480 q3 */
	before = antenna_div_policy_ema_q3(tr, 0u);
	antenna_div_policy_note_rx(&s, 0u, 0u, -59); /* delta +8 */
	after = antenna_div_policy_ema_q3(tr, 0u);
	printf("  delta=+8: %d -> %d (step %+d)\n", before, after, after - before);
	CHECK_EQ(after - before, 1, "positive delta +8 rounds to +1");

	printf("\n[ema] step rule, negative side\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_rx(&s, 0u, 0u, -60);
	before = antenna_div_policy_ema_q3(tr, 0u);
	antenna_div_policy_note_rx(&s, 0u, 0u, -61); /* delta -8 */
	after = antenna_div_policy_ema_q3(tr, 0u);
	printf("  delta=-8: %d -> %d (step %+d)\n", before, after, after - before);
	CHECK_EQ(after - before, -1, "negative delta -8 rounds to -1");

	printf("\n[ema] steady state with a constant input approached from below\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_rx(&s, 0u, 0u, -62); /* seed low */
	for (unsigned int i = 0; i < 200u; i++) {
		antenna_div_policy_note_rx(&s, 0u, 0u, -60);
	}
	after = antenna_div_policy_ema_q3(tr, 0u);
	printf("  constant -60.0 dBm settles at %d q3 = %.3f dBm (inherent 3 q3 deadband)\n",
	       after, (double)after / 8.0);
	CHECK_EQ(after, -483, "1/8 EMA deadband is at most 3 q3");

	printf("\n[ema] steady state with a constant input approached from above\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_rx(&s, 0u, 0u, -58);
	for (unsigned int i = 0; i < 200u; i++) {
		antenna_div_policy_note_rx(&s, 0u, 0u, -60);
	}
	after = antenna_div_policy_ema_q3(tr, 0u);
	printf("  constant -60.0 dBm settles at %d q3 = %.3f dBm (mirror deadband)\n",
	       after, (double)after / 8.0);
	CHECK(after >= -483 && after <= -477);
}

static void test_saturation(void)
{
	struct antenna_div_stats s;

	printf("\n[saturation] uint32 sample/loss counters stay clamped\n");
	antenna_div_policy_reset(&s);

	/* Seed at the ceiling instead of counting to it: a 32-bit counter is
	 * reached only after ~11 minutes of traffic, which the window logic
	 * relies on, so the clamp itself is what needs a unit test. */
	s.tracker[1].samples[0] = UINT32_MAX;
	s.tracker[1].seen = true;
	antenna_div_policy_note_rx(&s, 1u, 0u, -60);
	CHECK_EQ(s.tracker[1].samples[0], UINT32_MAX, "samples clamp at UINT32_MAX");
	CHECK_EQ(s.tracker[1].samples[1], 0, "other antenna untouched");
	CHECK_EQ(s.tracker[1].round_samples[0], 1, "round sample still counted");

	s.tracker[1].losses[1] = UINT32_MAX;
	antenna_div_policy_note_loss(&s, 1u, 1u);
	CHECK_EQ(s.tracker[1].losses[1], UINT32_MAX, "losses clamp at UINT32_MAX");
	CHECK_EQ(s.tracker[1].losses[0], 0, "loss on the other antenna untouched");

	antenna_div_policy_reset(&s);
	CHECK_EQ(s.tracker[1].samples[0], 0, "reset clears the counters");
	CHECK_EQ(s.tracker[1].losses[1], 0, "reset clears the losses");
}

static void test_invalid(void)
{
	struct antenna_div_stats s;
	struct antenna_div_stats before;

	printf("\n[invalid] ids, antenna indexes and NULL\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_rx(&s, 3u, 0u, -60);
	memcpy(&before, &s, sizeof(before));

	antenna_div_policy_note_rx(&s, ANTENNA_DIV_TRACKERS, 0u, -40);
	antenna_div_policy_note_rx(&s, 255u, 0u, -40);
	antenna_div_policy_note_rx(&s, 3u, ANTENNA_DIV_ANT_COUNT, -40);
	antenna_div_policy_note_rx(&s, 3u, 2u, -40);
	antenna_div_policy_note_loss_ambiguous(&s, ANTENNA_DIV_TRACKERS);
	antenna_div_policy_note_loss_ambiguous(&s, 255u);
	CHECK(memcmp(&before, &s, sizeof(before)) == 0);

	antenna_div_policy_note_rx(&s, 3u, 1u, -60);
	CHECK_EQ(s.tracker[3].samples[1], 1, "the valid antenna index still works");

	antenna_div_policy_note_rx(NULL, 0u, 0u, -60);
	antenna_div_policy_note_loss(NULL, 0u, 0u);
	antenna_div_policy_reset(NULL);
	CHECK_EQ(antenna_div_policy_ema_q3(NULL, 0u), 0, "NULL tracker -> 0");
	CHECK_EQ(antenna_div_policy_ema_q3(&s.tracker[0], 2u), 0, "bad antenna -> 0");
	CHECK(strcmp(antenna_div_mode_name((enum antenna_div_mode)99), "unknown") == 0);

	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_OFF), "off") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_WINDOW), "window") == 0);
	CHECK(strcmp(antenna_div_mode_name(ANTENNA_DIV_MODE_ALT), "alt") == 0);
}

static void test_loss_granularity(void)
{
	struct antenna_div_stats s;

	printf("\n[loss] one gap marker per burst, not per lost frame\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_loss(&s, 0u, 0u);
	CHECK_EQ(s.tracker[0].losses[0], 1, "one call = one loss");
	CHECK_EQ(s.tracker[0].seen, false, "note_loss does not mark the tracker as seen");
	CHECK_EQ(s.tracker[0].samples[0], 0, "note_loss does not add a sample");
	CHECK_EQ(s.tracker[0].active_ant, 0, "note_loss leaves active_ant alone");

	antenna_div_policy_note_loss_ambiguous(&s, 0u);
	CHECK_EQ(s.tracker[0].losses_amb, 1, "note_loss_ambiguous bumps its own counter");
	CHECK_EQ(s.tracker[0].losses[0], 1, "attributed losses untouched");

	antenna_div_policy_note_rx(&s, 0u, 1u, -60);
	CHECK_EQ(s.tracker[0].active_ant, 1, "note_rx updates active_ant");
	CHECK_EQ(antenna_div_policy_last_ant(&s, 0u), 1, "last_ant reads active_ant");
	CHECK_EQ(antenna_div_policy_last_ant(NULL, 0u), 0, "last_ant(NULL) -> 0");
	CHECK_EQ(antenna_div_policy_last_ant(&s, ANTENNA_DIV_TRACKERS), 0,
		 "last_ant(bad id) -> 0");
}

static void test_reset_midrun(void)
{
	struct tracker_truth truth[FLEET];

	printf("\n[reset] statistics restart cleanly mid-run\n");
	run_fleet(ANTENNA_DIV_MODE_WINDOW, 60000u, 0xABCDEF01ull, 59000u, truth);

	CHECK_EQ(g_rotations, 0, "no window rotation in the second after the reset");

	for (unsigned int i = 0; i < FLEET; i++) {
		const struct antenna_div_tracker *tr = &g_stats.tracker[k_ids[i]];
		unsigned int total = (unsigned int)tr->samples[0] + (unsigned int)tr->samples[1];

		CHECK(truth[i].accepted > 0u);
		CHECK_EQ(total, truth[i].accepted, "post-reset sample count");
		CHECK(total < 200u);
	}

	CHECK(g_stats.tracker[k_ids[0]].seen);
}

static void test_view_semantics(void)
{
	struct antenna_div_stats s;

	printf("\n[view] an antenna with no samples reads as 0 q3\n");
	antenna_div_policy_reset(&s);
	antenna_div_policy_note_rx(&s, 0u, 0u, -60);
	CHECK_EQ(antenna_div_policy_ema_q3(&s.tracker[0], 1u), 0, "unseen antenna returns 0");
	printf("  (this is the policy contract; antenna_div.c turns it into n/a)\n");
}

int main(void)
{
	struct tracker_truth truth[FLEET];

	printf("antenna_div policy simulator (real src/connection/antenna_div_policy.c)\n");
	printf("fleet: %d trackers, 100 Hz, 1 ms TDMA slot, sigma=2.0 dB, 1%% isolated "
	       "loss, bursts 3..12\n",
	       FLEET);

	test_pick();
	test_ema_rule();
	test_saturation();
	test_invalid();
	test_loss_granularity();
	test_view_semantics();

	printf("\n[fleet] 120 s, WINDOW mode (2000 ms)\n");
	run_fleet(ANTENNA_DIV_MODE_WINDOW, 120000u, 0x1234567890ABCDEFull, NO_RESET, truth);
	report_fleet("WINDOW 120s", ANTENNA_DIV_MODE_WINDOW, truth);

	printf("\n[fleet] 120 s, ALT mode (32 frames)\n");
	run_fleet(ANTENNA_DIV_MODE_ALT, 120000u, 0x0FEDCBA987654321ull, NO_RESET, truth);
	report_fleet("ALT 120s", ANTENNA_DIV_MODE_ALT, truth);

	test_reset_midrun();

	printf("\nSUMMARY checks=%d failures=%d findings=%d\n", g_checks, g_failures,
	       g_findings);

	return g_failures == 0 ? 0 : 1;
}
