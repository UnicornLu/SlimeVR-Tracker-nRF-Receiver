/*
 * hw_sim.c -- host simulator for the real src/connection/antenna_div.c.
 *
 * The real module is #included (not copied) so the scenarios can inspect the
 * file scope state it keeps (ant_stats, rotation, window_start_ms,
 * packet_count) and the ANT_SEL level actually driven through the stub GPIO.
 * Every module call goes through hw_note(), which also checks per packet:
 *   - exactly one sample counter was bumped,
 *   - it was bumped on the antenna the pin really drives,
 *   - the loss counter only moves for a gap packet.
 *
 * Build/run: python tests/host/antenna_div/sim/run.py
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stub/stub_state.h"

#include "../../../../src/connection/antenna_div.c"

#define WINDOW_MS ((uint32_t)CONFIG_ANT_DIV_WINDOW_MS)
#define ALT_PACKETS ((uint32_t)CONFIG_ANT_DIV_ALT_PACKETS)
#define PI 3.14159265358979323846

static int g_checks;
static int g_failures;
static int g_findings;

static void check_impl(int ok, const char *expr, int line)
{
	g_checks++;
	if (!ok) {
		g_failures++;
		printf("  FAIL hw_sim.c:%d: %s\n", line, expr);
	}
}

#define CHECK(expr) check_impl((expr) ? 1 : 0, #expr, __LINE__)

static void check_eq_impl(long got, long want, const char *what, int line)
{
	g_checks++;
	if (got != want) {
		g_failures++;
		printf("  FAIL hw_sim.c:%d: %s (got %ld, want %ld)\n", line, what, got, want);
	}
}

#define CHECK_EQ(got, want, what) check_eq_impl((long)(got), (long)(want), what, __LINE__)

struct module_snapshot {
	enum antenna_div_mode mode;
	uint32_t rotation;
	uint32_t window_start_ms;
	uint32_t packet_count;
	uint8_t current_ant;
	int gpio_ready;
	int pin_value;
};

static struct module_snapshot snapshot(void)
{
	struct module_snapshot s;

	s.mode = ant_mode;
	s.rotation = rotation;
	s.window_start_ms = window_start_ms;
	s.packet_count = packet_count;
	s.current_ant = current_ant;
	s.gpio_ready = gpio_ready ? 1 : 0;
	s.pin_value = antdiv_stub.pin_value;

	return s;
}

static int snapshot_equal(const struct module_snapshot *a, const struct module_snapshot *b)
{
	return a->mode == b->mode && a->rotation == b->rotation &&
	       a->window_start_ms == b->window_start_ms &&
	       a->packet_count == b->packet_count &&
	       a->current_ant == b->current_ant &&
	       a->gpio_ready == b->gpio_ready && a->pin_value == b->pin_value;
}

static unsigned long g_misattributed;
static unsigned long g_bad_sample_delta;
static unsigned long g_bad_loss_delta;
static unsigned long g_packets;

static void hw_note(uint8_t id, int8_t rssi, bool gap)
{
	uint16_t s0 = 0;
	uint16_t s1 = 0;
	uint16_t l0 = 0;
	uint16_t l1 = 0;
	uint16_t la = 0;
	uint8_t expected = 0;
	int phys = -1;

	if (id < ANTENNA_DIV_TRACKERS) {
		s0 = ant_stats.tracker[id].samples[0];
		s1 = ant_stats.tracker[id].samples[1];
		l0 = ant_stats.tracker[id].losses[0];
		l1 = ant_stats.tracker[id].losses[1];
		la = ant_stats.tracker[id].losses_amb;
		expected = current_ant;
		phys = antdiv_stub.pin_value;
	}

	antenna_div_note_packet(id, rssi, gap);
	g_packets++;

	if (id >= ANTENNA_DIV_TRACKERS) {
		return;
	}

	unsigned int d0 = (unsigned int)(uint16_t)(ant_stats.tracker[id].samples[0] - s0);
	unsigned int d1 = (unsigned int)(uint16_t)(ant_stats.tracker[id].samples[1] - s1);
	unsigned int e0 = (unsigned int)(uint16_t)(ant_stats.tracker[id].losses[0] - l0);
	unsigned int e1 = (unsigned int)(uint16_t)(ant_stats.tracker[id].losses[1] - l1);
	unsigned int ea = (unsigned int)(uint16_t)(ant_stats.tracker[id].losses_amb - la);

	if (d0 + d1 != 1u) {
		g_bad_sample_delta++;
		return;
	}
	if (e0 + e1 + ea != (gap ? 1u : 0u)) {
		g_bad_loss_delta++;
	}

	unsigned int got = (d0 != 0u) ? 0u : 1u;

	if (got != (unsigned int)expected) {
		g_bad_sample_delta++;
	}
	if (phys >= 0 && (int)got != phys) {
		g_misattributed++;
	}
}

static void begin(enum antenna_div_mode mode, uint32_t now)
{
	antdiv_stub.now_ms = now;
	antenna_div_set_mode(mode);
	antenna_div_reset_stats();
	antdiv_stub.set_calls = 0;
	antdiv_stub.log_len = 0;
	antdiv_stub.log[0] = '\0';
}

static int count_substr(const char *hay, const char *needle)
{
	int n = 0;
	const char *p = hay;
	size_t len = strlen(needle);

	while ((p = strstr(p, needle)) != NULL) {
		n++;
		p += len;
	}

	return n;
}

static void test_init(void)
{
	printf("\n[init] SYS_INIT runs as a constructor before main()\n");

	CHECK(antenna_div_available());
	CHECK_EQ(strcmp(antenna_div_unavailable_reason(), "ready"), 0, "reason");
	CHECK_EQ(antenna_div_get_mode(), ANTENNA_DIV_MODE_WINDOW, "default mode");
	CHECK_EQ(antenna_div_current_antenna(), 0, "initial antenna (rotation 0 -> ANT1)");
	CHECK_EQ(antdiv_stub.ready_calls, 1, "gpio_is_ready_dt calls");
	CHECK_EQ(antdiv_stub.configure_calls, 1, "gpio_pin_configure_dt calls");
	CHECK_EQ(antdiv_stub.configured, 1, "configure succeeded");
	CHECK_EQ(antdiv_stub.set_calls, 1, "init drives ANT_SEL once");
	CHECK_EQ(antdiv_stub.pin_value, 0, "initial ANT_SEL level");
	CHECK_EQ(window_start_ms, 0, "window_start seeded from k_uptime_get_32");
}

static void test_window_timing(void)
{
	printf("\n[window] %u ms window, single rotation per expiry\n", (unsigned int)WINDOW_MS);
	begin(ANTENNA_DIV_MODE_WINDOW, 1000u);

	antdiv_stub.now_ms = 1000u + WINDOW_MS - 1u;
	hw_note(0, -60, false);
	CHECK_EQ(rotation, 0, "no rotation 1 ms before the window");
	CHECK_EQ(current_ant, 0, "antenna unchanged");

	antdiv_stub.now_ms = 1000u + WINDOW_MS;
	hw_note(0, -60, false);
	CHECK_EQ(rotation, 1, "rotation exactly at the window edge");
	CHECK_EQ(current_ant, 1, "switched to ANT2");
	CHECK_EQ(antdiv_stub.pin_value, 1, "ANT_SEL driven high");
	CHECK_EQ(window_start_ms, 1000u + WINDOW_MS, "window_start restarted");

	/* note_packet already restarted the window, so service() right after is a no-op */
	struct module_snapshot a = snapshot();
	antenna_div_service();
	struct module_snapshot b = snapshot();
	CHECK(snapshot_equal(&a, &b));
	CHECK_EQ(antdiv_stub.set_calls, 1, "no extra GPIO write from service()");

	/* service() rotates on its own after a silent window */
	antdiv_stub.now_ms = 1000u + 2u * WINDOW_MS;
	antenna_div_service();
	CHECK_EQ(rotation, 2, "service() rotates after a silent window");
	CHECK_EQ(current_ant, 0, "service() switched back to ANT1");
	CHECK_EQ(window_start_ms, 1000u + 2u * WINDOW_MS, "service() restarted the window");
	CHECK_EQ(antdiv_stub.set_calls, 2, "one GPIO write per rotation");

	hw_note(0, -60, false);
	CHECK_EQ(rotation, 2, "packet right after service() does not double-flip");

	/* a long stall must not produce a rotation storm */
	antdiv_stub.now_ms = 1000u + 2u * WINDOW_MS + 10000u;
	hw_note(0, -60, false);
	CHECK_EQ(rotation, 3, "a 10 s stall rotates only once");
	CHECK_EQ(window_start_ms, antdiv_stub.now_ms, "window restarts at the packet time");
	CHECK_EQ(antdiv_stub.set_calls, 3, "one GPIO write for the stall");

	/* a packet that both closes the window and carries a gap marker:
	 * note_packet records before it rotates, so the sample and the loss stay
	 * on the antenna that was selected when the frame arrived
	 */
	uint8_t ant_before = current_ant;
	uint32_t rot_before = rotation;

	/* give tracker 3 a history on the current antenna first: a gap on the
	 * very first packet is ambiguous by design and cannot be attributed
	 */
	antdiv_stub.now_ms = window_start_ms + 1u;
	hw_note(3, -70, false);
	CHECK_EQ(rotation, rot_before, "history packet does not move the window");

	antdiv_stub.now_ms = window_start_ms + WINDOW_MS;
	hw_note(3, -70, true);
	CHECK_EQ(rotation, rot_before + 1u, "the gap packet still closes the window");
	CHECK_EQ(ant_stats.tracker[3].losses[ant_before], 1,
		 "loss recorded on the pre-flip antenna");
	CHECK_EQ(ant_stats.tracker[3].samples[ant_before], 2, "both samples pre-flip");
}

static void test_window_print_status(void)
{
	printf("\n[window] print_status() rotates through service() first\n");
	begin(ANTENNA_DIV_MODE_WINDOW, 0u);

	antdiv_stub.now_ms = WINDOW_MS - 1u;
	hw_note(0, -60, false);
	CHECK_EQ(rotation, 0, "no rotation before the edge");

	antdiv_stub.now_ms = WINDOW_MS;
	antenna_div_print_status();
	CHECK_EQ(rotation, 1, "status rotated once");

	hw_note(0, -60, false);
	CHECK_EQ(rotation, 1, "following packet does not rotate again");
	CHECK_EQ(antdiv_stub.set_calls, 1, "single GPIO write");
}

static void test_window_wrap(void)
{
	const uint32_t start = 0xFFFFF800u; /* 2048 ms before the 49.7 day wrap */

	printf("\n[window] k_uptime_get_32 wrap at %u\n", (unsigned int)start);
	begin(ANTENNA_DIV_MODE_WINDOW, start);

	for (uint32_t dt = 0; dt <= 5000u; dt++) {
		antdiv_stub.now_ms = start + dt; /* wraps inside the loop */
		hw_note(0, -60, false);
	}

	CHECK_EQ(rotation, 2, "two rotations in 5 s across the wrap");
	CHECK_EQ(antdiv_stub.set_calls, 2, "two GPIO writes, no rotation storm");
	CHECK_EQ(current_ant, 0, "back on ANT1 after two flips");
	CHECK_EQ(window_start_ms, start + 4000u, "window_start follows the wrap");
}

static void test_alt(void)
{
	printf("\n[alt] %u accepted frames per block, time ignored\n", (unsigned int)ALT_PACKETS);
	begin(ANTENNA_DIV_MODE_ALT, 0u);

	for (unsigned int i = 0; i + 1u < ALT_PACKETS; i++) {
		antdiv_stub.now_ms = 100u + i * 10u;
		hw_note(0, -60, false);
	}
	CHECK_EQ(rotation, 0, "one frame short of the block, no rotation");
	CHECK_EQ(packet_count, ALT_PACKETS - 1u, "packet_count counts accepted frames");

	antdiv_stub.now_ms = 70000u; /* 70 s: ALT must not look at time at all */
	hw_note(0, -60, true);       /* the last frame of the block is a gap packet */
	CHECK_EQ(rotation, 1, "32nd frame rotates");
	CHECK_EQ(packet_count, 0, "counter reset");
	CHECK_EQ(current_ant, 1, "ANT2 after the block");
	CHECK_EQ(ant_stats.tracker[0].samples[0], ALT_PACKETS, "all 32 frames on ANT1");
	CHECK_EQ(ant_stats.tracker[0].losses[0], 1, "gap loss recorded on ANT1");
	CHECK_EQ(window_start_ms, 0, "ALT ignores the window timer");

	for (unsigned int i = 0; i < ALT_PACKETS; i++) {
		antdiv_stub.now_ms += 1u;
		hw_note(0, -60, false);
	}
	CHECK_EQ(rotation, 2, "second block rotates back");
	CHECK_EQ(current_ant, 0, "ANT1 after two blocks");
	CHECK_EQ(ant_stats.tracker[0].samples[1], ALT_PACKETS, "second block on ANT2");

	antdiv_stub.now_ms += 100u * WINDOW_MS;
	antenna_div_service();
	CHECK_EQ(rotation, 2, "service() is a no-op outside WINDOW mode");
	CHECK_EQ(antdiv_stub.set_calls, 2, "no GPIO write from service() in ALT");
}

static void test_alt_gap_attribution(void)
{
	printf("\n[alt] a gap straddling a block boundary is ambiguous, never miscredited\n");
	begin(ANTENNA_DIV_MODE_ALT, 0u);

	antdiv_stub.now_ms = 0u;
	hw_note(7, -60, false); /* tracker 7 heard on ANT1, frame 1 */

	/* 31 frames from another tracker fill the block and rotate to ANT2 */
	for (unsigned int i = 0; i < ALT_PACKETS - 1u; i++) {
		antdiv_stub.now_ms += 1u;
		hw_note(8, -60, false);
	}
	CHECK_EQ(current_ant, 1, "block boundary moved the antenna to ANT2");

	/* tracker 7 lost one frame somewhere around the swap: the recovery
	 * packet sees that rotation changed since tracker 7's last packet, so
	 * the module must not guess which port owned the loss.
	 */
	antdiv_stub.now_ms += 1u;
	hw_note(7, -60, true);

	CHECK_EQ(ant_stats.tracker[7].samples[0], 1, "pre-boundary packet on ANT1");
	CHECK_EQ(ant_stats.tracker[7].samples[1], 1, "recovery packet on ANT2");
	CHECK_EQ(ant_stats.tracker[7].losses[0], 0, "loss not credited to ANT1");
	CHECK_EQ(ant_stats.tracker[7].losses[1], 0, "loss not credited to ANT2");
	CHECK_EQ(ant_stats.tracker[7].losses_amb, 1, "loss parked in the ambiguous bucket");
	printf("  verified OK: rotation changed across the gap, so no port can own the loss\n");
}

static void test_modes(void)
{
	printf("\n[mode] locks, off and invalid modes\n");
	begin(ANTENNA_DIV_MODE_WINDOW, 0u);
	antdiv_stub.now_ms = WINDOW_MS;
	hw_note(0, -60, false);
	CHECK_EQ(rotation, 1, "WINDOW rotated once");
	CHECK_EQ(current_ant, 1, "on ANT2 before the mode change");

	antdiv_stub.now_ms = 100000u;
	antenna_div_set_mode(ANTENNA_DIV_MODE_LOCK_ANT1);
	CHECK_EQ(rotation, 0, "lock restarts rotation");
	CHECK_EQ(current_ant, 0, "LOCK_ANT1 selects ANT1");
	CHECK_EQ(antdiv_stub.pin_value, 0, "ANT_SEL low");

	uint32_t rot = rotation;
	for (int i = 0; i < 100; i++) {
		antdiv_stub.now_ms += 1000u;
		hw_note(0, -60, false);
	}
	CHECK_EQ(rotation, rot, "100 s in LOCK_ANT1, no rotation");
	CHECK_EQ(current_ant, 0, "still ANT1");

	antenna_div_set_mode(ANTENNA_DIV_MODE_LOCK_ANT2);
	CHECK_EQ(current_ant, 1, "LOCK_ANT2 selects ANT2");
	CHECK_EQ(antdiv_stub.pin_value, 1, "ANT_SEL high");

	for (int i = 0; i < 100; i++) {
		antdiv_stub.now_ms += 1000u;
		hw_note(0, -60, false);
	}
	CHECK_EQ(current_ant, 1, "100 s in LOCK_ANT2, still ANT2");

	antenna_div_set_mode(ANTENNA_DIV_MODE_OFF);
	CHECK_EQ(current_ant, 0, "OFF selects ANT1");
	CHECK_EQ(antdiv_stub.pin_value, 0, "ANT_SEL low in OFF");
	CHECK_EQ(antenna_div_get_mode(), ANTENNA_DIV_MODE_OFF, "mode reported");

	unsigned int off_samples = (unsigned int)ant_stats.tracker[3].samples[0] +
				   (unsigned int)ant_stats.tracker[3].samples[1];

	antdiv_stub.now_ms += 10u * WINDOW_MS;
	antenna_div_note_packet(3u, -60, false);
	CHECK_EQ((unsigned int)ant_stats.tracker[3].samples[0] +
			 (unsigned int)ant_stats.tracker[3].samples[1],
		 off_samples, "OFF stops collecting (antenna_div.c:152)");
	CHECK_EQ(rotation, 0, "OFF never rotates");

	unsigned int samples = (unsigned int)ant_stats.tracker[0].samples[0] +
			       (unsigned int)ant_stats.tracker[0].samples[1];
	CHECK(samples > 0u);

	struct module_snapshot before = snapshot();
	int sets = antdiv_stub.set_calls;
	antenna_div_set_mode((enum antenna_div_mode)42);
	struct module_snapshot after = snapshot();
	CHECK(snapshot_equal(&before, &after));
	CHECK_EQ(antdiv_stub.set_calls, sets, "invalid mode writes no GPIO");
	CHECK_EQ(antenna_div_get_mode(), ANTENNA_DIV_MODE_OFF, "invalid mode keeps the mode");
	CHECK_EQ((unsigned int)ant_stats.tracker[0].samples[0] +
			 (unsigned int)ant_stats.tracker[0].samples[1],
		 samples, "mode changes keep the statistics");
}

static void test_reset(void)
{
	printf("\n[reset] restart is idempotent and keeps the mode\n");
	begin(ANTENNA_DIV_MODE_WINDOW, 0u);

	antdiv_stub.now_ms = WINDOW_MS;
	hw_note(5, -60, false);
	CHECK_EQ(rotation, 1, "rotated once");

	antdiv_stub.now_ms = 9000u;
	antenna_div_reset_stats();
	CHECK_EQ(rotation, 0, "rotation reset");
	CHECK_EQ(current_ant, 0, "antenna back to ANT1");
	CHECK_EQ(antdiv_stub.pin_value, 0, "ANT_SEL low");
	CHECK_EQ(window_start_ms, 9000u, "window restarted");
	CHECK_EQ(packet_count, 0, "packet counter cleared");
	CHECK_EQ(ant_stats.tracker[5].seen, false, "seen flag cleared");
	CHECK_EQ(ant_stats.tracker[5].samples[0] + ant_stats.tracker[5].samples[1], 0, "samples cleared");
	CHECK_EQ(ant_stats.tracker[5].losses[0] + ant_stats.tracker[5].losses[1], 0, "losses cleared");
	CHECK_EQ(antdiv_stub.set_calls, 2, "rotation write + reset write");

	struct module_snapshot a = snapshot();
	antenna_div_reset_stats(); /* second reset, same millisecond */
	struct module_snapshot b = snapshot();
	CHECK(snapshot_equal(&a, &b));
	CHECK_EQ(antdiv_stub.set_calls, 3, "second reset rewrites the same level");
	CHECK_EQ(antdiv_stub.pin_value, 0, "level unchanged");

	antdiv_stub.now_ms = 9000u + WINDOW_MS - 1u;
	hw_note(5, -60, false);
	CHECK_EQ(rotation, 0, "no rotation before the restarted window");
	antdiv_stub.now_ms = 9000u + WINDOW_MS;
	hw_note(5, -60, false);
	CHECK_EQ(rotation, 1, "rotation at the restarted window edge");
}

static void test_invalid_ids(void)
{
	printf("\n[invalid] tracker id >= %u is rejected by the policy\n",
	       (unsigned int)ANTENNA_DIV_TRACKERS);
	begin(ANTENNA_DIV_MODE_WINDOW, 0u);

	struct antenna_div_stats before;
	unsigned int rot = rotation;

	memcpy(&before, &ant_stats, sizeof(before));
	antenna_div_note_packet(ANTENNA_DIV_TRACKERS, -50, false);
	antenna_div_note_packet(255u, -50, true);
	CHECK(memcmp(&before, &ant_stats, sizeof(before)) == 0);
	CHECK_EQ(rotation, rot, "invalid id does not disturb the antenna state");

	antenna_div_policy_note_rx(&ant_stats, 0u, ANTENNA_DIV_ANT_COUNT, -50);
	antenna_div_policy_note_loss(&ant_stats, 0u, ANTENNA_DIV_ANT_COUNT);
	antenna_div_policy_note_loss_ambiguous(&ant_stats, ANTENNA_DIV_TRACKERS);
	antenna_div_policy_note_loss_ambiguous(NULL, 0u);
	CHECK(memcmp(&before, &ant_stats, sizeof(before)) == 0);

	/* documented behaviour: rotation is packet driven, not sample driven */
	antdiv_stub.now_ms = WINDOW_MS;
	antenna_div_note_packet(ANTENNA_DIV_TRACKERS, -50, false);
	CHECK_EQ(rotation, 1, "an invalid-id packet still advances the window");
	printf("  note: rotation follows accepted ESB frames, id validation happens in the policy\n");
}

static void test_gpio_set_failure(void)
{
	printf("\n[gpio] gpio_pin_set_dt() failure latches the module off\n");
	begin(ANTENNA_DIV_MODE_LOCK_ANT1, 0u);
	CHECK_EQ(antdiv_stub.pin_value, 0, "ANT1 selected");

	antdiv_stub.set_ret = -5;
	antenna_div_set_mode(ANTENNA_DIV_MODE_LOCK_ANT2);
	CHECK_EQ(antenna_div_current_antenna(), 0,
		 "software keeps the level the pin still drives");
	CHECK_EQ(antdiv_stub.pin_value, 0, "hardware still on ANT1");
	CHECK_EQ(antenna_div_available(), 0, "module reports itself unavailable");
	CHECK(strstr(antenna_div_unavailable_reason(), "write failed") != NULL);

	/* the latch survives later packets: nothing lands on a phantom antenna */
	antdiv_stub.now_ms += 1000u;
	antenna_div_note_packet(0u, -60, false);
	CHECK_EQ((unsigned int)ant_stats.tracker[0].samples[0] +
			 (unsigned int)ant_stats.tracker[0].samples[1],
		 0u, "no samples while latched");

	/* a reboot re-runs antenna_div_init(); simulate that by clearing the latch */
	antdiv_stub.set_ret = 0;
	gpio_ready = true;
	unavailable_reason = NULL;
	antenna_div_reset_stats();
	CHECK_EQ(antdiv_stub.pin_value, 1, "re-init restores the level the mode asks for");
	CHECK_EQ(antenna_div_current_antenna(), 1, "LOCK_ANT2 is selected again");
}

static void test_status_empty_antenna(void)
{
	printf("\n[status] tracker heard on one antenna only\n");
	begin(ANTENNA_DIV_MODE_LOCK_ANT1, 0u);

	antdiv_stub.now_ms = 10u;
	hw_note(0, -60, false);

	antdiv_stub.log_len = 0;
	antdiv_stub.log[0] = '\0';
	antenna_div_print_status();
	printf("%s", antdiv_stub.log);

	CHECK(strstr(antdiv_stub.log, "trk") != NULL);
	CHECK(strstr(antdiv_stub.log, "n/a") != NULL);
	CHECK_EQ(count_substr(antdiv_stub.log, "-60.0"), 1, "only the ANT1 column");
}

static void test_status_delta_sign(void)
{
	printf("\n[status] delta sign when |d| < 1 dB\n");
	begin(ANTENNA_DIV_MODE_LOCK_ANT1, 0u);

	/* seed ANT1 high, then pull it to -60 dBm: the 1/8 EMA parks at -483 q3
	 * (inherent 3 q3 deadband), i.e. 0.375 dB below ANT2's -60.0 dBm.
	 */
	antenna_div_policy_note_rx(&ant_stats, 1u, 0u, -62);
	for (int i = 0; i < 50; i++) {
		antenna_div_policy_note_rx(&ant_stats, 1u, 0u, -60);
	}
	antenna_div_policy_note_rx(&ant_stats, 1u, 1u, -60);

	CHECK_EQ(antenna_div_policy_ema_q3(&ant_stats.tracker[1], 0u), -483, "ANT1 EMA");
	CHECK_EQ(antenna_div_policy_ema_q3(&ant_stats.tracker[1], 1u), -480, "ANT2 EMA");

	antdiv_stub.log_len = 0;
	antdiv_stub.log[0] = '\0';
	antenna_div_print_status();
	printf("%s", antdiv_stub.log);

	CHECK(strstr(antdiv_stub.log, "-0.3") != NULL);
	CHECK(strstr(antdiv_stub.log, "+0.3") == NULL);
}

static void test_status_no_samples(void)
{
	printf("\n[status] empty table\n");
	begin(ANTENNA_DIV_MODE_OFF, 0u);

	antdiv_stub.log_len = 0;
	antdiv_stub.log[0] = '\0';
	antenna_div_print_status();

	CHECK(strstr(antdiv_stub.log, "no samples yet") != NULL);
	CHECK(strstr(antdiv_stub.log, "DISABLED") == NULL);
	CHECK(strstr(antdiv_stub.log, "current=ANT1") != NULL);
}

/* ------------------------------------------------------------------ */
/* synthetic TDMA traffic                                              */
/* ------------------------------------------------------------------ */

static uint64_t g_rng;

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

static int g_spare_valid;
static double g_spare;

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

struct trk_truth {
	uint32_t accepted;
	uint16_t gaps;
	double sum_q3[2];
	unsigned int n[2];
};

static uint32_t g_traffic_accepted;

static void traffic(enum antenna_div_mode mode, uint32_t duration_ms, uint64_t seed)
{
	static const uint8_t ids[10] = {0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 14u, 15u};
	static const double base_db[10] = {-58.0, -62.0, -55.0, -60.0, -57.0,
					   -63.0, -59.0, -56.0, -61.0, -54.0};
	/* gain[tracker][ant] in dB; ant 0 = ANT1 */
	static const double gain_db[10][2] = {{0.0, 3.0}, {3.0, 0.0}, {0.0, 6.0},
					      {6.0, 0.0}, {0.0, 0.0}, {4.0, 0.0},
					      {0.0, 4.0}, {5.0, 0.0}, {0.0, 2.0},
					      {2.0, 0.0}};
	struct trk_truth tr[10];
	uint32_t seq[10];
	uint32_t last[10];
	unsigned int have[10];
	int burst[10];

	memset(tr, 0, sizeof(tr));
	memset(seq, 0, sizeof(seq));
	memset(last, 0, sizeof(last));
	memset(have, 0, sizeof(have));
	memset(burst, 0, sizeof(burst));

	g_rng = seed;
	g_spare_valid = 0;
	g_traffic_accepted = 0u;
	begin(mode, 0u);

	for (uint32_t t = 0; t < duration_ms; t++) {
		unsigned int ti = (unsigned int)(t % 10u);
		uint32_t s = seq[ti]++;
		int drop;

		antdiv_stub.now_ms = t;

		if (burst[ti] > 0) {
			burst[ti]--;
			drop = 1;
		} else if (rng_unit() < 0.0005) {
			burst[ti] = 3 + (int)(rng_u32() % 10u);
			drop = 1;
		} else {
			drop = rng_unit() < 0.01;
		}

		if (drop) {
			continue;
		}

		int gap = have[ti] && s > last[ti] + 1u;
		double mu = (base_db[ti] + gain_db[ti][current_ant]) * 8.0;
		double x = mu + 16.0 * rng_gauss(); /* 2 dB shadowing, q3 units */
		int rssi = (int)(x >= 0.0 ? x / 8.0 + 0.5 : x / 8.0 - 0.5);

		if (rssi < -128) {
			rssi = -128;
		}
		if (rssi > 127) {
			rssi = 127;
		}

		tr[ti].sum_q3[current_ant] += mu;
		tr[ti].n[current_ant]++;
		tr[ti].accepted++;
		if (gap) {
			tr[ti].gaps++;
		}

		hw_note(ids[ti], (int8_t)rssi, gap != 0);
		g_traffic_accepted++;

		last[ti] = s;
		have[ti] = 1u;
	}

	printf("  %u ms, %u accepted frames, rotation=%u\n", (unsigned int)duration_ms,
	       (unsigned int)g_traffic_accepted, (unsigned int)rotation);

	for (unsigned int i = 0; i < 10u; i++) {
		const struct antenna_div_tracker *t = &ant_stats.tracker[ids[i]];
		unsigned int total = (unsigned int)t->samples[0] + (unsigned int)t->samples[1];

		CHECK_EQ(total, tr[i].accepted, "samples match accepted frames");
		CHECK_EQ((unsigned int)t->losses[0] + (unsigned int)t->losses[1] +
			 (unsigned int)t->losses_amb,
			 (unsigned int)tr[i].gaps, "losses + ambiguous match gap events");

		for (unsigned int ant = 0; ant < 2u; ant++) {
			if (tr[i].n[ant] == 0u) {
				continue;
			}

			double truth_db = tr[i].sum_q3[ant] / (double)tr[i].n[ant] / 8.0;
			double ema_db = (double)antenna_div_policy_ema_q3(t, ant) / 8.0;
			double err = ema_db - truth_db;

			if (err < 0.0) {
				err = -err;
			}
			if (err > 2.5) {
				printf("  FAIL tracker %u ANT%u: ema %.2f dBm, truth %.2f dBm\n",
				       (unsigned int)ids[i], ant + 1u, ema_db, truth_db);
				g_failures++;
			}
			g_checks++;
		}
	}
}

static void test_traffic(void)
{
	printf("\n[traffic] 20 s of 10-tracker 100 Hz ESB TDMA, WINDOW mode\n");
	traffic(ANTENNA_DIV_MODE_WINDOW, 20000u, 0x5EED1234u);

	CHECK_EQ(rotation, 9, "nine window rotations in 20 s");
	CHECK_EQ(g_misattributed, 0, "every sample landed on the pin-selected antenna");
	CHECK_EQ(g_bad_sample_delta, 0, "exactly one sample counter per packet");
	CHECK_EQ(g_bad_loss_delta, 0, "one loss counter per gap packet");

	printf("\n[traffic] 20 s of 10-tracker 100 Hz ESB TDMA, ALT mode\n");
	traffic(ANTENNA_DIV_MODE_ALT, 20000u, 0xC0FFEE42u);

	CHECK_EQ(rotation, g_traffic_accepted / ALT_PACKETS, "one rotation per 32 accepted frames");
	CHECK_EQ(g_misattributed, 0, "every sample landed on the pin-selected antenna");
	CHECK_EQ(g_bad_sample_delta, 0, "exactly one sample counter per packet");
	CHECK_EQ(g_bad_loss_delta, 0, "one loss counter per gap packet");

	for (unsigned int i = 0; i < 10u; i++) {
		const struct antenna_div_tracker *t = &ant_stats.tracker[i];

		if (!t->seen) {
			continue;
		}
		int d = (int)t->samples[0] - (int)t->samples[1];

		if (d < 0) {
			d = -d;
		}
		if (d > 100) {
			printf("  FAIL tracker %u: sample split ANT1=%u ANT2=%u\n", i,
			       (unsigned int)t->samples[0], (unsigned int)t->samples[1]);
			g_failures++;
		}
		g_checks++;
	}
}

/*
 * Adaptive mode: the real driver decides from its own dwells, so these
 * scenarios drive a single tracker at 100 Hz and tick the maintenance thread
 * the way esb_thread does.
 */
struct auto_stream {
	uint8_t tracker;
	int8_t rssi_ant1;
	int8_t rssi_ant2;
	bool mute_ant1;
	bool mute_ant2;
};

static void auto_run(const struct auto_stream *stream, uint32_t duration_ms)
{
	const uint32_t step_ms = 10u;

	for (uint32_t elapsed = 0; elapsed < duration_ms; elapsed += step_ms) {
		int8_t rssi = (current_ant == 0u) ? stream->rssi_ant1 : stream->rssi_ant2;
		bool muted = (current_ant == 0u) ? stream->mute_ant1 : stream->mute_ant2;

		/* A disconnected antenna hears nothing: drop the packet entirely. */
		if (!muted) {
			hw_note(stream->tracker, rssi, false);
		}
		antdiv_stub.now_ms += step_ms;
		antenna_div_service();
	}
}

static void auto_setup(void)
{
	begin(ANTENNA_DIV_MODE_AUTO, 0u);
	/* begin() only clears the GPIO counter; the radio gate is adaptive-only. */
	antdiv_stub.radio_begin_ret = 0;
	antdiv_stub.stop_rx_ret = 0;
	antdiv_stub.start_rx_ret = 0;
	antdiv_stub.channel_busy = 0;
	antdiv_stub.pairing_active = 0;
	antdiv_stub.radio_blocked = 0;
	antdiv_stub.radio_begin_calls = 0;
	antdiv_stub.radio_end_calls = 0;
	antdiv_stub.stop_rx_calls = 0;
	antdiv_stub.start_rx_calls = 0;
	g_misattributed = 0;
	g_bad_sample_delta = 0;
	g_bad_loss_delta = 0;
}

static void test_auto_switches_to_stronger_port(void)
{
	printf("\n[auto] ANT2 10 dB stronger: two confirming rounds move ANT_SEL\n");
	auto_setup();
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -70, .rssi_ant2 = -60 };

	/* Entering AUTO measures on the next tick; the confirmation round follows 1 s later,
	 * so 20 s covers both rounds and ends before the periodic re-check.
	 */
	auto_run(&stream, 20000u);

	CHECK_EQ(current_ant, 1, "switched to ANT2");
	CHECK_EQ(antdiv_stub.pin_value, 1, "ANT_SEL driven high");
	CHECK_EQ(auto_switches, 1, "exactly one adopted switch");
	CHECK_EQ(auto_rounds, 2, "two measurement rounds");
	CHECK_EQ(auto_last_decision.winner, 2, "last winner is ANT2");
	CHECK_EQ(auto_last_decision.median_delta_db, -10, "median delta -10 dB");
	CHECK_EQ(auto_phase, AUTO_PHASE_CHAMPION, "back on the champion track");
	CHECK_EQ(antdiv_stub.radio_begin_calls, 3, "two rounds: two switches, then in-place adopt");
	CHECK_EQ(antdiv_stub.stop_rx_calls, 3, "RX stopped for every switch");
	CHECK_EQ(antdiv_stub.radio_end_calls, 3, "radio gate released again");
	CHECK_EQ(g_misattributed, 0, "no sample misattributed");
	CHECK_EQ(g_bad_sample_delta, 0, "one sample counter per frame");
}

static void test_auto_ignores_small_difference(void)
{
	printf("\n[auto] 2 dB difference stays inside the hysteresis\n");
	auto_setup();
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -66, .rssi_ant2 = -64 };

	auto_run(&stream, 40000u);

	CHECK_EQ(current_ant, 0, "kept ANT1");
	CHECK_EQ(auto_switches, 0, "no adopted switch");
	CHECK_EQ(auto_rounds, 2, "two inconclusive rounds");
	CHECK_EQ(auto_last_decision.winner, 0, "no winner");
	CHECK_EQ(auto_last_decision.median_delta_db, -2, "median delta -2 dB");
	CHECK_EQ(antdiv_stub.stop_rx_calls, 4, "RX stopped for each B dwell and each return");
}

static void test_auto_defers_when_radio_busy(void)
{
	printf("\n[auto] radio gate busy: round abandoned, champion kept\n");
	auto_setup();
	antdiv_stub.radio_begin_ret = -16; /* -EBUSY */
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -70, .rssi_ant2 = -60 };

	auto_run(&stream, 10000u);

	CHECK(auto_deferrals > 0);
	CHECK_EQ(current_ant, 0, "champion kept on ANT1");
	CHECK_EQ(auto_switches, 0, "no adopted switch");
	CHECK_EQ(auto_phase, AUTO_PHASE_CHAMPION, "round abandoned");
	CHECK_EQ(antdiv_stub.stop_rx_calls, 0, "RX never stopped");
	CHECK_EQ(antdiv_stub.radio_end_calls, 0, "gate never acquired");
}

static void test_auto_pauses_during_pairing(void)
{
	printf("\n[auto] pairing owns the radio: no measurement round starts\n");
	auto_setup();
	antdiv_stub.pairing_active = 1;
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -70, .rssi_ant2 = -60 };

	auto_run(&stream, 20000u);

	CHECK_EQ(auto_rounds, 0, "no round while pairing");
	CHECK_EQ(current_ant, 0, "antenna untouched");
	CHECK_EQ(antdiv_stub.radio_begin_calls, 0, "radio never touched");
}

static void test_auto_pauses_while_collecting(void)
{
	printf("\n[auto] OTA/collection owns the radio: no measurement round starts\n");
	auto_setup();
	antdiv_stub.radio_blocked = 1;
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -70, .rssi_ant2 = -60 };

	auto_run(&stream, 20000u);

	CHECK_EQ(auto_rounds, 0, "no round while another owner blocks the radio");
	CHECK_EQ(current_ant, 0, "antenna untouched");
	CHECK_EQ(antdiv_stub.radio_begin_calls, 0, "gate never probed");
}

static void test_auto_recovers_rx_after_failed_restart(void)
{
	printf("\n[auto] esb_start_rx() fails once: RX is restarted on a later tick\n");
	auto_setup();
	antdiv_stub.start_rx_ret = -5; /* -EIO */
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -70, .rssi_ant2 = -60 };

	auto_run(&stream, 8000u);

	CHECK_EQ(antenna_div_available(), 0, "module reports itself unavailable");
	CHECK_EQ(current_ant, 1, "ANT_SEL already moved to the failed port");
	CHECK_EQ(antdiv_stub.pin_value, 1, "pin follows the attempted switch");

	antdiv_stub.start_rx_ret = 0;
	auto_run(&stream, 2000u);

	CHECK_EQ(antenna_div_available(), 1, "RX restart recovered the module");
	CHECK_EQ(antdiv_stub.start_rx_calls > 1, 1, "restart was retried");
}
static void test_auto_leaves_dead_antenna(void)
{
	printf("\n[auto] dead ANT1: one-sided silence moves the link to ANT2\n");
	auto_setup();
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -90, .rssi_ant2 = -55,
				      .mute_ant1 = true };

	auto_run(&stream, 20000u);

	CHECK_EQ(current_ant, 1, "left the dead port");
	CHECK_EQ(antdiv_stub.pin_value, 1, "ANT_SEL driven high");
	CHECK_EQ(auto_switches, 1, "one adopted switch");
	CHECK_EQ(auto_rounds, 2, "two confirming rounds");
	CHECK_EQ(auto_last_decision.winner, 2, "silence voted for ANT2");
	CHECK_EQ(auto_last_decision.valid_trackers, 1, "one silent-evidence tracker");
	CHECK_EQ(auto_last_decision.median_delta_db, 0, "no dB delta from a silent port");
	CHECK_EQ(auto_phase, AUTO_PHASE_CHAMPION, "back on the champion track");
}

static void test_auto_silence_watchdog_starts_a_round(void)
{
	printf("\n[auto] champion dies mid-session: the silence watchdog recovers the link\n");
	auto_setup();
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -60, .rssi_ant2 = -60 };

	/* Traffic on ANT1 arms the watchdog; the first scheduled round is still
	 * far away, so nothing switches yet.
	 */
	auto_run(&stream, 2000u);
	CHECK_EQ(auto_rounds, 0, "no round before the first period");

	/* The champion antenna dies: no packet arrives while we sit on ANT1, so
	 * only the watchdog can start the measurement that gets us to ANT2.
	 */
	stream.mute_ant1 = true;
	auto_run(&stream, 20000u);

	CHECK_EQ(current_ant, 1, "watchdog moved the link to ANT2");
	CHECK_EQ(auto_switches, 1, "one adopted switch");
	CHECK_EQ(auto_rounds, 2, "silent round plus its confirmation");
	CHECK_EQ(auto_last_decision.winner, 2, "silence voted for ANT2");
}

static void test_auto_holds_confirmation_through_evidence_free_round(void)
{
	printf("\n[auto] evidence-free round keeps the pending confirmation\n");
	auto_setup();
	struct auto_stream stream = { .tracker = 0u, .rssi_ant1 = -70, .rssi_ant2 = -60 };

	/* Round 1 finds ANT2 and schedules the confirmation round one second later. */
	auto_run(&stream, 7000u);

	/* The link collapses for 2 s, so the confirmation round sees no packets at
	 * all; it must not throw away the pending candidate.
	 */
	stream.mute_ant1 = true;
	stream.mute_ant2 = true;
	auto_run(&stream, 2000u);
	stream.mute_ant1 = false;
	stream.mute_ant2 = false;
	auto_run(&stream, 6000u);

	CHECK_EQ(current_ant, 1, "the held confirmation still adopted ANT2");
	CHECK_EQ(auto_switches, 1, "one adopted switch");
	CHECK_EQ(auto_rounds, 3, "candidate round, empty round, confirmation");
}

int main(void)
{
	printf("antenna_div hardware simulator (real src/connection/antenna_div.c + stub)\n");
	printf("CONFIG_ANT_DIV_WINDOW_MS=%d CONFIG_ANT_DIV_ALT_PACKETS=%d\n",
	       CONFIG_ANT_DIV_WINDOW_MS, CONFIG_ANT_DIV_ALT_PACKETS);

	test_init();
	test_window_timing();
	test_window_print_status();
	test_window_wrap();
	test_alt();
	test_alt_gap_attribution();
	test_modes();
	test_reset();
	test_invalid_ids();
	test_gpio_set_failure();
	test_status_empty_antenna();
	test_status_delta_sign();
	test_status_no_samples();
	test_traffic();
	test_auto_switches_to_stronger_port();
	test_auto_ignores_small_difference();
	test_auto_defers_when_radio_busy();
	test_auto_pauses_during_pairing();
	test_auto_pauses_while_collecting();
	test_auto_recovers_rx_after_failed_restart();
	test_auto_leaves_dead_antenna();
	test_auto_silence_watchdog_starts_a_round();
	test_auto_holds_confirmation_through_evidence_free_round();

	printf("\nSUMMARY checks=%d failures=%d findings=%d\n", g_checks, g_failures,
	       g_findings);

	return g_failures == 0 ? 0 : 1;
}
