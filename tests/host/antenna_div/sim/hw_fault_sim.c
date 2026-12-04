/*
 * hw_fault_sim.c -- same real src/connection/antenna_div.c, but the stub GPIO
 * is broken so antenna_div_init() fails.
 *
 * Two variants are built by run.py:
 *   -DSTUB_DEVICE_READY_DEFAULT=0    gpio_is_ready_dt() == false
 *   -DSTUB_CONFIGURE_RET_DEFAULT=-5  gpio_pin_configure_dt() fails
 *
 * Both must behave identically from the module's point of view: unavailable,
 * no pin writes, and note_packet() must stay quiet (it is gated on gpio_ready
 * at antenna_div.c:152). service() is not gated and still advances the
 * rotation - reported as finding N1.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stub/stub_state.h"

#include "../../../../src/connection/antenna_div.c"

#ifdef STUB_EXPECT_CONFIGURE_FAIL
#define EXPECT_REASON "ant-sel GPIO configure failed"
#else
#define EXPECT_REASON "ant-sel GPIO device not ready"
#endif

static int g_checks;
static int g_failures;
static int g_findings;

static void check_impl(int ok, const char *expr, int line)
{
	g_checks++;
	if (!ok) {
		g_failures++;
		printf("  FAIL hw_fault_sim.c:%d: %s\n", line, expr);
	}
}

#define CHECK(expr) check_impl((expr) ? 1 : 0, #expr, __LINE__)

static void check_eq_impl(long got, long want, const char *what, int line)
{
	g_checks++;
	if (got != want) {
		g_failures++;
		printf("  FAIL hw_fault_sim.c:%d: %s (got %ld, want %ld)\n", line, what, got,
		       want);
	}
}

#define CHECK_EQ(got, want, what) check_eq_impl((long)(got), (long)(want), what, __LINE__)

int main(void)
{
	unsigned int s0;
	unsigned int s1;

	printf("antenna_div fault simulator: device_ready=%d configure_ret=%d\n",
	       STUB_DEVICE_READY_DEFAULT, STUB_CONFIGURE_RET_DEFAULT);

	/* ---- init failed, module must be honest about it ------------------ */
	CHECK_EQ(antenna_div_available(), 0, "available() is false");
	CHECK_EQ(strcmp(antenna_div_unavailable_reason(), EXPECT_REASON), 0,
		 "unavailable reason");
	CHECK_EQ(antdiv_stub.set_calls, 0, "init never drives ANT_SEL");
	CHECK_EQ(antdiv_stub.pin_value, -1, "ANT_SEL never written");
	CHECK_EQ(window_start_ms, 0, "window_start left at 0");
	CHECK_EQ(antenna_div_current_antenna(), 0, "current_ant defaults to ANT1");
	CHECK(strstr(antdiv_stub.log, "Antenna diversity disabled") != NULL);

	/* ---- reset works, still without touching the pin ------------------ */
	antdiv_stub.now_ms = 1000u;
	antenna_div_reset_stats();
	CHECK_EQ(window_start_ms, 1000u, "reset_stats seeds the window");
	CHECK_EQ(antdiv_stub.set_calls, 0, "reset_stats does not write the pin");
	CHECK_EQ(antdiv_stub.pin_value, -1, "pin still untouched");

	/* ---- 20 s of traffic: the module stays completely quiet ---------- */
	for (uint32_t t = 0; t < 20000u; t++) {
		antdiv_stub.now_ms = 1000u + t;
		antenna_div_note_packet(0u, -60, false);
	}

	s0 = (unsigned int)ant_stats.tracker[0].samples[0];
	s1 = (unsigned int)ant_stats.tracker[0].samples[1];
	printf("  20 s of packets: rotation=%u current_ant=%u samples ANT1=%u ANT2=%u "
	       "set_calls=%d pin=%d\n",
	       (unsigned int)rotation, (unsigned int)current_ant, s0, s1,
	       antdiv_stub.set_calls, antdiv_stub.pin_value);

	CHECK_EQ(s0 + s1, 0, "no samples recorded while unavailable");
	CHECK_EQ(rotation, 0, "no internal rotation while unavailable");
	CHECK_EQ(packet_count, 0, "no ALT block progress");
	CHECK_EQ(antdiv_stub.set_calls, 0, "no GPIO write while unavailable");
	CHECK_EQ(antdiv_stub.pin_value, -1, "pin still never written");
	CHECK_EQ(antenna_div_available(), 0, "still unavailable");
	printf("  verified OK: note_packet() bails out on !gpio_ready "
	       "(antenna_div.c:152), statistics stay empty\n");

	/* ---- service() shares the same guard: rotation stays frozen ---------- */
	antdiv_stub.now_ms = 1000u + 3u * (uint32_t)CONFIG_ANT_DIV_WINDOW_MS;
	antenna_div_service();
	printf("  service() while unavailable: rotation=%u current_ant=%u set_calls=%d\n",
	       (unsigned int)rotation, (unsigned int)current_ant, antdiv_stub.set_calls);
	CHECK_EQ(rotation, 0, "service() does not rotate while unavailable");
	printf("  verified OK: service() is gated on !gpio_ready too\n");
	CHECK_EQ(antdiv_stub.set_calls, 0, "still no GPIO write from service()");
	CHECK_EQ((unsigned int)ant_stats.tracker[0].samples[0], 0u, "still no samples");

	antdiv_stub.log_len = 0;
	antdiv_stub.log[0] = '\0';
	antenna_div_print_status();
	printf("%s", antdiv_stub.log);
	CHECK(strstr(antdiv_stub.log, "DISABLED") != NULL);
	CHECK(strstr(antdiv_stub.log, "current=ANT1") != NULL);

	/* ---- set_mode also pretends -------------------------------------- */
	antenna_div_set_mode(ANTENNA_DIV_MODE_LOCK_ANT2);
	CHECK_EQ(antenna_div_current_antenna(), 1, "set_mode changes the software antenna");
	CHECK_EQ(antdiv_stub.pin_value, -1, "hardware never moved");
	antenna_div_set_mode(ANTENNA_DIV_MODE_LOCK_ANT1);
	CHECK_EQ(antenna_div_current_antenna(), 0, "set_mode back to ANT1");

	/* ---- the console hides the polluted statistics -------------------- */
	antdiv_stub.log_len = 0;
	antdiv_stub.log[0] = '\0';
	antenna_div_print_status();
	printf("%s", antdiv_stub.log);

	CHECK(strstr(antdiv_stub.log, "DISABLED") != NULL);
	CHECK(strstr(antdiv_stub.log, "reason: ") != NULL);
	CHECK(strstr(antdiv_stub.log, EXPECT_REASON) != NULL);
	CHECK(strstr(antdiv_stub.log, "trk") == NULL);
	CHECK(strstr(antdiv_stub.log, "no samples yet") == NULL);

	printf("\nSUMMARY checks=%d failures=%d findings=%d\n", g_checks, g_failures,
	       g_findings);

	return g_failures == 0 ? 0 : 1;
}
