/*
 * SE2431L antenna diversity (ANT_SEL) measurement control.
 *
 * ANT_SEL is a plain GPIO on the SE2431L: low selects ANT1, high selects ANT2.
 * The FEM keeps PA/LNA control on its own pins, so MPSL never needs to know
 * about the antenna switch. Measurement only: no adaptive decision is made
 * here yet.
 *
 * SPDX-License-Identifier: MIT
 */
#include "antenna_div.h"

#if defined(CONFIG_ANT_DIV)

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include <string.h>

LOG_MODULE_REGISTER(antenna_div, LOG_LEVEL_INF);

#define ANTDIV_NODE DT_NODELABEL(antdiv)

#if DT_NODE_EXISTS(ANTDIV_NODE) && DT_NODE_HAS_PROP(ANTDIV_NODE, ant_sel_gpios)
#define ANTDIV_HAS_GPIO 1
static const struct gpio_dt_spec ant_sel_gpio = GPIO_DT_SPEC_GET(ANTDIV_NODE, ant_sel_gpios);
#else
#define ANTDIV_HAS_GPIO 0
#endif

static struct antenna_div_stats ant_stats;

static enum antenna_div_mode ant_mode =
#if defined(CONFIG_ANT_DIV_MODE_ALT)
	ANTENNA_DIV_MODE_ALT;
#else
	ANTENNA_DIV_MODE_WINDOW;
#endif

static uint32_t rotation;
static uint32_t window_start_ms;
static uint32_t packet_count;
static uint8_t current_ant;
/* Rotation counter at each tracker's last successful packet (gap attribution). */
static uint32_t last_rot[ANTENNA_DIV_TRACKERS];
static bool gpio_ready;
static const char *unavailable_reason = "not initialized";

static void apply_antenna(uint8_t ant)
{
	uint8_t target = (ant != 0U) ? 1U : 0U;

#if ANTDIV_HAS_GPIO
	if (gpio_ready) {
		int err = gpio_pin_set_dt(&ant_sel_gpio, target);

		if (err != 0) {
			/*
			 * The switch did not move: keep current_ant on the level the
			 * hardware still drives so samples are never mislabelled, and
			 * latch the fault for the console.
			 */
			gpio_ready = false;
			unavailable_reason = "ant-sel GPIO write failed";
			return;
		}
	}
#endif

	if (target != current_ant) {
		/* CDC feedback: every real antenna switch reports the new level. */
		printk("ant_now_%s\n", target != 0U ? "B" : "A");
	}

	current_ant = target;
}

static void rotate_antenna(void)
{
	rotation++;
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
}

static int antenna_div_init(void)
{
#if ANTDIV_HAS_GPIO
	if (!gpio_is_ready_dt(&ant_sel_gpio)) {
		unavailable_reason = "ant-sel GPIO device not ready";
		LOG_WRN("Antenna diversity disabled: %s", unavailable_reason);
		return 0;
	}

	int err = gpio_pin_configure_dt(&ant_sel_gpio, GPIO_OUTPUT_INACTIVE);

	if (err != 0) {
		unavailable_reason = "ant-sel GPIO configure failed";
		LOG_WRN("Antenna diversity disabled: %s (%d)", unavailable_reason, err);
		return 0;
	}

	gpio_ready = true;
	unavailable_reason = NULL;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
	LOG_INF("Antenna diversity measurement ready (mode %s)", antenna_div_mode_name(ant_mode));
#else
	unavailable_reason = "no antdiv devicetree node";
	LOG_WRN("Antenna diversity disabled: %s", unavailable_reason);
#endif
	return 0;
}

SYS_INIT(antenna_div_init, POST_KERNEL, 90);

bool antenna_div_available(void)
{
	return gpio_ready;
}

const char *antenna_div_unavailable_reason(void)
{
	return unavailable_reason != NULL ? unavailable_reason : "ready";
}

uint8_t antenna_div_current_antenna(void)
{
	return current_ant;
}

enum antenna_div_mode antenna_div_get_mode(void)
{
	return ant_mode;
}

const char *antenna_div_mode_command_name(enum antenna_div_mode mode)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_LOCK_ANT1:
		return "set_ant_A";
	case ANTENNA_DIV_MODE_LOCK_ANT2:
		return "set_ant_B";
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		return "set_ant_auto";
	case ANTENNA_DIV_MODE_OFF:
	default:
		return "set_ant_off";
	}
}

void antenna_div_reset_stats(void)
{
	antenna_div_policy_reset(&ant_stats);
	memset(last_rot, 0, sizeof(last_rot));
	rotation = 0U;
	packet_count = 0U;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
}

void antenna_div_set_mode(enum antenna_div_mode mode)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_OFF:
	case ANTENNA_DIV_MODE_LOCK_ANT1:
	case ANTENNA_DIV_MODE_LOCK_ANT2:
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		break;
	default:
		return;
	}

	ant_mode = mode;
	memset(last_rot, 0, sizeof(last_rot));
	rotation = 0U;
	packet_count = 0U;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
}

void antenna_div_note_packet(uint8_t tracker_id, int8_t rssi, bool gap)
{
	/*
	 * Without a working ANT_SEL GPIO there is no second antenna to compare
	 * against: recording samples would split them across two labels while the
	 * hardware never switches, so stay quiet instead. OFF parks the switch on
	 * ANT1 and stops collecting as well.
	 */
	if (!gpio_ready || ant_mode == ANTENNA_DIV_MODE_OFF) {
		return;
	}

	uint8_t lost_ant = antenna_div_policy_last_ant(&ant_stats, tracker_id);
	uint32_t rot_at_last = 0U;
	bool seen_before = false;
	bool valid_id = tracker_id < ANTENNA_DIV_TRACKERS;

	if (valid_id) {
		rot_at_last = last_rot[tracker_id];
		seen_before = ant_stats.tracker[tracker_id].seen;
	}

	antenna_div_policy_note_rx(&ant_stats, tracker_id, current_ant, rssi);
	if (valid_id) {
		last_rot[tracker_id] = rotation;
	}

	if (gap) {
		/*
		 * The missing frames arrived between the last successful packet and
		 * this one. If the antenna rotated in that interval the loss cannot
		 * be credited to either port, so keep it in the ambiguous bucket.
		 */
		if (!seen_before || rot_at_last != rotation) {
			antenna_div_policy_note_loss_ambiguous(&ant_stats, tracker_id);
		} else {
			antenna_div_policy_note_loss(&ant_stats, tracker_id, lost_ant);
		}
	}

	switch (ant_mode) {
	case ANTENNA_DIV_MODE_WINDOW: {
		uint32_t now = k_uptime_get_32();

		if ((now - window_start_ms) >= (uint32_t)CONFIG_ANT_DIV_WINDOW_MS) {
			window_start_ms = now;
			rotate_antenna();
		}
		break;
	}
	case ANTENNA_DIV_MODE_ALT:
		packet_count++;
		if (packet_count >= (uint32_t)CONFIG_ANT_DIV_ALT_PACKETS) {
			packet_count = 0U;
			rotate_antenna();
		}
		break;
	default:
		break;
	}
}

void antenna_div_service(void)
{
	if (!gpio_ready) {
		return;
	}

	if (ant_mode == ANTENNA_DIV_MODE_WINDOW) {
		uint32_t now = k_uptime_get_32();

		if ((now - window_start_ms) >= (uint32_t)CONFIG_ANT_DIV_WINDOW_MS) {
			window_start_ms = now;
			rotate_antenna();
		}
	}
}

static void print_rssi_q3(int16_t ema_q3)
{
	int32_t deci = ((int32_t)ema_q3 * 10) / 8;
	int32_t whole = deci / 10;
	int32_t frac = deci % 10;

	if (frac < 0) {
		frac = -frac;
	}

	printk("%4d.%d", (int)whole, (int)frac);
}

static void print_rssi_or_na(const struct antenna_div_tracker *t, uint8_t ant)
{
	if (t->samples[ant] == 0U) {
		printk("   n/a");
		return;
	}

	print_rssi_q3(antenna_div_policy_ema_q3(t, ant));
}

static void print_delta(const struct antenna_div_tracker *t)
{
	if (t->samples[0] == 0U || t->samples[1] == 0U) {
		printk("   n/a\n");
		return;
	}

	int32_t delta_q3 = (int32_t)antenna_div_policy_ema_q3(t, 0U) -
			   (int32_t)antenna_div_policy_ema_q3(t, 1U);
	int32_t mag = (delta_q3 < 0) ? -delta_q3 : delta_q3;

	printk("   %s%d.%d\n", (delta_q3 < 0) ? "-" : "+", (int)(mag / 8),
	       (int)((mag % 8) * 10 / 8));
}

void antenna_div_print_status(void)
{
	antenna_div_service();

	printk("Antenna diversity: %s, mode=%s, current=ANT%u\n",
	       gpio_ready ? "enabled" : "DISABLED", antenna_div_mode_name(ant_mode),
	       (unsigned int)(current_ant + 1U));

	if (!gpio_ready) {
		printk("  reason: %s\n", antenna_div_unavailable_reason());
		return;
	}

	printk("  trk   ANT1 dBm  n1  loss1    ANT2 dBm  n2  loss2  amb   d(ANT1-ANT2)\n");

	unsigned int shown = 0U;

	for (uint8_t i = 0U; i < ANTENNA_DIV_TRACKERS; i++) {
		const struct antenna_div_tracker *t = &ant_stats.tracker[i];

		if (!t->seen) {
			continue;
		}

		printk("  %3u   ", (unsigned int)i);
		print_rssi_or_na(t, 0U);
		printk("  %4u  %5u    ", (unsigned int)t->samples[0],
		       (unsigned int)t->losses[0]);
		print_rssi_or_na(t, 1U);
		printk("  %4u  %5u  %3u", (unsigned int)t->samples[1],
		       (unsigned int)t->losses[1], (unsigned int)t->losses_amb);
		print_delta(t);
		shown++;
	}

	if (shown == 0U) {
		printk("  no samples yet\n");
	}
}

#else

typedef int antenna_div_disabled_unit;

#endif /* CONFIG_ANT_DIV */
