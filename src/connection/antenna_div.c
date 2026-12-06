/*
 * SE2431L antenna diversity (ANT_SEL) control.
 *
 * ANT_SEL is a plain GPIO on the SE2431L: low selects ANT1, high selects ANT2.
 * The FEM keeps PA/LNA control on its own pins, so MPSL never needs to know
 * about the antenna switch.
 *
 * The manual modes (window / alt / lock) come from the first measurement build:
 * they move the switch and record what each port hears. ANTENNA_DIV_MODE_AUTO
 * is the decision build. When the link degrades, or when the periodic re-check
 * is due, it docks the receiver on the current antenna for a short dwell, then
 * on the other one, compares the two dwells and only then moves ANT_SEL - and
 * only when the trackers agree with a hysteresis-sized margin. The switch is
 * therefore an explicit, bounded action rather than a blind rotation.
 *
 * SPDX-License-Identifier: MIT
 */
#include "antenna_div.h"

#if defined(CONFIG_ANT_DIV)

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

LOG_MODULE_REGISTER(antenna_div, LOG_LEVEL_INF);

/*
 * ESB radio primitives used to open a bounded RX gap. They are declared here
 * instead of including "connection/esb.h" so the host simulation can link this
 * file against tiny stubs; the authoritative contracts live in esb.h.
 */
int esb_radio_operation_begin(void);
void esb_radio_operation_end(void);
int esb_stop_rx(void);
int esb_start_rx(void);
bool esb_channel_is_busy(void);
bool esb_pairing_is_active(void);
bool esb_radio_operation_blocked(void);

#define ANTDIV_NODE DT_NODELABEL(antdiv)

/* Loss-trigger window: short enough to react, long enough to be significant. */
#define AUTO_LOSS_WINDOW_MS 2000U
/*
 * Retry cadence while another feature owns the radio. antenna_div_service()
 * runs once per 100 ms esb_thread tick, so a shorter period would only spin.
 */
#define AUTO_RETRY_MS 100U
/* How long one phase may keep deferring before the round is abandoned. */
#define AUTO_PHASE_GRACE_MS 2000U
/* First measurement after boot, so a bad antenna is not kept for a full period. */
#define AUTO_FIRST_ROUND_DELAY_MS 5000U
/*
 * A round that found a candidate asks for one more verdict, so its retry runs
 * back-to-back with the first one: a clear winner must not wait a full
 * re-check period before ANT_SEL moves.
 */
#define AUTO_CONFIRM_GAP_MS 1000U

#if DT_NODE_EXISTS(ANTDIV_NODE) && DT_NODE_HAS_PROP(ANTDIV_NODE, ant_sel_gpios)
#define ANTDIV_HAS_GPIO 1
static const struct gpio_dt_spec ant_sel_gpio = GPIO_DT_SPEC_GET(ANTDIV_NODE, ant_sel_gpios);
#else
#define ANTDIV_HAS_GPIO 0
#endif

enum auto_phase {
	AUTO_PHASE_CHAMPION = 0,
	AUTO_PHASE_ROUND_A,
	AUTO_PHASE_ROUND_B,
	AUTO_PHASE_RETURN,
};

static struct antenna_div_stats ant_stats;

static enum antenna_div_mode ant_mode =
#if defined(CONFIG_ANT_DIV_MODE_AUTO)
	ANTENNA_DIV_MODE_AUTO;
#elif defined(CONFIG_ANT_DIV_MODE_ALT)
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

/* Adaptive mode state: only advanced from antenna_div_service(). */
static enum auto_phase auto_phase;
static uint32_t auto_phase_deadline_ms;
static uint32_t auto_phase_started_ms;
static uint32_t auto_next_round_ms;
static uint32_t auto_cooldown_until_ms;
static uint8_t auto_champion;
static uint8_t auto_candidate;
static uint8_t auto_confirm;
static bool auto_pending_confirm;
static uint16_t auto_rounds;
static uint16_t auto_switches;
static uint16_t auto_deferrals;
static struct antenna_div_decision auto_last_decision;

/* 2 s loss snapshot used by the degradation trigger and the status line. */
static uint32_t loss_window_start_ms;
static uint32_t loss_window_rx;
static uint32_t loss_window_loss;
static uint16_t auto_loss_rate_pmt;
static uint32_t auto_loss_window_frames;
static uint32_t auto_block_log_ms;
/* Last time a packet was recorded, used by the silence watchdog. */
static uint32_t auto_last_rx_ms;
/* Armed by traffic: an idle receiver must not keep measuring nothing. */
static bool auto_silence_armed;

static const char *auto_phase_name(enum auto_phase phase)
{
	switch (phase) {
	case AUTO_PHASE_ROUND_A:
		return "round_a";
	case AUTO_PHASE_ROUND_B:
		return "round_b";
	case AUTO_PHASE_RETURN:
		return "return";
	case AUTO_PHASE_CHAMPION:
	default:
		return "champion";
	}
}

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

/*
 * Set when esb_start_rx() failed after a switch attempt: the receiver is
 * stopped and current_ant already moved, so every tick has to retry the
 * restart instead of returning early on "same antenna".
 */
static bool rx_down;

/*
 * Move ANT_SEL behind a stopped receiver: the radio-operation gate keeps
 * OTA / channel change / RSSI scan out, esb_stop_rx() opens a bounded gap,
 * and the rotation bump makes the straddling sequence gap ambiguous so the
 * lost frames are never credited to the port that did not hear them.
 */
static int switch_radio(uint8_t ant)
{
	uint8_t target = (ant != 0U) ? 1U : 0U;
	int err;

	if (rx_down) {
		return -EIO;
	}

	if (target == current_ant) {
		return 0;
	}

	if (esb_radio_operation_begin() != 0) {
		auto_deferrals++;
		return -EBUSY;
	}

	err = esb_stop_rx();
	if (err == 0) {
		rotation++;
		apply_antenna(target);
		err = esb_start_rx();
		if (err != 0) {
			/*
			 * apply_antenna() already moved current_ant: without a latch the
			 * next tick would return 0 for the same target and leave RX down
			 * for the whole dwell. service() retries the restart from here.
			 */
			rx_down = true;
			gpio_ready = false;
		}
	}

	esb_radio_operation_end();

	if (err != 0) {
		unavailable_reason = "ant-sel switch: radio restart failed";
		LOG_ERR("Antenna switch to ANT%u failed (%d)", (unsigned int)(target + 1U), err);
	}

	return err;
}

static bool auto_can_measure(void)
{
	/*
	 * channel_is_busy() only knows the startup state and the gate itself;
	 * OTA and raw collection hold their own flags, so probing the gate would
	 * otherwise spend a full dwell (plus 2 s of retries) measuring nothing.
	 */
	return !esb_channel_is_busy() && !esb_pairing_is_active() &&
	       !esb_radio_operation_blocked();
}

/*
 * Sample the aggregate loss rate of the last 2 s. Samples and gaps are the
 * only evidence the receiver can gather without transmitting, and they cost
 * nothing: both counters already exist for the measurement table.
 */
/* Lifetime receive/loss totals across every tracker seen so far. */
static void loss_totals(uint32_t *rx_total, uint32_t *loss_total)
{
	uint32_t rx = 0U;
	uint32_t loss = 0U;

	for (uint8_t i = 0U; i < ANTENNA_DIV_TRACKERS; i++) {
		const struct antenna_div_tracker *tracker = &ant_stats.tracker[i];

		if (!tracker->seen) {
			continue;
		}

		rx += tracker->samples[0] + tracker->samples[1];
		loss += tracker->losses[0] + tracker->losses[1] + tracker->losses_amb;
	}

	*rx_total = rx;
	*loss_total = loss;
}

static void update_loss_window(uint32_t now)
{
	uint32_t rx_total;
	uint32_t loss_total;
	uint32_t rx;
	uint32_t lost;
	uint32_t total;
	uint32_t rate;

	if ((int32_t)(now - loss_window_start_ms) < (int32_t)AUTO_LOSS_WINDOW_MS) {
		return;
	}

	loss_totals(&rx_total, &loss_total);

	/* Counters saturate (or reset on antenna_div_reset_stats): clamp, no wrap. */
	rx = (rx_total >= loss_window_rx) ? (rx_total - loss_window_rx) : rx_total;
	lost = (loss_total >= loss_window_loss) ? (loss_total - loss_window_loss) : loss_total;
	total = rx + lost;

	loss_window_rx = rx_total;
	loss_window_loss = loss_total;
	loss_window_start_ms = now;
	auto_loss_window_frames = total;

	if (total == 0U) {
		auto_loss_rate_pmt = 0U;
		return;
	}

	rate = (lost * 1000U) / total;
	auto_loss_rate_pmt = (uint16_t)((rate > 1000U) ? 1000U : rate);
}

static void auto_schedule_next(uint32_t now)
{
	auto_phase = AUTO_PHASE_CHAMPION;
	auto_next_round_ms = now + (uint32_t)CONFIG_ANT_DIV_AUTO_PERIOD_MS;
	auto_cooldown_until_ms = now + (uint32_t)CONFIG_ANT_DIV_AUTO_COOLDOWN_MS;
}

static void auto_schedule_confirm(uint32_t now)
{
	/* The verdict has to repeat, so measure again right away. */
	auto_phase = AUTO_PHASE_CHAMPION;
	auto_next_round_ms = now + AUTO_CONFIRM_GAP_MS;
	auto_cooldown_until_ms = now;
}

static void auto_start_round(uint32_t now)
{
	/* A verdict may only use the traffic heard inside this round. */
	antenna_div_policy_begin_round(&ant_stats);
	auto_champion = current_ant;
	LOG_INF("Antenna diversity: measuring ANT%u then ANT%u",
		(unsigned int)(auto_champion + 1U), (unsigned int)((auto_champion ^ 1U) + 1U));
	auto_phase = AUTO_PHASE_ROUND_A;
	auto_phase_started_ms = now;
	auto_phase_deadline_ms = now + (uint32_t)CONFIG_ANT_DIV_AUTO_DWELL_MS;
}

static void auto_finish_round(uint32_t now)
{
	struct antenna_div_decision decision;
	uint8_t other = (uint8_t)(auto_champion ^ 1U);
	uint8_t candidate;

	antenna_div_policy_decide(&ant_stats, auto_champion, CONFIG_ANT_DIV_AUTO_MIN_SAMPLES,
				  CONFIG_ANT_DIV_AUTO_HYSTERESIS_DB,
				  CONFIG_ANT_DIV_AUTO_MAJORITY_PCT, &decision);
	auto_last_decision = decision;
	auto_rounds++;
	/* Heard nothing at all: there is no traffic to guard, stop watching. */
	if (decision.valid_trackers == 0U) {
		auto_silence_armed = false;
	}
	if (decision.winner != 0U) {
		LOG_INF("Antenna diversity: round %u winner=ANT%u valid=%u support=%u%% median=%d dB",
			(unsigned int)auto_rounds, (unsigned int)decision.winner,
			(unsigned int)decision.valid_trackers, (unsigned int)decision.support_pct,
			(int)decision.median_delta_db);
	} else {
		LOG_INF("Antenna diversity: round %u no winner (valid=%u support=%u%% median=%d dB)",
			(unsigned int)auto_rounds, (unsigned int)decision.valid_trackers,
			(unsigned int)decision.support_pct, (int)decision.median_delta_db);
	}

	candidate = (decision.winner == 1U) ? 0U : ((decision.winner == 2U) ? 1U : 0xFFU);

	if (decision.valid_trackers == 0U) {
		/*
		 * An evidence-free round neither supports nor contradicts the pending
		 * candidate, so keep the confirmation count instead of resetting it.
		 * Resetting it turned one sparse round into a long outage.
		 */
	} else if (candidate == other) {
		if (auto_candidate == candidate) {
			if (auto_confirm != UINT8_MAX) {
				auto_confirm++;
			}
		} else {
			auto_candidate = candidate;
			auto_confirm = 1U;
		}
	} else {
		auto_candidate = 0U;
		auto_confirm = 0U;
	}

	if (decision.valid_trackers != 0U) {
		auto_pending_confirm = (candidate == other) &&
				       (auto_confirm < (uint8_t)CONFIG_ANT_DIV_AUTO_CONFIRM_ROUNDS);
	}
	/* else: keep the pending confirmation; a blind round says nothing about it. */

	if (auto_confirm >= (uint8_t)CONFIG_ANT_DIV_AUTO_CONFIRM_ROUNDS &&
	    auto_candidate == other) {
		/* The receiver already sits on the winner: adopt it in place. */
		auto_champion = candidate;
		auto_switches++;
		auto_candidate = 0U;
		auto_confirm = 0U;
		auto_pending_confirm = false;
		LOG_INF("Antenna diversity: ANT%u selected (median %d dB, support %u%%)",
			(unsigned int)(candidate + 1U), (int)decision.median_delta_db,
			(unsigned int)decision.support_pct);
		auto_schedule_next(now);
		return;
	}

	if (current_ant != auto_champion) {
		/* Get back to the champion before the next round is scheduled. */
		auto_phase = AUTO_PHASE_RETURN;
		auto_phase_started_ms = now;
		auto_phase_deadline_ms = now + AUTO_PHASE_GRACE_MS;
		return;
	}

	auto_schedule_next(now);
}

static void auto_advance(uint32_t now)
{
	if (!auto_can_measure()) {
		/* Only announce a block that actually postpones a due round. */
		bool due_now = (int32_t)(now - auto_next_round_ms) >= 0;

		if (auto_phase == AUTO_PHASE_CHAMPION && due_now &&
		    (int32_t)(now - auto_block_log_ms) >= 0) {
			LOG_WRN("Antenna diversity: measurement deferred (radio busy)");
			auto_block_log_ms = now + 10000U;
		}
		return;
	}

	switch (auto_phase) {
	case AUTO_PHASE_CHAMPION: {
		bool due = (int32_t)(now - auto_next_round_ms) >= 0;
		bool cooled = (int32_t)(now - auto_cooldown_until_ms) >= 0;
		bool lossy = (CONFIG_ANT_DIV_AUTO_LOSS_TRIGGER_PMT > 0) &&
			     (auto_loss_window_frames >=
			      (uint32_t)CONFIG_ANT_DIV_AUTO_MIN_SAMPLES) &&
			     (auto_loss_rate_pmt >=
			      (uint32_t)CONFIG_ANT_DIV_AUTO_LOSS_TRIGGER_PMT);
		/*
		 * A deaf champion produces no packets, hence no loss evidence: the
		 * only way out of that hole is to notice the silence itself.
		 */
		bool silent = auto_silence_armed && (CONFIG_ANT_DIV_AUTO_SILENCE_MS > 0) &&
			      ((int32_t)(now - auto_last_rx_ms) >=
			       (int32_t)CONFIG_ANT_DIV_AUTO_SILENCE_MS);

		if (cooled && (due || lossy || silent)) {
			auto_start_round(now);
		}
		break;
	}
	case AUTO_PHASE_ROUND_A: {
		uint8_t other = (uint8_t)(auto_champion ^ 1U);

		if ((int32_t)(now - auto_phase_deadline_ms) < 0) {
			break;
		}

		if (switch_radio(other) == 0) {
			auto_phase = AUTO_PHASE_ROUND_B;
			auto_phase_started_ms = now;
			auto_phase_deadline_ms = now + (uint32_t)CONFIG_ANT_DIV_AUTO_DWELL_MS;
		} else if ((int32_t)(now - auto_phase_started_ms) >=
			   (int32_t)((uint32_t)CONFIG_ANT_DIV_AUTO_DWELL_MS +
				     AUTO_PHASE_GRACE_MS)) {
			/* The radio stayed busy: abandon this round, keep the champion. */
			LOG_WRN("Antenna diversity: B dwell skipped, radio busy");
			auto_candidate = 0U;
			auto_confirm = 0U;
			auto_schedule_next(now);
		} else {
			auto_phase_deadline_ms = now + AUTO_RETRY_MS;
		}
		break;
	}
	case AUTO_PHASE_ROUND_B:
		if ((int32_t)(now - auto_phase_deadline_ms) >= 0) {
			auto_finish_round(now);
		}
		break;
	case AUTO_PHASE_RETURN:
		if (current_ant == auto_champion) {
			if (auto_pending_confirm) {
				auto_schedule_confirm(now);
			} else {
				auto_schedule_next(now);
			}
			break;
		}
		if (switch_radio(auto_champion) == 0) {
			if (auto_pending_confirm) {
				auto_schedule_confirm(now);
			} else {
				auto_schedule_next(now);
			}
			break;
		}
		if ((int32_t)(now - auto_phase_deadline_ms) >= 0) {
			LOG_WRN("Antenna diversity: staying on ANT%u, return blocked",
				(unsigned int)(current_ant + 1U));
			auto_champion = current_ant;
			auto_schedule_next(now);
		}
		break;
	default:
		auto_phase = AUTO_PHASE_CHAMPION;
		break;
	}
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
	auto_champion = current_ant;
	auto_phase = AUTO_PHASE_CHAMPION;
	auto_phase_started_ms = window_start_ms;
	auto_phase_deadline_ms = window_start_ms;
	auto_next_round_ms = window_start_ms + AUTO_FIRST_ROUND_DELAY_MS;
	auto_cooldown_until_ms = window_start_ms;
	auto_block_log_ms = window_start_ms;
	auto_last_rx_ms = window_start_ms;
	auto_silence_armed = false;
	loss_window_start_ms = window_start_ms;
	LOG_INF("Antenna diversity ready (mode %s)", antenna_div_mode_name(ant_mode));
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
	case ANTENNA_DIV_MODE_AUTO:
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		return "set_ant_auto";
	case ANTENNA_DIV_MODE_OFF:
	default:
		return "set_ant_off";
	}
}

static void auto_restart(uint32_t now)
{
	auto_phase = AUTO_PHASE_CHAMPION;
	auto_champion = current_ant;
	auto_candidate = 0U;
	auto_confirm = 0U;
	auto_pending_confirm = false;
	auto_block_log_ms = now;
	auto_last_rx_ms = now;
	auto_silence_armed = false;
	memset(&auto_last_decision, 0, sizeof(auto_last_decision));
	auto_rounds = 0U;
	auto_switches = 0U;
	auto_deferrals = 0U;
	auto_phase_started_ms = now;
	auto_phase_deadline_ms = now;
	auto_cooldown_until_ms = now;
	auto_next_round_ms = now + ((ant_mode == ANTENNA_DIV_MODE_AUTO)
				 ? AUTO_FIRST_ROUND_DELAY_MS
				 : (uint32_t)CONFIG_ANT_DIV_AUTO_PERIOD_MS);
	/*
	 * Snapshot the lifetime counters instead of clearing them: a zero
	 * snapshot would divide the whole session's loss by its 2 s share and
	 * trip the trigger on the first window after boot or a mode change.
	 */
	loss_window_start_ms = now;
	loss_totals(&loss_window_rx, &loss_window_loss);
	auto_loss_rate_pmt = 0U;
	auto_loss_window_frames = 0U;
}

void antenna_div_reset_stats(void)
{
	antenna_div_policy_reset(&ant_stats);
	/*
	 * Unknown last rotation: a tracker whose first frame after the reset is
	 * already missing must not charge that gap to the abandoned port.
	 */
	memset(last_rot, 0xFF, sizeof(last_rot));
	rotation = 0U;
	packet_count = 0U;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
	auto_restart(window_start_ms);
}

void antenna_div_set_mode(enum antenna_div_mode mode)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_OFF:
	case ANTENNA_DIV_MODE_LOCK_ANT1:
	case ANTENNA_DIV_MODE_LOCK_ANT2:
	case ANTENNA_DIV_MODE_AUTO:
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		break;
	default:
		return;
	}

	ant_mode = mode;
	/* Same unknown-rotation marker as reset_stats(): cross-mode gaps are ambiguous. */
	memset(last_rot, 0xFF, sizeof(last_rot));
	rotation = 0U;
	packet_count = 0U;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
	auto_restart(window_start_ms);

	if (mode == ANTENNA_DIV_MODE_AUTO) {
		/*
		 * The console asked for adaptive operation: measure on the next
		 * 100 ms tick rather than waiting out AUTO_FIRST_ROUND_DELAY_MS again.
		 */
		auto_next_round_ms = window_start_ms;
	}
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

	/*
	 * The ESB payload carries the RADIO RSSISAMPLE attenuation as a positive
	 * magnitude; everything above this point works in dBm (stronger = larger),
	 * which is also what the console prints and what the policy compares.
	 */
	if (rssi > 0) {
		rssi = (int8_t)(-rssi);
	}

	auto_last_rx_ms = k_uptime_get_32();
	auto_silence_armed = true;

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
		/* AUTO switches from the maintenance thread, never from the ISR. */
		break;
	}
}

/* Retry esb_start_rx() after a switch left the receiver stopped. */
static void recover_rx(void)
{
	if (esb_radio_operation_begin() != 0) {
		return;
	}

	int err = esb_start_rx();

	esb_radio_operation_end();

	if (err == 0) {
		rx_down = false;
		gpio_ready = true;
		unavailable_reason = NULL;
		LOG_INF("Antenna diversity: RX restarted after a failed antenna switch");
	}
}

void antenna_div_service(void)
{
	uint32_t now;

	if (!gpio_ready) {
		/*
		 * A failed restart leaves the receiver stopped; retry on every tick so
		 * a transient failure cannot silence RX for a whole dwell.
		 */
		if (rx_down) {
			recover_rx();
		}
		return;
	}

	now = k_uptime_get_32();

	if (ant_mode == ANTENNA_DIV_MODE_AUTO) {
		update_loss_window(now);
		auto_advance(now);
		return;
	}

	if (ant_mode == ANTENNA_DIV_MODE_WINDOW) {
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

static void print_signed_db(int16_t db)
{
	printk("%s%d", (db < 0) ? "-" : "+", (int)((db < 0) ? -db : db));
}

void antenna_div_print_status(void)
{
	if (ant_mode != ANTENNA_DIV_MODE_AUTO) {
		/*
		 * In the manual modes service() performs the timed rotation; the
		 * adaptive state must not be advanced from the console thread.
		 */
		antenna_div_service();
	}

	printk("Antenna diversity: %s, mode=%s, current=ANT%u\n",
	       gpio_ready ? "enabled" : "DISABLED", antenna_div_mode_name(ant_mode),
	       (unsigned int)(current_ant + 1U));

	if (!gpio_ready) {
		printk("  reason: %s\n", antenna_div_unavailable_reason());
		return;
	}

	if (ant_mode == ANTENNA_DIV_MODE_AUTO) {
		printk("  auto: phase=%s champion=ANT%u winner=",
		       auto_phase_name(auto_phase), (unsigned int)(auto_champion + 1U));
		if (auto_last_decision.winner != 0U) {
			printk("ANT%u", (unsigned int)auto_last_decision.winner);
		} else {
			printk("none");
		}
		printk(" valid=%u support=%u%% median=",
		       (unsigned int)auto_last_decision.valid_trackers,
		       (unsigned int)auto_last_decision.support_pct);
		print_signed_db(auto_last_decision.median_delta_db);
		printk("dB rounds=%u switches=%u deferrals=%u loss=%u.%u%%\n",
		       (unsigned int)auto_rounds, (unsigned int)auto_switches,
		       (unsigned int)auto_deferrals,
		       (unsigned int)(auto_loss_rate_pmt / 10U),
		       (unsigned int)(auto_loss_rate_pmt % 10U));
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
