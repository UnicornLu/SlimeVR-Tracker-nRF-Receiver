/*
 * Shared state for the host-side Zephyr stubs.
 *
 * The stub implementations live in stub_impl.c and are linked into the same
 * binary as the real src/connection/antenna_div.c. Keeping the fake hardware
 * in one struct lets each scenario snapshot and reset it deterministically.
 */
#ifndef ANTDIV_STUB_STATE_H_
#define ANTDIV_STUB_STATE_H_

#include <stddef.h>
#include <stdint.h>

/* Compile-time fault injection knobs, overridden with -D from run.py. */
#ifndef STUB_DEVICE_READY_DEFAULT
#define STUB_DEVICE_READY_DEFAULT 1
#endif

#ifndef STUB_CONFIGURE_RET_DEFAULT
#define STUB_CONFIGURE_RET_DEFAULT 0
#endif

struct antdiv_stub_state {
	uint32_t now_ms;      /* value returned by k_uptime_get_32() */
	int device_ready;     /* gpio_is_ready_dt() result */
	int configure_ret;    /* gpio_pin_configure_dt() result */
	int set_ret;          /* gpio_pin_set_dt() result */
	int ready_calls;
	int configure_calls;
	int set_calls;
	int configured;       /* configure succeeded at least once */
	int pin_value;        /* last level driven on ANT_SEL, -1 = never */
	int last_flags;
	char log[8192];       /* printk()/LOG_* output */
	size_t log_len;
	unsigned int dropped_logs;

	/*
	 * ESB radio-operation gate and RX restart used by the adaptive mode.
	 * Defaults let a scenario open a switch; a test can inject -EBUSY by
	 * setting radio_begin_ret, or model a restart failure with stop/start.
	 */
	int radio_begin_ret;
	int stop_rx_ret;
	int start_rx_ret;
	int channel_busy;
	int pairing_active;
	int radio_blocked;
	int radio_begin_calls;
	int radio_end_calls;
	int stop_rx_calls;
	int start_rx_calls;
};

extern struct antdiv_stub_state antdiv_stub;

void antdiv_stub_reset(void);
void antdiv_stub_logf(const char *fmt, ...);

#endif /* ANTDIV_STUB_STATE_H_ */
