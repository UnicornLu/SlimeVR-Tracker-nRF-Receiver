/*
 * Minimal Zephyr kernel services needed by src/connection/antenna_div.c.
 *
 * Only what the module calls is implemented: k_uptime_get_32(), printk(),
 * the GPIO API (as static inlines in stub/zephyr/drivers/gpio.h) and the
 * LOG_* macros (stub/zephyr/logging/log.h).
 */
#include "stub_state.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

struct antdiv_stub_state antdiv_stub = {
	.now_ms = 0u,
	.device_ready = STUB_DEVICE_READY_DEFAULT,
	.configure_ret = STUB_CONFIGURE_RET_DEFAULT,
	.set_ret = 0,
	.pin_value = -1,
};

static int stub_vlogf(const char *fmt, va_list ap)
{
	size_t room;
	int n;

	if (antdiv_stub.log_len + 1u >= sizeof(antdiv_stub.log)) {
		antdiv_stub.dropped_logs++;
		return 0;
	}

	room = sizeof(antdiv_stub.log) - antdiv_stub.log_len;
	n = vsnprintf(antdiv_stub.log + antdiv_stub.log_len, room, fmt, ap);

	if (n < 0) {
		antdiv_stub.log[antdiv_stub.log_len] = '\0';
		antdiv_stub.dropped_logs++;
		return 0;
	}
	if ((size_t)n >= room) {
		antdiv_stub.log_len = sizeof(antdiv_stub.log) - 1u;
		antdiv_stub.dropped_logs++;
		return (int)(room - 1u);
	}

	antdiv_stub.log_len += (size_t)n;
	return n;
}

void antdiv_stub_logf(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	(void)stub_vlogf(fmt, ap);
	va_end(ap);
}

void antdiv_stub_reset(void)
{
	antdiv_stub.now_ms = 0u;
	antdiv_stub.ready_calls = 0;
	antdiv_stub.configure_calls = 0;
	antdiv_stub.set_calls = 0;
	antdiv_stub.log_len = 0u;
	antdiv_stub.dropped_logs = 0u;
	antdiv_stub.log[0] = '\0';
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
}

uint32_t k_uptime_get_32(void)
{
	return antdiv_stub.now_ms;
}

/*
 * ESB radio-operation gate and RX restart, as used by the adaptive mode. The
 * real implementations live in src/connection/esb.c; these stubs only count
 * calls and return the injected result.
 */
int esb_radio_operation_begin(void)
{
	antdiv_stub.radio_begin_calls++;

	return antdiv_stub.radio_begin_ret;
}

void esb_radio_operation_end(void)
{
	antdiv_stub.radio_end_calls++;
}

int esb_stop_rx(void)
{
	antdiv_stub.stop_rx_calls++;

	return antdiv_stub.stop_rx_ret;
}

int esb_start_rx(void)
{
	antdiv_stub.start_rx_calls++;

	return antdiv_stub.start_rx_ret;
}

bool esb_channel_is_busy(void)
{
	return antdiv_stub.channel_busy != 0;
}

bool esb_pairing_is_active(void)
{
	return antdiv_stub.pairing_active != 0;
}

bool esb_radio_operation_blocked(void)
{
	return antdiv_stub.radio_blocked != 0;
}

int printk(const char *fmt, ...)
{
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = stub_vlogf(fmt, ap);
	va_end(ap);

	return n;
}
