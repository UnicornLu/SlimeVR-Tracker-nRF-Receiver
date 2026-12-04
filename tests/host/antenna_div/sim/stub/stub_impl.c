/*
 * Minimal Zephyr kernel services needed by src/connection/antenna_div.c.
 *
 * Only what the module calls is implemented: k_uptime_get_32(), printk(),
 * the GPIO API (as static inlines in stub/zephyr/drivers/gpio.h) and the
 * LOG_* macros (stub/zephyr/logging/log.h).
 */
#include "stub_state.h"

#include <stdarg.h>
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
}

uint32_t k_uptime_get_32(void)
{
	return antdiv_stub.now_ms;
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
