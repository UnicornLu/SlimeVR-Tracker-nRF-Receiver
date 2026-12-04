/*
 * Minimal stand-in for <zephyr/drivers/gpio.h>.
 *
 * gpio_pin_set_dt() only updates pin_value when the write "succeeds", so a
 * scenario can inject a failing write with antdiv_stub.set_ret and observe
 * that antenna_div.c ignores the error.
 */
#ifndef ANTDIV_STUB_GPIO_H_
#define ANTDIV_STUB_GPIO_H_

#include <stdint.h>

#include "../../stub_state.h"

#define GPIO_OUTPUT_INACTIVE 0
#define GPIO_ACTIVE_HIGH 0

struct gpio_dt_spec {
	int port;
	uint32_t pin;
	uint32_t dt_flags;
};

#define GPIO_DT_SPEC_GET(node_id, prop) { .port = 0, .pin = 15u, .dt_flags = 0u }

static inline int gpio_is_ready_dt(const struct gpio_dt_spec *spec)
{
	(void)spec;
	antdiv_stub.ready_calls++;

	return antdiv_stub.device_ready;
}

static inline int gpio_pin_configure_dt(const struct gpio_dt_spec *spec, int flags)
{
	(void)spec;
	antdiv_stub.configure_calls++;

	if (antdiv_stub.configure_ret != 0) {
		return antdiv_stub.configure_ret;
	}

	antdiv_stub.configured = 1;
	antdiv_stub.last_flags = flags;

	return 0;
}

static inline int gpio_pin_set_dt(const struct gpio_dt_spec *spec, int value)
{
	(void)spec;
	antdiv_stub.set_calls++;

	if (antdiv_stub.set_ret != 0) {
		return antdiv_stub.set_ret;
	}

	antdiv_stub.pin_value = (value != 0) ? 1 : 0;

	return 0;
}

#endif /* ANTDIV_STUB_GPIO_H_ */
