/*
 * Minimal stand-in for <zephyr/kernel.h>.
 *
 * k_uptime_get_32() is backed by antdiv_stub.now_ms, so a scenario can walk
 * the 49.7 day wrap deterministically. SYS_INIT() becomes a constructor, so
 * antenna_div_init() runs before main() exactly like POST_KERNEL does on
 * target.
 */
#ifndef ANTDIV_STUB_KERNEL_H_
#define ANTDIV_STUB_KERNEL_H_

#include <stdint.h>

#define PRE_KERNEL_1 0
#define POST_KERNEL 0
#define APPLICATION 0

uint32_t k_uptime_get_32(void);

#define SYS_INIT(fn, level, prio) static void antdiv_sys_init_##fn(void) __attribute__((constructor)); static void antdiv_sys_init_##fn(void) { (void)(level); (void)(prio); (void)fn(); }

#endif /* ANTDIV_STUB_KERNEL_H_ */
