/*
 * SE2431L antenna diversity (ANT_SEL) measurement control.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef ANTENNA_DIV_H_
#define ANTENNA_DIV_H_

#include <stdbool.h>
#include <stdint.h>

#include "antenna_div_policy.h"

#if defined(CONFIG_ANT_DIV)

bool antenna_div_available(void);
const char *antenna_div_unavailable_reason(void);
void antenna_div_set_mode(enum antenna_div_mode mode);
enum antenna_div_mode antenna_div_get_mode(void);
/* Console name of a mode: set_ant_A / set_ant_B / set_ant_auto / set_ant_off. */
const char *antenna_div_mode_command_name(enum antenna_div_mode mode);
uint8_t antenna_div_current_antenna(void);

/* Called after an accepted ESB frame; gap marks a sequence gap before it. */
void antenna_div_note_packet(uint8_t tracker_id, int8_t rssi, bool gap);

void antenna_div_service(void);
void antenna_div_reset_stats(void);
void antenna_div_print_status(void);

#else

static inline bool antenna_div_available(void)
{
	return false;
}

static inline const char *antenna_div_unavailable_reason(void)
{
	return "CONFIG_ANT_DIV is disabled";
}

static inline void antenna_div_set_mode(enum antenna_div_mode mode)
{
	(void)mode;
}

static inline enum antenna_div_mode antenna_div_get_mode(void)
{
	return ANTENNA_DIV_MODE_OFF;
}

static inline const char *antenna_div_mode_command_name(enum antenna_div_mode mode)
{
	(void)mode;
	return "set_ant_off";
}

static inline uint8_t antenna_div_current_antenna(void)
{
	return 0U;
}

static inline void antenna_div_note_packet(uint8_t tracker_id, int8_t rssi, bool gap)
{
	(void)tracker_id;
	(void)rssi;
	(void)gap;
}

static inline void antenna_div_service(void)
{
}

static inline void antenna_div_reset_stats(void)
{
}

static inline void antenna_div_print_status(void)
{
}

#endif /* CONFIG_ANT_DIV */

#endif /* ANTENNA_DIV_H_ */
