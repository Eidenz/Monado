// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Switch and status of the room levelling.
 * @ingroup aux_util
 */

#include "u_room_level.h"

#include "util/u_debug.h"

#include "xrt/xrt_config_os.h"

#include <stdlib.h>

DEBUG_GET_ONCE_BOOL_OPTION(room_leveling, "XRT_ROOM_LEVELING", false)

// 0 = nobody said anything yet, 1 = on, 2 = off.
static xrt_atomic_s32_t enabled_state = 0;
static xrt_atomic_s32_t level_state = U_ROOM_LEVEL_OFF;
static xrt_atomic_s32_t lean_millideg = 0;

bool
u_room_level_get_enabled(void)
{
	const int32_t state = xrt_atomic_s32_load(&enabled_state);
	return state == 0 ? debug_get_bool_option_room_leveling() : state == 1;
}

void
u_room_level_set_enabled(bool enabled)
{
	xrt_atomic_s32_store(&enabled_state, enabled ? 1 : 2);
}

void
u_room_level_restore(bool enabled)
{
	if (getenv("XRT_ROOM_LEVELING") == NULL) {
		xrt_atomic_s32_cmpxchg(&enabled_state, 0, enabled ? 1 : 2);
	}
}

enum u_room_level_state
u_room_level_get_state(float *out_lean_deg)
{
	if (out_lean_deg != NULL) {
		*out_lean_deg = (float)xrt_atomic_s32_load(&lean_millideg) / 1000.f;
	}
	return (enum u_room_level_state)xrt_atomic_s32_load(&level_state);
}

void
u_room_level_set_state(enum u_room_level_state state, float lean_deg)
{
	xrt_atomic_s32_store(&level_state, (int32_t)state);
	xrt_atomic_s32_store(&lean_millideg, (int32_t)(lean_deg * 1000.f));
}
