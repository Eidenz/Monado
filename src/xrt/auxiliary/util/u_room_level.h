// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Switch and status of the room levelling.
 *
 * The levelling lives in a driver and is steered over IPC, this sits between
 * the two so that neither has to know the other.
 *
 * @ingroup aux_util
 */

#pragma once

#include "xrt/xrt_compiler.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @ingroup aux_util
 */
enum u_room_level_state
{
	//! Off, or the driver in use has no such thing.
	U_ROOM_LEVEL_OFF = 0,
	//! Working out which way is up.
	U_ROOM_LEVEL_MEASURING = 1,
	//! The room is level.
	U_ROOM_LEVEL_LEVEL = 2,
};

/*!
 * Whether the room is kept level by the motion sensors of the devices in it, and
 * not by what the tracking system says is up. Process-wide, defaults to off (env
 * `XRT_ROOM_LEVELING`), switched at runtime through libmonado. The driver
 * remembers it until the next start.
 *
 * @ingroup aux_util
 */
bool
u_room_level_get_enabled(void);

//! @ingroup aux_util
void
u_room_level_set_enabled(bool enabled);

/*!
 * What it was last time. Neither the environment nor somebody who already
 * switched it is overruled.
 *
 * @ingroup aux_util
 */
void
u_room_level_restore(bool enabled);

/*!
 * @param[out] out_lean_deg How far the tracking system's idea of up is off.
 *
 * @ingroup aux_util
 */
enum u_room_level_state
u_room_level_get_state(float *out_lean_deg);

//! For the driver. @ingroup aux_util
void
u_room_level_set_state(enum u_room_level_state state, float lean_deg);

#ifdef __cplusplus
}
#endif
