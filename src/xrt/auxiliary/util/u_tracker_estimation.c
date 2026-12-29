// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Switches and status of the hidden tracker estimation.
 * @ingroup aux_util
 */

#include "u_tracker_estimation.h"

#include "util/u_debug.h"
#include "util/u_misc.h"

#include "xrt/xrt_device.h"

#include <pthread.h>

DEBUG_GET_ONCE_BOOL_OPTION(tracker_estimation, "XRT_TRACKER_ESTIMATION", false)
DEBUG_GET_ONCE_BOOL_OPTION(tracker_recording, "XRT_TRACKER_RECORDING", false)

// 0 = not read from the environment yet, 1 = on, 2 = off.
static xrt_atomic_s32_t enabled_state = 0;
static xrt_atomic_s32_t recording_state = 0;

static pthread_mutex_t states_mutex = PTHREAD_MUTEX_INITIALIZER;
static struct
{
	const struct xrt_device *xdev;
	enum u_tracker_estimation_state state;
} states[XRT_SYSTEM_MAX_DEVICES];

static bool
get_switch(xrt_atomic_s32_t *value, bool from_env)
{
	int32_t state = xrt_atomic_s32_load(value);
	if (state == 0) {
		// Only the first reader seeds it; a runtime set always wins.
		xrt_atomic_s32_cmpxchg(value, 0, from_env ? 1 : 2);
		state = xrt_atomic_s32_load(value);
	}
	return state == 1;
}

bool
u_tracker_estimation_get_enabled(void)
{
	return get_switch(&enabled_state, debug_get_bool_option_tracker_estimation());
}

void
u_tracker_estimation_set_enabled(bool enabled)
{
	xrt_atomic_s32_store(&enabled_state, enabled ? 1 : 2);
}

bool
u_tracker_estimation_get_recording(void)
{
	return get_switch(&recording_state, debug_get_bool_option_tracker_recording());
}

void
u_tracker_estimation_set_recording(bool recording)
{
	xrt_atomic_s32_store(&recording_state, recording ? 1 : 2);
}

enum u_tracker_estimation_state
u_tracker_estimation_get_state(const struct xrt_device *xdev)
{
	enum u_tracker_estimation_state state = U_TRACKER_ESTIMATION_NONE;

	pthread_mutex_lock(&states_mutex);
	for (size_t i = 0; i < ARRAY_SIZE(states); i++) {
		if (states[i].xdev == xdev) {
			state = states[i].state;
			break;
		}
	}
	pthread_mutex_unlock(&states_mutex);

	return state;
}

void
u_tracker_estimation_set_state(const struct xrt_device *xdev, enum u_tracker_estimation_state state)
{
	size_t slot = ARRAY_SIZE(states);

	pthread_mutex_lock(&states_mutex);
	for (size_t i = 0; i < ARRAY_SIZE(states); i++) {
		if (states[i].xdev == xdev) {
			slot = i;
			break;
		}
		if (states[i].xdev == NULL && slot == ARRAY_SIZE(states)) {
			slot = i;
		}
	}
	if (slot < ARRAY_SIZE(states)) {
		states[slot].xdev = state == U_TRACKER_ESTIMATION_NONE ? NULL : xdev;
		states[slot].state = state;
	}
	pthread_mutex_unlock(&states_mutex);
}
