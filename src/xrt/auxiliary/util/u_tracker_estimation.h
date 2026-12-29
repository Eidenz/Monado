// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Switches and status of the hidden tracker estimation.
 *
 * The estimation lives in a driver and is steered over IPC, this sits between
 * the two so that neither has to know the other.
 *
 * @ingroup aux_util
 */

#pragma once

#include "xrt/xrt_compiler.h"

#ifdef __cplusplus
extern "C" {
#endif

struct xrt_device;

/*!
 * What is being done for a body tracker.
 *
 * @ingroup aux_util
 */
enum u_tracker_estimation_state
{
	//! Not a tracker that can be estimated.
	U_TRACKER_ESTIMATION_NONE = 0,
	//! Tracked, but not enough seen yet to stand in for it.
	U_TRACKER_ESTIMATION_LEARNING = 1,
	//! Tracked, and will be estimated once the base stations lose sight of it.
	U_TRACKER_ESTIMATION_READY = 2,
	//! Hidden, its position is estimated.
	U_TRACKER_ESTIMATION_ESTIMATING = 3,
	//! Hidden, with nothing to go by: standing still.
	U_TRACKER_ESTIMATION_HOLDING = 4,
};

/*!
 * Whether body trackers are estimated while no base station sees them.
 * Process-wide, defaults to off (env `XRT_TRACKER_ESTIMATION`), switched at
 * runtime through libmonado.
 *
 * @ingroup aux_util
 */
bool
u_tracker_estimation_get_enabled(void);

//! @ingroup aux_util
void
u_tracker_estimation_set_enabled(bool enabled);

/*!
 * Whether tracker data is being recorded to a file. Env `XRT_TRACKER_RECORDING`
 * starts with the service. The driver turns it off by itself if it can't write.
 *
 * @ingroup aux_util
 */
bool
u_tracker_estimation_get_recording(void);

//! @ingroup aux_util
void
u_tracker_estimation_set_recording(bool recording);

/*!
 * Get the status of one device, NONE if nobody ever set one.
 *
 * @ingroup aux_util
 */
enum u_tracker_estimation_state
u_tracker_estimation_get_state(const struct xrt_device *xdev);

/*!
 * Set the status of one device, NONE forgets it. Drivers have to do that before
 * the device is freed.
 *
 * @ingroup aux_util
 */
void
u_tracker_estimation_set_state(const struct xrt_device *xdev, enum u_tracker_estimation_state state);

#ifdef __cplusplus
}
#endif
