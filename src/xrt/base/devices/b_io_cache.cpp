// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Base implementation of @ref xrt_io_cache.
 * @ingroup base
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_space.h"
#include "xrt/xrt_system.h"

#include "util/u_debug.h"
#include "util/u_logging.h"
#include "util/u_misc.h"

#include "b_io_cache.h"
#include "b_io_cache.hpp"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <memory>


DEBUG_GET_ONCE_LOG_OPTION(io_cache_log, "B_IO_CACHE_LOG", U_LOGGING_INFO)

#define BIC_TRACE(...) U_LOG_IFL_T(debug_get_log_option_io_cache_log(), __VA_ARGS__)
#define BIC_DEBUG(...) U_LOG_IFL_D(debug_get_log_option_io_cache_log(), __VA_ARGS__)
#define BIC_INFO(...) U_LOG_IFL_I(debug_get_log_option_io_cache_log(), __VA_ARGS__)
#define BIC_WARN(...) U_LOG_IFL_W(debug_get_log_option_io_cache_log(), __VA_ARGS__)
#define BIC_ERROR(...) U_LOG_IFL_E(debug_get_log_option_io_cache_log(), __VA_ARGS__)

namespace {

static xrt_device *
resolve_xdev(xrt_system_devices *xsysd, xrt_device_id id)
{
	for (uint32_t i = 0; i < xsysd->static_xdev_count; i++) {
		xrt_device *xdev = xsysd->static_xdevs[i];
		if (xdev != nullptr && xdev->id.val == id.val) {
			return xdev;
		}
	}

	return nullptr;
}

/*
 * Device hotplug (fork): drivers append devices while clients read. The slot is
 * filled before the count is published, so loading the count once per call
 * gives a consistent prefix of the list to walk.
 */
static uint32_t
load_xdev_count(const xrt_system_devices *xsysd)
{
	size_t count = __atomic_load_n(&xsysd->static_xdev_count, __ATOMIC_ACQUIRE);

	return count > XRT_SYSTEM_MAX_DEVICES ? (uint32_t)XRT_SYSTEM_MAX_DEVICES : (uint32_t)count;
}

//! FNV-1a over one 64-bit value, used to build the layout signature.
static uint64_t
hash_u64(uint64_t hash, uint64_t value)
{
	for (int i = 0; i < 8; i++) {
		hash ^= (value >> (i * 8)) & 0xff;
		hash *= 0x100000001b3ULL;
	}

	return hash;
}

/*
 * Everything a client's snapshot arrays depend on: the roles, which devices
 * there are, and how many inputs and outputs each one has. Also totals them.
 */
static uint64_t
layout_signature(const xrt_system_devices *xsysd,
                 uint32_t xdev_count,
                 uint64_t roles_generation_id,
                 uint32_t *out_total_inputs,
                 uint32_t *out_total_outputs)
{
	uint64_t hash = 0xcbf29ce484222325ULL;
	uint32_t total_inputs = 0;
	uint32_t total_outputs = 0;

	hash = hash_u64(hash, roles_generation_id);

	for (uint32_t i = 0; i < xdev_count; i++) {
		const xrt_device *xdev = xsysd->static_xdevs[i];
		if (xdev == nullptr) {
			continue;
		}

		hash = hash_u64(hash, xdev->id.val);
		hash = hash_u64(hash, (uint64_t)xdev->name);
		hash = hash_u64(hash, (uint64_t)xdev->input_count);
		hash = hash_u64(hash, (uint64_t)xdev->output_count);

		total_inputs += (uint32_t)xdev->input_count;
		total_outputs += (uint32_t)xdev->output_count;
	}

	*out_total_inputs = total_inputs;
	*out_total_outputs = total_outputs;

	return hash;
}

static xrt_result_t
create_io_cache(xrt_system_devices *xsysd, xrt_space_overseer *xso, xrt_io_cache **out_xic)
{
	assert(xsysd != nullptr);
	assert(xso != nullptr);
	assert(out_xic != nullptr);

	*out_xic = nullptr;

	auto io_cache = std::make_unique<IoCache>(xsysd, xso);

	*out_xic = io_cache.release()->getXIC();

	BIC_INFO("Created io cache for %u static devices", (uint32_t)xsysd->static_xdev_count);

	return XRT_SUCCESS;
}

} // namespace

IoCache::IoCache(xrt_system_devices *xsysd, xrt_space_overseer *xso) : mSystemDevices(xsysd), mXso(xso) {}

uint64_t
IoCache::generationForSignature(uint64_t signature)
{
	std::lock_guard lk(mGenerationMutex);

	// Valid generations start at 1, so a zeroed snapshot is always stale.
	if (mGeneration == 0 || signature != mSignature) {
		mGeneration++;
		mSignature = signature;
	}

	return mGeneration;
}

xrt_result_t
IoCache::getInfo(xrt_io_cache_info *out_info)
{
	assert(out_info != nullptr);

	const uint32_t xdev_count = load_xdev_count(mSystemDevices);

	*out_info = {
	    .generation_id = 0,
	    .devices = {},
	    .device_count = 0,
	    .input_count = 0,
	    .output_count = 0,
	    .head = -1,
	    .eyes = -1,
	    .left = -1,
	    .right = -1,
	    .gamepad = -1,
	};

	/*
	 * Map from static_xdevs index to the compacted devices[] index (skips
	 * null slots); -1 means the static device is not present in the table.
	 */
	int32_t static_to_cache[XRT_SYSTEM_MAX_DEVICES];
	for (uint32_t i = 0; i < XRT_SYSTEM_MAX_DEVICES; i++) {
		static_to_cache[i] = -1;
	}

	uint32_t total_inputs = 0;
	uint32_t total_outputs = 0;

	for (uint32_t i = 0; i < xdev_count; i++) {
		xrt_device *xdev = mSystemDevices->static_xdevs[i];
		if (xdev == nullptr) {
			continue;
		}

		xrt_io_cache_device *dev = &out_info->devices[out_info->device_count];

		dev->id = xdev->id;
		dev->name = xdev->name;
		snprintf(dev->str, sizeof(dev->str), "%s", xdev->str);

		dev->first_input = total_inputs;
		dev->input_count = (uint32_t)xdev->input_count;
		dev->first_output = total_outputs;
		dev->output_count = (uint32_t)xdev->output_count;

		total_inputs += dev->input_count;
		total_outputs += dev->output_count;

		static_to_cache[i] = (int32_t)out_info->device_count;

		out_info->device_count++;
	}

	out_info->input_count = total_inputs;
	out_info->output_count = total_outputs;

	/*
	 * Device hotplug (fork): the generation follows the role assignment
	 * and the device layout above, which grows when a device is hotplugged
	 * and can change when a powered-off device comes back. A role index
	 * pointing past the devices walked above (a device appended since)
	 * maps to none; the next read is stale and the client asks again.
	 */
	xrt_system_roles roles = XRT_SYSTEM_ROLES_INIT;
	xrt_result_t xret = xrt_system_devices_get_roles(mSystemDevices, &roles);
	if (xret != XRT_SUCCESS) {
		BIC_WARN("Failed to get device roles: %i", xret);
		return xret;
	}

	uint64_t signature = 0xcbf29ce484222325ULL;
	signature = hash_u64(signature, roles.generation_id);
	for (uint32_t i = 0; i < out_info->device_count; i++) {
		const xrt_io_cache_device *dev = &out_info->devices[i];
		signature = hash_u64(signature, dev->id.val);
		signature = hash_u64(signature, (uint64_t)dev->name);
		signature = hash_u64(signature, (uint64_t)dev->input_count);
		signature = hash_u64(signature, (uint64_t)dev->output_count);
	}

	out_info->generation_id = generationForSignature(signature);

	if (roles.left >= 0 && roles.left < (int32_t)XRT_SYSTEM_MAX_DEVICES) {
		out_info->left = static_to_cache[roles.left];
	}
	if (roles.right >= 0 && roles.right < (int32_t)XRT_SYSTEM_MAX_DEVICES) {
		out_info->right = static_to_cache[roles.right];
	}
	if (roles.gamepad >= 0 && roles.gamepad < (int32_t)XRT_SYSTEM_MAX_DEVICES) {
		out_info->gamepad = static_to_cache[roles.gamepad];
	}

	/*
	 * Head and eyes are static roles stored as device pointers (not indices),
	 * so locate their compacted cache entry by device id. They are duplicated
	 * here so a consumer can resolve every top-level path from the cache.
	 */
	auto find_cache_index = [&](const xrt_device *xdev) -> int32_t {
		if (xdev == nullptr) {
			return -1;
		}
		for (uint32_t i = 0; i < out_info->device_count; i++) {
			if (out_info->devices[i].id.val == xdev->id.val) {
				return (int32_t)i;
			}
		}
		return -1;
	};
	out_info->head = find_cache_index(mSystemDevices->static_roles.head);
	out_info->eyes = find_cache_index(mSystemDevices->static_roles.eyes);

	return XRT_SUCCESS;
}

xrt_result_t
IoCache::read(uint64_t generation_id,
              uint32_t input_count,
              xrt_input *inputs,
              uint32_t output_count,
              xrt_output *outputs,
              bool *out_stale)
{
	assert(out_stale != nullptr);
	*out_stale = false;

	xrt_system_roles roles = XRT_SYSTEM_ROLES_INIT;
	xrt_result_t roles_ret = xrt_system_devices_get_roles(mSystemDevices, &roles);
	if (roles_ret != XRT_SUCCESS) {
		BIC_WARN("Failed to get device roles: %i", roles_ret);
		return roles_ret;
	}

	// Device hotplug (fork): see getInfo for what the generation follows.
	const uint32_t xdev_count = load_xdev_count(mSystemDevices);

	uint32_t total_inputs = 0;
	uint32_t total_outputs = 0;
	uint64_t signature = layout_signature( //
	    mSystemDevices,                    //
	    xdev_count,                        //
	    roles.generation_id,               //
	    &total_inputs,                     //
	    &total_outputs);                   //

	if (generation_id != generationForSignature(signature)) {
		*out_stale = true;
		return XRT_SUCCESS;
	}

	if (input_count != total_inputs || output_count != total_outputs) {
		return XRT_ERROR_INVALID_ARGUMENT;
	}

	uint32_t first_input = 0;
	uint32_t first_output = 0;

	for (uint32_t i = 0; i < xdev_count; i++) {
		xrt_device *xdev = mSystemDevices->static_xdevs[i];
		if (xdev == nullptr) {
			continue;
		}

		xrt_result_t xret = xrt_device_update_inputs(xdev);
		if (xret != XRT_SUCCESS) {
			BIC_WARN("Failed to update inputs for device '%s': %i", xdev->str, xret);
		}

		const uint32_t dev_input_count = (uint32_t)xdev->input_count;
		const uint32_t dev_output_count = (uint32_t)xdev->output_count;

		// A device changed under us since the totals above, never write past the caller's arrays.
		if (dev_input_count > input_count - first_input || dev_output_count > output_count - first_output) {
			*out_stale = true;
			return XRT_SUCCESS;
		}

		if (dev_input_count > 0) {
			memcpy(&inputs[first_input], xdev->inputs, dev_input_count * sizeof(xrt_input));
		}

		if (dev_output_count > 0) {
			memcpy(&outputs[first_output], xdev->outputs, dev_output_count * sizeof(xrt_output));
		}

		first_input += dev_input_count;
		first_output += dev_output_count;
	}

	return XRT_SUCCESS;
}

xrt_result_t
IoCache::createSpace(xrt_device_id id, xrt_input_name name, xrt_space **out_space)
{
	xrt_device *xdev = resolve_xdev(mSystemDevices, id);
	if (xdev == nullptr) {
		return XRT_ERROR_INVALID_ARGUMENT;
	}

	return xrt_space_overseer_create_pose_space(mXso, xdev, name, out_space);
}

xrt_result_t
IoCache::setOutput(xrt_device_id id, xrt_output_name name, const xrt_output_value *value)
{
	assert(value != nullptr);

	xrt_device *xdev = resolve_xdev(mSystemDevices, id);
	if (xdev == nullptr) {
		return XRT_ERROR_INVALID_ARGUMENT;
	}

	return xrt_device_set_output(xdev, name, value);
}

xrt_result_t
IoCache::getOutputLimits(xrt_device_id id, xrt_output_limits *out_limits)
{
	xrt_device *xdev = resolve_xdev(mSystemDevices, id);
	if (xdev == nullptr) {
		return XRT_ERROR_INVALID_ARGUMENT;
	}

	return xrt_device_get_output_limits(xdev, out_limits);
}

void
IoCache::destroyIoCache(struct xrt_io_cache *xic)
{
	delete IoCache::fromXIC(xic);
}


/*
 *
 * 'Exported' functions.
 *
 */

extern "C" xrt_result_t
b_io_cache_create(xrt_system_devices *xsysd, xrt_space_overseer *xso, xrt_io_cache **out_xic)
{
	return create_io_cache(xsysd, xso, out_xic);
}
