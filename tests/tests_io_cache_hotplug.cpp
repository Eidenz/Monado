// Copyright 2026, Eidenz.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests that b_io_cache follows devices that are hotplugged (fork).
 *
 * Upstream's cache only notices a new layout when the roles change. This fork
 * appends devices to the system while clients are reading, mostly ones that
 * take no role (trackers), so the cache has to go stale on its own.
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_io_cache.h"
#include "xrt/xrt_space.h"
#include "xrt/xrt_system.h"
#include "xrt/xrt_tracking.h"

#include "util/u_device_id.h"
#include "util/u_tracking_origin.h"

#include "b_io_cache.h"
#include "b_space_overseer.h"

#include "catch_amalgamated.hpp"

#include <cstdio>
#include <vector>


namespace {

xrt_result_t
noop_update_inputs(xrt_device *xdev)
{
	return XRT_SUCCESS;
}

/*!
 * Stand-in for the fork's system devices: a list drivers append to, and roles
 * whose generation only moves when the test says a role changed hands.
 */
struct FakeSystem
{
	xrt_system_devices xsysd = {};
	xrt_system_roles roles = XRT_SYSTEM_ROLES_INIT;
	xrt_tracking_origin origin = {};
	xrt_space_overseer *xso = nullptr;
	xrt_io_cache *xic = nullptr;

	// Stable storage, the cache keeps pointers to the devices.
	xrt_device xdevs[4] = {};
	std::vector<xrt_input> inputs[4];
	xrt_output outputs[4] = {};

	static xrt_result_t
	get_roles(xrt_system_devices *xsysd, xrt_system_roles *out_roles)
	{
		FakeSystem *fs = (FakeSystem *)xsysd; // xsysd is the first member.
		*out_roles = fs->roles;
		return XRT_SUCCESS;
	}

	FakeSystem()
	{
		u_tracking_origin_init(&origin, XRT_TRACKING_TYPE_NONE, "Test Origin");
		roles.generation_id = 1;
		xsysd.get_roles = get_roles;
		xso = (xrt_space_overseer *)b_space_overseer_create(nullptr);
		REQUIRE(b_io_cache_create(&xsysd, xso, &xic) == XRT_SUCCESS);
	}

	~FakeSystem()
	{
		xrt_io_cache_destroy(&xic);
		xrt_space_overseer_destroy(&xso);
	}

	//! What a driver does on hotplug: fill the slot, then publish the count.
	void
	append(enum xrt_device_name name, uint32_t input_count, bool has_output)
	{
		uint32_t index = (uint32_t)xsysd.static_xdev_count;
		REQUIRE(index < 4);

		xrt_device &xdev = xdevs[index];
		xdev.name = name;
		xdev.tracking_origin = &origin;
		xdev.update_inputs = noop_update_inputs;
		u_device_id_assign(&xdev);
		snprintf(xdev.str, sizeof(xdev.str), "Device %u", index);

		set_input_count(index, input_count);

		if (has_output) {
			outputs[index].name = XRT_OUTPUT_NAME_INDEX_HAPTIC;
			xdev.outputs = &outputs[index];
			xdev.output_count = 1;
		}

		xsysd.static_xdevs[index] = &xdev;
		xsysd.static_xdev_count = index + 1;
	}

	void
	set_input_count(uint32_t index, uint32_t input_count)
	{
		inputs[index].assign(input_count, xrt_input{});
		for (uint32_t i = 0; i < input_count; i++) {
			inputs[index][i].active = true;
			inputs[index][i].name = XRT_INPUT_GENERIC_TRACKER_POSE;
		}
		xdevs[index].inputs = inputs[index].data();
		xdevs[index].input_count = input_count;
	}
};

//! What a client does each frame with the layout it last asked for.
xrt_result_t
read_with(xrt_io_cache *xic, const xrt_io_cache_info &info, bool *out_stale)
{
	// One spare element so a zero count still has somewhere to point.
	std::vector<xrt_input> inputs(info.input_count + 1);
	std::vector<xrt_output> outputs(info.output_count + 1);

	return xrt_io_cache_read( //
	    xic,                  //
	    info.generation_id,   //
	    info.input_count,     //
	    inputs.data(),        //
	    info.output_count,    //
	    outputs.data(),       //
	    out_stale);           //
}

} // namespace


TEST_CASE("io_cache_hotplug_stable_layout_is_not_stale")
{
	FakeSystem fs;
	fs.append(XRT_DEVICE_GENERIC_HMD, 1, false);
	fs.append(XRT_DEVICE_INDEX_CONTROLLER, 5, true);

	xrt_io_cache_info info = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &info) == XRT_SUCCESS);
	CHECK(info.generation_id != 0);
	CHECK(info.device_count == 2);
	CHECK(info.input_count == 6);
	CHECK(info.output_count == 1);

	bool stale = true;
	CHECK(read_with(fs.xic, info, &stale) == XRT_SUCCESS);
	CHECK_FALSE(stale);

	// Asking again without any change hands out the same generation.
	xrt_io_cache_info again = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &again) == XRT_SUCCESS);
	CHECK(again.generation_id == info.generation_id);

	stale = true;
	CHECK(read_with(fs.xic, info, &stale) == XRT_SUCCESS);
	CHECK_FALSE(stale);
}

TEST_CASE("io_cache_hotplug_device_without_role_makes_reads_stale")
{
	FakeSystem fs;
	fs.append(XRT_DEVICE_GENERIC_HMD, 1, false);

	xrt_io_cache_info before = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &before) == XRT_SUCCESS);

	// A tracker shows up: no role changes hands, the roles generation stays.
	fs.append(XRT_DEVICE_VIVE_TRACKER, 1, false);

	// The client's snapshot is out of date, which is not an error.
	bool stale = false;
	CHECK(read_with(fs.xic, before, &stale) == XRT_SUCCESS);
	CHECK(stale);

	xrt_io_cache_info after = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &after) == XRT_SUCCESS);
	CHECK(after.generation_id != before.generation_id);
	CHECK(after.device_count == 2);
	CHECK(after.input_count == 2);

	stale = true;
	CHECK(read_with(fs.xic, after, &stale) == XRT_SUCCESS);
	CHECK_FALSE(stale);
}

TEST_CASE("io_cache_hotplug_role_change_makes_reads_stale")
{
	FakeSystem fs;
	fs.append(XRT_DEVICE_GENERIC_HMD, 1, false);
	fs.append(XRT_DEVICE_INDEX_CONTROLLER, 5, true);

	xrt_io_cache_info before = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &before) == XRT_SUCCESS);
	CHECK(before.left == -1);

	fs.roles.left = 1;
	fs.roles.generation_id++;

	bool stale = false;
	CHECK(read_with(fs.xic, before, &stale) == XRT_SUCCESS);
	CHECK(stale);

	xrt_io_cache_info after = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &after) == XRT_SUCCESS);
	CHECK(after.generation_id != before.generation_id);
	CHECK(after.left == 1);
}

TEST_CASE("io_cache_hotplug_device_coming_back_with_more_inputs_makes_reads_stale")
{
	FakeSystem fs;
	fs.append(XRT_DEVICE_GENERIC_HMD, 1, false);
	// Published while off: activation failed, it has no inputs yet.
	fs.append(XRT_DEVICE_INDEX_CONTROLLER, 0, false);

	xrt_io_cache_info before = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &before) == XRT_SUCCESS);
	CHECK(before.input_count == 1);

	// Powered on again, same slot, now with its inputs.
	fs.set_input_count(1, 5);

	bool stale = false;
	CHECK(read_with(fs.xic, before, &stale) == XRT_SUCCESS);
	CHECK(stale);

	xrt_io_cache_info after = {};
	REQUIRE(xrt_io_cache_get_info(fs.xic, &after) == XRT_SUCCESS);
	CHECK(after.generation_id != before.generation_id);
	CHECK(after.input_count == 6);

	stale = true;
	CHECK(read_with(fs.xic, after, &stale) == XRT_SUCCESS);
	CHECK_FALSE(stale);
}
