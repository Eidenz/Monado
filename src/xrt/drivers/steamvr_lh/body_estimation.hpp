// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Runs the hidden tracker estimation next to the lighthouse driver.
 * @ingroup drv_steamvr_lh
 */

#pragma once

#include "fbt/fbt_estimator.hpp"
#include "fbt/fbt_level.hpp"
#include "fbt/fbt_memory.hpp"
#include "fbt/fbt_record.hpp"

#include "util/u_logging.h"

#include "openvr_driver.h"

#include <array>
#include <atomic>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

class Context;
class Device;

/*!
 * Collects poses and motion samples on the driver's threads, does all the work
 * on a thread of its own, and hands estimates to the devices.
 *
 * Costs nothing but a few checks while both the estimation and the recording
 * are off (see u_tracker_estimation.h).
 */
class BodyEstimation
{
public:
	//! Property containers the driver gets for its motion sample channels.
	static constexpr vr::PropertyContainerHandle_t FIRST_CONTAINER = 0x10000;

	BodyEstimation(Context &ctx, u_logging_level level);
	~BodyEstimation();

	void
	start();
	void
	stop();

	//! Whether anybody wants to hear about poses and samples.
	bool
	active() const
	{
		return is_active.load(std::memory_order_relaxed);
	}

	//! Called for every pose of every device, only copies.
	void
	add_pose(const xrt::auxiliary::fbt::PoseEvent &ev);

	void
	room_changed();

	//! What the driver logs. The part about the room is worth keeping with a recording.
	void
	driver_said(const char *text);

	/*
	 * Motion samples, straight from the driver.
	 */

	//! @return the channel's handle, 0 if the path isn't a motion sensor.
	vr::IOBufferHandle_t
	open_samples(const char *path, uint32_t element_size);
	bool
	wants_samples(vr::IOBufferHandle_t handle) const;
	void
	add_samples(vr::IOBufferHandle_t handle, const void *data, uint32_t size);
	//! @return false if it isn't one of our containers.
	bool
	write_properties(vr::PropertyContainerHandle_t container, const vr::PropertyWrite_t *batch, uint32_t count);

private:
	static constexpr size_t MAX_CHANNELS = 32;
	struct Channel
	{
		std::string serial;
		//! Index of the device in poses, -1 while unknown or not of interest.
		std::atomic<int> dev{-1};
		std::array<float, 12> factory{};
	};

	struct Known
	{
		const Device *device{nullptr};
		xrt::auxiliary::fbt::Kind kind{xrt::auxiliary::fbt::Kind::NONE};
	};

	void
	run();
	void
	refresh_devices(int64_t now_ns);
	void
	follow_switches(int64_t now_ns);
	void
	hand_out(int64_t now_ns);
	void
	log_status(int64_t now_ns);
	void
	keep_level(int64_t now_ns);
	void
	record_room(int64_t now_ns);
	void
	begin_recording(int64_t now_ns);
	//! Give the estimator what is known from earlier sessions, for the trackers that are there.
	void
	give_memory(int64_t now_ns, const xrt::auxiliary::fbt::Serials &trackers);
	//! Keep what was learned for the next session.
	void
	keep_memory(bool wait);

	Context &ctx;
	const u_logging_level log_level;

	std::atomic<bool> running{false};
	std::atomic<bool> is_active{false};
	std::thread thread;

	std::mutex queue_mutex;
	std::vector<xrt::auxiliary::fbt::PoseEvent> pose_queue;
	std::vector<xrt::auxiliary::fbt::ImuEvent> imu_queue;
	bool room_queue{false};
	//! The latest of @ref driver_said, by time.
	std::deque<std::pair<int64_t, std::string>> said;
	size_t said_new{0}; //!< How many of them weren't recorded yet.

	mutable std::mutex channel_mutex;
	std::array<Channel, MAX_CHANNELS> channels;
	std::atomic<size_t> channel_count{0};
	std::atomic<int64_t> next_refresh_ns{0};

	// Only touched by our own thread.
	xrt::auxiliary::fbt::Config config;
	std::unique_ptr<xrt::auxiliary::fbt::Estimator> estimator;
	xrt::auxiliary::fbt::Recorder recorder;
	std::array<Known, xrt::auxiliary::fbt::kMaxDevices> known;
	std::array<xrt::auxiliary::fbt::State, xrt::auxiliary::fbt::kMaxDevices> last_state{};
	bool enabled{false};
	bool recording{false};
	//! While the room is kept level.
	std::unique_ptr<xrt::auxiliary::fbt::LevelSensor> level;
	bool was_level{false};
	bool was_headset{false};
	int last_relevels{0};
	std::string head_serial;
	int64_t next_head_save_ns{0};
	int64_t head_saved_ns{0};
	double saved_unsure{1};
	int64_t next_shown_record_ns{0};
	struct RecordedBase
	{
		bool known{false};
		xrt::auxiliary::fbt::Quat q{xrt::auxiliary::fbt::Quat::Identity()};
		xrt::auxiliary::fbt::Vec3 p{xrt::auxiliary::fbt::Vec3::Zero()};
	};
	std::array<RecordedBase, xrt::auxiliary::fbt::kMaxDevices> recorded_bases;
	//! As it was at the start, see @ref give_memory.
	std::optional<xrt::auxiliary::fbt::BodyMemory> memory;
	xrt::auxiliary::fbt::Serials memory_trackers;
	int64_t next_memory_save_ns{0};
	std::future<void> memory_saving;
	int64_t next_status_ns{0};
	int64_t next_estimate_record_ns{0};
	int last_hip{0};
};
