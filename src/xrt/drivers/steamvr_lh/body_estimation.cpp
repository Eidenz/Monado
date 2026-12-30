// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Runs the hidden tracker estimation next to the lighthouse driver.
 * @ingroup drv_steamvr_lh
 */

#include "interfaces/context.hpp"
#include "device.hpp"

#include "body_estimation.hpp"
#include "room_level.hpp"

#include "os/os_time.h"

#include "util/u_debug.h"
#include "util/u_room_level.h"
#include "util/u_tracker_estimation.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <ctime>
#include <filesystem>

using namespace xrt::auxiliary::fbt;

#define BODY_INFO(...) U_LOG_IFL_I(log_level, __VA_ARGS__)
#define BODY_WARN(...) U_LOG_IFL_W(log_level, __VA_ARGS__)

DEBUG_GET_ONCE_OPTION(recording_dir, "XRT_TRACKER_RECORDING_DIR", nullptr)
DEBUG_GET_ONCE_NUM_OPTION(recording_max_mb, "XRT_TRACKER_RECORDING_MAX_MB", 4000)
DEBUG_GET_ONCE_BOOL_OPTION(lh_tracker_imu, "LH_TRACKER_IMU", true)
//! Tuning values for experiments: name=value,name=value
DEBUG_GET_ONCE_OPTION(estimation_tuning, "XRT_TRACKER_ESTIMATION_TUNING", nullptr)

namespace {

constexpr auto PERIOD = std::chrono::milliseconds(4);

Config
make_config(u_logging_level log_level)
{
	Config config;
	const char *tuning = debug_get_option_estimation_tuning();
	if (tuning == nullptr) {
		return config;
	}
	const std::string all = tuning;
	size_t at = 0;
	while (at < all.size()) {
		const size_t end = std::min(all.find(',', at), all.size());
		const std::string one = all.substr(at, end - at);
		const size_t eq = one.find('=');
		if (eq == std::string::npos || !config.set(one.substr(0, eq), std::atof(one.c_str() + eq + 1))) {
			U_LOG_IFL_W(log_level, "Tracker estimation: unknown tuning '%s'", one.c_str());
		} else {
			U_LOG_IFL_I(log_level, "Tracker estimation: tuning %s", one.c_str());
		}
		at = end + 1;
	}
	return config;
}

std::filesystem::path
recording_dir()
{
	if (const char *dir = debug_get_option_recording_dir(); dir != nullptr && dir[0] != '\0') {
		return dir;
	}
	return lighthouse_state_dir() / "tracker-recordings";
}

const char *
state_name(State s)
{
	switch (s) {
	case State::NONE: return "off";
	case State::LEARNING: return "learning";
	case State::READY: return "ready";
	case State::ESTIMATING: return "estimating";
	case State::HOLDING: return "holding";
	}
	return "?";
}

} // namespace

BodyEstimation::BodyEstimation(Context &ctx_, u_logging_level level) : ctx(ctx_), log_level(level) {}

BodyEstimation::~BodyEstimation()
{
	stop();
}

void
BodyEstimation::start()
{
	if (running.exchange(true)) {
		return;
	}
	thread = std::thread([this] { run(); });
}

void
BodyEstimation::stop()
{
	running = false;
	if (thread.joinable()) {
		thread.join();
	}
	is_active = false;
	recorder.stop();
}

/*
 *
 * From the driver's threads
 *
 */

void
BodyEstimation::add_pose(const PoseEvent &ev)
{
	std::lock_guard lk(queue_mutex);
	// Way more than ever piles up in one period, a stuck thread must not eat the memory.
	if (pose_queue.size() < 20000) {
		pose_queue.push_back(ev);
	}
}

void
BodyEstimation::room_changed()
{
	std::lock_guard lk(queue_mutex);
	room_queue = true;
}

void
BodyEstimation::driver_said(const char *text)
{
	const std::string_view t = text != nullptr ? text : "";
	bool about_room = false;
	for (const std::string_view word :
	     {"tilt", "universe", "BOOTSTRAPPED", "Moving base", "RELATIONSHIP", "to global"}) {
		about_room = about_room || t.find(word) != std::string_view::npos;
	}
	if (!about_room) {
		return;
	}
	std::lock_guard lk(queue_mutex);
	said.emplace_back(os_monotonic_get_ns(), std::string(t.substr(0, 300)));
	said_new++;
	if (said.size() > 300) {
		said.pop_front();
	}
	said_new = std::min(said_new, said.size());
}

vr::IOBufferHandle_t
BodyEstimation::open_samples(const char *path, uint32_t element_size)
{
	constexpr std::string_view prefix = "/devices/lighthouse/";
	constexpr std::string_view suffix = "/imu";
	const std::string_view p = path != nullptr ? path : "";
	if (!debug_get_bool_option_lh_tracker_imu() || element_size != sizeof(vr::ImuSample_t) ||
	    p.size() <= prefix.size() + suffix.size() || !p.starts_with(prefix) || !p.ends_with(suffix)) {
		return vr::k_ulInvalidIOBufferHandle;
	}
	const std::string serial{p.substr(prefix.size(), p.size() - prefix.size() - suffix.size())};

	std::lock_guard lk(channel_mutex);
	const size_t count = channel_count.load();
	for (size_t i = 0; i < count; i++) {
		if (channels[i].serial == serial) {
			return i + 1; // The device came back.
		}
	}
	if (count >= MAX_CHANNELS) {
		return vr::k_ulInvalidIOBufferHandle;
	}
	channels[count].serial = serial;
	channel_count.store(count + 1);
	next_refresh_ns = 0;
	return count + 1;
}

bool
BodyEstimation::wants_samples(vr::IOBufferHandle_t handle) const
{
	return active() && handle >= 1 && handle <= channel_count.load(std::memory_order_acquire) &&
	       channels[handle - 1].dev.load(std::memory_order_relaxed) >= 0;
}

void
BodyEstimation::add_samples(vr::IOBufferHandle_t handle, const void *data, uint32_t size)
{
	if (!wants_samples(handle) || data == nullptr) {
		return;
	}
	const int dev = channels[handle - 1].dev.load(std::memory_order_relaxed);
	const int64_t now = os_monotonic_get_ns();
	const auto *bytes = static_cast<const uint8_t *>(data);

	std::lock_guard lk(queue_mutex);
	for (uint32_t at = 0; at + sizeof(vr::ImuSample_t) <= size; at += sizeof(vr::ImuSample_t)) {
		vr::ImuSample_t s;
		std::memcpy(&s, bytes + at, sizeof(s));
		if (imu_queue.size() >= 50000) {
			return;
		}
		ImuEvent ev;
		ev.arrival_ns = now;
		ev.sample_time = s.fSampleTime;
		ev.dev = dev;
		ev.acc = Vec3(s.vAccel.v[0], s.vAccel.v[1], s.vAccel.v[2]);
		ev.gyr = Vec3(s.vGyro.v[0], s.vGyro.v[1], s.vGyro.v[2]);
		ev.off_scale = s.unOffScaleFlags;
		if (ev.acc.allFinite() && ev.gyr.allFinite()) {
			imu_queue.push_back(ev);
		}
	}
}

bool
BodyEstimation::write_properties(vr::PropertyContainerHandle_t container, const vr::PropertyWrite_t *batch, uint32_t count)
{
	if (container < FIRST_CONTAINER || container >= FIRST_CONTAINER + MAX_CHANNELS + 1) {
		return false;
	}
	const size_t index = size_t(container - FIRST_CONTAINER);
	std::lock_guard lk(channel_mutex);
	if (index < 1 || index > channel_count.load()) {
		return true;
	}
	for (uint32_t i = 0; batch != nullptr && i < count; i++) {
		size_t slot = 0;
		switch (batch[i].prop) {
		case vr::Prop_ImuFactoryGyroBias_Vector3: slot = 0; break;
		case vr::Prop_ImuFactoryGyroScale_Vector3: slot = 3; break;
		case vr::Prop_ImuFactoryAccelerometerBias_Vector3: slot = 6; break;
		case vr::Prop_ImuFactoryAccelerometerScale_Vector3: slot = 9; break;
		default: continue;
		}
		if (batch[i].pvBuffer != nullptr && batch[i].unBufferSize >= 3 * sizeof(float)) {
			std::memcpy(&channels[index - 1].factory[slot], batch[i].pvBuffer, 3 * sizeof(float));
		}
	}
	return true;
}

/*
 *
 * Our own thread
 *
 */

void
BodyEstimation::run()
{
	std::vector<PoseEvent> poses;
	std::vector<ImuEvent> imus;
	auto next = std::chrono::steady_clock::now();

	while (running.load()) {
		next += PERIOD;
		const auto now_tp = std::chrono::steady_clock::now();
		if (next < now_tp) {
			next = now_tp; // Fell behind, don't try to catch up in a burst.
		}
		std::this_thread::sleep_until(next);

		const int64_t now = os_monotonic_get_ns();
		follow_switches(now);
		if (!active()) {
			// Checking the switches now and then is all there is to do.
			next += std::chrono::milliseconds(100);
			continue;
		}
		if (now >= next_refresh_ns.load()) {
			next_refresh_ns = now + U_TIME_1S_IN_NS;
			refresh_devices(now);
		}

		bool room = false;
		{
			std::lock_guard lk(queue_mutex);
			poses.swap(pose_queue);
			imus.swap(imu_queue);
			std::swap(room, room_queue);
		}
		if (room) {
			recorder.add_room(now);
			if (estimator) {
				estimator->room_changed();
			}
			if (level) {
				level->clear();
			}
		}

		// In the order things arrived.
		size_t p = 0;
		size_t i = 0;
		while (p < poses.size() || i < imus.size()) {
			if (i < imus.size() && (p >= poses.size() || imus[i].arrival_ns <= poses[p].arrival_ns)) {
				if (recording) {
					recorder.add_imu(imus[i]);
				}
				if (estimator) {
					estimator->on_imu(imus[i]);
				}
				if (level) {
					level->on_imu(imus[i]);
				}
				i++;
			} else {
				if (recording) {
					recorder.add_pose(poses[p]);
				}
				if (estimator) {
					estimator->on_pose(poses[p]);
				}
				if (level) {
					level->on_pose(poses[p]);
				}
				p++;
			}
		}
		poses.clear();
		imus.clear();

		if (estimator) {
			estimator->tick(now);
			hand_out(now);
			log_status(now);
			if (now >= next_memory_save_ns) {
				next_memory_save_ns = now + 120 * U_TIME_1S_IN_NS;
				keep_memory(false);
			}
		}
		if (level) {
			keep_level(now);
		}
		if (recording) {
			record_room(now);
		}
	}

	// Leave the devices to the driver again.
	enabled = false;
	if (estimator) {
		hand_out(os_monotonic_get_ns());
		keep_memory(true);
	}
}

void
BodyEstimation::follow_switches(int64_t now_ns)
{
	const bool want_enabled = u_tracker_estimation_get_enabled();
	const bool want_recording = u_tracker_estimation_get_recording();

	if (want_enabled != enabled) {
		enabled = want_enabled;
		BODY_INFO("Tracker estimation: %s", enabled ? "on" : "off");
		if (enabled && !estimator) {
			config = make_config(log_level);
			estimator = std::make_unique<Estimator>(config, true);
			memory = load_body_memory(lighthouse_state_dir() / "body-memory.bin");
			memory_trackers = {};
			next_memory_save_ns = now_ns + 120 * U_TIME_1S_IN_NS;
			known.fill({});
			last_state.fill(State::NONE);
			next_refresh_ns = 0;
		}
		if (recording) {
			recorder.add_mark(now_ns, enabled ? "estimation on" : "estimation off");
		}
		// Switched off it keeps learning, so that it can be compared back and forth.
	}

	if (want_recording && !recording) {
		begin_recording(now_ns);
	} else if (recording && (!want_recording || !recorder.active())) {
		if (want_recording) {
			BODY_WARN("Tracker recording: stopped by itself, the disk is full or the file got too large");
			u_tracker_estimation_set_recording(false);
		}
		recorder.stop();
		recording = false;
		BODY_INFO("Tracker recording: saved %s", recorder.path().c_str());
	}

	const bool want_level = u_room_level_get_enabled();
	if (want_level != (level != nullptr)) {
		if (Device::set_leveling(want_level) && estimator) {
			estimator->room_changed();
		}
		if (want_level) {
			level = std::make_unique<LevelSensor>(LevelConfig{});
			for (int i = kHmd + 1; i < kMaxDevices; i++) {
				level->set_device(i, known[size_t(i)].kind);
			}
			known[kHmd] = {}; // Introduced again, with what is known from last time.
			next_refresh_ns = 0;
			was_level = false;
			was_headset = false;
			saved_unsure = 1;
			head_saved_ns = now_ns;
			u_room_level_set_state(U_ROOM_LEVEL_MEASURING, 0);
		} else {
			level.reset();
			u_room_level_set_state(U_ROOM_LEVEL_OFF, 0);
		}
		BODY_INFO("Room level: %s", want_level ? "on" : "off");
		if (const auto status = Device::advance_level(double(now_ns) * 1e-9, {}, {});
		    status.save && !save_room_level(*status.save)) {
			BODY_WARN("Room level: can't save it for the next time");
		}
	}
	is_active = estimator != nullptr || recording || level != nullptr;
}

void
BodyEstimation::keep_level(int64_t now_ns)
{
	level->tick(now_ns);
	const Device::LevelStatus status =
	    Device::advance_level(double(now_ns) * 1e-9, level->up(), level->up_here(), level->up_head());
	u_room_level_set_state(status.level ? U_ROOM_LEVEL_LEVEL : U_ROOM_LEVEL_MEASURING, float(status.lean_deg));

	char text[160];
	auto say = [&] {
		BODY_INFO("%s", text);
		if (recording) {
			recorder.add_mark(now_ns, text);
		}
	};
	if (status.level && !was_level) {
		std::snprintf(text, sizeof(text), "Room level: leaned over by %.1f degrees, corrected (%s)",
		              status.lean_deg, level->up() ? "measured" : "from last time");
		say();
	}
	was_level = status.level;
	if (status.relevels != last_relevels) {
		last_relevels = status.relevels;
		std::snprintf(text, sizeof(text), "Room level: the driver changed its mind about what is up, ignored");
		say();
	}
	if (status.save && !save_room_level(*status.save)) {
		BODY_WARN("Room level: can't save it for the next time");
	}

	const bool headset = level->up_head().has_value();
	if (headset != was_headset) {
		was_headset = headset;
		std::snprintf(text, sizeof(text), "Room level: the headset %s",
		              headset ? "keeps itself straight" : "follows the room");
		say();
	}
	if (now_ns >= next_head_save_ns) {
		next_head_save_ns = now_ns + 5 * U_TIME_1S_IN_NS;
		const double unsure = level->head_unsure();
		if (auto sensor = level->head_sensor();
		    sensor && !head_serial.empty() &&
		    (unsure < 0.75 * saved_unsure || now_ns > head_saved_ns + 600 * U_TIME_1S_IN_NS)) {
			sensor->serial = head_serial;
			Device::save_head_sensor(*sensor);
			saved_unsure = unsure;
			head_saved_ns = now_ns;
		}
	}
	if (recording && now_ns >= next_shown_record_ns) {
		next_shown_record_ns = now_ns + 20 * U_TIME_1MS_IN_NS;
		Quat q;
		Vec3 p;
		Quat head;
		Device::shown_frame(q, p, head);
		recorder.add_shown(now_ns, q, p, head);
	}
}

void
BodyEstimation::record_room(int64_t now_ns)
{
	for (int i = 0; i < kMaxDevices; i++) {
		RecordedBase &last = recorded_bases[size_t(i)];
		Quat q;
		Vec3 p;
		if (Device::room_base(i, q, p) && (!last.known || q.coeffs() != last.q.coeffs() || p != last.p)) {
			last = {true, q, p};
			recorder.add_base(now_ns, i, q, p);
		}
	}
	std::lock_guard lk(queue_mutex);
	for (size_t i = said.size() - said_new; i < said.size(); i++) {
		recorder.add_mark(said[i].first, "driver: " + said[i].second);
	}
	said_new = 0;
}

void
BodyEstimation::begin_recording(int64_t now_ns)
{
	const std::filesystem::path dir = recording_dir();
	std::error_code ec;
	std::filesystem::create_directories(dir, ec);

	char name[64];
	const std::time_t t = std::time(nullptr);
	std::tm tm = {};
	localtime_r(&t, &tm);
	std::strftime(name, sizeof(name), "trackers-%Y%m%d-%H%M%S.fbt", &tm);
	const std::string path = (dir / name).string();

	const auto space = std::filesystem::space(dir, ec);
	uint64_t limit = uint64_t(std::max<int64_t>(debug_get_num_option_recording_max_mb(), 1)) * 1000 * 1000;
	if (!ec) {
		// Leave some room for everybody else.
		constexpr uint64_t reserve = 2'000'000'000;
		limit = std::min(limit, space.available > reserve ? space.available - reserve : 0);
	}
	if (limit < 10'000'000 || !recorder.start(path, limit)) {
		BODY_WARN("Tracker recording: can't write %s", path.c_str());
		u_tracker_estimation_set_recording(false);
		return;
	}
	recording = true;
	known.fill({}); // Introduce every device to the new file.
	next_refresh_ns = 0;
	recorded_bases.fill({});
	{
		std::lock_guard lk(queue_mutex);
		said_new = said.size();
	}
	recorder.add_mark(now_ns, enabled ? "estimation on" : "estimation off");
	BODY_INFO("Tracker recording: writing %s", path.c_str());
}

void
BodyEstimation::give_memory(int64_t now_ns, const Serials &trackers)
{
	memory_trackers = trackers;
	if (!memory) {
		return;
	}
	std::vector<Snapshot> samples = memory->as_devices(trackers);
	int hip = 0;
	for (size_t i = 1; i < trackers.size(); i++) {
		if (!trackers[i].empty() && trackers[i] == memory->hip) {
			hip = int(i);
		}
	}
	if (samples.empty()) {
		return;
	}
	char text[96];
	std::snprintf(text, sizeof(text), "Tracker estimation: remembers %zu moments with these trackers",
	              samples.size());
	BODY_INFO("%s", text);
	if (recording) {
		recorder.add_mark(now_ns, text);
	}
	estimator->set_memory(std::move(samples), hip);
}

void
BodyEstimation::keep_memory(bool wait)
{
	constexpr size_t kLeast = 300; // Not worth it for less.
	constexpr size_t kMost = 3000;

	std::vector<Snapshot> learned = estimator->learned();
	const auto with_tracker = [](const Snapshot &s) { return (s.mask & ~1u) != 0; };
	if (size_t(std::count_if(learned.begin(), learned.end(), with_tracker)) >= kLeast) {
		// Always on top of what there was at the start, or this session would count again and again.
		auto save = [next = memory.value_or(BodyMemory{}), trackers = memory_trackers,
		             learned = std::move(learned), used = estimator->remembered(), hip = estimator->hip(),
		             level = log_level]() mutable {
			next.update(trackers, learned, used, hip, kMost);
			std::error_code ec;
			std::filesystem::create_directories(lighthouse_state_dir(), ec);
			if (!save_body_memory(lighthouse_state_dir() / "body-memory.bin", next)) {
				U_LOG_IFL_W(level, "Tracker estimation: can't save what was learned for the next time");
			}
		};
		if (memory_saving.valid()) {
			memory_saving.wait();
		}
		// The disk may take its time, the trackers can't wait for it.
		memory_saving = std::async(std::launch::async, std::move(save));
	}
	if (wait && memory_saving.valid()) {
		memory_saving.wait();
	}
}

void
BodyEstimation::refresh_devices(int64_t now_ns)
{
	std::array<std::string, kMaxDevices> serials;
	{
		std::lock_guard lk(ctx.devices_mut);
		for (int i = 0; i < kMaxDevices; i++) {
			const Device *dev = i == kHmd ? static_cast<const Device *>(ctx.hmd)
			                              : static_cast<const Device *>(ctx.controller[i - 1]);
			Kind kind = Kind::NONE;
			if (dev != nullptr) {
				if (i == kHmd) {
					kind = Kind::HMD;
				} else if (dev->name == XRT_DEVICE_VIVE_TRACKER) {
					kind = Kind::TRACKER;
				} else {
					kind = Kind::CONTROLLER;
				}
				serials[size_t(i)] = dev->serial;
			}
			Known &k = known[size_t(i)];
			if (k.device == dev && k.kind == kind) {
				continue;
			}
			k = {dev, kind};
			if (estimator) {
				estimator->set_device(i, kind);
			}
			if (level) {
				const bool is_new = level->set_device(i, kind);
				if (i == kHmd && dev != nullptr && is_new) {
					head_serial = dev->serial;
					if (const auto saved = Device::saved_head_sensor();
					    saved && saved->serial == head_serial) {
						level->restore_head(*saved);
					}
				}
			}
			if (recording && dev != nullptr) {
				RecordDevice r = {};
				r.kind = uint32_t(kind);
				std::snprintf(r.serial, sizeof(r.serial), "%.31s", dev->serial);
				std::snprintf(r.model, sizeof(r.model), "%.63s", dev->str);
				const xrt_pose local = dev->sensor_to_device();
				r.local_q[0] = local.orientation.x;
				r.local_q[1] = local.orientation.y;
				r.local_q[2] = local.orientation.z;
				r.local_q[3] = local.orientation.w;
				r.local_p[0] = local.position.x;
				r.local_p[1] = local.position.y;
				r.local_p[2] = local.position.z;
				{
					std::lock_guard clk(channel_mutex);
					for (size_t c = 0; c < channel_count.load(); c++) {
						if (channels[c].serial == dev->serial) {
							std::copy(channels[c].factory.begin(), channels[c].factory.end(),
							          r.imu_factory);
						}
					}
				}
				recorder.add_device(now_ns, i, r);
			}
		}
	}

	Serials trackers;
	for (size_t i = 1; i < trackers.size(); i++) {
		if (known[i].kind == Kind::TRACKER) {
			trackers[i] = serials[i];
		}
	}
	if (estimator && trackers != memory_trackers) {
		give_memory(now_ns, trackers);
	}

	std::lock_guard lk(channel_mutex);
	for (size_t c = 0; c < channel_count.load(); c++) {
		int found = -1;
		for (int i = 0; i < kMaxDevices; i++) {
			if (known[size_t(i)].kind != Kind::NONE && serials[size_t(i)] == channels[c].serial) {
				found = i;
			}
		}
		channels[c].dev.store(found, std::memory_order_relaxed);
	}
}

void
BodyEstimation::hand_out(int64_t now_ns)
{
	const bool record = recording && now_ns >= next_estimate_record_ns;
	if (record) {
		next_estimate_record_ns = now_ns + 10 * U_TIME_1MS_IN_NS;
	}

	std::lock_guard lk(ctx.devices_mut);
	for (int i = 1; i < kMaxDevices; i++) {
		Device *dev = static_cast<Device *>(ctx.controller[i - 1]);
		if (dev == nullptr || known[size_t(i)].kind != Kind::TRACKER || known[size_t(i)].device != dev) {
			continue;
		}
		const Estimate &est = estimator->estimate(i);
		const bool standing_in = est.state == State::ESTIMATING || est.state == State::HOLDING;

		Handover handover;
		if (estimator->take_handover(i, handover)) {
			dev->end_estimate(handover);
		}
		if (enabled && standing_in) {
			dev->push_estimate(est);
		} else if (!enabled) {
			dev->end_estimate({});
		}
		dev->estimation_armed.store(enabled && (standing_in || est.state == State::READY),
		                            std::memory_order_relaxed);
		dev->ease_jumps.store(enabled, std::memory_order_relaxed);
		dev->jump_guard.store(enabled && config.guard && est.state == State::READY ? float(config.guard_jump_m) : 0.f,
		                      std::memory_order_relaxed);
		u_tracker_estimation_set_state(dev, enabled ? u_tracker_estimation_state(est.state)
		                                            : U_TRACKER_ESTIMATION_NONE);

		if (record && standing_in) {
			recorder.add_estimate(now_ns, i, est);
		}
		if (last_state[size_t(i)] != est.state) {
			U_LOG_IFL_D(log_level, "Tracker estimation: %s %s -> %s", dev->serial,
			            state_name(last_state[size_t(i)]), state_name(est.state));
			last_state[size_t(i)] = est.state;
			if (recording) {
				recorder.add_estimate(now_ns, i, est);
			}
		}
	}
}

void
BodyEstimation::log_status(int64_t now_ns)
{
	if (estimator->hip() != last_hip) {
		last_hip = estimator->hip();
		if (last_hip != 0) {
			std::lock_guard lk(ctx.devices_mut);
			const Device *dev = ctx.controller[last_hip - 1];
			BODY_INFO("Tracker estimation: the hip tracker is %s", dev != nullptr ? dev->serial : "?");
		}
	}
	if (now_ns < next_status_ns) {
		return;
	}
	next_status_ns = now_ns + 30 * U_TIME_1S_IN_NS;
	BODY_INFO("Tracker estimation: the room setup leans over by %.1f degrees", estimator->room_tilt_deg());

	for (int i = 1; i < kMaxDevices; i++) {
		if (known[size_t(i)].kind != Kind::TRACKER) {
			continue;
		}
		const Estimator::Info info = estimator->info(i);
		std::string serial;
		{
			std::lock_guard lk(ctx.devices_mut);
			const Device *dev = ctx.controller[i - 1];
			if (dev == nullptr || !dev->connected.load(std::memory_order_relaxed)) {
				continue;
			}
			serial = dev->serial;
		}
		BODY_INFO("Tracker estimation: %s %s, %d samples, model error %.1f cm (lately %.1f), motion sensor %s "
		          "(%.0f/s, match %.3f, delay %.1f ms), hidden %d times",
		          serial.c_str(), state_name(estimator->estimate(i).state), info.samples, 100 * info.model_sigma,
		          100 * info.recent_error, info.imu.valid ? "ok" : (info.imu_rate > 0 ? "not understood yet" : "silent"),
		          info.imu_rate, info.imu.correlation, 1e3 * info.imu.delay_s, info.losses);
	}
}
