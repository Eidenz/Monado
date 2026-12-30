// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps the room level, whatever the lighthouse driver thinks is up.
 *
 * The driver levels the whole room by a single base station: the one that got
 * the best score when the first device was found. Is that station's idea of up
 * wrong, everything leans, by another amount every time. It only changes its mind
 * for a better score that is more than a degree off.
 *
 * Here every motion sensor in the room gets a say instead, all the time.
 *
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_head.hpp"
#include "fbt_ins.hpp"
#include "fbt_types.hpp"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace xrt::auxiliary::fbt {

struct LevelConfig
{
	TuningConfig tuning;
	double settle_s{0.4};
	double retune_s{5};
	//! Same for the first minute, when every bit helps.
	double retune_early_s{1};
	double early_s{60};
	//! What was measured longer ago doesn't count any more.
	double forget_s{1200};
	double recent_s{45};
	int recent_windows{60};
	double known_deg{0.5}; //!< Good enough to go by.
	double floor_deg{0.1}; //!< It never gets better than this.
	double max_lean_deg{10};
	HeadLevelConfig head;
	double head_save_s{60}; //!< What was learned about its sensor in this time is worth keeping.
};

/*!
 * Measures which way is up with the motion sensors of all tracked devices.
 */
class LevelSensor
{
public:
	explicit LevelSensor(const LevelConfig &config) : config(config), tuner(config.tuning), head(config.head) {}

	//! @return true if it is a new one.
	bool
	set_device(int dev, Kind kind);
	void
	on_pose(const PoseEvent &ev);
	void
	on_imu(const ImuEvent &ev);
	//! Run every few milliseconds, after feeding everything that arrived.
	void
	tick(int64_t now_ns);
	//! The space the poses are in changed, start over.
	void
	clear();

	struct Up
	{
		Vec3 dir{0, 1, 0}; //!< In the space of the poses.
		double sigma_deg{0};
	};
	//! By everything measured lately.
	const std::optional<Up> &
	up() const
	{
		return overall;
	}
	//! By the last moments only: the stations may not agree on it all over the room.
	const std::optional<Up> &
	up_here() const
	{
		return recent;
	}
	//! For the headset alone, right now: it depends on which stations see it.
	const std::optional<Vec3> &
	up_head() const
	{
		return head.up();
	}
	//! What is known about the headset's sensor, once that is worth keeping.
	std::optional<HeadSensor>
	head_sensor() const;
	//! Gets smaller as more is learned about it.
	double
	head_unsure() const;
	//! Same from last time, so that it doesn't have to start over. Call after @ref set_device.
	void
	restore_head(const HeadSensor &sensor);
	//! How many devices have a say.
	int
	sources() const;

private:
	struct Device
	{
		Kind kind{Kind::NONE};
		SampleClock clock;
		ImuCalibration calibration;
		ImuCalibration::Result imu;
		double ok_since{0};
		double last_ok{0};
		bool ok{false};
		double next_calibration{0};
		double next_window{0};
	};

	LevelConfig config;
	SensorTuner tuner;
	HeadLevel head;
	double head_known_s{0}; //!< For how long.
	std::array<Device, kMaxDevices> devices;
	double first{0};
	double last_tick{0};
	double next_tune{0};
	std::optional<Up> overall;
	std::optional<Up> recent;
};

//! Which way is up as seen by one base station. Stays true until somebody touches it.
struct StationUp
{
	double distance{0}; //!< To the station the room is measured from, tells which one it is.
	Vec3 up{0, 1, 0};
	int sessions{0};
};

//! What is worth keeping until next time.
struct SavedLevel
{
	bool enabled{false};
	std::string universe;
	//! The room setup this belongs to.
	Quat room_q{Quat::Identity()};
	Vec3 room_p{Vec3::Zero()};
	//! Middle of the play space, from the reference station, in a level room.
	std::optional<Vec3> centre;
	std::vector<StationUp> stations;
	std::optional<HeadSensor> head;
};

struct RoomFrameConfig
{
	double fast_deg_s{0.5};  //!< Until the room is level for the first time.
	double slow_deg_s{0.05}; //!< Later, when somebody may be looking.
	double start_deg{0.25};  //!< Not worth moving the room for less.
	double done_deg{0.02};
	double here_deg{0.6}; //!< Same for a lean that is only there where the user is.
	double here_s{20};
	double settled_deg{0.25}; //!< Known this well, the middle of the room can be saved.
	double settled_s{30};
	double same_station_m{0.03};
	double follow_s{2.0}; //!< All devices hear about a new level within this time.
	//! The driver doesn't bother with less than a degree.
	double relevel_deg{0.5};

	double head_blend_s{4};  //!< For the headset's own level to come and go.
	double head_deg_s{5};    //!< It never turns faster than this.
	double head_max_deg{10}; //!< Further off is a mistake.
};

/*!
 * Places the driver's poses in the room.
 *
 * The driver's world has its origin at the reference station, which doesn't move.
 * Only its idea of up changes, so a level room around the same origin is the same
 * room every time, and that is where the middle of the play space is remembered.
 *
 * Not thread safe.
 */
class RoomFrame
{
public:
	//! From the driver's world to the room.
	struct Frames
	{
		Quat q{Quat::Identity()}; //!< For everybody to see.
		Vec3 p{Vec3::Zero()};
		//! For those who measure: leans like the driver's world did at first,
		//! and never moves.
		Quat steady_q{Quat::Identity()};
		Vec3 steady_p{Vec3::Zero()};
	};

	explicit RoomFrame(const RoomFrameConfig &config = {}) : config(config) {}

	void
	load(const SavedLevel &saved);
	//! What to save, see @ref take_changed.
	const SavedLevel &
	saved() const
	{
		return store;
	}
	//! @return true if there is something new to save since the last time.
	bool
	take_changed();

	/*!
	 * SteamVR's room setup, from the driver's world to the room.
	 *
	 * @param live  It was made just now, out of the poses we show.
	 */
	void
	set_room(const std::string &universe, const Quat &q, const Vec3 &p, bool live);

	//! @return true if the steady space is another one from now on.
	bool
	set_enabled(bool enabled);
	bool
	enabled() const
	{
		return on;
	}

	/*!
	 * Call for every pose.
	 *
	 * @param base_q  From the space the driver tracks this device in (which is
	 *                the view of one of the stations) to its world.
	 */
	Frames
	follow(int dev, const Quat &base_q, const Vec3 &base_p, double now);
	//! Same, for a pose that doesn't say.
	Frames
	current(int dev) const;
	//! @return false if nothing is known about the device.
	bool
	base(int dev, Quat &out_q, Vec3 &out_p) const;

	/*!
	 * Move towards what was measured.
	 *
	 * @param up    In the steady space, if known.
	 * @param here  Same, around the user.
	 * @param head  Same, for how the headset's poses are right now.
	 */
	void
	advance(double now,
	        const std::optional<LevelSensor::Up> &up,
	        const std::optional<LevelSensor::Up> &here,
	        const std::optional<Vec3> &head = std::nullopt);

	/*!
	 * What it takes to hold the headset straight in the room we show, on top of
	 * everything else. Its place stays the same.
	 */
	const Quat &
	head_turn() const
	{
		return head_q;
	}

	void
	set_head_sensor(const HeadSensor &sensor)
	{
		store.head = sensor;
		changed = true;
	}

	//! From the steady space, with the room setup, to what is shown.
	void
	steady_to_shown(Quat &q, Vec3 &p) const;
	//! The turn in that.
	Quat
	steady_turn() const;

	//! How far the driver's world leans, as far as corrected for.
	double
	lean_deg() const;
	//! Whether the room is level by now.
	bool
	level() const
	{
		return on && settled;
	}
	//! How often the driver changed its mind on what is up.
	int
	relevels() const
	{
		return relevel_count;
	}

private:
	struct Base
	{
		bool known{false};
		Quat q{Quat::Identity()};
		Vec3 p{Vec3::Zero()};
		Quat turned{Quat::Identity()}; //!< From the first level to the driver's current one.
		double turned_at{0};
		double seen{0};
	};

	void
	set_up(const Vec3 &up);
	void
	reset();
	void
	remember(double now, const Vec3 &measured);
	void
	straighten_head(double dt, const std::optional<Vec3> &head);

	RoomFrameConfig config;
	SavedLevel store;
	bool changed{false};
	bool on{false};

	std::string universe;
	Quat room_q{Quat::Identity()};
	Vec3 room_p{Vec3::Zero()};

	std::array<Base, kMaxDevices> bases;
	Quat turned{Quat::Identity()};
	double turned_at{0};
	int relevel_count{0};

	Vec3 up_now{0, 1, 0}; //!< Steady space without the room setup.
	Quat level_q{Quat::Identity()};
	Vec3 centre{Vec3::Zero()}; //!< Same space.
	bool started{false};       //!< Somebody has seen the room already.
	bool by_memory{false};
	Vec3 memory_up{0, 1, 0};
	bool follow_here{false};
	bool settled{false};
	bool moving{false};
	double good_since{0};
	double here_since{0};
	double last_advance{0};
	bool remembered{false};
	Vec3 head_off{Vec3::Zero()}; //!< Rotation vector, before blending.
	double head_share{0};
	Quat head_q{Quat::Identity()};
};

} // namespace xrt::auxiliary::fbt
