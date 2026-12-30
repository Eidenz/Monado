// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps body trackers going while the base stations can't see them.
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_ins.hpp"
#include "fbt_model.hpp"
#include "fbt_types.hpp"

#include <array>
#include <compare>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace xrt::auxiliary::fbt {

struct Config
{
	ModelConfig model;
	InsConfig ins;
	TuningConfig tuning;

	bool use_imu{true};
	bool use_model{true};
	//! Learn sensor offsets and the tilt of the room.
	bool tune{true};
	//! Treat sudden jumps of a tracked pose as if the tracker was hidden.
	bool guard{false};

	//! A model that is off by more than this isn't used, meters per axis.
	double max_sigma{0.16};
	//! The model's error lasts this long, it can't be averaged away faster.
	double model_corr_s{1.2};
	//! Same without samples, where the model has to follow the motion alone.
	double model_corr_noimu_s{0.02};
	//! Pull of the model on a tracker that isn't moving, 0 for none.
	double rest_pull{0.02};
	//! Same for a foot on the ground: it takes its corrections in the next step.
	double stance_pull{0.02};
	//! Further off than this it gets pulled over regardless.
	double still_off_m{0.20};
	double stance_sigma{0.04};
	//! Only this close above the lowest height seen can it be a foot on the ground.
	double stance_height{0.12};
	//! How long samples alone are trusted with the position.
	double alone_s{0.4};
	//! Distance from the model, in sigmas, that shakes the filter's confidence.
	double doubt_sigmas{12};
	double doubt_p{0.15};
	double doubt_v{0.8};
	//! Let hidden trackers lean on the estimate of a hidden hip tracker.
	bool chain_hip{true};

	//! Corrections of a hidden tracker are spread over about this long.
	double smooth_s{0.1};

	//! Without any word on its rotation for this long, the body tells that too.
	double blind_after_s{0.15};
	//! Time to get from the last known rotation to the one that suits the body.
	double blind_ease_s{0.8};
	/*!
	 * How long to stand in for a tracker that disconnected. A body part on top
	 * of a tracker blocks the radio as well, which looks just like switching it
	 * off. Only as long as another tracker is still on.
	 */
	double off_max_s{120};

	//! Memory of a tracker that is off by more than this isn't about how it is worn now, meters.
	double memory_off{0.30};
	double memory_judge_s{5}; //!< In the first seconds, that is.
	//! Seconds to look before relying on it,
	double memory_check_s{2};
	//! and to find out whether two of them were worn the other way round.
	double memory_swap_s{20};
	double memory_swap_better{0.75};
	//! Seconds after which it is decided if one is this much better.
	double memory_swap_early_s{2.5};
	double memory_swap_clear{0.4};
	//! With fewer moments like this one, being off is no surprise.
	double familiar{0.5};
	//! What contradicts everything known for this long is no mistake, and gets learned.
	double misfit_learn_s{4};
	//! And when that doesn't help, the tracker must be somewhere else on the body.
	double misfit_forget_s{40};

	double retune_s{5};
	//! Sensor offset left after the tuning, m/s^2.
	double tuned_offset{0.08};
	double refit_s{10};
	double learn_hz{10};
	double settle_s{0.4};

	//! Back in sight: how long the pose has to make sense before it is used.
	double confirm_s{0.04};
	//! Longest wait for a pose that doesn't, after which it is used anyway.
	double confirm_far_s{1.0};
	double confirm_guard_s{5.0};
	//! This close to the estimate it makes sense without asking the model.
	double near_m{0.08};
	double blend_speed{1.5};
	double blend_min_s{0.12};
	double blend_max_s{1.0};

	double guard_jump_m{0.07};

	//! Set one value by name, for experiments. @return false if unknown.
	bool
	set(const std::string &name, double value);
};

/*!
 * Eases from the estimate back to the tracked pose. Lives with whoever hands
 * out the tracked poses, so those don't have to wait for the estimator.
 */
struct Handover
{
	int64_t start_ns{0};
	double duration_s{0};
	Vec3 dp{Vec3::Zero()};
	Quat dq{Quat::Identity()};

	//! @return false once it is over.
	bool
	apply(int64_t t_ns, Quat &q, Vec3 &p, Vec3 &v) const;
};

class Estimator
{
public:
	/*!
	 * @param background  Fit models on a thread of its own. Off, everything
	 *                    happens in @ref tick and repeats exactly.
	 */
	Estimator(const Config &config, bool background);
	~Estimator();

	void
	set_device(int dev, Kind kind);
	//! Positions before and after don't compare, start learning again.
	void
	room_changed();

	/*!
	 * What was learned in earlier sessions, to not start from nothing. Checked
	 * against what is seen now, the trackers may be strapped on differently.
	 *
	 * @param hip  Which device was worn on the hips, 0 if not known.
	 */
	void
	set_memory(std::vector<Snapshot> samples, int hip);
	//! What was learned this time, for the next.
	std::vector<Snapshot>
	learned()
	{
		return store.learned();
	}
	//! What is left of the memory, trackers that were worn the other way round put right.
	std::vector<Snapshot>
	remembered()
	{
		return store.remembered();
	}

	void
	on_pose(const PoseEvent &ev);
	void
	on_imu(const ImuEvent &ev);
	//! Run every few milliseconds, after feeding everything that arrived.
	void
	tick(int64_t now_ns);

	const Estimate &
	estimate(int dev) const
	{
		return devices[size_t(dev)].out;
	}

	//! @return true once per return to the tracked pose.
	bool
	take_handover(int dev, Handover &out);

	//! Which device is worn on the hips, 0 if not known yet.
	int
	hip() const
	{
		return hip_dev;
	}

	//! How far the room setup leans over, as far as known.
	double
	room_tilt_deg() const
	{
		return tuner.tilt_deg();
	}

	struct Info
	{
		Kind kind{Kind::NONE};
		int samples{0};
		double model_sigma{0};
		double recent_error{0};
		ImuCalibration::Result imu;
		double imu_rate{0};
		int losses{0};
		int guards{0};
		int dropped{0};
	};
	Info
	info(int dev);

private:
	struct ModelKey
	{
		int target;
		DeviceMask refs;
		bool blind; //!< Without the tracker's own rotation.

		auto
		operator<=>(const ModelKey &) const = default;
	};
	using ModelPtr = std::shared_ptr<const FittedModel>;

	struct HipVotes
	{
		int n{0};
		Vec3 mean{Vec3::Zero()};
		double var{0};
	};

	struct Device
	{
		Kind kind{Kind::NONE};
		bool have_pose{false};
		PoseEvent pose;       //!< The newest report, whatever its state.
		PoseEvent good;       //!< The newest tracked one.
		double ok_since{0};   //!< Start of the current tracked stretch, seconds.
		bool hidden{false};   //!< We are standing in for it.
		bool capable{false};  //!< Known well enough to stand in for it.
		double off_since{0};  //!< Disconnected while hidden.
		double turn_known{0}; //!< Last time anything told its rotation.
		bool blind{false};    //!< Its rotation comes from the body.
		double blind_since{0};
		Quat blind_dq{Quat::Identity()};
		double unanchored_since{0};
		Vec3 hold{Vec3::Zero()}; //!< Where it stands while holding.
		bool resting{false};
		bool planted{false};
		Vec3 smooth{Vec3::Zero()}; //!< Correction not shown yet.
		double last_tick{0};
		double return_since{0};  //!< The driver calls it tracked again.
		double sense_since{0};   //!< And it has made sense.
		bool by_guard{false};    //!< Hidden because of a jump.
		Ins ins{InsConfig{}};
		SampleClock clock;
		RailDetector rail;
		ImuCalibration calibration;
		ImuCalibration::Result imu;
		double next_calibration{0};
		SensorTuning tuning; //!< What the filter currently works with.
		Vec3 gravity{0, kGravity, 0};
		Vec3 last_acc{0, kGravity, 0};
		double next_window{0};
		double last_imu{-1};
		double imu_rate{0};
		int imu_count{0};
		double imu_count_since{0};
		double last_pose_fix{0};
		double last_model_fix{0};
		double floor{1e9};
		double reach{0}; //!< Furthest from the head so far.
		double error_var{0};
		bool error_known{false};
		double misfit{0}; //!< How long it hasn't fit the body, seconds.
		//! Working from memory, still to be checked.
		bool from_memory{false};
		int memory_checked{0};
		double memory_error{0}; //!< Average.
		HipVotes votes;
		Estimate out;
		Handover handover;
		bool handover_ready{false};
		int losses{0};
		int guards{0};
		int dropped{0};
	};

	struct FitRequest
	{
		ModelKey key;
		int hip;
		double now;
		int generation;
	};

	bool
	imu_live(const Device &d, double now) const;
	void
	hide(int dev, double now, bool by_guard);
	bool
	makes_sense(int dev, const PoseEvent &ev, double now);
	void
	show(int dev, double now, bool blend);
	bool
	capable(int dev, DeviceMask refs);
	//! Any tracker other than this one still connected.
	bool
	others_on(int dev) const;
	void
	retune();
	void
	learn(double now);
	void
	vote_hip(double now);
	void
	tick_hidden(int dev, double now);
	void
	correct_hidden(int dev, double now);
	bool
	predict(int dev,
	        double now,
	        bool allow_chain,
	        Vec3 &out,
	        double &sigma,
	        Mat3 *out_turn,
	        std::optional<Quat> *out_q);
	//! Where everything tracked was at a given moment, close to now.
	Snapshot
	snapshot(double now, double at, int except, bool with_estimated_hip) const;
	ModelPtr
	find_model(int target, DeviceMask available, bool blind, double now);
	void
	want_model(int target, DeviceMask refs, bool blind, double now, double max_age);
	void
	run_fits();
	void
	forget_device(int dev);
	void
	forget_models_of(int dev);
	void
	check_worn(const Snapshot &s);

	Config config;
	std::array<Device, kMaxDevices> devices;
	SampleStore store;
	SensorTuner tuner;
	int hip_dev{0};
	//! For two trackers: how far off they are as they are and the other way round.
	struct Worn
	{
		int n{0};
		double same{0};
		double other{0};
		bool decided{false};
	};
	std::map<std::pair<int, int>, Worn> worn;
	bool worn_open{false};
	double next_learn{0};
	double next_vote{0};
	double next_refit{0};
	double next_tune{0};

	std::mutex fit_mutex;
	std::condition_variable fit_cv;
	std::map<ModelKey, ModelPtr> models;
	std::map<ModelKey, double> requested;
	std::vector<FitRequest> queue;
	int generation{0};
	bool background;
	bool quit{false};
	std::thread worker;
};

} // namespace xrt::auxiliary::fbt
