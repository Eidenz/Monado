// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Learned relation between a tracker and the rest of the body.
 *
 * Two layers, both linear and both solved in one go from the samples seen while
 * everything was tracked:
 *
 * - Joints: the tracker is held by the other devices as if through ball joints.
 *   Few numbers, turns with the body, so it also holds in poses never seen.
 * - Correction: a ridge regression on what the joints get wrong, from the
 *   directions of everything as seen from the head and from the hips. Better in
 *   poses it knows, and faded out in the ones it doesn't.
 *
 * The regression on all devices at once follows the work of the OpenUT project
 * (https://github.com/Rytaryu/OpenUT, MIT), no code is taken from it.
 *
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_types.hpp"

#include <array>
#include <memory>
#include <mutex>
#include <vector>

namespace xrt::auxiliary::fbt {

using DeviceMask = uint32_t;

//! Where every device was at one moment, only the ones in the mask are valid.
struct Snapshot
{
	double t{0}; //!< Seconds.
	DeviceMask mask{0};
	std::array<Eigen::Quaternionf, kMaxDevices> q;
	std::array<Eigen::Vector3f, kMaxDevices> p;

	bool
	has(int dev) const
	{
		return (mask >> dev) & 1;
	}
};

//! The same moment, had these two been worn the other way round.
Snapshot
swapped(const Snapshot &snap, int a, int b);

struct ModelConfig
{
	double ridge{1e-3};
	double joint_ridge{1e-4};
	//! Leverage at which the correction counts half.
	double leverage_half{1.0};
	int min_samples{250};
	size_t max_samples{6000};
	//! Forgetting time, seconds: straps move over a session.
	double forget_s{2400};
	//! What the oldest samples still count, and those from earlier sessions.
	double old_weight{0.15};
	//! Residuals above this many sigmas count less.
	double huber{2.0};

	/*
	 * One formula doesn't suit all postures. What it got wrong in the most similar
	 * moments is added on top.
	 */
	bool similar{true};
	//! How far apart is similar: heights and distances,
	double similar_m{0.25};
	//! and directions.
	double similar_turn{0.6};
	//! It takes this many of them to believe it half.
	double similar_half{0.3};
};

//! Predicts one tracker from one set of other devices.
class FittedModel
{
public:
	int target{0};
	DeviceMask refs{0};
	int hip{0}; //!< Device worn on the hips or 0 if unknown.
	//! Doesn't know the tracker's own rotation, and predicts that as well.
	bool blind{false};
	int samples{0};
	double fit_time{0};
	double sigma{1}; //!< Typical error per axis on the samples, meters.

	/*!
	 * @param snap  Needs the headset and all of @ref refs.
	 * @param q     The tracker's own rotation, not used by blind ones.
	 * @param out_sigma  Expected error per axis, grows in unknown poses.
	 * @param out_q  The rotation, only from blind ones.
	 */
	Vec3
	predict(const Snapshot &snap, const Quat &q, double *out_sigma, Quat *out_q = nullptr) const;

	//! Same by earlier sessions, without putting it right by what was seen in this one.
	Vec3
	predict_by_memory(const Snapshot &snap, const Quat &q) const;

	//! How many moments like this it was made from, going by everything but the tracker itself.
	double
	familiar(const Snapshot &snap) const;

private:
	friend class SampleStore;
	std::vector<int> ref_list;
	Eigen::VectorXd joints;
	Eigen::MatrixXd correction; //!< features x 3, blind ones have 6 more for the rotation
	Eigen::MatrixXd inverse;    //!< For the leverage.
	double leverage_half{1};

	//! What is compared to find similar moments, one per row.
	Eigen::MatrixXf moments;
	Eigen::MatrixXf missed; //!< By how much, same as the correction.
	long first_new{0};      //!< Those before are from earlier sessions.
	ModelConfig config;

	Eigen::VectorXf
	moment(const Snapshot &snap, const Mat3 &heading, const Mat3 *own) const;
	//! @param out  What to add to the correction.
	void
	recall(const Eigen::VectorXf &now, bool only_memory, Eigen::VectorXd &out) const;
	Vec3
	predict(const Snapshot &snap, const Quat &q, bool only_memory, double *out_sigma, Quat *out_q) const;
};

/*!
 * Remembers poses while they are tracked and fits models from them. Adding is
 * cheap, fitting takes milliseconds and may run on another thread.
 */
class SampleStore
{
public:
	explicit SampleStore(const ModelConfig &config) : config(config) {}

	//! Kept only if it differs from the previous one.
	bool
	add(const Snapshot &snap);

	//! Forget one device, after it was taken off or moved on the body.
	void
	drop_device(int dev);

	void
	clear();

	//! Samples from earlier sessions, replaces the ones from before.
	void
	set_memory(std::vector<Snapshot> samples);
	//! Same as @ref drop_device, for those only.
	void
	drop_memory(int dev);
	//! Two devices were worn the other way round then.
	void
	swap_memory(int a, int b);
	//! What was learned this time.
	std::vector<Snapshot>
	learned();
	//! What is left of @ref set_memory.
	std::vector<Snapshot>
	remembered();

	size_t
	size();

	//! How many samples hold all of these devices.
	int
	count(DeviceMask mask);

	//! @return null with too few samples.
	std::shared_ptr<const FittedModel>
	fit(int target, DeviceMask refs, bool blind, int hip, double now);

private:
	ModelConfig config;
	std::mutex mutex;
	std::vector<Snapshot> samples;
	std::vector<Snapshot> memory;
	Snapshot last{};
	uint32_t rng{12345};
};

/*!
 * Picks what to remember. Hours of standing around must not push out the few
 * samples there are of lying down.
 *
 * @param newer  Goes first, in the order of time.
 * @param most   In total.
 */
std::vector<Snapshot>
pick_memory(const std::vector<Snapshot> &newer, const std::vector<Snapshot> &older, size_t most);

/*!
 * The heading of a rotation: a rotation about the up axis only, that keeps
 * working when looking straight up or down.
 */
Mat3
heading_of(const Mat3 &r);

} // namespace xrt::auxiliary::fbt
