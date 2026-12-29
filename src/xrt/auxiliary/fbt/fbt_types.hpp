// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Shared types of the hidden tracker estimation.
 * @ingroup aux_fbt
 */

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>

namespace xrt::auxiliary::fbt {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

//! Device 0 is the headset, the others follow the lighthouse driver's indices.
constexpr int kMaxDevices = 17;
constexpr int kHmd = 0;

constexpr double kGravity = 9.80665;

enum class Kind : uint8_t
{
	NONE = 0,
	HMD = 1,
	CONTROLLER = 2,
	TRACKER = 3,
};

//! How much of a device's pose the lighthouse driver stands behind.
enum class Track : uint8_t
{
	OFF = 0,      //!< Disconnected or powered off.
	INVALID = 1,  //!< Connected, the driver says the pose is not usable.
	DEGRADED = 2, //!< Rotation only or out of range: the position is a guess.
	OK = 3,       //!< Position and rotation are optically tracked.
};

/*!
 * One pose report, in room space (gravity aligned, Y up) and of the point the
 * driver tracks, which is the motion sensor.
 */
struct PoseEvent
{
	int64_t arrival_ns{0};
	int64_t t_ns{0}; //!< When the pose was true.
	int dev{0};
	Track track{Track::OFF};
	int32_t result{0}; //!< The driver's own vr::ETrackingResult.
	Quat q{Quat::Identity()};
	Vec3 p{Vec3::Zero()};
	Vec3 v{Vec3::Zero()}; //!< Room space, m/s.
	Vec3 w{Vec3::Zero()}; //!< Room space, rad/s.
};

//! One raw motion sensor sample.
struct ImuEvent
{
	int64_t arrival_ns{0};
	double sample_time{0}; //!< The driver's own clock, seconds.
	int dev{0};
	Vec3 acc{Vec3::Zero()};
	Vec3 gyr{Vec3::Zero()};
	uint32_t off_scale{0};
};

//! What the estimator currently does for a tracker.
enum class State : uint8_t
{
	NONE = 0,       //!< Not a tracker we look after.
	LEARNING = 1,   //!< Tracked, not enough seen yet to stand in for it.
	READY = 2,      //!< Tracked, and can be estimated as soon as it is hidden.
	ESTIMATING = 3, //!< Hidden, its position is estimated.
	HOLDING = 4,    //!< Hidden and nothing to go by: standing still.
};

struct Estimate
{
	State state{State::NONE};
	int64_t t_ns{0};
	Quat q{Quat::Identity()};
	Vec3 p{Vec3::Zero()};
	Vec3 v{Vec3::Zero()};
	Vec3 w{Vec3::Zero()};
	double sigma{0}; //!< Expected position error, meters.
};

inline Mat3
skew(const Vec3 &v)
{
	Mat3 m;
	m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
	return m;
}

inline Quat
quat_exp(const Vec3 &r)
{
	const double a = r.norm();
	if (a < 1e-9) {
		return Quat(1, r.x() / 2, r.y() / 2, r.z() / 2).normalized();
	}
	const Vec3 s = r * (std::sin(a / 2) / a);
	return Quat(std::cos(a / 2), s.x(), s.y(), s.z());
}

inline Vec3
quat_log(Quat q)
{
	if (q.w() < 0) {
		q.coeffs() = -q.coeffs();
	}
	const double s = q.vec().norm();
	if (s < 1e-9) {
		return 2 * q.vec();
	}
	return q.vec() * (2 * std::atan2(s, q.w()) / s);
}

} // namespace xrt::auxiliary::fbt
