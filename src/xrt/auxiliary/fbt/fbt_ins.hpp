// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Motion sensor side of the hidden tracker estimation: making sense of
 *         the raw samples, and carrying a pose forward with them.
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_types.hpp"

#include <deque>
#include <vector>

namespace xrt::auxiliary::fbt {

/*!
 * Finds out how raw sensor samples relate to the driver's poses: axes, units,
 * the sign of gravity and the delay between the two. None of that is
 * documented, so it is measured while the device is tracked.
 */
class ImuCalibration
{
public:
	struct Result
	{
		bool valid{false};
		Mat3 axes{Mat3::Identity()}; //!< Sensor to device axes.
		double gyro_scale{1};
		double accel_scale{1};
		double delay_s{0};     //!< How much later than the poses the samples are stamped.
		double correlation{0}; //!< 1 when gyro and poses agree perfectly.
		double tilt_deg{0};    //!< Average gravity direction error.
		int pairs{0};
		bool usual{false}; //!< Plain axes, as they come.
	};

	void
	add_pose(double t, const Quat &q);
	void
	add_imu(double t, const Vec3 &acc, const Vec3 &gyr);
	//! The device was not tracked for a while.
	void
	gap();

	//! Whether enough motion was seen to try.
	bool
	worth_trying() const;
	//! Whether there was enough to tell any axes apart, not just confirm the usual ones.
	bool
	turned_a_lot() const;

	//! @param snap  Round to plain axes and units when close, for live use.
	Result
	solve(bool snap) const;

	void
	clear();

private:
	struct PoseEntry
	{
		double t;
		Quat q;
		bool after_gap;
	};
	struct ImuEntry
	{
		double t;
		Vec3 acc;
		Vec3 gyr;
	};
	std::deque<PoseEntry> poses;
	std::deque<ImuEntry> imus;
	bool gap_pending{true};
	double turned{0};
};

//! Turns the driver's sample clock into ours, robust to late deliveries.
class SampleClock
{
public:
	//! @return seconds on the arrival clock.
	double
	map(double sample_time, double arrival_s);
	void
	reset()
	{
		started = false;
	}

private:
	bool started{false};
	double offset{0};
	double last_sample{0};
	double last_out{0};
};

/*!
 * Notices when samples hit the end of the sensor's range, like a foot stamping
 * on the ground. What the range is shows by the value that keeps coming back.
 */
class RailDetector
{
public:
	//! @return true if this sample is cut off.
	bool
	check(const Vec3 &raw_acc, uint32_t off_scale);

private:
	double rail{0};
	int hits{0};
};

struct InsConfig
{
	double accel_noise{0.06};   //!< m/s^2/sqrt(Hz)
	double accel_rel{0.01};     //!< Extra, share of the acceleration.
	double clipped_accel{60};   //!< How far off a cut off sample may be, m/s^2.
	double gyro_noise{0.002};   //!< rad/s/sqrt(Hz)
	double gyro_rel{0.004};     //!< Extra, share of the rotation rate.
	double accel_bias_walk{0.002};
	double gyro_bias_walk{0.0001};
	double pose_sigma_p{0.0015};
	double pose_sigma_q{0.003};
	double coast_accel{4.0};    //!< Without samples: how hard a body moves.
	double coast_damping_s{0.35};

	double stance_window_s{0.07};
	double stance_gyro{0.45};
	double stance_accel{0.7};
	//! Factor on the limits for staying still, as opposed to coming to rest.
	double still_slack{2.2};
	double rest_window_s{0.35};
	double rest_gyro{0.10};
	double rest_accel{0.18};
};

/*!
 * Strapdown navigation with an error state Kalman filter: position, velocity,
 * rotation and both sensor biases. Runs all the time, so that the biases are
 * known and nothing jumps when the optical tracking goes away.
 */
class Ins
{
public:
	explicit Ins(const InsConfig &config) : config(config) {}

	bool
	started() const
	{
		return running;
	}

	//! Start over from a known pose, sensor biases are kept.
	void
	reset(double t, const Quat &q, const Vec3 &p, const Vec3 &v);

	void
	stop()
	{
		running = false;
	}

	//! Calibrated sample in device axes and SI units.
	void
	imu(double t, const Vec3 &acc, const Vec3 &gyr, bool clipped);

	//! Advance without samples, slowing down.
	void
	coast(double t);

	//! A tracked pose, which may be a little older than the newest sample.
	void
	correct_pose(double t, const Quat &q, const Vec3 &p);

	//! How far a pose is from where the filter was at that time.
	double
	innovation(double t, const Vec3 &p) const;

	/*!
	 * @param turn  How the given position moves with our own rotation, for
	 *              positions that were worked out from it.
	 */
	void
	correct_position(const Vec3 &p, double sigma, const Mat3 &turn);
	void
	correct_velocity(const Vec3 &v, double sigma);
	//! Take over a rotation, while there are no samples.
	void
	set_rotation(const Quat &q, const Vec3 &w);
	void
	stop_moving();
	void
	clamp_height(double floor);
	void
	clamp_distance(const Vec3 &from, double max);

	//! Loosen position and velocity, the last optical poses may be off.
	void
	doubt(double sigma_p, double sigma_v);

	double
	position_sigma() const;

	/*!
	 * Not moving right now, as for a foot on the ground.
	 *
	 * @param already Whether it was until now, which takes more to end.
	 */
	bool
	stance(bool already) const;
	//! Not moving for a while.
	bool
	resting(bool already) const;

	double t{0};
	Quat q{Quat::Identity()};
	Vec3 p{Vec3::Zero()};
	Vec3 v{Vec3::Zero()};
	Vec3 w{Vec3::Zero()}; //!< Room space.
	Vec3 accel_bias{Vec3::Zero()};
	Vec3 gyro_bias{Vec3::Zero()};

private:
	using Mat15 = Eigen::Matrix<double, 15, 15>;
	using Vec15 = Eigen::Matrix<double, 15, 1>;

	struct Past
	{
		double t;
		Quat q;
		Vec3 p;
	};
	struct Still
	{
		double t;
		Vec3 acc;
		double gyro;
	};

	void
	propagate(double dt, const Vec3 &acc, const Vec3 &gyr);
	void
	correct(const Eigen::Matrix<double, 3, 15> &h, const Vec3 &residual, double sigma, double since);
	bool
	past_at(double at, Past &out) const;
	bool
	still(double window, double max_gyro, double max_accel) const;

	InsConfig config;
	bool running{false};
	bool have_bias{false};
	Mat15 cov{Mat15::Identity()};
	double pend_dt{0};
	double pend_clipped{0};
	Vec3 pend_acc{Vec3::Zero()};
	Vec3 pend_gyr{Vec3::Zero()};
	std::deque<Past> past;
	std::deque<Still> recent;
};

} // namespace xrt::auxiliary::fbt
