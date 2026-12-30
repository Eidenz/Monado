// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Which way is up for the headset, right now.
 *
 * The lighthouse driver knows only roughly how its base stations hang towards
 * each other. It is easily off by some degrees, so a device leans one way while one
 * station sees it, and another way with the next one. For the headset that means
 * the whole world sways a little, all the time.
 *
 * Its own motion sensor knows better: the gyro how it turned over the last seconds,
 * the accelerometer where up is over anything longer.
 *
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_types.hpp"

#include <deque>
#include <optional>
#include <string>

namespace xrt::auxiliary::fbt {

struct HeadLevelConfig
{
	/*!
	 * How much to trust the gyro over the accelerometer, both also stand for
	 * what the driver adds to the speeds. Together they make for a memory of a
	 * few seconds.
	 */
	double turn_noise{5e-4};  //!< rad/sqrt(s)
	double speed_noise{0.06}; //!< m/s*sqrt(s)
	double accel_noise{0.01}; //!< m/s/sqrt(s)
	double max_step_m{0.003}; //!< From one pose to the next, further off is a correction by the driver.
	double start_deg{3};      //!< How far off the first guess may be.

	double smooth_s{0.15};  //!< Anything faster is left to the driver.
	double lag_s{0.01};     //!< Samples wait this long for the poses of the same time.
	double max_gap_s{20};   //!< The gyro can go on without poses for this long.
	double ready_deg{0.35}; //!< Known this well it is worth listening to.
	double lost_deg{0.8};   //!< Not any more.

	/*
	 * What is wrong with the sensor is learned on the way. It is never mounted quite
	 * straight, and two degrees of that turn into more than one with every look
	 * to the side.
	 */
	double axes_off{0.03};          //!< What to expect: scale and axes,
	double gyro_offset{0.03};       //!< rad/s,
	double accel_offset{0.3};       //!< and m/s^2.
	double gyro_offset_walk{2e-5};  //!< How they wander, rad/s/sqrt(s)
	double accel_offset_walk{5e-4}; //!< and m/s^2/sqrt(s).
	double delay{0.005};            //!< Seconds between samples and poses, both ways.
	double delay_walk{1e-5};        //!< Seconds/sqrt(s)
	double learn_s{0.4};            //!< The gyro is compared to the driver over this long.
	double learn_noise{0.002};      //!< How far off the driver usually is in that time, radians.
	double known{0.012};            //!< Known this well the gyro is good enough to go by.
};

//! How a sensor differs from a perfect one: true = (1 + axes) * measured + offset.
struct SensorError
{
	Mat3 axes{Mat3::Zero()};
	Vec3 offset{Vec3::Zero()};
	double unsure{1}; //!< Of the worst entry of the axes.
};

//! What was learned about the headset's motion sensor, stays true for as long as it lives.
struct HeadSensor
{
	std::string serial;
	SensorError gyro;
	SensorError accel;
	double delay{0}; //!< How much later its samples are than the poses, seconds.
};

/*!
 * Compares the driver's poses of the headset to its motion sensor. Speeds are held
 * against each other instead of accelerations, so walking around doesn't matter.
 */
class HeadLevel
{
public:
	explicit HeadLevel(const HeadLevelConfig &config = {});

	//! Roughly how much later the samples are than the poses. It finds out the rest.
	void
	guess_delay(double seconds);

	//! One sample, in device axes and SI units.
	void
	imu(double t, const Vec3 &acc, const Vec3 &gyr);

	/*!
	 * @param tracked  Whether the position is any good.
	 * @param up       Rough idea of what is up in the space of the poses, to start from.
	 */
	void
	pose(double t, const Quat &q, const Vec3 &p, bool tracked, const Vec3 &up);

	//! The space of the poses is another one from now on.
	void
	reset();

	//! What is up in the space of the poses, going by the headset's current one.
	const std::optional<Vec3> &
	up() const
	{
		return result;
	}
	//! How well that is known.
	double
	sigma_deg() const;

	HeadSensor
	sensor() const;
	//! From an earlier time, the offsets may have wandered since.
	void
	restore(const HeadSensor &sensor);

private:
	using Vec12 = Eigen::Matrix<double, 12, 1>; //!< Axes column by column, offset.
	using Mat13 = Eigen::Matrix<double, 13, 13>;
	using Mat3x12 = Eigen::Matrix<double, 3, 12>;
	using Vec18 = Eigen::Matrix<double, 18, 1>; //!< Turn, speed, error of the accelerometer.
	using Mat18 = Eigen::Matrix<double, 18, 18>;

	struct Pose
	{
		double t;
		Quat q;
		Vec3 p;
		bool tracked;
		Vec3 up;
	};

	struct Sample
	{
		double t;
		Vec3 acc;
		Vec3 gyr;
	};

	void
	advance(const Sample &sample);
	void
	compare(const Pose &pose, double share);
	void
	start(const Pose &pose);
	void
	predict(double dt);
	void
	correct(const Vec3 &off, double dt);
	void
	learn(const Pose &pose, const Quat &now_turned, const Vec3 &now_rate);

	HeadLevelConfig config;

	bool running{false};
	double t{0};                          //!< Of the last sample.
	Quat turned{Quat::Identity()};        //!< By the gyro alone.
	Quat turned_before{Quat::Identity()}; //!< Same, one sample earlier.
	Quat straight{Quat::Identity()};      //!< From there to a level world.
	Vec3 v{Vec3::Zero()};                 //!< In the level world.
	Vec3 moved{Vec3::Zero()};             //!< Since the last pose, same.
	Vec3 moved_before{Vec3::Zero()};

	Vec12 accel_error{Vec12::Zero()};
	Mat18 cov{Mat18::Zero()};
	Vec3 pushed{Vec3::Zero()};     //!< Specific force since the last prediction, times time.
	Mat3x12 felt{Mat3x12::Zero()}; //!< Same, by entry of the error.
	double rotated{0};             //!< Radians, same.

	Vec12 gyro_error{Vec12::Zero()};
	std::optional<double> delay;                        //!< How much later the samples are than the poses.
	Mat13 gyro_cov{Mat13::Zero()};                      //!< With the delay.
	Vec3 rate{Vec3::Zero()}, rate_before{Vec3::Zero()}; //!< Of the last two samples.
	bool learning{false};
	Pose learn_from{};
	Quat learn_turned{Quat::Identity()};
	Vec3 learn_rate{Vec3::Zero()};
	Mat3x12 learn_felt{Mat3x12::Zero()};

	std::deque<Sample> samples; //!< Not used yet.
	std::deque<Pose> waiting;   //!< Same.
	Pose last{};
	bool lost{false}; //!< And not found again yet.
	Vec3 smooth{0, 1, 0};
	std::optional<Vec3> result;
};

} // namespace xrt::auxiliary::fbt
