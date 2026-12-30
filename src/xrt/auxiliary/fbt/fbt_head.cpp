// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Which way is up for the headset, right now.
 * @ingroup aux_fbt
 */

#include "fbt_head.hpp"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>

namespace xrt::auxiliary::fbt {

namespace {
	constexpr double kDeg = 180 / M_PI;

	Vec3
	limited(const Vec3 &v, double max)
	{
		const double n = v.norm();
		return n > max ? Vec3(v * (max / n)) : v;
	}

	Mat3
	cross(const Vec3 &v)
	{
		Mat3 m;
		m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
		return m;
	}

	Vec3
	corrected(const Vec3 &x, const Eigen::Matrix<double, 12, 1> &error)
	{
		return x + x[0] * error.segment<3>(0) + x[1] * error.segment<3>(3) + x[2] * error.segment<3>(6) +
		       error.segment<3>(9);
	}

	//! What a turned sample does to the result by entry of the error, times time.
	void
	add_felt(Eigen::Matrix<double, 3, 12> &felt, const Mat3 &turn_dt, const Vec3 &x)
	{
		for (int c = 0; c < 3; c++) {
			felt.block<3, 3>(0, 3 * c) += x[c] * turn_dt;
		}
		felt.block<3, 3>(0, 9) += turn_dt;
	}

	SensorError
	unpack(const Eigen::Matrix<double, 12, 1> &error, double unsure)
	{
		SensorError e;
		for (int c = 0; c < 3; c++) {
			e.axes.col(c) = error.segment<3>(3 * c);
		}
		e.offset = error.tail<3>();
		e.unsure = unsure;
		return e;
	}

	Eigen::Matrix<double, 12, 1>
	pack(const SensorError &e)
	{
		Eigen::Matrix<double, 12, 1> error;
		error << e.axes.col(0), e.axes.col(1), e.axes.col(2), e.offset;
		return error;
	}

	double
	square(double x)
	{
		return x * x;
	}
} // namespace

HeadLevel::HeadLevel(const HeadLevelConfig &config) : config(config)
{
	gyro_cov.diagonal().head<9>().setConstant(square(config.axes_off));
	gyro_cov.diagonal().segment<3>(9).setConstant(square(config.gyro_offset));
	gyro_cov(12, 12) = square(config.delay);
	cov.diagonal().segment<9>(6).setConstant(square(config.axes_off));
	cov.diagonal().segment<3>(15).setConstant(square(config.accel_offset));
}

void
HeadLevel::guess_delay(double seconds)
{
	if (!delay) {
		delay = seconds;
		gyro_cov(12, 12) = square(config.delay);
	}
}

HeadSensor
HeadLevel::sensor() const
{
	HeadSensor s;
	s.gyro = unpack(gyro_error, std::sqrt(gyro_cov.diagonal().head<9>().maxCoeff()));
	s.accel = unpack(accel_error, std::sqrt(cov.diagonal().segment<9>(6).maxCoeff()));
	s.delay = delay.value_or(0);
	return s;
}

void
HeadLevel::restore(const HeadSensor &sensor)
{
	reset();
	gyro_error = pack(sensor.gyro);
	accel_error = pack(sensor.accel);
	gyro_cov.setZero();
	gyro_cov.diagonal().head<9>().setConstant(
	    square(std::clamp(sensor.gyro.unsure, 0.5 * config.known, config.axes_off)));
	gyro_cov.diagonal().segment<3>(9).setConstant(square(0.002));
	delay = sensor.delay;
	gyro_cov(12, 12) = square(0.001);
	cov.setZero();
	// Its entries were only ever known together, and together they are better than each on its own.
	const double accel = std::clamp(0.3 * sensor.accel.unsure, 0.0015, config.axes_off);
	cov.diagonal().segment<9>(6).setConstant(square(accel));
	cov.diagonal().segment<3>(15).setConstant(square(kGravity * accel));
}

double
HeadLevel::sigma_deg() const
{
	return running ? std::sqrt(std::max(cov(0, 0), cov(2, 2))) * kDeg : 180;
}

void
HeadLevel::reset()
{
	// What was learned about the sensor stays true.
	learning = false;
	running = false;
	waiting.clear();
	result.reset();
}

void
HeadLevel::start(const Pose &pose)
{
	straight = (Quat::FromTwoVectors(pose.up, Vec3::UnitY()) * pose.q * turned.conjugate()).normalized();
	v.setZero();
	moved.setZero();
	moved_before.setZero();
	pushed.setZero();
	felt.setZero();
	rotated = 0;
	cov.topRows<6>().setZero();
	cov.leftCols<6>().setZero();
	cov(0, 0) = cov(2, 2) = square(config.start_deg / kDeg);
	cov.diagonal().segment<3>(3).setConstant(1);
	smooth = pose.up.normalized();
	result.reset();
	last = pose;
	lost = true;
	running = true;
}

void
HeadLevel::imu(double now, const Vec3 &acc, const Vec3 &gyr)
{
	if (!samples.empty() && now <= samples.back().t) {
		return;
	}
	samples.push_back({now, acc, gyr});
	// Poses come a little later than the samples from the same time.
	while (samples.front().t < now - config.lag_s) {
		const Sample next = samples.front();
		samples.pop_front();
		advance(next);
	}
}

void
HeadLevel::advance(const Sample &sample)
{
	const auto &[now, acc, gyr] = sample;
	const double dt = now - t;
	if (!(dt > 0)) {
		return;
	}
	if (dt > 0.05) {
		// Missed too much of how it turned.
		reset();
		t = now;
		turned_before = turned;
		return;
	}
	t = now;
	turned_before = turned;
	moved_before = moved;
	rate_before = rate;
	rate = corrected(gyr, gyro_error);
	const Vec3 step = dt * rate;
	const Quat middle = (turned * quat_exp(0.5 * step)).normalized();
	turned = (turned * quat_exp(step)).normalized();
	if (learning) {
		add_felt(learn_felt, dt * (learn_turned.conjugate() * middle).toRotationMatrix(), gyr);
	}
	if (running) {
		const Mat3 r = (straight * middle).toRotationMatrix();
		const Vec3 f = r * corrected(acc, accel_error);
		const Vec3 a = f - Vec3(0, kGravity, 0);
		moved += dt * (v + 0.5 * dt * a);
		v += dt * a;
		pushed += dt * f;
		add_felt(felt, dt * r, acc);
		rotated += step.norm();
		if (t - last.t > config.max_gap_s) {
			reset();
		}
	}
	while (!waiting.empty() && waiting.front().t <= t) {
		const Pose next = waiting.front();
		waiting.pop_front();
		compare(next, std::clamp(1 - (t - next.t) / dt, 0.0, 1.0));
	}
}

void
HeadLevel::pose(double at, const Quat &q, const Vec3 &p, bool tracked, const Vec3 &up)
{
	at += delay.value_or(0);
	if (!waiting.empty() && at <= waiting.back().t) {
		return;
	}
	waiting.push_back({at, q, p, tracked, up});
	if (waiting.size() > 100) {
		waiting.pop_front(); // No samples.
	}
}

/*!
 * How much less is known after the samples since the last time.
 */
void
HeadLevel::predict(double dt)
{
	// The speed goes wrong where the turn or the accelerometer is.
	Eigen::Matrix<double, 3, 18> f = Eigen::Matrix<double, 3, 18>::Zero();
	f.block<3, 3>(0, 0) = -cross(pushed);
	f.block<3, 3>(0, 3).setIdentity();
	f.block<3, 12>(0, 6) = felt;
	const Eigen::Matrix<double, 3, 18> row = f * cov;
	const Mat3 speed = row * f.transpose();
	cov.block<3, 18>(3, 0) = row;
	cov.block<18, 3>(0, 3) = row.transpose();
	cov.block<3, 3>(3, 3) = speed;

	// An error of the gyro goes the same way for as long as the head turns.
	const double unsure = gyro_cov.diagonal().head<9>().maxCoeff();
	const double offset = gyro_cov.diagonal().segment<3>(9).maxCoeff();
	const double turn = square(config.turn_noise) * dt + unsure * rotated * std::min(rotated * 100, 0.5) +
	                    2 * offset * dt; // Same, for the few seconds that it is remembered.
	cov(0, 0) += turn;
	cov(2, 2) += turn;
	cov.diagonal().segment<3>(3).array() += square(config.accel_noise) * dt;
	cov.diagonal().segment<3>(15).array() += square(config.accel_offset_walk) * dt;
	pushed.setZero();
	felt.setZero();
	rotated = 0;
}

/*!
 * @param off  How much further it went than we thought, by the driver.
 */
void
HeadLevel::correct(const Vec3 &off, double dt)
{
	Eigen::Matrix<double, 3, 18> h = Eigen::Matrix<double, 3, 18>::Zero();
	h.block<3, 3>(0, 0) = cross(v); // Which way the driver's step went is by our turn as well.
	h.block<3, 3>(0, 3).setIdentity();
	const Eigen::Matrix<double, 3, 18> hp = h * cov;
	const Mat3 s = hp * h.transpose() + square(config.speed_noise) / dt * Mat3::Identity();
	const Eigen::Matrix<double, 18, 3> k = s.ldlt().solve(hp).transpose();
	const Vec18 x = k * limited(off, config.max_step_m) / dt;
	cov -= k * hp;
	cov = 0.5 * (cov + cov.transpose()).eval();
	straight = (quat_exp(x.head<3>()) * straight).normalized();
	v += x.segment<3>(3);
	accel_error += x.tail<12>();
}

/*!
 * @param share  Where between the last two samples the pose is.
 */
void
HeadLevel::compare(const Pose &pose, double share)
{
	if (!running) {
		start(pose);
		return;
	}
	const double dt = pose.t - last.t;
	if (dt <= 0) {
		return;
	}
	const Quat now_turned = turned_before.slerp(share, turned);
	const Vec3 now_moved = moved_before + share * (moved - moved_before);

	// Where the driver's space is in the level world, by the way the headset is held.
	const auto there = [&] { return (straight * now_turned * pose.q.conjugate()).normalized(); };

	moved -= now_moved;
	moved_before = Vec3::Zero();
	predict(dt);
	if (pose.tracked && last.tracked && dt < 0.03) {
		const Vec3 step = there() * (pose.p - last.p);
		if (lost) {
			v = limited(step / dt, 2); // No idea how it moved meanwhile.
			cov.middleRows<3>(3).setZero();
			cov.middleCols<3>(3).setZero();
			cov.diagonal().segment<3>(3).setConstant(0.25);
			lost = false;
		} else {
			correct(step - now_moved, dt);
		}
		learn(pose, now_turned, rate_before + share * (rate - rate_before));
	} else if (!pose.tracked || dt > 0.1) {
		lost = true;
		learning = false;
	}

	const Vec3 up = there().conjugate() * Vec3::UnitY();
	smooth = (smooth + std::min(dt / config.smooth_s, 1.0) * (up - smooth)).normalized();
	const double limit = result ? config.lost_deg : config.ready_deg;
	if (!cov.allFinite() || !smooth.allFinite()) {
		*this = HeadLevel(config);
	} else if (sigma_deg() < limit && gyro_cov.diagonal().head<9>().maxCoeff() < square(config.known)) {
		result = smooth;
	} else {
		result.reset();
	}
	last = pose;
}

/*!
 * The driver sways, but not much within half a second. How it turned meanwhile
 * tells what is wrong with the gyro.
 */
void
HeadLevel::learn(const Pose &pose, const Quat &now_turned, const Vec3 &now_rate)
{
	const double dt = pose.t - learn_from.t;
	if (learning && dt < config.learn_s) {
		return;
	}
	if (learning) {
		const Quat ours = learn_turned.conjugate() * now_turned;
		const Quat theirs = learn_from.q.conjugate() * pose.q;
		const Vec3 off = quat_log(ours.conjugate() * theirs);
		const Mat3 back = ours.toRotationMatrix().transpose();
		Eigen::Matrix<double, 3, 13> h;
		h.leftCols<12>() = back * learn_felt;
		h.col(12) = now_rate - back * learn_rate; // Looking at the samples of a little later.

		gyro_cov.diagonal().segment<3>(9).array() += square(config.gyro_offset_walk) * dt;
		gyro_cov(12, 12) += square(config.delay_walk) * dt;
		const Eigen::Matrix<double, 3, 13> hp = h * gyro_cov;
		const Mat3 expected = hp * h.transpose();
		const double noise = square(config.learn_noise);
		// Far off for what is known by now: that was the driver, not the gyro.
		const double odd = off.squaredNorm() / (4 * (noise + expected.trace()));
		const Mat3 s = expected + noise * (1 + odd) * Mat3::Identity();
		const Eigen::Matrix<double, 13, 3> k = s.ldlt().solve(hp).transpose();
		const Eigen::Matrix<double, 13, 1> x = k * off;
		gyro_error += x.head<12>();
		delay = std::clamp(delay.value_or(0) + x[12], -0.05, 0.05);
		gyro_cov -= k * hp;
		gyro_cov = 0.5 * (gyro_cov + gyro_cov.transpose()).eval();
	}
	learning = true;
	learn_from = pose;
	learn_turned = now_turned;
	learn_rate = now_rate;
	learn_felt.setZero();
}

} // namespace xrt::auxiliary::fbt
