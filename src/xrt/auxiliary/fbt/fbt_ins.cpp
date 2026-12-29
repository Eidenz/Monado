// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Motion sensor side of the hidden tracker estimation.
 * @ingroup aux_fbt
 */

#include "fbt_ins.hpp"

#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>

namespace xrt::auxiliary::fbt {

/*
 *
 * Calibration
 *
 */

namespace {
constexpr double kCalibrationWindow = 20.0;
constexpr double kPairSpacing = 0.02;
} // namespace

void
ImuCalibration::add_pose(double t, const Quat &q)
{
	if (!poses.empty()) {
		if (t <= poses.back().t) {
			return;
		}
		if (t - poses.back().t < kPairSpacing) {
			return;
		}
		if (t - poses.back().t > 0.1) {
			gap_pending = true;
		}
		if (!gap_pending) {
			const double a = quat_log(poses.back().q.conjugate() * q).norm();
			if (a > 0.2 * (t - poses.back().t)) {
				turned += a;
			}
		}
	}
	poses.push_back({t, q, gap_pending});
	gap_pending = false;
	while (poses.back().t - poses.front().t > kCalibrationWindow) {
		poses.pop_front();
	}
}

void
ImuCalibration::add_imu(double t, const Vec3 &acc, const Vec3 &gyr)
{
	if (!imus.empty() && t <= imus.back().t) {
		return;
	}
	imus.push_back({t, acc, gyr});
	while (imus.back().t - imus.front().t > kCalibrationWindow + 0.5) {
		imus.pop_front();
	}
}

void
ImuCalibration::gap()
{
	gap_pending = true;
}

bool
ImuCalibration::worth_trying() const
{
	return turned > 1.0 && poses.size() > 150 && imus.size() > 200;
}

bool
ImuCalibration::turned_a_lot() const
{
	// More than one full turn in total, in any direction. Hips turn slowly.
	return turned > 8.0;
}

void
ImuCalibration::clear()
{
	poses.clear();
	imus.clear();
	gap_pending = true;
	turned = 0;
}

ImuCalibration::Result
ImuCalibration::solve(bool snap) const
{
	Result res;
	if (poses.size() < 50 || imus.size() < 100) {
		return res;
	}

	// Running integral of the gyro, so any interval is one subtraction.
	std::vector<double> ts(imus.size());
	std::vector<Vec3> integral(imus.size());
	integral[0] = Vec3::Zero();
	ts[0] = imus[0].t;
	for (size_t i = 1; i < imus.size(); i++) {
		ts[i] = imus[i].t;
		const double dt = std::min(ts[i] - ts[i - 1], 0.05);
		integral[i] = integral[i - 1] + 0.5 * dt * (imus[i].gyr + imus[i - 1].gyr);
	}
	auto at = [&](double t, size_t &hint) -> Vec3 {
		while (hint + 2 < ts.size() && ts[hint + 1] < t) {
			hint++;
		}
		const double span = ts[hint + 1] - ts[hint];
		const double f = std::clamp((t - ts[hint]) / std::max(span, 1e-9), 0.0, 1.0);
		return integral[hint] + f * (integral[hint + 1] - integral[hint]);
	};

	struct Pair
	{
		double t0, t1;
		Vec3 w;
	};
	std::vector<Pair> pairs;
	for (size_t i = 1; i < poses.size(); i++) {
		if (poses[i].after_gap || poses[i - 1].t < ts.front() + 0.06 || poses[i].t > ts.back() - 0.06) {
			continue;
		}
		const double dt = poses[i].t - poses[i - 1].t;
		pairs.push_back({poses[i - 1].t, poses[i].t, quat_log(poses[i - 1].q.conjugate() * poses[i].q) / dt});
	}
	if (pairs.size() < 50) {
		return res;
	}
	res.pairs = int(pairs.size());

	struct Fit
	{
		double corr{-1};
		Mat3 r{Mat3::Identity()};
		double scale{1};
		//! With the axes as they come.
		double usual_corr{-1};
		double usual_scale{1};
	};
	auto try_delay = [&](double delay) {
		size_t h0 = 0;
		size_t h1 = 0;
		std::vector<Vec3> g(pairs.size());
		Vec3 gm = Vec3::Zero();
		Vec3 wm = Vec3::Zero();
		for (size_t i = 0; i < pairs.size(); i++) {
			g[i] = (at(pairs[i].t1 + delay, h1) - at(pairs[i].t0 + delay, h0)) / (pairs[i].t1 - pairs[i].t0);
			gm += g[i];
			wm += pairs[i].w;
		}
		gm /= double(pairs.size());
		wm /= double(pairs.size());
		Mat3 b = Mat3::Zero();
		double gg = 0;
		double ww = 0;
		for (size_t i = 0; i < pairs.size(); i++) {
			const Vec3 gi = g[i] - gm;
			const Vec3 wi = pairs[i].w - wm;
			b += wi * gi.transpose();
			gg += gi.squaredNorm();
			ww += wi.squaredNorm();
		}
		Fit f;
		if (gg < 1e-12 || ww < 1e-6) {
			return f;
		}
		const Eigen::JacobiSVD<Mat3> svd(b, Eigen::ComputeFullU | Eigen::ComputeFullV);
		Vec3 d(1, 1, (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1 : 1);
		f.r = svd.matrixU() * d.asDiagonal() * svd.matrixV().transpose();
		const double tr = svd.singularValues().dot(d);
		f.corr = tr / std::sqrt(gg * ww);
		f.scale = tr / gg;
		f.usual_corr = b.trace() / std::sqrt(gg * ww);
		f.usual_scale = b.trace() / gg;
		return f;
	};

	constexpr double kStep = 0.002;
	constexpr int kSteps = 25;
	std::vector<double> corr;
	int best = 0;
	Fit best_fit;
	for (int k = -kSteps; k <= kSteps; k++) {
		const Fit f = try_delay(k * kStep);
		corr.push_back(f.corr);
		if (f.corr > best_fit.corr) {
			best_fit = f;
			best = k + kSteps;
		}
	}
	double delay = (best - kSteps) * kStep;
	if (best > 0 && best + 1 < int(corr.size())) {
		const double l = corr[size_t(best - 1)];
		const double c = corr[size_t(best)];
		const double r = corr[size_t(best + 1)];
		const double den = l - 2 * c + r;
		if (den < -1e-12) {
			delay += kStep * std::clamp(0.5 * (l - r) / den, -0.5, 0.5);
		}
	}
	res.correlation = best_fit.corr;
	res.delay_s = delay;
	res.axes = best_fit.r;
	res.gyro_scale = best_fit.scale;
	if (snap && best_fit.usual_corr > best_fit.corr - 0.02) {
		// With little motion anything fits, so prefer what is most likely.
		res.usual = true;
		res.axes = Mat3::Identity();
		res.correlation = best_fit.usual_corr;
		res.gyro_scale = best_fit.usual_scale;
	}

	if (snap) {
		// Real mountings are plain axis swaps, anything finer is noise.
		Mat3 plain = Mat3::Zero();
		for (int c = 0; c < 3; c++) {
			int row = 0;
			res.axes.col(c).cwiseAbs().maxCoeff(&row);
			plain(row, c) = res.axes(row, c) > 0 ? 1 : -1;
		}
		if (std::abs(plain.determinant() - 1) < 0.1) {
			const double angle = Eigen::AngleAxisd(Mat3(plain.transpose() * res.axes)).angle();
			if (angle < 0.10) {
				res.axes = plain;
			}
		}
		for (double unit : {1.0, M_PI / 180.0}) {
			if (std::abs(res.gyro_scale / unit - 1) < 0.12) {
				res.gyro_scale = unit;
			}
		}
	}

	// Averaged over a long time only gravity is left of the acceleration.
	Vec3 mean = Vec3::Zero();
	int count = 0;
	size_t j = 0;
	for (size_t i = 0; i + 1 < poses.size(); i++) {
		if (poses[i + 1].after_gap) {
			continue;
		}
		const double t = poses[i].t + delay;
		while (j + 1 < imus.size() && imus[j + 1].t < t) {
			j++;
		}
		if (std::abs(imus[j].t - t) > 0.02) {
			continue;
		}
		mean += poses[i].q * (res.axes * imus[j].acc);
		count++;
	}
	if (count < 50) {
		return res;
	}
	mean /= count;
	const double up = mean.y();
	if (std::abs(up) < 1e-6) {
		return res;
	}
	res.tilt_deg = std::acos(std::clamp(std::abs(up) / mean.norm(), 0.0, 1.0)) * 180 / M_PI;
	res.accel_scale = kGravity / up;
	if (snap) {
		for (double unit : {1.0, -1.0, kGravity, -kGravity}) {
			if (std::abs(res.accel_scale / unit - 1) < 0.08) {
				res.accel_scale = unit;
			}
		}
	}
	res.valid = res.correlation > 0.93 && res.tilt_deg < 6 && (res.usual || turned_a_lot() || !snap);
	return res;
}


/*
 *
 * Sample clock
 *
 */

double
SampleClock::map(double sample_time, double arrival_s)
{
	if (started && sample_time == last_sample) {
		// A clock that stands still is no clock.
		last_out = std::max(last_out, arrival_s);
		return last_out;
	}
	const double seen = arrival_s - sample_time;
	if (!started || std::abs(seen - offset) > 0.5 || sample_time < last_sample - 0.5) {
		started = true;
		offset = seen;
	} else {
		// Deliveries are only ever late: follow the earliest, let go slowly.
		offset = std::min(offset + 2e-5 * std::max(0.0, sample_time - last_sample), seen);
	}
	last_sample = sample_time;
	last_out = sample_time + offset;
	return last_out;
}


bool
RailDetector::check(const Vec3 &raw_acc, uint32_t off_scale)
{
	const double a = raw_acc.cwiseAbs().maxCoeff();
	if (a > rail * 1.002) {
		rail = a;
		hits = 0;
	} else if (a > rail * 0.998) {
		hits++;
	}
	return (off_scale & 0x7) != 0 || (hits >= 3 && a > rail * 0.998);
}


/*
 *
 * Navigation
 *
 */

void
Ins::reset(double t0, const Quat &q0, const Vec3 &p0, const Vec3 &v0)
{
	t = t0;
	q = q0.normalized();
	p = p0;
	v = v0;
	const Mat15 old = cov;
	cov.setZero();
	cov.diagonal().segment<3>(0).setConstant(0.003 * 0.003);
	cov.diagonal().segment<3>(3).setConstant(0.15 * 0.15);
	cov.diagonal().segment<3>(6).setConstant(0.01 * 0.01);
	if (have_bias) {
		cov.block<6, 6>(9, 9) = old.block<6, 6>(9, 9);
	} else {
		cov.diagonal().segment<3>(9).setConstant(0.3 * 0.3);
		cov.diagonal().segment<3>(12).setConstant(0.02 * 0.02);
		have_bias = true;
	}
	pend_dt = 0;
	pend_clipped = 0;
	pend_acc.setZero();
	pend_gyr.setZero();
	past.clear();
	past.push_back({t, q, p});
	recent.clear();
	running = true;
}

void
Ins::imu(double t1, const Vec3 &acc, const Vec3 &gyr, bool clipped)
{
	recent.push_back({t1, acc, (gyr - gyro_bias).norm()});
	while (recent.back().t - recent.front().t > config.rest_window_s + 0.05) {
		recent.pop_front();
	}
	if (!running) {
		return;
	}
	const double dt = t1 - t;
	if (dt <= 0) {
		return;
	}
	if (dt > 0.05) {
		coast(t1);
		return;
	}
	const Vec3 a = acc - accel_bias;
	const Vec3 g = gyr - gyro_bias;

	const Quat mid = q * quat_exp(0.5 * dt * g);
	const Vec3 aw = mid * a - Vec3(0, kGravity, 0);
	p += v * dt + 0.5 * dt * dt * aw;
	v += aw * dt;
	q = (q * quat_exp(dt * g)).normalized();
	w = q * g;
	t = t1;

	pend_dt += dt;
	pend_clipped += clipped ? dt : 0;
	pend_acc += a * dt;
	pend_gyr += g * dt;
	if (pend_dt >= 0.004) {
		propagate(pend_dt, pend_acc / pend_dt, pend_gyr / pend_dt);
		if (pend_clipped > 0) {
			// Impacts last around 10 ms, all of it cut off to the same side.
			cov.diagonal().segment<3>(3).array() +=
			    config.clipped_accel * config.clipped_accel * pend_clipped * 0.01;
		}
		pend_clipped = 0;
		pend_dt = 0;
		pend_acc.setZero();
		pend_gyr.setZero();
	}

	past.push_back({t, q, p});
	while (past.size() > 2 && past.back().t - past.front().t > 0.15) {
		past.pop_front();
	}
}

void
Ins::propagate(double dt, const Vec3 &acc, const Vec3 &gyr)
{
	const Mat3 r = q.toRotationMatrix();
	Mat15 f = Mat15::Identity();
	f.block<3, 3>(0, 3) = Mat3::Identity() * dt;
	f.block<3, 3>(3, 6) = -r * skew(acc) * dt;
	f.block<3, 3>(3, 9) = -r * dt;
	f.block<3, 3>(6, 6) = quat_exp(-gyr * dt).toRotationMatrix();
	f.block<3, 3>(6, 12) = -Mat3::Identity() * dt;

	cov = (f * cov * f.transpose()).eval();

	const double excess = (acc - r.transpose() * Vec3(0, kGravity, 0)).norm();
	const double na = config.accel_noise * config.accel_noise * dt +
	                  std::pow(config.accel_rel * excess, 2) * dt * 0.1;
	const double ng = config.gyro_noise * config.gyro_noise * dt +
	                  std::pow(config.gyro_rel * gyr.norm(), 2) * dt * 0.1;
	cov.diagonal().segment<3>(3).array() += na;
	cov.diagonal().segment<3>(6).array() += ng;
	cov.diagonal().segment<3>(9).array() += config.accel_bias_walk * config.accel_bias_walk * dt;
	cov.diagonal().segment<3>(12).array() += config.gyro_bias_walk * config.gyro_bias_walk * dt;
}

void
Ins::coast(double t1)
{
	const double dt = t1 - t;
	if (!running || dt <= 0) {
		return;
	}
	const double keep = std::exp(-dt / config.coast_damping_s);
	p += v * config.coast_damping_s * (1 - keep);
	v *= keep;
	w *= keep;
	t = t1;

	Mat15 f = Mat15::Identity();
	f.block<3, 3>(0, 3) = Mat3::Identity() * std::min(dt, config.coast_damping_s);
	f.block<3, 3>(3, 3) = Mat3::Identity() * keep;
	cov = (f * cov * f.transpose()).eval();
	const double step = std::min(dt, 0.1);
	cov.diagonal().segment<3>(3).array() += config.coast_accel * config.coast_accel * step * 0.1;
	pend_dt = 0;
	pend_clipped = 0;
	pend_acc.setZero();
	pend_gyr.setZero();
	past.push_back({t, q, p});
	while (past.size() > 2 && past.back().t - past.front().t > 0.15) {
		past.pop_front();
	}
}

bool
Ins::past_at(double at, Past &out) const
{
	if (past.empty()) {
		return false;
	}
	if (at >= past.back().t) {
		// The pose is newer than the newest sample: bring us there.
		const double dt = std::min(at - past.back().t, 0.03);
		out = {at, q * quat_exp(q.conjugate() * w * dt), p + v * dt};
		return true;
	}
	if (at <= past.front().t) {
		out = past.front();
		return past.front().t - at < 0.02;
	}
	size_t i = past.size() - 1;
	while (i > 0 && past[i - 1].t > at) {
		i--;
	}
	const Past &a = past[i - 1];
	const Past &b = past[i];
	const double f = (at - a.t) / std::max(b.t - a.t, 1e-9);
	out = {at, a.q.slerp(f, b.q), a.p + f * (b.p - a.p)};
	return true;
}

namespace {
//! Measures one of the parts of the state directly.
Eigen::Matrix<double, 3, 15>
part(int block)
{
	Eigen::Matrix<double, 3, 15> h = Eigen::Matrix<double, 3, 15>::Zero();
	h.block<3, 3>(0, block).setIdentity();
	return h;
}
} // namespace

void
Ins::correct(const Eigen::Matrix<double, 3, 15> &h, const Vec3 &residual, double sigma, double since)
{
	const Eigen::Matrix<double, 15, 3> ph = cov * h.transpose();
	Mat3 s = h * ph;
	s.diagonal().array() += sigma * sigma;
	const Eigen::Matrix<double, 15, 3> k = ph * s.inverse();
	const Vec15 d = k * residual;
	cov -= (k * s * k.transpose()).eval();
	cov = (0.5 * (cov + cov.transpose())).eval();
	for (int i = 0; i < 15; i++) {
		cov(i, i) = std::max(cov(i, i), 1e-12);
	}

	const Vec3 dp = d.segment<3>(0);
	const Quat dq = quat_exp(d.segment<3>(6));
	p += dp;
	v += d.segment<3>(3);
	q = (q * dq).normalized();
	accel_bias += d.segment<3>(9);
	gyro_bias += d.segment<3>(12);
	for (int i = 0; i < 3; i++) {
		accel_bias[i] = std::clamp(accel_bias[i], -1.5, 1.5);
		gyro_bias[i] = std::clamp(gyro_bias[i], -0.15, 0.15);
	}

	// Later poses are compared with the past, which needs the same nudge.
	for (auto it = past.rbegin(); it != past.rend() && it->t >= since - 0.05; ++it) {
		it->p += dp;
		it->q = it->q * dq;
	}
}

void
Ins::correct_pose(double at, const Quat &mq, const Vec3 &mp)
{
	Past was;
	if (!running || !past_at(at, was)) {
		return;
	}
	correct(part(0), mp - was.p, config.pose_sigma_p, at);
	past_at(at, was);
	correct(part(6), quat_log(was.q.conjugate() * mq), config.pose_sigma_q, at);
}

double
Ins::innovation(double at, const Vec3 &mp) const
{
	Past was;
	if (!running || !past_at(at, was)) {
		return 0;
	}
	return (mp - was.p).norm();
}

void
Ins::correct_position(const Vec3 &mp, double sigma, const Mat3 &turn)
{
	Eigen::Matrix<double, 3, 15> h = part(0);
	h.block<3, 3>(0, 6) = -turn;
	correct(h, mp - p, sigma, t);
}

void
Ins::correct_velocity(const Vec3 &mv, double sigma)
{
	correct(part(3), mv - v, sigma, t);
}

void
Ins::set_rotation(const Quat &mq, const Vec3 &mw)
{
	q = mq.normalized();
	w = mw;
}

void
Ins::stop_moving()
{
	v.setZero();
	cov.block<15, 3>(0, 3).setZero();
	cov.block<3, 15>(3, 0).setZero();
	cov.diagonal().segment<3>(3).setConstant(0.01 * 0.01);
}

void
Ins::clamp_height(double floor)
{
	if (p.y() < floor) {
		p.y() = floor;
		v.y() = std::max(v.y(), 0.0);
	}
}

void
Ins::clamp_distance(const Vec3 &from, double max)
{
	const Vec3 d = p - from;
	const double n = d.norm();
	if (n > max) {
		const Vec3 dir = d / n;
		p = from + dir * max;
		v -= dir * std::max(0.0, v.dot(dir));
	}
}

void
Ins::doubt(double sigma_p, double sigma_v)
{
	cov.diagonal().segment<3>(0).array() += sigma_p * sigma_p;
	cov.diagonal().segment<3>(3).array() += sigma_v * sigma_v;
}

double
Ins::position_sigma() const
{
	return std::sqrt(cov.diagonal().segment<3>(0).sum() / 3);
}

bool
Ins::still(double window, double max_gyro, double max_accel) const
{
	if (recent.size() < 5 || recent.back().t - recent.front().t < window * 0.9) {
		return false;
	}
	const double from = recent.back().t - window;
	Vec3 mean = Vec3::Zero();
	int n = 0;
	for (auto it = recent.rbegin(); it != recent.rend() && it->t >= from; ++it) {
		if (it->gyro > max_gyro) {
			return false;
		}
		mean += it->acc;
		n++;
	}
	if (n < 4) {
		return false;
	}
	mean /= n;
	// Against the direction of gravity too: at the end of a swing nothing turns
	// or shakes for a moment, but it is well on its way back.
	const double off = (q * (mean - accel_bias) - Vec3(0, kGravity, 0)).norm();
	if (off > max_accel) {
		return false;
	}
	double var = 0;
	for (auto it = recent.rbegin(); it != recent.rend() && it->t >= from; ++it) {
		var += (it->acc - mean).squaredNorm();
	}
	return std::sqrt(var / n) < max_accel;
}

bool
Ins::stance(bool already) const
{
	const double k = already ? config.still_slack : 1;
	return still(config.stance_window_s, k * config.stance_gyro, k * config.stance_accel);
}

bool
Ins::resting(bool already) const
{
	const double k = already ? config.still_slack : 1;
	return still(config.rest_window_s, k * config.rest_gyro, k * config.rest_accel);
}

} // namespace xrt::auxiliary::fbt
