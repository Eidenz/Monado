// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Motion sensor side of the hidden tracker estimation.
 * @ingroup aux_fbt
 */

#include "fbt_ins.hpp"

#include <Eigen/Eigenvalues>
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
ImuCalibration::add_pose(double t, const Quat &q, const Vec3 &p)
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
	poses.push_back({t, q, p, gap_pending});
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
ImuCalibration::solve(bool snap, double max_tilt) const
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
	res.valid = res.correlation > 0.93 && res.tilt_deg < max_tilt && (res.usual || turned_a_lot() || !snap);
	return res;
}


bool
ImuCalibration::compare(double t0, double t1, const Result &cal, SensorWindow &out) const
{
	constexpr double kEdge = 0.02;  // Around the ends, for the speeds there.
	constexpr double kChunk = 0.05; // Short enough for rotations to add up.
	if (poses.size() < 5 || imus.size() < 5 || poses.back().t < t1 + kEdge || poses.front().t > t0 - kEdge) {
		return false;
	}
	size_t k = poses.size() - 1;
	for (; k > 0 && poses[k].t > t0 - kEdge; k--) {
		if (poses[k].after_gap) {
			return false;
		}
	}
	const size_t first = k;
	size_t hint = first;
	auto pose_at = [&](double t, Quat &q, Vec3 &p) {
		while (hint + 2 < poses.size() && poses[hint + 1].t < t) {
			hint++;
		}
		const PoseEntry &a = poses[hint];
		const PoseEntry &b = poses[hint + 1];
		const double f = std::clamp((t - a.t) / std::max(b.t - a.t, 1e-9), 0.0, 1.0);
		q = a.q.slerp(f, b.q);
		p = a.p + f * (b.p - a.p);
	};
	auto speed_at = [&](double t) {
		Quat q;
		Vec3 a;
		Vec3 b;
		hint = first;
		pose_at(t - kEdge, q, a);
		pose_at(t + kEdge, q, b);
		return Vec3((b - a) / (2 * kEdge));
	};

	auto it = imus.end();
	while (it != imus.begin() && std::prev(it)->t - cal.delay_s > t0) {
		--it;
	}
	if (it == imus.begin()) {
		return false;
	}

	out = {};
	out.t = t1;
	hint = first;
	double last = t0;
	double total = 0;
	Quat chunk_q;
	Vec3 unused;
	pose_at(t0, chunk_q, unused);
	double chunk_t = t0;
	Vec3 chunk_turn = Vec3::Zero();
	Vec3 mean_f = Vec3::Zero();
	Vec3 mean_u = Vec3::Zero();
	bool done = false;
	for (; !done; ++it) {
		if (it == imus.end()) {
			return false;
		}
		const double at = it->t - cal.delay_s;
		if (at - last > 0.015) {
			return false;
		}
		const double t = std::min(at, t1);
		done = at >= t1;
		const double dt = t - last;
		if (dt <= 0) {
			continue;
		}
		Quat q;
		pose_at(0.5 * (last + t), q, unused);
		const Mat3 r = q.toRotationMatrix();
		const Vec3 acc = cal.accel_scale * (cal.axes * it->acc);
		const Vec3 gyr = cal.gyro_scale * (cal.axes * it->gyr);
		for (int c = 0; c < 3; c++) {
			out.felt.block<3, 3>(0, 3 * c) += dt * acc[c] * r;
		}
		out.felt.block<3, 3>(0, 9) += dt * r;
		mean_f += dt * r.col(2);
		mean_u += dt * r.col(1);
		total += dt;
		chunk_turn += dt * gyr;
		last = t;
		if (t - chunk_t >= kChunk) {
			Quat now;
			pose_at(t, now, unused);
			const double span = t - chunk_t;
			Eigen::Vector4d x;
			x << chunk_turn / span, 1.0;
			const Vec3 rate = quat_log(chunk_q.conjugate() * now) / span;
			out.rate_h += x * x.transpose();
			out.rate_g += x * rate.transpose();
			chunk_q = now;
			chunk_t = t;
			chunk_turn.setZero();
		}
	}
	if (total < 0.9 * (t1 - t0) || mean_f.norm() < 1e-6 || mean_u.norm() < 1e-6) {
		return false;
	}
	out.felt /= total;
	out.moved = (speed_at(t1) - speed_at(t0)) / (t1 - t0);
	out.turn.col(2) = mean_f.normalized();
	out.turn.col(0) = mean_u.cross(mean_f).normalized();
	out.turn.col(1) = out.turn.col(2).cross(out.turn.col(0));
	return out.felt.allFinite() && out.moved.allFinite() && out.turn.allFinite();
}


/*
 *
 * Tuning
 *
 */

void
SensorTuner::add(int dev, const SensorWindow &w)
{
	// Which way is up for the device, and which way it faces.
	const Vec3 up = w.turn.row(1).transpose();
	int view = 0;
	for (int i = 0; i < 3; i++) {
		view = view * 4 + std::clamp(int((up[i] + 1) * 2), 0, 3);
	}
	int side = 0;
	up.cwiseAbs().minCoeff(&side);
	const Vec3 f = w.turn.col(side);
	view = view * 8 + std::clamp(int((std::atan2(f.x(), f.z()) + M_PI) / (M_PI / 4)), 0, 7);

	std::deque<SensorWindow> &list = windows[size_t(dev)][view];
	list.push_back(w);
	while (int(list.size()) > config.per_view) {
		list.pop_front();
	}
}

void
SensorTuner::drop_device(int dev)
{
	windows[size_t(dev)].clear();
	tunings[size_t(dev)] = {};
}

void
SensorTuner::clear()
{
	for (int i = 0; i < kMaxDevices; i++) {
		drop_device(i);
	}
	tilt.setZero();
	tilt_sigma = 1;
}

int
SensorTuner::count(int dev) const
{
	int n = 0;
	for (const auto &[view, list] : windows[size_t(dev)]) {
		n += int(list.size());
	}
	return n;
}

Vec3
SensorTuner::gravity() const
{
	return kGravity * Vec3(tilt.x(), 1, tilt.y()).normalized();
}

double
SensorTuner::tilt_deg() const
{
	return std::atan(tilt.norm()) * 180 / M_PI;
}

double
SensorTuner::tilt_sigma_deg() const
{
	return tilt_sigma * 180 / M_PI;
}

void
SensorTuner::expire(double before)
{
	for (auto &views : windows) {
		for (auto it = views.begin(); it != views.end();) {
			std::deque<SensorWindow> &list = it->second;
			while (!list.empty() && list.front().t < before) {
				list.pop_front();
			}
			it = list.empty() ? views.erase(it) : std::next(it);
		}
	}
}

int
SensorTuner::recent_up(double since, Vec3 &out) const
{
	std::vector<Vec3> ups;
	for (size_t d = 0; d < windows.size(); d++) {
		const SensorTuning &s = tunings[d];
		Eigen::Matrix<double, 12, 1> x;
		x << s.accel.col(0), s.accel.col(1), s.accel.col(2), s.accel_offset;
		for (const auto &[view, list] : windows[d]) {
			for (auto it = list.rbegin(); it != list.rend() && it->t >= since; ++it) {
				ups.push_back(it->felt * x - it->moved);
			}
		}
	}
	out = Vec3::UnitY();
	if (ups.empty()) {
		return 0;
	}
	// The middle one, a few are always way off.
	for (int c = 0; c < 3; c++) {
		std::vector<double> v(ups.size());
		std::transform(ups.begin(), ups.end(), v.begin(), [c](const Vec3 &u) { return u[c]; });
		std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end());
		out[c] = v[v.size() / 2];
	}
	out.normalize();
	return int(ups.size());
}

void
SensorTuner::solve()
{
	using Mat12 = Eigen::Matrix<double, 12, 12>;
	using Vec12 = Eigen::Matrix<double, 12, 1>;
	using Cross = Eigen::Matrix<double, 12, 2>;

	std::array<Vec12, kMaxDevices> x; // Difference to a perfect sensor.
	Mat12 prior = Mat12::Zero();
	for (int i = 0; i < 12; i++) {
		const double s = i >= 9 ? config.offset : (i % 4 == 0 ? config.scale : config.misaligned);
		prior(i, i) = 1 / (s * s);
	}
	auto from_tuning = [](const SensorTuning &s) {
		Vec12 v;
		for (int c = 0; c < 3; c++) {
			v.segment<3>(3 * c) = s.accel.col(c) - Vec3::Unit(c);
		}
		v.tail<3>() = s.accel_offset;
		return v;
	};
	for (int d = 0; d < kMaxDevices; d++) {
		x[size_t(d)] = from_tuning(tunings[size_t(d)]);
	}
	Vec12 perfect = Vec12::Zero();
	perfect[0] = perfect[4] = perfect[8] = 1;

	bool any = false;
	for (int pass = 0; pass < 4; pass++) {
		std::array<Eigen::LLT<Mat12>, kMaxDevices> lh;
		std::array<Cross, kMaxDevices> cross;
		std::array<Vec12, kMaxDevices> rhs;
		// Everybody's say on the tilt, with their own part taken out.
		Eigen::Matrix2d ht = Eigen::Matrix2d::Identity() / (config.tilt * config.tilt);
		Eigen::Vector2d gt = Eigen::Vector2d::Zero();
		for (int d = 0; d < kMaxDevices; d++) {
			if (windows[size_t(d)].empty()) {
				continue;
			}
			any = true;
			Mat12 h = prior;
			cross[size_t(d)].setZero();
			rhs[size_t(d)].setZero();
			for (const auto &[view, list] : windows[size_t(d)]) {
				for (const SensorWindow &w : list) {
					// felt * (perfect + x) = moved + g + g * tilt
					const Vec3 off = w.moved + Vec3(0, kGravity, 0) - w.felt * perfect;
					const Vec3 left =
					    off + kGravity * Vec3(tilt.x(), 0, tilt.y()) - w.felt * x[size_t(d)];
					const double n = left.norm();
					const double limit = 1.5 * config.noise;
					const double weight =
					    (n > limit ? limit / n : 1.0) / (config.noise * config.noise);
					Eigen::Matrix<double, 3, 2> tt = Eigen::Matrix<double, 3, 2>::Zero();
					tt(0, 0) = -kGravity;
					tt(2, 1) = -kGravity;
					h.noalias() += weight * w.felt.transpose() * w.felt;
					cross[size_t(d)].noalias() += weight * w.felt.transpose() * tt;
					rhs[size_t(d)].noalias() += weight * w.felt.transpose() * off;
					ht += weight * tt.transpose() * tt;
					gt += weight * tt.transpose() * off;
				}
			}
			lh[size_t(d)].compute(h);
			ht -= cross[size_t(d)].transpose() * lh[size_t(d)].solve(cross[size_t(d)]);
			gt -= cross[size_t(d)].transpose() * lh[size_t(d)].solve(rhs[size_t(d)]);
		}
		if (!any) {
			return;
		}
		tilt = ht.ldlt().solve(gt);
		const double least = Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(ht).eigenvalues()[0];
		tilt_sigma = least > 1e-6 ? 1 / std::sqrt(least) : 1;
		for (int d = 0; d < kMaxDevices; d++) {
			if (!windows[size_t(d)].empty()) {
				x[size_t(d)] = lh[size_t(d)].solve(rhs[size_t(d)] - cross[size_t(d)] * tilt);
			}
		}
	}
	if (!tilt.allFinite()) {
		tilt.setZero();
	}

	for (int d = 0; d < kMaxDevices; d++) {
		if (windows[size_t(d)].empty() || !x[size_t(d)].allFinite()) {
			continue;
		}
		SensorTuning &out = tunings[size_t(d)];
		for (int c = 0; c < 3; c++) {
			out.accel.col(c) = Vec3::Unit(c) + x[size_t(d)].segment<3>(3 * c);
		}
		out.accel_offset = x[size_t(d)].tail<3>();

		Eigen::Matrix4d h = Eigen::Matrix4d::Zero();
		Eigen::Matrix<double, 4, 3> g = Eigen::Matrix<double, 4, 3>::Zero();
		for (const auto &[view, list] : windows[size_t(d)]) {
			for (const SensorWindow &w : list) {
				h += w.rate_h;
				g += w.rate_g;
			}
		}
		// Against a perfect one again. The offset is left to the filter.
		g -= h.leftCols<3>();
		const double k = config.gyro_noise / config.gyro_off;
		h.diagonal().head<3>().array() += k * k;
		h(3, 3) += std::pow(config.gyro_noise / 0.05, 2);
		const Eigen::Matrix<double, 4, 3> y = h.ldlt().solve(g);
		if (y.allFinite()) {
			out.gyro = Mat3::Identity() + y.topRows<3>().transpose();
		}
	}
}


/*
 *
 * Sample clock
 *
 */

std::optional<double>
SampleClock::map(double sample_time, double arrival_s)
{
	if (started && sample_time == last_sample) {
		// A clock that stands still is no clock.
		last_out = std::max(last_out, arrival_s);
		return last_out;
	}
	const double seen = arrival_s - sample_time;
	if (started && (seen < offset - 0.008 || seen > offset + 0.5)) {
		// After a gap in the radio link the driver gets one stamp wrong, by as
		// much as the gap. A clock that really changed stays that way.
		if (++odd < 50) {
			return std::nullopt;
		}
		started = false;
	}
	odd = 0;
	if (!started) {
		started = true;
		offset = seen;
		latest_count = 0;
	} else {
		// Deliveries are only ever late: follow the earliest, let go slowly.
		offset = std::min(offset + 2e-5 * std::max(0.0, sample_time - last_sample), seen);
	}
	latest_least = latest_count == 0 ? seen : std::min(latest_least, seen);
	if (++latest_count >= 500) {
		if (latest_least > offset + 0.004) {
			offset = latest_least; // Nothing was this early in a while, it was a mistake.
		}
		latest_count = 0;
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
	const bool loose = config.pose_sigma_tilt > config.pose_sigma_q;
	q = loose && running && std::abs(t0 - t) < 0.1 ? turned_like(q0) : q0.normalized();
	t = t0;
	p = p0;
	v = v0;
	const Mat15 old = cov;
	cov.setZero();
	cov.diagonal().segment<3>(0).setConstant(0.003 * 0.003);
	cov.diagonal().segment<3>(3).setConstant(0.15 * 0.15);
	cov.diagonal().segment<3>(6).setConstant(loose ? 0.03 * 0.03 : 0.01 * 0.01);
	if (have_bias) {
		cov.block<6, 6>(9, 9) = old.block<6, 6>(9, 9);
	} else {
		cov.diagonal().segment<3>(9).setConstant(0.5 * 0.5);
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
	const Vec3 aw = mid * a - gravity;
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

	const double excess = (acc - r.transpose() * gravity).norm();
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
	const Vec3 turned = w * config.coast_damping_s * (1 - keep);
	q = (quat_exp(turned) * q).normalized();
	w *= keep;
	t = t1;

	Mat15 f = Mat15::Identity();
	f.block<3, 3>(0, 3) = Mat3::Identity() * std::min(dt, config.coast_damping_s);
	f.block<3, 3>(3, 3) = Mat3::Identity() * keep;
	cov = (f * cov * f.transpose()).eval();
	const double step = std::min(dt, 0.1);
	cov.diagonal().segment<3>(3).array() += config.coast_accel * config.coast_accel * step * 0.1;
	cov.diagonal().segment<3>(6).array() += 0.25 * turned.squaredNorm() + 0.3 * step * step;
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
	// Around the vertical first, then the other two.
	const Mat3 room = was.q.toRotationMatrix();
	Mat3 weight = Mat3::Identity();
	weight(0, 0) = weight(2, 2) = config.pose_sigma_q / std::max(config.pose_sigma_tilt, config.pose_sigma_q);
	Eigen::Matrix<double, 3, 15> h = Eigen::Matrix<double, 3, 15>::Zero();
	h.block<3, 3>(0, 6) = weight * room;
	correct(h, weight * room * quat_log(was.q.conjugate() * mq), config.pose_sigma_q, at);
}

//! That rotation, but leaning the way we think.
Quat
Ins::turned_like(const Quat &mq) const
{
	const Quat off = mq * q.conjugate();
	Quat heading(off.w(), 0, off.y(), 0);
	if (heading.norm() < 0.1) {
		return mq.normalized();
	}
	return (heading.normalized() * q).normalized();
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
Ins::set_gravity(const Vec3 &g, double offset)
{
	gravity = g;
	if (offset > 0) {
		accel_bias.setZero();
		cov.block<15, 3>(0, 9).setZero();
		cov.block<3, 15>(9, 0).setZero();
		cov.diagonal().segment<3>(9).setConstant(offset * offset);
	}
}

bool
Ins::level()
{
	Vec3 mean = Vec3::Zero();
	int n = 0;
	for (auto it = recent.rbegin(); it != recent.rend() && recent.back().t - it->t < 0.12; ++it) {
		mean += it->acc;
		n++;
	}
	if (n < 15 || mean.norm() < 0.5 * n * kGravity) {
		return false;
	}
	const Vec3 up = q * (mean / n - accel_bias);
	q = (Quat::FromTwoVectors(up, gravity) * q).normalized();
	cov.block<15, 3>(0, 6).setZero();
	cov.block<3, 15>(6, 0).setZero();
	cov.diagonal().segment<3>(6).setConstant(0.08 * 0.08);
	cov.diagonal().segment<3>(3).array() += 0.3 * 0.3;
	return true;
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
	const double off = (q * (mean - accel_bias) - gravity).norm();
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
