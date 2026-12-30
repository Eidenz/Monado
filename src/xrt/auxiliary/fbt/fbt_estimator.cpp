// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps body trackers going while the base stations can't see them.
 * @ingroup aux_fbt
 */

#include "fbt_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace xrt::auxiliary::fbt {

namespace {
double
seconds(int64_t ns)
{
	return double(ns) * 1e-9;
}

//! A reference older than this says nothing about now.
constexpr double kFresh = 0.1;
} // namespace

bool
Config::set(const std::string &name, double value)
{
	const std::unordered_map<std::string, double *> reals = {
	    {"ridge", &model.ridge},
	    {"joint_ridge", &model.joint_ridge},
	    {"leverage_half", &model.leverage_half},
	    {"forget_s", &model.forget_s},
	    {"huber", &model.huber},
	    {"accel_noise", &ins.accel_noise},
	    {"accel_rel", &ins.accel_rel},
	    {"gyro_noise", &ins.gyro_noise},
	    {"gyro_rel", &ins.gyro_rel},
	    {"pose_sigma_p", &ins.pose_sigma_p},
	    {"pose_sigma_q", &ins.pose_sigma_q},
	    {"coast_accel", &ins.coast_accel},
	    {"coast_damping_s", &ins.coast_damping_s},
	    {"stance_window_s", &ins.stance_window_s},
	    {"stance_gyro", &ins.stance_gyro},
	    {"stance_accel", &ins.stance_accel},
	    {"still_slack", &ins.still_slack},
	    {"rest_window_s", &ins.rest_window_s},
	    {"rest_gyro", &ins.rest_gyro},
	    {"rest_accel", &ins.rest_accel},
	    {"max_sigma", &max_sigma},
	    {"model_corr_s", &model_corr_s},
	    {"model_corr_noimu_s", &model_corr_noimu_s},
	    {"rest_pull", &rest_pull},
	    {"stance_pull", &stance_pull},
	    {"still_off_m", &still_off_m},
	    {"stance_sigma", &stance_sigma},
	    {"stance_height", &stance_height},
	    {"alone_s", &alone_s},
	    {"doubt_sigmas", &doubt_sigmas},
	    {"doubt_p", &doubt_p},
	    {"doubt_v", &doubt_v},
	    {"clipped_accel", &ins.clipped_accel},
	    {"smooth_s", &smooth_s},
	    {"refit_s", &refit_s},
	    {"similar_m", &model.similar_m},
	    {"similar_turn", &model.similar_turn},
	    {"similar_half", &model.similar_half},
	    {"old_weight", &model.old_weight},
	    {"memory_off", &memory_off},
	    {"learn_hz", &learn_hz},
	    {"settle_s", &settle_s},
	    {"confirm_s", &confirm_s},
	    {"confirm_far_s", &confirm_far_s},
	    {"confirm_guard_s", &confirm_guard_s},
	    {"near_m", &near_m},
	    {"blend_speed", &blend_speed},
	    {"blend_min_s", &blend_min_s},
	    {"blend_max_s", &blend_max_s},
	    {"guard_jump_m", &guard_jump_m},
	    {"accel_bias_walk", &ins.accel_bias_walk},
	    {"pose_tilt", &ins.pose_sigma_tilt},
	    {"gyro_rel", &ins.gyro_rel},
	    {"pose_p", &ins.pose_sigma_p},
	    {"blind_after_s", &blind_after_s},
	    {"blind_ease_s", &blind_ease_s},
	    {"off_max_s", &off_max_s},
	    {"retune_s", &retune_s},
	    {"tuned_offset", &tuned_offset},
	    {"tune_noise", &tuning.noise},
	    {"tune_scale", &tuning.scale},
	    {"tune_misaligned", &tuning.misaligned},
	    {"tune_offset", &tuning.offset},
	    {"tune_tilt", &tuning.tilt},
	    {"tune_gyro", &tuning.gyro_off},
	    {"tune_window_s", &tuning.window_s},
	};
	if (auto it = reals.find(name); it != reals.end()) {
		*it->second = value;
		return true;
	}
	if (name == "similar") {
		model.similar = value != 0;
	} else if (name == "min_samples") {
		model.min_samples = int(value);
	} else if (name == "max_samples") {
		model.max_samples = size_t(value);
	} else if (name == "imu") {
		use_imu = value != 0;
	} else if (name == "model") {
		use_model = value != 0;
	} else if (name == "tune") {
		tune = value != 0;
	} else if (name == "guard") {
		guard = value != 0;
	} else if (name == "chain_hip") {
		chain_hip = value != 0;
	} else {
		return false;
	}
	return true;
}

bool
Handover::apply(int64_t t_ns, Quat &q, Vec3 &p, Vec3 &v) const
{
	const double s = duration_s > 0 ? seconds(t_ns - start_ns) / duration_s : 1.0;
	if (s >= 1.0) {
		return false;
	}
	// Smooth at both ends.
	const double u = std::max(0.0, s);
	const double left = 1.0 - u * u * (3 - 2 * u);
	const double rate = -6 * u * (1 - u) / duration_s;
	p += left * dp;
	v += rate * dp;
	q = (Quat::Identity().slerp(left, dq) * q).normalized();
	return true;
}

Estimator::Estimator(const Config &config_, bool background_)
    : config(config_), store(config_.model), tuner(config_.tuning), background(background_)
{
	for (Device &d : devices) {
		d.ins = Ins(config.ins);
	}
	if (background) {
		worker = std::thread([this] {
			std::unique_lock lk(fit_mutex);
			while (!quit) {
				if (queue.empty()) {
					fit_cv.wait(lk);
					continue;
				}
				const FitRequest r = queue.front();
				queue.erase(queue.begin());
				lk.unlock();
				ModelPtr m = store.fit(r.key.target, r.key.refs, r.key.blind, r.hip, r.now);
				lk.lock();
				if (m != nullptr && r.generation == generation) {
					models[r.key] = m;
				}
			}
		});
	}
}

Estimator::~Estimator()
{
	{
		std::lock_guard lk(fit_mutex);
		quit = true;
	}
	fit_cv.notify_all();
	if (worker.joinable()) {
		worker.join();
	}
}

void
Estimator::run_fits()
{
	if (background) {
		return;
	}
	std::vector<FitRequest> todo;
	todo.swap(queue);
	for (const FitRequest &r : todo) {
		ModelPtr m = store.fit(r.key.target, r.key.refs, r.key.blind, r.hip, r.now);
		if (m != nullptr) {
			models[r.key] = m;
		}
	}
}

void
Estimator::set_device(int dev, Kind kind)
{
	if (dev < 0 || dev >= kMaxDevices) {
		return;
	}
	Device &d = devices[size_t(dev)];
	if (d.kind == kind) {
		return;
	}
	d.kind = kind;
	d.out.state = kind == Kind::TRACKER ? State::LEARNING : State::NONE;
}

void
Estimator::room_changed()
{
	store.clear();
	{
		std::lock_guard lk(fit_mutex);
		generation++;
		models.clear();
		requested.clear();
		queue.clear();
	}
	hip_dev = 0;
	tuner.clear();
	for (Device &d : devices) {
		d.votes = {};
		d.capable = false;
		d.off_since = 0;
		d.tuning = {};
		d.gravity = Vec3(0, kGravity, 0);
		d.ins.set_gravity(d.gravity, 0.5);
		d.calibration.gap();
		d.floor = 1e9;
		d.reach = 0;
		d.have_pose = false;
		d.error_known = false;
		d.ins.stop();
		if (d.hidden) {
			// Nothing left to go by, let the driver's own pose through.
			d.hidden = false;
			d.handover = {};
			d.handover_ready = true;
		}
		if (d.out.state != State::NONE) {
			d.out.state = State::LEARNING;
		}
	}
}

void
Estimator::set_memory(std::vector<Snapshot> samples, int hip)
{
	DeviceMask known = 0;
	for (const Snapshot &s : samples) {
		known |= s.mask;
	}
	store.set_memory(std::move(samples));
	for (int i = 1; i < kMaxDevices; i++) {
		Device &d = devices[size_t(i)];
		if (((known >> i) & 1) != 0 && d.kind == Kind::TRACKER) {
			d.from_memory = true;
			d.memory_checked = 0;
			d.memory_error = 0;
		}
	}
	if (hip_dev == 0 && hip > 0 && hip < kMaxDevices && devices[size_t(hip)].kind == Kind::TRACKER) {
		hip_dev = hip;
	}
	worn.clear();
	worn_open = true;
	next_refit = 0;
	std::lock_guard lk(fit_mutex);
	generation++;
	models.clear();
	requested.clear();
	queue.clear();
}

/*!
 * Feet trackers look all the same. Does the memory fit better with two of them
 * changed over?
 */
void
Estimator::check_worn(const Snapshot &s)
{
	auto miss = [&](const Snapshot &x, int i) {
		ModelPtr m;
		{
			std::lock_guard lk(fit_mutex);
			if (auto it = models.find({i, x.mask & ~(1u << i) & ~1u, false}); it != models.end()) {
				m = it->second;
			}
		}
		const Vec3 p = x.p[size_t(i)].cast<double>();
		return m == nullptr
		           ? -1.0
		           : std::min((m->predict_by_memory(x, x.q[size_t(i)].cast<double>()) - p).norm(), 1.0);
	};
	bool open = false;
	for (int a = 1; a < kMaxDevices; a++) {
		for (int b = a + 1; b < kMaxDevices; b++) {
			if (!devices[size_t(a)].from_memory || !devices[size_t(b)].from_memory) {
				continue;
			}
			Worn &w = worn[{a, b}];
			if (w.decided) {
				continue;
			}
			open = true;
			if (!s.has(a) || !s.has(b)) {
				continue;
			}
			const Snapshot x = swapped(s, a, b);
			const double same_a = miss(s, a);
			const double same_b = miss(s, b);
			const double other_a = miss(x, a);
			const double other_b = miss(x, b);
			if (same_a < 0 || same_b < 0 || other_a < 0 || other_b < 0) {
				continue;
			}
			w.n++;
			w.same += (same_a + same_b - w.same) / w.n;
			w.other += (other_a + other_b - w.other) / w.n;
			const double least = std::min(w.same, w.other);
			const double most = std::max(w.same, w.other);
			w.decided = w.n >= config.memory_swap_s * config.learn_hz ||
			            (w.n >= config.memory_swap_early_s * config.learn_hz &&
			             least < config.memory_swap_clear * most);
			if (w.decided && w.other < config.memory_swap_better * w.same) {
				store.swap_memory(a, b);
				if (hip_dev == a || hip_dev == b) {
					hip_dev = 0;
				}
				for (int i : {a, b}) {
					devices[size_t(i)].memory_checked = 0;
					devices[size_t(i)].memory_error = 0;
					devices[size_t(i)].error_known = false;
				}
				worn.clear();
				worn_open = false;
				next_refit = 0;
				std::lock_guard lk(fit_mutex);
				generation++;
				models.clear();
				requested.clear();
				queue.clear();
				return;
			}
		}
	}
	worn_open = open;
}

void
Estimator::forget_device(int dev)
{
	store.drop_device(dev);
	forget_models_of(dev);
}

void
Estimator::forget_models_of(int dev)
{
	std::lock_guard lk(fit_mutex);
	generation++;
	for (auto it = models.begin(); it != models.end();) {
		const bool uses = it->first.target == dev || ((it->first.refs >> dev) & 1) != 0;
		it = uses ? models.erase(it) : std::next(it);
	}
	requested.clear();
	queue.clear();
}

bool
Estimator::imu_live(const Device &d, double now) const
{
	return config.use_imu && d.imu.valid && now - d.last_imu < 0.06;
}

/*
 *
 * Input
 *
 */

void
Estimator::on_imu(const ImuEvent &ev)
{
	if (ev.dev <= 0 || ev.dev >= kMaxDevices) {
		return;
	}
	Device &d = devices[size_t(ev.dev)];
	if (d.kind != Kind::TRACKER || !config.use_imu) {
		return;
	}
	const double arrival = seconds(ev.arrival_ns);
	const std::optional<double> stamp = d.clock.map(ev.sample_time, arrival);
	if (!stamp) {
		return;
	}
	const double t = *stamp;
	d.last_imu = arrival;
	d.imu_count++;
	if (arrival - d.imu_count_since > 2) {
		d.imu_rate = d.imu_count_since > 0 ? d.imu_count / (arrival - d.imu_count_since) : 0;
		d.imu_count = 0;
		d.imu_count_since = arrival;
	}

	const bool clipped = d.rail.check(ev.acc, ev.off_scale);
	if (!d.hidden) {
		d.calibration.add_imu(t, ev.acc, ev.gyr);
	}
	if (!d.imu.valid) {
		return;
	}
	d.last_acc = d.imu.accel_scale * (d.imu.axes * ev.acc);
	d.ins.imu(t - d.imu.delay_s, d.tuning.accel * d.last_acc + d.tuning.accel_offset,
	          d.tuning.gyro * (d.imu.gyro_scale * (d.imu.axes * ev.gyr)), clipped);
}

void
Estimator::on_pose(const PoseEvent &ev)
{
	if (ev.dev < 0 || ev.dev >= kMaxDevices) {
		return;
	}
	Device &d = devices[size_t(ev.dev)];
	const double now = seconds(ev.arrival_ns);
	const double t = seconds(ev.t_ns);
	const bool was_ok = d.have_pose && d.pose.track == Track::OK;
	d.pose = ev;
	d.have_pose = true;

	if (ev.track == Track::OK) {
		if (!was_ok) {
			d.ok_since = now;
		}
		d.good = ev;
	}
	if (d.kind != Kind::TRACKER) {
		return;
	}

	if (ev.track == Track::OFF) {
		d.calibration.gap();
		if (!d.hidden && others_on(ev.dev)) {
			hide(ev.dev, now, false);
		}
		if (!d.hidden) {
			d.ins.stop();
		} else if (d.off_since == 0) {
			d.off_since = now;
			d.return_since = 0;
		}
		return;
	}
	d.off_since = 0;

	if (d.hidden) {
		if (!imu_live(d, now) && ev.track >= Track::DEGRADED) {
			// Without our own samples the driver's rotation has to do.
			d.ins.set_rotation(ev.q, ev.w);
			d.turn_known = now;
			d.blind = false;
		}
		if (ev.track != Track::OK) {
			d.return_since = 0;
			return;
		}
		// Back in sight, but the first poses are often still settling, and
		// a reflection claims to be tracked as well.
		if (d.return_since == 0) {
			d.return_since = now;
			d.sense_since = 0;
		}
		if (!makes_sense(ev.dev, ev, now)) {
			d.sense_since = 0;
		} else if (d.sense_since == 0) {
			d.sense_since = now;
		}
		const double limit = d.by_guard ? config.confirm_guard_s : config.confirm_far_s;
		if ((d.sense_since > 0 && now - d.sense_since >= config.confirm_s) || now - d.return_since >= limit) {
			show(ev.dev, now, true);
		}
		return;
	}

	if (ev.track != Track::OK) {
		d.calibration.gap();
		hide(ev.dev, now, false);
		return;
	}

	d.calibration.add_pose(t, ev.q, ev.p);
	if (!d.ins.started() || t - d.ins.t > 0.25) {
		d.ins.reset(t, ev.q, ev.p, ev.v);
		d.last_pose_fix = t;
		return;
	}
	const double jump = d.ins.innovation(t, ev.p);
	if (config.guard && d.capable && now - d.ok_since > config.settle_s &&
	    jump > config.guard_jump_m + 4 * d.ins.position_sigma()) {
		d.guards++;
		hide(ev.dev, now, true);
		return;
	}
	if (!imu_live(d, now)) {
		// The filter only idles along, ready to take over.
		d.ins.reset(t, ev.q, ev.p, ev.v);
		d.ins.w = ev.w;
		d.last_pose_fix = t;
		return;
	}
	if (t - d.last_pose_fix < 0.009) {
		return;
	}
	d.last_pose_fix = t;
	if (jump > 0.10) {
		// The optical side corrected itself, follow.
		d.ins.reset(t, ev.q, ev.p, ev.v);
		return;
	}
	d.ins.correct_pose(t, ev.q, ev.p);
}

bool
Estimator::makes_sense(int dev, const PoseEvent &ev, double now)
{
	const Device &d = devices[size_t(dev)];
	const Vec3 est = d.ins.p + d.ins.v * std::clamp(seconds(ev.t_ns) - d.ins.t, -0.03, 0.03);
	const double off = (ev.p - est).norm();
	if (off < config.near_m) {
		return true;
	}
	Vec3 body;
	double sigma = 0;
	if (!predict(dev, now, true, body, sigma, nullptr, nullptr)) {
		// Nobody to ask. Shortly after hiding the estimate can't be that wrong.
		return off < 0.35;
	}
	// The one that suits the body better, in doubt the driver.
	const double driver_off = (ev.p - body).norm();
	return driver_off < 1.5 * sigma || driver_off < (est - body).norm() + 0.03;
}

void
Estimator::hide(int dev, double now, bool by_guard)
{
	Device &d = devices[size_t(dev)];
	if (!d.capable || !d.ins.started()) {
		return;
	}
	d.hidden = true;
	d.turn_known = now;
	d.blind = false;
	d.off_since = 0;
	d.unanchored_since = 0;
	d.resting = false;
	d.planted = false;
	d.smooth.setZero();
	if (d.handover.duration_s > 0) {
		// Gone again before it was fully back, go on from what was shown.
		Quat q = Quat::Identity();
		Vec3 v = Vec3::Zero();
		if (!d.handover.apply(int64_t(now * 1e9), q, d.smooth, v)) {
			d.smooth.setZero();
		}
	}
	d.handover = {};
	d.last_tick = now;
	d.return_since = 0;
	d.sense_since = 0;
	d.by_guard = by_guard;
	d.last_model_fix = now;
	d.losses++;
	d.handover_ready = false;
	// The first poses after a loss are not the best.
	const bool settled = now - d.ok_since > config.settle_s;
	d.ins.doubt(settled ? 0.01 : 0.03, settled ? 0.05 : 0.15);
	d.out.state = State::ESTIMATING;
}

void
Estimator::show(int dev, double now, bool blend)
{
	Device &d = devices[size_t(dev)];
	const PoseEvent &m = d.pose;
	d.handover = {};
	d.handover.start_ns = m.t_ns;
	if (blend) {
		const double t = seconds(m.t_ns);
		const Vec3 est = d.ins.p + d.smooth + d.ins.v * std::clamp(t - d.ins.t, -0.03, 0.03);
		d.handover.dp = est - m.p;
		d.handover.dq = (d.ins.q * m.q.conjugate()).normalized();
		const double angle = quat_log(d.handover.dq).norm();
		d.handover.duration_s = std::clamp(std::max(d.handover.dp.norm() / config.blend_speed, angle / 3.0),
		                                   config.blend_min_s, config.blend_max_s);
	}
	d.handover_ready = true;
	d.hidden = false;
	d.blind = false;
	d.off_since = 0;
	d.ok_since = now;
	d.last_pose_fix = seconds(m.t_ns);
	d.ins.reset(seconds(m.t_ns), m.q, m.p, m.v);
	d.out.state = State::LEARNING;
}

bool
Estimator::take_handover(int dev, Handover &out)
{
	Device &d = devices[size_t(dev)];
	if (!d.handover_ready) {
		return false;
	}
	d.handover_ready = false;
	out = d.handover;
	return true;
}

/*
 *
 * Learning
 *
 */

Snapshot
Estimator::snapshot(double now, double at, int except, bool with_estimated_hip) const
{
	Snapshot s;
	s.t = at;
	for (int i = 0; i < kMaxDevices; i++) {
		const Device &d = devices[size_t(i)];
		if (i == except || (d.kind != Kind::HMD && d.kind != Kind::TRACKER) || !d.have_pose) {
			continue;
		}
		Quat q = d.good.q;
		Vec3 p = d.good.p;
		if (d.hidden) {
			if (!with_estimated_hip || i != hip_dev || d.out.state != State::ESTIMATING) {
				continue;
			}
			q = d.ins.q;
			p = d.ins.p;
		} else {
			if (d.pose.track != Track::OK || now - seconds(d.good.t_ns) > kFresh) {
				continue;
			}
			const double ahead = std::clamp(at - seconds(d.good.t_ns), -0.03, 0.03);
			p += d.good.v * ahead;
			q = quat_exp(d.good.w * ahead) * q;
		}
		s.mask |= 1u << i;
		s.q[size_t(i)] = q.cast<float>();
		s.p[size_t(i)] = p.cast<float>();
	}
	return s;
}

void
Estimator::vote_hip(double now)
{
	const Snapshot s = snapshot(now, now, -1, false);
	if (!s.has(kHmd) || s.p[kHmd].y() < 1.05f) {
		return;
	}
	const Vec3 head = s.p[kHmd].cast<double>();
	const Mat3 yt = heading_of(s.q[kHmd].cast<double>().toRotationMatrix()).transpose();
	for (int i = 1; i < kMaxDevices; i++) {
		if (!s.has(i)) {
			continue;
		}
		const Vec3 p = s.p[size_t(i)].cast<double>();
		const Vec3 rel = yt * (p - head);
		const double share = p.y() / head.y();
		HipVotes &v = devices[size_t(i)].votes;
		if (share < 0.40 || share > 0.80 || std::hypot(rel.x(), rel.z()) > 0.55) {
			v.n = std::max(0, v.n - 1);
			continue;
		}
		v.n = std::min(v.n + 1, 60);
		const double a = std::max(1.0 / v.n, 0.03);
		const Vec3 diff = rel - v.mean;
		v.mean += a * diff;
		v.var += a * (diff.squaredNorm() - v.var);
	}
	// Hands also hang at hip height, but they don't stay there.
	int best = 0;
	for (int i = 1; i < kMaxDevices; i++) {
		const HipVotes &v = devices[size_t(i)].votes;
		if (v.n < 8 || std::sqrt(v.var) > 0.22) {
			continue;
		}
		if (best == 0 || v.var < devices[size_t(best)].votes.var) {
			best = i;
		}
	}
	if (best != 0 && best != hip_dev) {
		const bool clear = hip_dev == 0 || devices[size_t(hip_dev)].votes.n < 8 ||
		                   devices[size_t(best)].votes.var < 0.4 * devices[size_t(hip_dev)].votes.var;
		if (clear) {
			hip_dev = best;
			next_refit = 0;
			std::lock_guard lk(fit_mutex);
			requested.clear();
		}
	}
}

void
Estimator::want_model(int target, DeviceMask refs, bool blind, double now, double max_age)
{
	const ModelKey key{target, refs, blind};
	std::lock_guard lk(fit_mutex);
	auto it = requested.find(key);
	if (it != requested.end() && now - it->second < max_age) {
		return;
	}
	requested[key] = now;
	queue.push_back({key, hip_dev, now, generation});
	if (background) {
		fit_cv.notify_one();
	}
}

Estimator::ModelPtr
Estimator::find_model(int target, DeviceMask available, bool blind, double now)
{
	want_model(target, available, blind, now, config.refit_s);
	run_fits();
	std::lock_guard lk(fit_mutex);
	if (auto it = models.find({target, available, blind}); it != models.end()) {
		return it->second;
	}
	// Not there yet: the best of what needs less.
	ModelPtr best;
	for (const auto &[key, m] : models) {
		if (key.target == target && key.blind == blind && (key.refs & ~available) == 0 &&
		    (best == nullptr || m->sigma < best->sigma)) {
			best = m;
		}
	}
	return best;
}

void
Estimator::learn(double now)
{
	Snapshot s = snapshot(now, now, -1, false);
	if (!s.has(kHmd)) {
		return;
	}
	const Vec3 head = s.p[kHmd].cast<double>();
	for (int i = 1; i < kMaxDevices; i++) {
		if (!s.has(i)) {
			continue;
		}
		const Device &d = devices[size_t(i)];
		// Fresh out of hiding, or nowhere near the body.
		if (now - d.ok_since < config.settle_s || (s.p[size_t(i)].cast<double>() - head).norm() > 2.3) {
			s.mask &= ~(1u << i);
		}
	}

	if (worn_open) {
		check_worn(s);
	}

	// How well would we have done just now?
	DeviceMask contradicting = 0;
	for (int i = 1; i < kMaxDevices; i++) {
		if (!s.has(i)) {
			continue;
		}
		Device &d = devices[size_t(i)];
		const Vec3 p = s.p[size_t(i)].cast<double>();
		d.floor = std::min(d.floor, p.y());
		d.reach = std::max(d.reach, (p - head).norm());
		const DeviceMask refs = s.mask & ~(1u << i) & ~1u;
		ModelPtr m;
		{
			std::lock_guard lk(fit_mutex);
			if (auto it = models.find({i, refs, false}); it != models.end()) {
				m = it->second;
			}
		}
		if (m == nullptr) {
			continue;
		}
		double sigma = 0;
		const double e = (m->predict(s, s.q[size_t(i)].cast<double>(), &sigma) - p).norm();
		if (d.from_memory) {
			d.memory_checked++;
			if (d.memory_checked <= config.memory_judge_s * config.learn_hz) {
				// Later on, the rest of it has got used to today as well.
				const double off = (m->predict_by_memory(s, s.q[size_t(i)].cast<double>()) - p).norm();
				d.memory_error += (off - d.memory_error) / d.memory_checked;
			}
			if (!worn_open && d.memory_checked >= config.memory_check_s * config.learn_hz &&
			    d.memory_error > config.memory_off) {
				// Worn differently today.
				d.from_memory = false;
				d.error_known = false;
				d.misfit = 0;
				d.dropped++;
				if (hip_dev == i) {
					hip_dev = 0;
				}
				store.drop_memory(i);
				forget_models_of(i);
				continue;
			}
			if (d.memory_checked > 60 * config.learn_hz) {
				d.from_memory = false; // Good.
			}
		}
		// Off by a lot in a pose we know. Sigma is large in new poses, those
		// are allowed to surprise us and are what we want to learn from.
		bool contradicts = e > std::max(0.25, 6 * sigma);
		if (contradicts && config.model.similar) {
			// Lying down for the first time is no reason to doubt the tracker.
			contradicts = m->familiar(s) > config.familiar;
		}
		d.misfit += (contradicts ? 1.0 : -2.0) / config.learn_hz;
		d.misfit = std::max(d.misfit, 0.0);
		if (contradicts) {
			// A reflection, most likely, which must not be learned.
			if (d.misfit < config.misfit_learn_s) {
				contradicting |= 1u << i;
			}
		} else {
			if (!d.error_known) {
				d.error_known = true;
				d.error_var = e * e;
			}
			d.error_var += (1.0 / (config.learn_hz * 20)) * (e * e - d.error_var);
		}
		// Taken off, or strapped on elsewhere: what we know is about the old spot.
		if (d.misfit > config.misfit_forget_s) {
			d.misfit = 0;
			d.error_known = false;
			d.dropped++;
			d.votes = {};
			if (hip_dev == i) {
				hip_dev = 0;
			}
			forget_device(i);
		}
	}
	s.mask &= ~contradicting;
	store.add(s);

	if (now < next_refit) {
		return;
	}
	next_refit = now + 1.0;
	for (int i = 1; i < kMaxDevices; i++) {
		if (!s.has(i)) {
			continue;
		}
		const DeviceMask refs = s.mask & ~(1u << i) & ~1u;
		want_model(i, refs, false, now, config.refit_s);
		want_model(i, 0, false, now, config.refit_s * 2);
		if (hip_dev != 0 && hip_dev != i && s.has(hip_dev)) {
			want_model(i, 1u << hip_dev, false, now, config.refit_s * 2);
		}
	}
	run_fits();
}

bool
Estimator::capable(int dev, DeviceMask refs)
{
	const Device &d = devices[size_t(dev)];
	if (!d.ins.started()) {
		return false;
	}
	if (!config.use_model) {
		return true;
	}
	if (d.from_memory && d.memory_checked < config.memory_check_s * config.learn_hz) {
		return false;
	}
	std::lock_guard lk(fit_mutex);
	auto it = models.find({dev, refs, false});
	if (it == models.end()) {
		it = models.find({dev, 0, false});
	}
	if (it == models.end() || it->second->sigma > config.max_sigma) {
		return false;
	}
	return !d.error_known || std::sqrt(d.error_var / 3) < 1.5 * config.max_sigma;
}

bool
Estimator::others_on(int dev) const
{
	for (int i = 1; i < kMaxDevices; i++) {
		const Device &d = devices[size_t(i)];
		if (i != dev && d.kind == Kind::TRACKER && d.have_pose && d.pose.track != Track::OFF) {
			return true;
		}
	}
	return false;
}

void
Estimator::retune()
{
	tuner.solve();
	const Vec3 g = tuner.gravity();
	for (int i = 1; i < kMaxDevices; i++) {
		Device &d = devices[size_t(i)];
		// Not in the middle of relying on it.
		if (d.kind != Kind::TRACKER || d.hidden || tuner.count(i) == 0) {
			continue;
		}
		const SensorTuning &s = tuner.tuning(i);
		const Vec3 before =
		    d.tuning.accel * d.last_acc + d.tuning.accel_offset - d.ins.q.conjugate() * d.gravity;
		const Vec3 after = s.accel * d.last_acc + s.accel_offset - d.ins.q.conjugate() * g;
		d.tuning = s;
		d.gravity = g;
		d.ins.set_gravity(g, (after - before).norm() > 0.02 ? config.tuned_offset : 0);
	}
}

/*
 *
 * Standing in
 *
 */

bool
Estimator::predict(
    int dev, double now, bool allow_chain, Vec3 &out, double &sigma, Mat3 *out_turn, std::optional<Quat> *out_q)
{
	if (!config.use_model) {
		return false;
	}
	const Device &d = devices[size_t(dev)];
	const bool chain = allow_chain && config.chain_hip && dev != hip_dev && hip_dev != 0 && devices[size_t(hip_dev)].hidden;
	const Snapshot s = snapshot(now, d.ins.t, dev, chain);
	if (!s.has(kHmd)) {
		return false;
	}
	ModelPtr m = out_q != nullptr ? find_model(dev, s.mask & ~1u, true, now) : nullptr;
	const bool blind = m != nullptr;
	if (!blind) {
		m = find_model(dev, s.mask & ~1u, false, now);
	}
	if (m == nullptr) {
		return false;
	}
	if (blind) {
		Quat q = d.ins.q;
		out = m->predict(s, q, &sigma, &q);
		*out_q = q;
	} else {
		out = m->predict(s, d.ins.q, &sigma);
	}
	if (out_turn != nullptr && blind) {
		out_turn->setZero();
	} else if (out_turn != nullptr) {
		constexpr double h = 0.01;
		for (int i = 0; i < 3; i++) {
			const Quat dq = quat_exp(h * Vec3::Unit(i));
			out_turn->col(i) = (m->predict(s, d.ins.q * dq, nullptr) - out) / h;
		}
	}
	if (chain) {
		sigma = std::hypot(sigma, 0.5 * devices[size_t(hip_dev)].out.sigma);
	}
	return out.allFinite();
}

void
Estimator::tick_hidden(int dev, double now)
{
	Device &d = devices[size_t(dev)];
	if (!imu_live(d, now)) {
		d.ins.coast(now);
	} else {
		if (d.blind && d.ins.level()) {
			d.blind = false;
		}
		if (!d.blind) {
			d.turn_known = now;
		}
	}

	// The filter may correct itself at once, to the eye that is a twitch.
	d.smooth *= std::exp(-std::max(0.0, now - d.last_tick) / std::max(config.smooth_s, 1e-3));
	d.last_tick = now;
	const Vec3 before = d.ins.p;
	correct_hidden(dev, now);
	d.smooth += before - d.ins.p;
}

void
Estimator::correct_hidden(int dev, double now)
{
	Device &d = devices[size_t(dev)];
	const bool imu = imu_live(d, now);

	d.resting = imu && d.ins.resting(d.resting);
	d.planted = imu && dev != hip_dev && d.ins.p.y() < d.floor + config.stance_height && d.ins.stance(d.planted);
	const bool resting = d.resting;
	const bool stance = d.planted;
	if (resting) {
		d.ins.correct_velocity(Vec3::Zero(), 0.005);
	} else if (stance) {
		d.ins.correct_velocity(Vec3::Zero(), config.stance_sigma);
	}

	if (d.out.state == State::HOLDING) {
		// The samples only turn it from here on.
		d.ins.p = d.hold;
		d.ins.stop_moving();
	}

	const double step = now - d.last_model_fix;
	if (step >= 0.0195) {
		d.last_model_fix = now;
		Vec3 p;
		double sigma = 0;
		Mat3 turn;
		std::optional<Quat> seen;
		const bool lost_turn = now - d.turn_known > config.blind_after_s;
		if (predict(dev, now, true, p, sigma, &turn, lost_turn ? &seen : nullptr)) {
			d.unanchored_since = 0;
			if (seen) {
				if (!d.blind) {
					d.blind = true;
					d.blind_since = now;
					d.blind_dq = (d.ins.q * seen->conjugate()).normalized();
				}
				const double u =
				    std::min((now - d.blind_since) / std::max(config.blind_ease_s, 1e-3), 1.0);
				const double left = 1 - u * u * (3 - 2 * u);
				const Quat q = Quat::Identity().slerp(left, d.blind_dq) * *seen;
				const Vec3 w = quat_log(q * d.ins.q.conjugate()) / std::max(step, 0.02);
				d.ins.set_rotation(q, w * std::min(1.0, 6.0 / std::max(w.norm(), 1e-6)));
			}
			const double corr = imu ? config.model_corr_s : config.model_corr_noimu_s;
			double r = sigma * std::sqrt(std::max(1.0, corr / std::min(step, 0.1)));
			bool use = true;
			const double off = (p - d.ins.p).norm();
			if (off > config.doubt_sigmas * std::hypot(sigma, d.ins.position_sigma())) {
				// No body bends like that, the samples led us astray.
				d.ins.doubt(config.doubt_p * off, config.doubt_v * off);
			}
			if (resting || stance) {
				// It hasn't moved, so whatever the model now thinks is about
				// the rest of the body. Only fix what is plainly wrong.
				const double pull = resting ? config.rest_pull : config.stance_pull;
				use = pull > 0 && off > std::max(config.still_off_m, 2.5 * sigma);
				r /= std::sqrt(std::max(pull, 1e-3));
			}
			if (use) {
				d.ins.correct_position(p, r, imu ? turn : Mat3(Mat3::Zero()));
			}
			d.out.sigma = std::min(sigma, std::max(0.005, d.ins.position_sigma()));
			d.out.state = State::ESTIMATING;
		} else {
			if (d.unanchored_since == 0) {
				d.unanchored_since = now;
			}
			// Samples alone are good for a moment, then only for the rotation.
			const double alone = now - d.unanchored_since;
			if (alone > config.alone_s) {
				if (alone <= config.alone_s + 0.6) {
					d.ins.correct_velocity(Vec3::Zero(), 0.2);
				} else if (d.out.state != State::HOLDING) {
					d.out.state = State::HOLDING;
					d.hold = d.ins.p;
				}
			}
			d.out.sigma = std::max(0.005, d.ins.position_sigma());
		}
	}
	if (d.floor < 1e8) {
		d.ins.clamp_height(d.floor - 0.04);
	}
	const Device &head = devices[kHmd];
	if (d.reach > 0.2 && head.pose.track == Track::OK && now - seconds(head.pose.arrival_ns) < kFresh) {
		d.ins.clamp_distance(head.pose.p, d.reach * 1.06);
	}
}

void
Estimator::tick(int64_t now_ns)
{
	const double now = seconds(now_ns);

	if (now >= next_vote || next_vote - now > 2) {
		next_vote = now + 0.5;
		vote_hip(now);
	}
	if (now >= next_learn || next_learn - now > 2) {
		next_learn = now + 1.0 / config.learn_hz;
		learn(now);
	}

	if (config.tune && (now >= next_tune || next_tune - now > 2 * config.retune_s)) {
		next_tune = now + config.retune_s;
		retune();
	}

	const Snapshot tracked = snapshot(now, now, -1, false);
	// The hips first, the feet may lean on them.
	for (int k = 0; k < kMaxDevices; k++) {
		const int i = k == 0 ? hip_dev : (k == hip_dev ? 0 : k);
		Device &d = devices[size_t(i)];
		if (d.kind != Kind::TRACKER || !d.have_pose) {
			continue;
		}

		if (!d.hidden && config.use_imu && now >= d.next_calibration) {
			d.next_calibration = now + (d.imu.valid ? 60 : 2);
			if (d.calibration.worth_trying()) {
				const ImuCalibration::Result r = d.calibration.solve(true);
				if (r.valid) {
					if (!d.imu.valid) {
						d.ins.stop(); // Starts over with the next pose.
					}
					if (r.axes != d.imu.axes || r.accel_scale != d.imu.accel_scale ||
					    r.gyro_scale != d.imu.gyro_scale) {
						tuner.drop_device(i);
						d.tuning = {};
						d.ins.set_gravity(d.gravity, 0.5);
					}
					d.imu = r;
				} else if (!d.imu.valid) {
					d.imu.correlation = r.correlation;
					d.imu.tilt_deg = r.tilt_deg;
					d.imu.pairs = r.pairs;
				}
			}
		}

		if (!d.hidden && d.pose.track == Track::OK && now - seconds(d.pose.arrival_ns) > 0.06 &&
		    now - seconds(d.pose.arrival_ns) < 2) {
			// The driver went quiet without a word.
			hide(i, now, false);
		}
		if (!d.hidden && config.tune && d.imu.valid && now >= d.next_window && d.pose.track == Track::OK &&
		    now - d.ok_since > config.settle_s + config.tuning.window_s) {
			d.next_window = now + config.tuning.window_s;
			SensorWindow w;
			if (d.calibration.compare(now - 0.06 - config.tuning.window_s, now - 0.06, d.imu, w)) {
				tuner.add(i, w);
			}
		}
		if (d.hidden && d.off_since > 0 && (now - d.off_since > config.off_max_s || !others_on(i))) {
			// Switched off, then.
			show(i, now, false);
			d.ins.stop();
		}
		if (d.hidden) {
			tick_hidden(i, now);
		} else {
			if (d.pose.track == Track::OK) {
				d.capable = capable(i, tracked.mask & ~(1u << i) & ~1u);
			}
			d.out.state = d.pose.track == Track::OK && d.capable ? State::READY : State::LEARNING;
			d.out.sigma = 0;
		}
		d.out.t_ns = int64_t(d.ins.t * 1e9);
		d.out.q = d.ins.q;
		d.out.p = d.ins.p;
		d.out.v = d.ins.v;
		if (d.hidden) {
			d.out.p += d.smooth;
			d.out.v -= d.smooth / std::max(config.smooth_s, 1e-3);
		}
		d.out.w = d.ins.w;
	}
}

Estimator::Info
Estimator::info(int dev)
{
	const Device &d = devices[size_t(dev)];
	Info r;
	r.kind = d.kind;
	r.samples = d.kind == Kind::TRACKER ? store.count((1u << dev) | 1u) : 0;
	r.recent_error = d.error_known ? std::sqrt(d.error_var) : 0;
	r.imu = d.imu;
	r.imu_rate = d.imu_rate;
	r.losses = d.losses;
	r.guards = d.guards;
	r.dropped = d.dropped;
	std::lock_guard lk(fit_mutex);
	for (const auto &[key, m] : models) {
		if (key.target == dev && !key.blind && (r.model_sigma == 0 || m->sigma < r.model_sigma)) {
			r.model_sigma = m->sigma;
		}
	}
	return r;
}

} // namespace xrt::auxiliary::fbt
