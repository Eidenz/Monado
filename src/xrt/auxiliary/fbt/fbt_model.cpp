// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Learned relation between a tracker and the rest of the body.
 * @ingroup aux_fbt
 */

#include "fbt_model.hpp"

#include <Eigen/Cholesky>

#include <algorithm>
#include <bit>
#include <map>
#include <tuple>
#include <cmath>

namespace xrt::auxiliary::fbt {

Mat3
heading_of(const Mat3 &r)
{
	// Devices look along -Z, the sign only has to be consistent.
	const Vec3 f = -r.col(2);
	Vec3 h(f.x(), 0, f.z());
	if (h.norm() < 0.2) {
		// Looking straight up or down: the top of the head points the way.
		const Vec3 u = r.col(1);
		h = Vec3(u.x(), 0, u.z()) * (f.y() < 0 ? 1.0 : -1.0);
	}
	const double n = h.norm();
	if (n < 1e-6) {
		return Mat3::Identity();
	}
	h /= n;
	Mat3 out;
	const Vec3 up = Vec3::UnitY();
	out.col(2) = -h;
	out.col(1) = up;
	out.col(0) = up.cross(Vec3(-h));
	return out;
}

namespace {

	//! Time of samples from earlier sessions.
	constexpr double kEarlier = -1e9;

	struct Pose
	{
		Mat3 r;
		Vec3 p;
	};

Pose
pose_of(const Snapshot &s, int dev)
{
	return {s.q[dev].cast<double>().toRotationMatrix(), s.p[dev].cast<double>()};
}

/*
 * Joints: p_t - p_hmd = sum w_r (p_r - p_hmd) + R_hmd a + sum R_r a_r + R_t b + up (c + g h)
 */
int
joint_size(size_t refs, bool blind)
{
	return int(4 * refs) + 3 + (blind ? 0 : 3) + 2;
}

template <typename Derived>
void
joint_rows(const Pose &hmd, const std::vector<Pose> &refs, const Mat3 *rt, Eigen::MatrixBase<Derived> &a)
{
	int c = 0;
	for (const Pose &r : refs) {
		a.col(c++) = r.p - hmd.p;
	}
	a.template block<3, 3>(0, c) = hmd.r;
	c += 3;
	for (const Pose &r : refs) {
		a.template block<3, 3>(0, c) = r.r;
		c += 3;
	}
	if (rt != nullptr) {
		a.template block<3, 3>(0, c) = *rt;
		c += 3;
	}
	a.col(c++) = Vec3::UnitY();
	a.col(c++) = Vec3::UnitY() * hmd.p.y();
}

int
feature_size(size_t refs, bool hip, bool blind)
{
	return (blind ? 11 : 20) + int(12 * refs) + (hip ? (blind ? 3 : 21) : 0);
}

template <typename Derived>
void
put(Eigen::MatrixBase<Derived> &z, int &c, const Mat3 &m)
{
	for (int k = 0; k < 3; k++) {
		z.template segment<3>(c) = m.col(k);
		c += 3;
	}
}

template <typename Derived>
void
features(const Pose &hmd,
	 const std::vector<Pose> &refs,
	 int hip_slot,
	 const Mat3 *rt,
	 const Mat3 &heading,
	 Eigen::MatrixBase<Derived> &z)
{
	const Mat3 yt = heading.transpose();
	int c = 0;
	z[c++] = 1;
	z[c++] = hmd.p.y();
	put(z, c, yt * hmd.r);
	if (rt != nullptr) {
		put(z, c, yt * *rt);
	}
	for (const Pose &r : refs) {
		z.template segment<3>(c) = yt * (r.p - hmd.p);
		c += 3;
		put(z, c, yt * r.r);
	}
	if (hip_slot >= 0) {
		const Pose &h = refs[size_t(hip_slot)];
		const Mat3 wt = heading_of(h.r).transpose();
		z.template segment<3>(c) = wt * (hmd.p - h.p);
		c += 3;
		if (rt != nullptr) {
			put(z, c, wt * *rt);
			put(z, c, h.r.transpose() * *rt);
		}
	}
}

} // namespace

Eigen::VectorXf
FittedModel::moment(const Snapshot &snap, const Mat3 &heading, const Mat3 *own) const
{
	const Mat3 yt = heading.transpose();
	Eigen::VectorXf m(7 + 3 * long(ref_list.size()) + (own != nullptr ? 6 : 0));
	const Pose hmd = pose_of(snap, kHmd);
	const float far = float(1 / config.similar_m);
	const float turned = float(1 / config.similar_turn);
	long c = 0;
	auto put_turn = [&](const Mat3 &r) {
		m.segment<3>(c) = turned * (yt * r.col(1)).cast<float>();
		m.segment<3>(c + 3) = turned * (yt * r.col(2)).cast<float>();
		c += 6;
	};
	m[c++] = far * float(hmd.p.y());
	put_turn(hmd.r);
	for (int r : ref_list) {
		m.segment<3>(c) = far * (yt * (snap.p[size_t(r)].cast<double>() - hmd.p)).cast<float>();
		c += 3;
	}
	if (own != nullptr) {
		put_turn(*own);
	}
	return m;
}

void
FittedModel::recall(const Eigen::VectorXf &now, bool only_memory, Eigen::VectorXd &out) const
{
	auto add = [&](long from, long to, Eigen::VectorXd &sum) {
		double total = 0;
		for (long i = from; i < to; i++) {
			const float d = (moments.col(i) - now).squaredNorm();
			if (d < 18) {
				const double k = std::exp(-0.5 * double(d));
				total += k;
				sum += k * missed.col(i).cast<double>();
			}
		}
		return total;
	};
	// Earlier sessions only have a say as far as this one doesn't know better:
	// however many of them there are, they don't count more than a few of today's.
	out = Eigen::VectorXd::Zero(missed.rows());
	const double before = add(0, first_new, out);
	if (only_memory) {
		out /= before + config.similar_half;
		return;
	}
	out *= config.similar_half / (before + config.similar_half);
	const double today = add(first_new, moments.cols(), out);
	out /= today + config.similar_half;
}

double
FittedModel::familiar(const Snapshot &snap) const
{
	if (moments.cols() == 0) {
		return 0;
	}
	const Mat3 heading = heading_of(snap.q[kHmd].cast<double>().toRotationMatrix());
	const Eigen::VectorXf now = moment(snap, heading, nullptr);
	double sum = 0;
	for (long i = 0; i < moments.cols(); i++) {
		sum += std::exp(-0.5 * double((moments.col(i).head(now.size()) - now).squaredNorm()));
	}
	return sum;
}

Vec3
FittedModel::predict(const Snapshot &snap, const Quat &q, double *out_sigma, Quat *out_q) const
{
	return predict(snap, q, false, out_sigma, out_q);
}

Vec3
FittedModel::predict_by_memory(const Snapshot &snap, const Quat &q) const
{
	return predict(snap, q, true, nullptr, nullptr);
}

Vec3
FittedModel::predict(const Snapshot &snap, const Quat &q, bool only_memory, double *out_sigma, Quat *out_q) const
{
	const Pose hmd = pose_of(snap, kHmd);
	std::vector<Pose> refs_now;
	refs_now.reserve(ref_list.size());
	int hip_slot = -1;
	for (size_t i = 0; i < ref_list.size(); i++) {
		refs_now.push_back(pose_of(snap, ref_list[i]));
		if (ref_list[i] == hip) {
			hip_slot = int(i);
		}
	}
	const Mat3 own = q.toRotationMatrix();
	const Mat3 *rt = blind ? nullptr : &own;

	Eigen::Matrix<double, 3, Eigen::Dynamic, 0, 3, 80> a(3, joints.size());
	joint_rows(hmd, refs_now, rt, a);
	const Vec3 base = hmd.p + a * joints;

	const Mat3 heading = heading_of(hmd.r);
	Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 256, 1> z(correction.rows());
	features(hmd, refs_now, hip_slot, rt, heading, z);
	const double leverage = std::max(0.0, z.dot(inverse * z));
	Eigen::VectorXd similar = Eigen::VectorXd::Zero(correction.cols());
	if (moments.cols() > 0) {
		recall(moment(snap, heading, rt), only_memory, similar);
	}
	const Vec3 corr = heading * (correction.leftCols<3>().transpose() * z);

	// Leverage says how far the pose is from everything learned so far.
	const double x = leverage / leverage_half;
	const double trust = 1.0 / (1.0 + x * x);
	if (out_sigma != nullptr) {
		*out_sigma = sigma * std::sqrt(1.0 + 4.0 * std::min(leverage, 2.0));
	}
	if (blind && out_q != nullptr) {
		// Two of the axes, which only have to be made square again.
		const Vec3 front = correction.middleCols<3>(3).transpose() * z + similar.segment<3>(3);
		const Vec3 up = correction.middleCols<3>(6).transpose() * z + similar.segment<3>(6);
		if (front.norm() > 0.1 && up.cross(front).norm() > 0.01) {
			Mat3 r;
			r.col(2) = front.normalized();
			r.col(0) = up.cross(front).normalized();
			r.col(1) = r.col(2).cross(r.col(0));
			*out_q = Quat(Mat3(heading * r));
		}
	}
	return base + trust * corr + heading * similar.head<3>();
}

Snapshot
swapped(const Snapshot &snap, int a, int b)
{
	Snapshot s = snap;
	std::swap(s.q[size_t(a)], s.q[size_t(b)]);
	std::swap(s.p[size_t(a)], s.p[size_t(b)]);
	s.mask &= ~((1u << a) | (1u << b));
	s.mask |= snap.has(a) ? 1u << b : 0;
	s.mask |= snap.has(b) ? 1u << a : 0;
	return s;
}

bool
SampleStore::add(const Snapshot &snap)
{
	if (!snap.has(kHmd)) {
		return false;
	}
	std::lock_guard lk(mutex);

	// Standing still teaches nothing new, and would drown everything else.
	bool moved = snap.mask != last.mask || snap.t - last.t > 5.0 || snap.t < last.t;
	for (int i = 0; i < kMaxDevices && !moved; i++) {
		if (!snap.has(i)) {
			continue;
		}
		moved = (snap.p[i] - last.p[i]).norm() > 0.015f || snap.q[i].angularDistance(last.q[i]) > 0.07f;
	}
	if (!moved) {
		return false;
	}
	last = snap;

	if (samples.size() < config.max_samples) {
		samples.push_back(snap);
		return true;
	}
	// Full: make room among the older ones, but keep a bit of everything.
	rng = rng * 1664525u + 1013904223u;
	const size_t victim = (uint64_t(rng) * (samples.size() * 3 / 4)) >> 32;
	samples.erase(samples.begin() + long(victim));
	samples.push_back(snap);
	return true;
}

void
SampleStore::drop_device(int dev)
{
	drop_memory(dev);
	std::lock_guard lk(mutex);
	for (Snapshot &s : samples) {
		s.mask &= ~(1u << dev);
	}
}

void
SampleStore::clear()
{
	std::lock_guard lk(mutex);
	samples.clear();
	last = {};
}

void
SampleStore::set_memory(std::vector<Snapshot> list)
{
	for (Snapshot &s : list) {
		s.t = kEarlier;
	}
	std::lock_guard lk(mutex);
	memory = std::move(list);
}

void
SampleStore::drop_memory(int dev)
{
	std::lock_guard lk(mutex);
	for (Snapshot &s : memory) {
		s.mask &= ~(1u << dev);
	}
}

void
SampleStore::swap_memory(int a, int b)
{
	std::lock_guard lk(mutex);
	for (Snapshot &s : memory) {
		s = swapped(s, a, b);
	}
}

std::vector<Snapshot>
SampleStore::learned()
{
	std::lock_guard lk(mutex);
	return samples;
}

std::vector<Snapshot>
SampleStore::remembered()
{
	std::lock_guard lk(mutex);
	return memory;
}

std::vector<Snapshot>
pick_memory(const std::vector<Snapshot> &newer, const std::vector<Snapshot> &older, size_t most)
{
	// Postures, roughly: how high the head is, how far it looks up or down, and
	// which devices were seen.
	std::map<std::tuple<int, int, DeviceMask>, std::vector<const Snapshot *>> postures;
	size_t total = 0;
	for (const std::vector<Snapshot> *list : {&newer, &older}) {
		// The latest first.
		for (auto it = list->rbegin(); it != list->rend(); ++it) {
			if (!it->has(kHmd) || std::popcount(it->mask) < 2) {
				continue;
			}
			const float look = it->q[kHmd].toRotationMatrix()(1, 2);
			const int height = int(std::floor(it->p[kHmd].y() / 0.15f));
			postures[{height, int(std::lround(look / 0.4f)), it->mask}].push_back(&*it);
			total++;
		}
	}
	// As many of each as possible without going over.
	size_t each = total;
	if (total > most) {
		size_t low = 0;
		while (low < each) {
			const size_t mid = (low + each + 1) / 2;
			size_t sum = 0;
			for (const auto &[key, list] : postures) {
				sum += std::min(list.size(), mid);
			}
			if (sum <= most) {
				low = mid;
			} else {
				each = mid - 1;
			}
		}
	}
	std::vector<Snapshot> out;
	for (const auto &[key, list] : postures) {
		const size_t n = std::min(list.size(), each);
		// Half of them the latest, the rest from all over.
		const size_t latest = list.size() > n ? n / 2 : n;
		for (size_t i = 0; i < latest; i++) {
			out.push_back(*list[i]);
		}
		for (size_t i = latest; i < n; i++) {
			out.push_back(*list[latest + (i - latest) * (list.size() - latest) / (n - latest)]);
		}
	}
	return out;
}

size_t
SampleStore::size()
{
	std::lock_guard lk(mutex);
	return samples.size();
}

int
SampleStore::count(DeviceMask mask)
{
	std::lock_guard lk(mutex);
	const auto all = [mask](const Snapshot &s) { return (s.mask & mask) == mask; };
	return int(std::count_if(samples.begin(), samples.end(), all) +
	           std::count_if(memory.begin(), memory.end(), all));
}

std::shared_ptr<const FittedModel>
SampleStore::fit(int target, DeviceMask refs, bool blind, int hip, double now)
{
	const DeviceMask need = refs | (1u << target) | (1u << kHmd);
	std::vector<Snapshot> use;
	{
		std::lock_guard lk(mutex);
		use.reserve(memory.size() + samples.size());
		for (const std::vector<Snapshot> *list : {&memory, &samples}) {
			for (const Snapshot &s : *list) {
				if ((s.mask & need) == need) {
					use.push_back(s);
				}
			}
		}
	}
	const int n = int(use.size());
	if (n < config.min_samples) {
		return nullptr;
	}

	auto m = std::make_shared<FittedModel>();
	m->target = target;
	m->refs = refs;
	m->blind = blind;
	m->samples = n;
	m->fit_time = now;
	m->leverage_half = config.leverage_half;
	int hip_slot = -1;
	for (int i = 1; i < kMaxDevices; i++) {
		if ((refs >> i) & 1) {
			if (i == hip) {
				hip_slot = int(m->ref_list.size());
			}
			m->ref_list.push_back(i);
		}
	}
	m->hip = hip_slot >= 0 ? hip : 0;

	const int jd = joint_size(m->ref_list.size(), blind);
	const int fd = feature_size(m->ref_list.size(), hip_slot >= 0, blind);

	// Everything per sample once, both layers and the reweighting reuse it.
	Eigen::MatrixXd ja(3 * n, jd);
	Eigen::VectorXd jb(3 * n);
	Eigen::MatrixXd z(n, fd);
	std::vector<Mat3> headings(static_cast<size_t>(n));
	Eigen::VectorXd recency(n);
	Eigen::MatrixXd y(n, blind ? 9 : 3);
	std::vector<Pose> refs_now;
	for (int i = 0; i < n; i++) {
		const Snapshot &s = use[size_t(i)];
		const Pose hmd = pose_of(s, kHmd);
		const Pose t = pose_of(s, target);
		refs_now.clear();
		for (int r : m->ref_list) {
			refs_now.push_back(pose_of(s, r));
		}
		Eigen::Matrix<double, 3, Eigen::Dynamic, 0, 3, 80> a(3, jd);
		joint_rows(hmd, refs_now, blind ? nullptr : &t.r, a);
		ja.middleRows<3>(3 * i) = a;
		jb.segment<3>(3 * i) = t.p - hmd.p;
		headings[size_t(i)] = heading_of(hmd.r);
		Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 256, 1> zi(fd);
		features(hmd, refs_now, hip_slot, blind ? nullptr : &t.r, headings[size_t(i)], zi);
		if (blind) {
			const Mat3 seen = headings[size_t(i)].transpose() * t.r;
			y.row(i).segment<3>(3) = seen.col(2).transpose();
			y.row(i).segment<3>(6) = seen.col(1).transpose();
		}
		z.row(i) = zi.transpose();
		recency[i] = std::max(config.old_weight, std::exp(-(now - s.t) / config.forget_s));
	}

	Eigen::VectorXd w = recency;
	Eigen::VectorXd err(n);
	Eigen::MatrixXd g;
	for (int pass = 0; pass < 2; pass++) {
		const double wsum = w.sum();

		Eigen::VectorXd sw3(3 * n);
		for (int i = 0; i < n; i++) {
			sw3.segment<3>(3 * i).setConstant(std::sqrt(w[i]));
		}
		const Eigen::MatrixXd wa = sw3.asDiagonal() * ja;
		Eigen::MatrixXd gj = Eigen::MatrixXd::Zero(jd, jd);
		gj.selfadjointView<Eigen::Lower>().rankUpdate(wa.transpose());
		gj.diagonal().array() += config.joint_ridge * wsum;
		const Eigen::LLT<Eigen::MatrixXd> lj(gj.selfadjointView<Eigen::Lower>());
		if (lj.info() != Eigen::Success) {
			return nullptr;
		}
		m->joints = lj.solve(wa.transpose() * (sw3.asDiagonal() * jb));

		const Eigen::VectorXd rj = jb - ja * m->joints;
		for (int i = 0; i < n; i++) {
			y.row(i).head<3>() = (headings[size_t(i)].transpose() * rj.segment<3>(3 * i)).transpose();
		}

		const Eigen::VectorXd sw = w.array().sqrt();
		const Eigen::MatrixXd wz = sw.asDiagonal() * z;
		g = Eigen::MatrixXd::Zero(fd, fd);
		g.selfadjointView<Eigen::Lower>().rankUpdate(wz.transpose());
		g.diagonal().array() += config.ridge * wsum;
		g(0, 0) += (1e-9 - config.ridge) * wsum;
		const Eigen::LLT<Eigen::MatrixXd> lz(g.selfadjointView<Eigen::Lower>());
		if (lz.info() != Eigen::Success) {
			return nullptr;
		}
		m->correction = lz.solve(wz.transpose() * (sw.asDiagonal() * y));
		m->inverse = lz.solve(Eigen::MatrixXd::Identity(fd, fd));

		err = (y - z * m->correction).leftCols<3>().rowwise().norm();
		const double var = (w.array() * err.array().square()).sum() / wsum;
		m->sigma = std::max(0.004, std::sqrt(var / 3.0));
		const double knee = config.huber * std::sqrt(var);
		for (int i = 0; i < n; i++) {
			w[i] = recency[i] * (err[i] > knee ? knee / err[i] : 1.0);
		}
	}
	if (!m->joints.allFinite() || !m->correction.allFinite() || !m->inverse.allFinite()) {
		return nullptr;
	}
	m->config = config;
	if (config.similar) {
		Eigen::MatrixXf moments;
		Eigen::MatrixXf missed(y.cols(), n);
		for (int i = 0; i < n; i++) {
			const Snapshot &s = use[size_t(i)];
			const Pose t = pose_of(s, target);
			const Mat3 &heading = headings[size_t(i)];
			const Eigen::VectorXf mo = m->moment(s, heading, blind ? nullptr : &t.r);
			if (i == 0) {
				moments.resize(mo.size(), n);
			}
			moments.col(i) = mo;
			// Without this yet, as it is still empty.
			const Vec3 off = t.p - m->predict(s, s.q[size_t(target)].cast<double>(), nullptr);
			missed.col(i).head<3>() = (heading.transpose() * off).cast<float>();
			if (blind) {
				missed.col(i).tail(6) =
				    (y.row(i) - z.row(i) * m->correction).tail(6).transpose().cast<float>();
			}
		}
		m->first_new = std::count_if(use.begin(), use.end(), [](const Snapshot &s) { return s.t <= kEarlier; });
		m->moments = std::move(moments);
		m->missed = std::move(missed);
	}
	return m;
}

} // namespace xrt::auxiliary::fbt
