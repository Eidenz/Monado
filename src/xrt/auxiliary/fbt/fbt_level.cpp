// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Keeps the room level, whatever the lighthouse driver thinks is up.
 * @ingroup aux_fbt
 */

#include "fbt_level.hpp"

#include <algorithm>
#include <cmath>

namespace xrt::auxiliary::fbt {

namespace {
	constexpr double kDeg = 180 / M_PI;

	double
	seconds(int64_t ns)
	{
		return double(ns) * 1e-9;
	}

	double
	angle_deg(const Vec3 &a, const Vec3 &b)
	{
		return std::atan2(a.cross(b).norm(), a.dot(b)) * kDeg;
	}

	double
	angle_deg(const Quat &a, const Quat &b)
	{
		return quat_log(a.conjugate() * b).norm() * kDeg;
	}
} // namespace

/*
 *
 * Measuring
 *
 */

bool
LevelSensor::set_device(int dev, Kind kind)
{
	if (devices[size_t(dev)].kind == kind) {
		return false;
	}
	devices[size_t(dev)] = {};
	devices[size_t(dev)].kind = kind;
	tuner.drop_device(dev);
	if (dev == kHmd) {
		head = HeadLevel(config.head);
		head_known_s = 0;
	}
	return true;
}

void
LevelSensor::clear()
{
	for (Device &d : devices) {
		const Kind kind = d.kind;
		d = {};
		d.kind = kind;
	}
	tuner.clear();
	head.reset();
	first = 0;
	next_tune = 0;
	overall.reset();
	recent.reset();
}

int
LevelSensor::sources() const
{
	int n = 0;
	for (int i = 0; i < kMaxDevices; i++) {
		n += tuner.count(i) > 0 ? 1 : 0;
	}
	return n;
}

std::optional<HeadSensor>
LevelSensor::head_sensor() const
{
	return head.up() && head_known_s > config.head_save_s ? std::optional(head.sensor()) : std::nullopt;
}

double
LevelSensor::head_unsure() const
{
	const HeadSensor s = head.sensor();
	return std::max(s.gyro.unsure, s.accel.unsure);
}

void
LevelSensor::restore_head(const HeadSensor &sensor)
{
	head.restore(sensor);
}

void
LevelSensor::on_imu(const ImuEvent &ev)
{
	if (ev.dev < 0 || ev.dev >= kMaxDevices || devices[size_t(ev.dev)].kind == Kind::NONE) {
		return;
	}
	Device &d = devices[size_t(ev.dev)];
	if (const std::optional<double> t = d.clock.map(ev.sample_time, seconds(ev.arrival_ns))) {
		d.calibration.add_imu(*t, ev.acc, ev.gyr);
		if (ev.dev == kHmd && d.imu.valid) {
			head.guess_delay(d.imu.delay_s);
			head.imu(*t, d.imu.accel_scale * (d.imu.axes * ev.acc),
			         d.imu.gyro_scale * (d.imu.axes * ev.gyr));
		}
	}
}

void
LevelSensor::on_pose(const PoseEvent &ev)
{
	if (ev.dev < 0 || ev.dev >= kMaxDevices || devices[size_t(ev.dev)].kind == Kind::NONE) {
		return;
	}
	Device &d = devices[size_t(ev.dev)];
	const double now = seconds(ev.arrival_ns);
	if (ev.dev == kHmd && ev.track >= Track::DEGRADED && d.imu.valid) {
		// Right after it was found again as well, that is when it is off the most.
		head.pose(seconds(ev.t_ns), ev.q, ev.p, ev.track == Track::OK,
		          overall ? overall->dir : Vec3(Vec3::UnitY()));
	}
	if (ev.track != Track::OK) {
		d.ok = false;
		d.calibration.gap();
		return;
	}
	if (!d.ok || now - d.last_ok > 0.1) {
		d.ok_since = now;
	}
	d.ok = true;
	d.last_ok = now;
	// What comes right after it was found again is often wrong.
	if (now - d.ok_since > config.settle_s) {
		d.calibration.add_pose(seconds(ev.t_ns), ev.q, ev.p);
	} else {
		d.calibration.gap();
	}
}

void
LevelSensor::tick(int64_t now_ns)
{
	const double now = seconds(now_ns);
	for (int i = 0; i < kMaxDevices; i++) {
		Device &d = devices[size_t(i)];
		if (d.kind == Kind::NONE || !d.ok) {
			continue;
		}
		if (now >= d.next_calibration) {
			d.next_calibration = now + (d.imu.valid ? 60 : 1);
			if (d.calibration.worth_trying()) {
				const ImuCalibration::Result r = d.calibration.solve(true, config.max_lean_deg + 4);
				if (r.valid) {
					if (r.axes != d.imu.axes || r.accel_scale != d.imu.accel_scale ||
					    r.gyro_scale != d.imu.gyro_scale) {
						tuner.drop_device(i);
					}
					d.imu = r;
				}
			}
		}
		if (i == kHmd && head.up()) {
			head_known_s += std::clamp(now - last_tick, 0.0, 0.1);
		}
		const double w = config.tuning.window_s;
		if (d.imu.valid && now >= d.next_window && now - d.last_ok < 0.05 &&
		    now - d.ok_since > config.settle_s + w + 0.1) {
			d.next_window = now + w;
			SensorWindow window;
			if (d.calibration.compare(now - 0.06 - w, now - 0.06, d.imu, window)) {
				tuner.add(i, window);
				if (first == 0) {
					first = now;
				}
			}
		}
	}

	last_tick = now;

	if (first == 0 || now < next_tune) {
		return;
	}
	next_tune = now + (now - first < config.early_s ? config.retune_early_s : config.retune_s);
	tuner.expire(now - config.forget_s);
	tuner.solve();

	auto usable = [&](const Vec3 &dir, double sigma) -> std::optional<Up> {
		sigma = std::hypot(sigma, config.floor_deg);
		if (!(sigma < config.known_deg) || angle_deg(dir, Vec3::UnitY()) > config.max_lean_deg) {
			return std::nullopt;
		}
		return Up{dir, sigma};
	};
	const std::optional<Up> next = usable(tuner.gravity().normalized(), tuner.tilt_sigma_deg());
	if (next) {
		overall = next; // Otherwise the last one is as good as it gets.
	}
	Vec3 dir;
	const int n = tuner.recent_up(now - config.recent_s, dir);
	recent = next && n >= config.recent_windows ? usable(dir, tuner.tilt_sigma_deg()) : std::nullopt;
}


/*
 *
 * Placing
 *
 */

void
RoomFrame::load(const SavedLevel &saved)
{
	store = saved;
	changed = false;
}

bool
RoomFrame::take_changed()
{
	const bool was = changed;
	changed = false;
	return was;
}

void
RoomFrame::set_up(const Vec3 &up)
{
	up_now = up.normalized();
	level_q = Quat::FromTwoVectors(up_now, Vec3::UnitY());
}

void
RoomFrame::reset()
{
	turned = Quat::Identity();
	turned_at = 0;
	for (Base &b : bases) {
		b.turned = Quat::Identity();
		b.turned_at = 0;
	}
	set_up(Vec3::UnitY());
	centre = -(room_q.conjugate() * room_p);
	by_memory = false;
	follow_here = false;
	settled = false;
	moving = false;
	good_since = 0;
	here_since = 0;
	last_advance = 0;
	remembered = false;
	head_off.setZero();
	head_share = 0;
	head_q = Quat::Identity();
}

bool
RoomFrame::set_enabled(bool enabled)
{
	if (enabled == on) {
		return false;
	}
	on = enabled;
	const bool moved = angle_deg(turned, Quat::Identity()) > 1e-6;
	reset();
	if (store.enabled != on) {
		store.enabled = on;
		changed = true;
	}
	return moved;
}

void
RoomFrame::set_room(const std::string &id, const Quat &q, const Vec3 &p, bool live)
{
	const Vec3 before = -(room_q.conjugate() * room_p);
	const Vec3 after = -(q.conjugate() * p);
	const bool same_universe = id == store.universe;
	const bool same_room = same_universe && angle_deg(q, store.room_q) < 0.001 && (p - store.room_p).norm() < 1e-5;
	room_q = q;
	room_p = p;
	universe = id;

	if (live && on && same_universe) {
		// Whoever wrote this went by the poses we show, so what moved is the
		// middle of the room we show.
		centre += level_q.conjugate() * (after - before);
		if (store.centre && !same_room) {
			store.centre = level_q * centre;
		}
	} else {
		if (!same_room) {
			store.centre.reset();
		}
		if (!same_universe) {
			store.stations.clear();
		}
		if (!live) {
			reset();
		} else if (!same_room) {
			centre = after;
		}
	}
	if (!same_room) {
		store.universe = id;
		store.room_q = q;
		store.room_p = p;
		changed = true;
	}
}

RoomFrame::Frames
RoomFrame::follow(int dev, const Quat &base_q, const Vec3 &base_p, double now)
{
	Base &b = bases[size_t(dev)];
	if (!b.known) {
		b.known = true;
		b.turned = turned;
	} else if (on && base_q.coeffs() != b.q.coeffs()) {
		// A new level turns the driver's world around the reference station.
		// Anything else is about where a station hangs.
		const Quat turn = (base_q * b.q.conjugate()).normalized();
		if (angle_deg(turn, Quat::Identity()) > config.relevel_deg && (base_p - turn * b.p).norm() < 0.003) {
			b.turned = (turn * b.turned).normalized();
			b.turned_at = now;
			// The headset has the last word, it is what everything is seen from.
			if (dev == kHmd || !bases[kHmd].known || now - bases[kHmd].seen > 1) {
				if (angle_deg(b.turned, turned) > 0.005) {
					turned = b.turned;
					turned_at = now;
					relevel_count++;
				}
			}
		}
	}
	if (now - std::max(turned_at, b.turned_at) > config.follow_s) {
		b.turned = turned;
	}
	b.q = base_q;
	b.p = base_p;
	b.seen = now;

	if (!on) {
		started = started || dev == kHmd;
		return current(dev);
	}

	if (!settled && !by_memory && !moving && good_since == 0) {
		// Nothing measured yet, but the stations hang where they did last time.
		const StationUp *best = nullptr;
		bool clear = true;
		for (const StationUp &s : store.stations) {
			if (std::abs(s.distance - base_p.norm()) < config.same_station_m) {
				clear = clear && best == nullptr;
				best = &s;
			}
		}
		if (best != nullptr && clear) {
			by_memory = true;
			const Vec3 up = b.turned.conjugate() * (base_q * best->up);
			if (!started) {
				set_up(up); // Nobody has seen anything yet.
				if (store.centre) {
					centre = level_q.conjugate() * *store.centre;
				}
				settled = true;
			}
			memory_up = up;
		}
	}
	if (dev == kHmd) {
		started = true;
	}

	return current(dev);
}

RoomFrame::Frames
RoomFrame::current(int dev) const
{
	Frames f;
	if (!on) {
		f.q = f.steady_q = room_q;
		f.p = f.steady_p = room_p;
		return f;
	}
	const Base &b = bases[size_t(dev)];
	const Quat back = (b.known ? b.turned : turned).conjugate();
	f.steady_q = (room_q * back).normalized();
	f.steady_p = room_p;
	f.q = (room_q * level_q * back).normalized();
	f.p = -(room_q * (level_q * centre));
	return f;
}

void
RoomFrame::straighten_head(double dt, const std::optional<Vec3> &head)
{
	std::optional<Vec3> want;
	if (head) {
		const Vec3 r = quat_log(Quat::FromTwoVectors(steady_turn() * *head, Vec3::UnitY()));
		if (r.norm() * kDeg < config.head_max_deg) {
			want = r;
		}
	}
	if (want) {
		if (head_share == 0) {
			head_off = *want; // Not seen by anybody yet.
		}
		const Vec3 left = *want - head_off;
		const double step = config.head_deg_s / kDeg * dt;
		head_off += left.norm() > step ? Vec3(left * (step / left.norm())) : left;
	}
	head_share = std::clamp(head_share + (want ? dt : -dt) / config.head_blend_s, 0.0, 1.0);
	const double smooth = head_share * head_share * (3 - 2 * head_share);
	head_q = quat_exp(smooth * head_off);
}

void
RoomFrame::advance(double now,
                   const std::optional<LevelSensor::Up> &up,
                   const std::optional<LevelSensor::Up> &around,
                   const std::optional<Vec3> &head)
{
	const double dt = last_advance > 0 ? std::clamp(now - last_advance, 0.0, 0.1) : 0;
	last_advance = now;
	if (!on) {
		return;
	}
	straighten_head(dt, head);
	// The headset looks after itself, no need to move everything else with it.
	const std::optional<LevelSensor::Up> here = head_share > 0 ? up : around;

	// Both are measured with the room setup on top.
	const Quat back = room_q.conjugate();
	std::optional<Vec3> target;
	if (up && (!settled || up->sigma_deg <= config.settled_deg)) {
		target = back * up->dir; // A room that is level isn't moved on a hunch.
	} else if (by_memory && !settled) {
		target = memory_up;
	}
	if (up && here && settled && angle_deg(up->dir, here->dir) > config.here_deg / 2 &&
	    angle_deg(back * here->dir, up_now) > config.here_deg) {
		here_since = here_since == 0 ? now : here_since;
		if (now - here_since > config.here_s) {
			follow_here = true;
		}
	} else if (!follow_here) {
		here_since = 0;
	}
	if (follow_here) {
		if (!here) {
			return; // Lying still. Stay as it is.
		}
		if (up && angle_deg(up->dir, here->dir) > config.here_deg / 3) {
			target = back * here->dir;
		} else {
			follow_here = false;
			here_since = 0;
		}
	}
	if (!target) {
		return;
	}

	const double off = angle_deg(up_now, *target);
	if (off > (settled ? config.start_deg : config.done_deg)) {
		moving = true;
	}
	if (moving) {
		const double step = (settled ? config.slow_deg_s : config.fast_deg_s) * dt;
		if (off <= std::max(step, config.done_deg)) {
			set_up(*target);
			moving = false;
		} else {
			const Vec3 axis = up_now.cross(*target).normalized();
			set_up(quat_exp(axis * (step / kDeg)) * up_now);
		}
		if (!settled && store.centre) {
			// Not the first time in this room: it is where it was, only level.
			centre = level_q.conjugate() * *store.centre;
		}
	}

	if (!up || up->sigma_deg > config.settled_deg) {
		good_since = 0;
		return;
	}
	good_since = good_since == 0 ? now : good_since;
	if (now - good_since < config.settled_s || moving) {
		return;
	}
	if (!settled) {
		settled = true;
	}
	remember(now, back * up->dir);
}

void
RoomFrame::remember(double now, const Vec3 &measured)
{
	if (remembered) {
		return;
	}
	remembered = true;
	if (!store.centre) {
		store.centre = level_q * centre;
		changed = true;
	}
	// What each station that the driver starts from thinks of this level.
	std::vector<double> done;
	for (const Base &b : bases) {
		if (!b.known || now - b.seen > 1) {
			continue;
		}
		const Vec3 up = b.q.conjugate() * (b.turned * measured);
		const double distance = b.p.norm();
		if (std::any_of(done.begin(), done.end(),
		                [&](double d) { return std::abs(d - distance) < config.same_station_m; })) {
			continue; // Several devices, one station.
		}
		done.push_back(distance);
		auto it = std::find_if(store.stations.begin(), store.stations.end(), [&](const StationUp &s) {
			return std::abs(s.distance - distance) < config.same_station_m;
		});
		if (it == store.stations.end()) {
			store.stations.push_back({distance, up, 1});
		} else if (angle_deg(it->up, up) > 1.5) {
			*it = {distance, up, 1}; // Somebody moved it.
		} else {
			const double weight = 1.0 / std::min(it->sessions + 1, 5);
			it->up = (it->up + weight * (up - it->up)).normalized();
			it->distance += weight * (distance - it->distance);
			it->sessions++;
		}
		changed = true;
	}
}

bool
RoomFrame::base(int dev, Quat &out_q, Vec3 &out_p) const
{
	const Base &b = bases[size_t(dev)];
	out_q = b.q;
	out_p = b.p;
	return b.known;
}

Quat
RoomFrame::steady_turn() const
{
	return on ? (room_q * level_q * room_q.conjugate()).normalized() : Quat::Identity();
}

void
RoomFrame::steady_to_shown(Quat &q, Vec3 &p) const
{
	if (!on) {
		return;
	}
	const Quat turn = steady_turn();
	// Out of the room setup, level, and back in around the middle.
	const Vec3 raw = room_q.conjugate() * (p - room_p);
	p = room_q * (level_q * (raw - centre));
	q = (turn * q).normalized();
}

double
RoomFrame::lean_deg() const
{
	return on ? angle_deg(up_now, Vec3::UnitY()) : 0;
}

} // namespace xrt::auxiliary::fbt
