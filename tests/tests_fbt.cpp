// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Hidden tracker estimation tests, on a simple simulated body.
 */

#include "catch_amalgamated.hpp"

#include "fbt/fbt_estimator.hpp"
#include "fbt/fbt_record.hpp"

#include <cstdio>
#include <filesystem>
#include <functional>
#include <vector>

using namespace xrt::auxiliary::fbt;

namespace {

constexpr int HIP = 3;
constexpr int LEFT = 4;
constexpr int RIGHT = 5;

struct Rigid
{
	Quat q;
	Vec3 p;
};

Quat
turn(double a, const Vec3 &axis)
{
	return Quat(Eigen::AngleAxisd(a, axis.normalized()));
}

/*
 * Somebody who walks in circles, looks around, and bends over now and then.
 * Smooth in time, so that speeds and accelerations are what they should be.
 */
Rigid
body(int dev, double t)
{
	const double yaw = 0.35 * t + 0.5 * std::sin(0.31 * t);
	const Quat heading = turn(yaw, Vec3::UnitY());
	const Vec3 at(1.2 * std::sin(0.35 * t), 0, 1.2 * std::cos(0.35 * t));
	const double bend = 0.45 * (1 + std::sin(0.23 * t)) * 0.5;
	const Quat torso = heading * turn(-bend, Vec3::UnitX()) * turn(0.12 * std::sin(1.3 * t), Vec3::UnitZ());
	const Vec3 hips = at + Vec3(0, 0.95 - 0.12 * bend + 0.02 * std::sin(6 * t), 0);

	if (dev == HIP) {
		return {torso * turn(0.4, Vec3(1, 2, 3)), hips + torso * Vec3(0, 0.03, 0.13)};
	}
	if (dev == kHmd) {
		const Quat head = torso * turn(0.5 * std::sin(0.7 * t), Vec3::UnitY()) * turn(0.3 * std::sin(0.9 * t), Vec3::UnitX());
		return {head, hips + torso * Vec3(0, 0.55, 0) + head * Vec3(0, 0.12, -0.09)};
	}
	const double side = dev == LEFT ? -1 : 1;
	const double swing = 0.45 * std::sin(3 * t + (dev == LEFT ? 0 : M_PI));
	const Quat leg = heading * turn(swing, Vec3::UnitX());
	return {leg * turn(-0.8 * side, Vec3(3, 1, 2)), hips + heading * Vec3(0.1 * side, 0, 0) + leg * Vec3(0, -0.82, 0.04)};
}

struct Sensor
{
	Mat3 axes{Mat3::Identity()};
	double acc_unit{1};
	double gyr_unit{1};
	//! Never calibrated, and in a room setup that leans over.
	Vec3 offset{Vec3::Zero()};
	Vec3 gravity{0, kGravity, 0};
};

//! What a motion sensor on the device would measure, from finite differences.
ImuEvent
sample(int dev, double t, const Sensor &s)
{
	constexpr double h = 1e-3;
	const Rigid a = body(dev, t - h);
	const Rigid b = body(dev, t);
	const Rigid c = body(dev, t + h);
	const Vec3 acc = (a.p - 2 * b.p + c.p) / (h * h) + s.gravity;
	ImuEvent ev;
	ev.dev = dev;
	ev.arrival_ns = int64_t((t + 0.002) * 1e9);
	ev.sample_time = t - 500; // Its own clock.
	ev.acc = s.axes * (b.q.conjugate() * acc + s.offset) * s.acc_unit;
	ev.gyr = s.axes * (quat_log(a.q.conjugate() * c.q) / (2 * h)) * s.gyr_unit;
	return ev;
}

PoseEvent
pose(int dev, double t, Track track)
{
	constexpr double h = 1e-3;
	const Rigid a = body(dev, t - h);
	const Rigid b = body(dev, t);
	const Rigid c = body(dev, t + h);
	PoseEvent ev;
	ev.dev = dev;
	ev.t_ns = int64_t(t * 1e9);
	ev.arrival_ns = int64_t((t + 0.004) * 1e9);
	ev.track = track;
	ev.q = b.q;
	ev.p = b.p;
	ev.v = (c.p - a.p) / (2 * h);
	ev.w = b.q * (quat_log(a.q.conjugate() * c.q) / (2 * h));
	return ev;
}

struct Session
{
	Estimator est;
	Sensor sensor;
	bool with_imu{true};
	double t{1000};
	//! Changes a pose before the estimator gets to see it.
	std::function<void(PoseEvent &)> meddle;
	//! Same for a sample. @return false to lose it.
	std::function<bool(ImuEvent &)> meddle_imu;
	std::function<void()> each_tick;

	explicit Session(const Config &config) : est(config, false)
	{
		est.set_device(kHmd, Kind::HMD);
		for (int d : {HIP, LEFT, RIGHT}) {
			est.set_device(d, Kind::TRACKER);
		}
	}

	void
	run(double seconds)
	{
		const int steps = int(seconds * 500);
		for (int i = 0; i < steps; i++) {
			t += 0.002;
			for (int d : {HIP, LEFT, RIGHT}) {
				ImuEvent ev = sample(d, t, sensor);
				if (with_imu && (!meddle_imu || meddle_imu(ev))) {
					est.on_imu(ev);
				}
			}
			if (i % 2 == 0) {
				for (int d : {kHmd, HIP, LEFT, RIGHT}) {
					PoseEvent ev = pose(d, t, Track::OK);
					if (meddle) {
						meddle(ev);
					}
					est.on_pose(ev);
				}
				est.tick(int64_t((t + 0.0045) * 1e9));
				if (each_tick) {
					each_tick();
				}
			}
		}
	}

	double
	error(int dev) const
	{
		const Estimate &e = est.estimate(dev);
		return (e.p - body(dev, double(e.t_ns) * 1e-9).p).norm();
	}
};

void
hide_all(PoseEvent &ev)
{
	if (ev.dev != kHmd) {
		ev.track = Track::INVALID;
		ev.p = Vec3::Zero();
		ev.q = Quat::Identity();
	}
}

} // namespace

TEST_CASE("fbt recording")
{
	const std::string path = (std::filesystem::temp_directory_path() / "tests_fbt_recording.fbt").string();
	{
		Recorder rec;
		REQUIRE(rec.start(path, 100'000'000));
		RecordDevice d = {};
		d.kind = uint32_t(Kind::TRACKER);
		std::snprintf(d.serial, sizeof(d.serial), "LHR-12345678");
		rec.add_device(5, HIP, d);
		for (int i = 0; i < 1000; i++) {
			rec.add_imu(sample(HIP, 10 + i * 0.001, {}));
			rec.add_pose(pose(HIP, 10 + i * 0.001, i == 500 ? Track::INVALID : Track::OK));
		}
		rec.add_mark(6, "hello");
		rec.stop();
		CHECK_FALSE(rec.active());
	}

	int poses = 0;
	int imus = 0;
	int lost = 0;
	bool device = false;
	bool mark = false;
	REQUIRE(read_recording(path, [&](const Record &r) {
		switch (r.type) {
		case RecordType::DEVICE: device = std::string(r.device.serial) == "LHR-12345678" && r.dev == HIP; break;
		case RecordType::MARK: mark = r.text == "hello"; break;
		case RecordType::IMU:
			CHECK((r.imu.acc - sample(HIP, 10 + imus * 0.001, {}).acc).norm() < 1e-4);
			imus++;
			break;
		case RecordType::POSE: {
			const double t = double(r.pose.t_ns) * 1e-9;
			CHECK((r.pose.p - body(HIP, t).p).norm() < 1e-4);
			lost += r.pose.track == Track::INVALID;
			poses++;
			break;
		}
		default: break;
		}
	}));
	CHECK(device);
	CHECK(mark);
	CHECK(imus == 1000);
	CHECK(poses < 400); // Thinned out,
	CHECK(poses > 200);
	CHECK(lost == 1); // but never a change of state.

	// Half a record at the end is what a crash leaves behind.
	std::filesystem::resize_file(path, std::filesystem::file_size(path) - 5);
	CHECK(read_recording(path, [](const Record &) {}));
	std::filesystem::resize_file(path, 4);
	CHECK_FALSE(read_recording(path, [](const Record &) {}));
	std::filesystem::remove(path);
}

TEST_CASE("fbt motion sensor calibration")
{
	Sensor s;
	s.axes << 0, 1, 0, 0, 0, 1, 1, 0, 0;
	s.acc_unit = -1 / kGravity;
	s.gyr_unit = 180 / M_PI;

	ImuCalibration cal;
	CHECK_FALSE(cal.worth_trying());
	for (int i = 0; i < 20000; i++) {
		const double t = 50 + i * 0.001;
		const ImuEvent ev = sample(LEFT, t, s);
		cal.add_imu(t + 0.007, ev.acc, ev.gyr); // Stamped late.
		if (i % 4 == 0) {
			cal.add_pose(t, body(LEFT, t).q, body(LEFT, t).p);
		}
	}
	REQUIRE(cal.worth_trying());
	const ImuCalibration::Result r = cal.solve(true);
	REQUIRE(r.valid);
	CHECK(r.correlation > 0.999);
	CHECK((r.axes - s.axes.transpose()).norm() < 1e-9);
	CHECK(r.gyro_scale == Catch::Approx(M_PI / 180));
	CHECK(r.accel_scale == Catch::Approx(-kGravity));
	CHECK(r.delay_s == Catch::Approx(0.007).margin(0.001));
}

TEST_CASE("fbt motion sensor calibration with little motion")
{
	// A foot that shifts a bit while standing.
	auto stand = [](double t) { return turn(0.25 * std::sin(1.3 * t), Vec3(1, 0.4, 0.2)) * turn(0.7, Vec3(1, 2, 3)); };
	Mat3 swapped;
	swapped << 0, 1, 0, 0, 0, 1, 1, 0, 0;
	for (const Mat3 &axes : {Mat3(Mat3::Identity()), swapped}) {
		ImuCalibration cal;
		for (int i = 0; i < 10000; i++) {
			const double t = 50 + i * 0.001;
			const Vec3 gyr = quat_log(stand(t - 1e-3).conjugate() * stand(t + 1e-3)) / 2e-3;
			cal.add_imu(t, axes * (stand(t).conjugate() * Vec3(0, kGravity, 0)), axes * gyr);
			if (i % 4 == 0) {
				cal.add_pose(t, stand(t), Vec3::Zero());
			}
		}
		REQUIRE(cal.worth_trying());
		CHECK_FALSE(cal.turned_a_lot());
		// Enough to recognize what is expected, not to believe anything else.
		CHECK(cal.solve(true).valid == axes.isIdentity());
	}
}

TEST_CASE("fbt stands in for hidden trackers")
{
	const bool with_imu = GENERATE(true, false);
	CAPTURE(with_imu);

	Session s{Config{}};
	s.with_imu = with_imu;
	s.run(60);
	CHECK(s.est.hip() == HIP);
	for (int d : {HIP, LEFT, RIGHT}) {
		CAPTURE(d);
		CHECK(s.est.estimate(d).state == State::READY);
		CHECK(s.est.info(d).imu.valid == with_imu);
	}

	std::array<Vec3, kMaxDevices> frozen;
	std::array<double, kMaxDevices> sum{};
	std::array<double, kMaxDevices> freeze{};
	int n = 0;
	for (int d : {HIP, LEFT, RIGHT}) {
		frozen[size_t(d)] = body(d, s.t).p;
	}
	s.meddle = hide_all;
	s.each_tick = [&] {
		n++;
		for (int d : {HIP, LEFT, RIGHT}) {
			sum[size_t(d)] += s.error(d);
			freeze[size_t(d)] += (frozen[size_t(d)] - body(d, s.t).p).norm();
		}
	};
	// Without rotation from the driver either: only the sensor knows how it turns.
	if (!with_imu) {
		s.meddle = [](PoseEvent &ev) {
			if (ev.dev != kHmd) {
				ev.track = Track::DEGRADED;
				ev.p = Vec3::Zero();
			}
		};
	}
	s.run(10);
	for (int d : {HIP, LEFT, RIGHT}) {
		CAPTURE(d, sum[size_t(d)] / n, freeze[size_t(d)] / n);
		CHECK(s.est.estimate(d).state == State::ESTIMATING);
		CHECK(sum[size_t(d)] / n < (with_imu ? 0.06 : 0.12));
		CHECK(sum[size_t(d)] < 0.15 * freeze[size_t(d)]);
	}
}

TEST_CASE("fbt hands back without a jump")
{
	Session s{Config{}};
	s.run(60);
	s.meddle = hide_all;
	s.run(8);
	const Vec3 before = s.est.estimate(LEFT).p;
	const double before_t = double(s.est.estimate(LEFT).t_ns) * 1e-9;
	s.meddle = nullptr;

	Handover h;
	bool got = false;
	double worst = 0;
	Vec3 last = before;
	double last_t = before_t;
	s.each_tick = [&] {
		got |= s.est.take_handover(LEFT, h);
		// The way the driver serves it.
		PoseEvent m = pose(LEFT, s.t, Track::OK);
		Vec3 p = s.est.estimate(LEFT).p;
		double t = double(s.est.estimate(LEFT).t_ns) * 1e-9;
		if (got) {
			h.apply(m.t_ns, m.q, m.p, m.v);
			p = m.p;
			t = s.t;
		}
		const double true_step = (body(LEFT, t).p - body(LEFT, last_t).p).norm();
		worst = std::max(worst, (p - last).norm() - true_step);
		last = p;
		last_t = t;
	};
	s.run(1.5);
	REQUIRE(got);
	CHECK(worst < 0.01);
	CHECK((last - body(LEFT, last_t).p).norm() < 1e-6);
	CHECK(s.est.estimate(LEFT).state == State::READY);
	CHECK_FALSE(s.est.take_handover(LEFT, h));
}

TEST_CASE("fbt carries on when a tracker only shows up briefly")
{
	Session s{Config{}};
	s.run(60);
	s.meddle = hide_all;
	s.run(2);
	REQUIRE(s.est.estimate(HIP).state == State::ESTIMATING);
	s.meddle = nullptr;
	s.run(0.15); // Long enough to go back to it, too short to settle.
	CHECK(s.est.estimate(HIP).state == State::READY);
	s.meddle = hide_all;
	s.run(0.1);
	CHECK(s.est.estimate(HIP).state == State::ESTIMATING);
	s.run(8);
	for (int d : {HIP, LEFT, RIGHT}) {
		CAPTURE(d);
		CHECK(s.est.estimate(d).state == State::ESTIMATING);
		CHECK(s.error(d) < 0.15);
	}
}

TEST_CASE("fbt carries on without a radio link")
{
	Session s{Config{}};
	s.run(60);

	// Covered by the body: nothing arrives at all, then the driver gives it up.
	bool noticed = false;
	auto cover = [&](PoseEvent &ev) {
		if (ev.dev == HIP) {
			ev = PoseEvent{.arrival_ns = ev.arrival_ns,
			               .t_ns = ev.t_ns,
			               .dev = HIP,
			               .track = noticed ? Track::OFF : Track::INVALID};
		}
	};
	s.meddle = cover;
	s.meddle_imu = [](ImuEvent &ev) { return ev.dev != HIP; };
	s.run(3);
	noticed = true;

	double sum = 0;
	double worst_turn = 0;
	double freeze = 0;
	const Vec3 frozen = body(HIP, s.t).p;
	int n = 0;
	s.each_tick = [&] {
		const Estimate &e = s.est.estimate(HIP);
		sum += s.error(HIP);
		freeze += (body(HIP, s.t).p - frozen).norm();
		worst_turn = std::max(worst_turn, e.q.angularDistance(body(HIP, double(e.t_ns) * 1e-9).q));
		n++;
	};
	s.run(10);
	CHECK(s.est.estimate(HIP).state == State::ESTIMATING);
	CAPTURE(sum / n, freeze / n);
	CHECK(sum / n < 0.08);
	CHECK(sum < 0.2 * freeze);
	CHECK(worst_turn < 0.45);

	// The link comes back before the base stations see it again.
	s.meddle_imu = nullptr;
	noticed = false;
	s.each_tick = nullptr;
	s.run(4);
	CHECK(s.est.estimate(HIP).state == State::ESTIMATING);
	CHECK(s.error(HIP) < 0.12);
	s.meddle = nullptr;
	s.run(1);
	CHECK(s.est.estimate(HIP).state == State::READY);
}

TEST_CASE("fbt lets go of trackers that are switched off")
{
	Session s{Config{}};
	s.run(60);
	auto off = [&](int from) {
		return [from](PoseEvent &ev) {
			if (ev.dev >= from) {
				ev.track = Track::OFF;
			}
		};
	};
	Handover h;
	SECTION("all of them")
	{
		s.meddle = off(HIP);
		s.run(0.1);
		for (int d : {HIP, LEFT, RIGHT}) {
			CHECK(s.est.estimate(d).state == State::LEARNING);
		}
	}
	SECTION("one of them, after a while")
	{
		s.meddle = off(RIGHT);
		s.run(100);
		CHECK(s.est.estimate(RIGHT).state == State::ESTIMATING);
		s.run(25);
		CHECK(s.est.estimate(RIGHT).state == State::LEARNING);
		CHECK(s.est.take_handover(RIGHT, h));
		CHECK(h.duration_s == 0);
		s.meddle = nullptr;
		s.run(2);
		CHECK(s.est.estimate(RIGHT).state == State::READY);
	}
}

TEST_CASE("fbt copes with a leaning room and uncalibrated sensors")
{
	std::array<double, 2> error{};
	for (const bool tune : {false, true}) {
		Config config;
		config.tune = tune;
		Session s{config};
		s.sensor.offset = Vec3(0.25, -0.1, 0.2);
		s.sensor.gravity = kGravity * Vec3(-0.03, 1, -0.037).normalized();
		s.run(60);
		if (tune) {
			CHECK(s.est.room_tilt_deg() == Catch::Approx(2.73).margin(0.4));
		}
		s.meddle = hide_all;
		int n = 0;
		s.each_tick = [&] {
			for (int d : {HIP, LEFT, RIGHT}) {
				error[size_t(tune)] += s.error(d);
				n++;
			}
		};
		s.run(5);
		error[size_t(tune)] /= n;

		s.meddle = nullptr;
		s.est.room_changed();
		CHECK(s.est.room_tilt_deg() == 0);
	}
	CAPTURE(error[0], error[1]);
	CHECK(error[1] < 0.03);
	CHECK(error[1] < 0.5 * error[0]);
}

TEST_CASE("fbt sample clock")
{
	SampleClock clock;
	double t = 100;
	auto next = [&](double stamp_error, double late) {
		t += 0.004;
		return clock.map(t - 60 + stamp_error, t + late);
	};
	for (int i = 0; i < 1000; i++) {
		const auto got = next(0, 0.002 + 0.001 * (i % 5));
		REQUIRE(got);
		CHECK(std::abs(*got - t) < 0.0085);
	}
	// A gap in the radio link: one stamp ahead by the gap, then as before.
	t += 0.17;
	CHECK_FALSE(next(0.17, 0.002));
	for (int i = 0; i < 100; i++) {
		const auto got = next(0, 0.002);
		REQUIRE(got);
		CHECK(std::abs(*got - t) < 0.0035);
	}
	// A clock that starts over is followed.
	int lost = 0;
	for (int i = 0; i < 200; i++) {
		lost += !next(30, 0.002);
	}
	CHECK(lost < 60);
	CHECK(std::abs(*next(30, 0.002) - t) < 0.0035);
	// So is a wrong start.
	clock.reset();
	CHECK(next(0.17, 0.002));
	for (int i = 0; i < 1500; i++) {
		next(0, 0.002);
	}
	CHECK(std::abs(*next(0, 0.002) - t) < 0.0065);
}

TEST_CASE("fbt holds still without a headset")
{
	Session s{Config{}};
	s.run(60);
	s.meddle = [](PoseEvent &ev) { ev.track = Track::INVALID; };
	s.run(3);
	CHECK(s.est.estimate(LEFT).state == State::HOLDING);
	const Vec3 at = s.est.estimate(LEFT).p;
	s.run(3);
	CHECK((s.est.estimate(LEFT).p - at).norm() < 0.02);
}

TEST_CASE("fbt starts over in a new room setup")
{
	Session s{Config{}};
	s.run(60);
	s.meddle = hide_all;
	s.run(1);
	REQUIRE(s.est.estimate(LEFT).state == State::ESTIMATING);
	s.est.room_changed();
	Handover h;
	CHECK(s.est.take_handover(LEFT, h));
	CHECK(s.est.estimate(LEFT).state == State::LEARNING);
	CHECK(s.est.hip() == 0);
	s.meddle = nullptr;
	s.run(40);
	CHECK(s.est.estimate(LEFT).state == State::READY);
}

TEST_CASE("fbt reflections")
{
	const bool guard = GENERATE(true, false);
	const bool with_imu = GENERATE(true, false);
	CAPTURE(guard, with_imu);
	Config config;
	config.guard = guard;
	Session s{config};
	s.with_imu = with_imu;
	s.run(60);

	// Somewhere else, but the driver swears by it.
	s.meddle = [](PoseEvent &ev) {
		if (ev.dev == LEFT) {
			ev.p += Vec3(0.5, 0.2, 0.3);
		}
	};
	double worst = 0;
	s.each_tick = [&] { worst = std::max(worst, s.error(LEFT)); };
	s.run(3);
	if (guard) {
		CHECK(s.est.info(LEFT).guards == 1);
		CHECK(s.est.estimate(LEFT).state == State::ESTIMATING);
		CHECK(worst < 0.15);
	} else {
		CHECK(s.est.info(LEFT).guards == 0);
	}

	// Either way none of it was learned.
	s.meddle = nullptr;
	s.each_tick = nullptr;
	s.run(5);
	CHECK(s.est.estimate(LEFT).state == State::READY);
	CHECK(s.est.info(LEFT).model_sigma < 0.05);
	if (with_imu) {
		s.meddle = hide_all;
		s.run(3);
		CHECK(s.error(LEFT) < 0.12);
	}
}

TEST_CASE("fbt no false alarms")
{
	Config config;
	config.guard = true;
	Session s{config};
	s.run(120);
	for (int d : {HIP, LEFT, RIGHT}) {
		CHECK(s.est.info(d).guards == 0);
		CHECK(s.est.info(d).losses == 0);
		CHECK(s.est.info(d).dropped == 0);
	}
}
