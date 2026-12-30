// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Hidden tracker estimation tests, on a simple simulated body.
 */

#include "catch_amalgamated.hpp"

#include "fbt/fbt_estimator.hpp"
#include "fbt/fbt_level.hpp"
#include "fbt/fbt_memory.hpp"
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

TEST_CASE("fbt another base station's lean doesn't carry a hidden tracker away")
{
	// The one that saw it last has it leaning over by 3.5 degrees more.
	auto drift = [](double tilt_sigma) {
		Config config;
		config.ins.pose_sigma_tilt = tilt_sigma;
		config.use_model = false; // Only the samples, for as long as they are any good.
		config.alone_s = 10;
		Session s(config);
		s.run(60);
		s.meddle = [](PoseEvent &ev) {
			if (ev.dev == HIP) {
				ev.q = turn(3.5 * M_PI / 180, Vec3(1, 0, 0.4)) * ev.q;
			}
		};
		s.run(6);
		s.meddle = [&](PoseEvent &ev) {
			if (ev.dev == HIP) {
				hide_all(ev);
			}
		};
		s.run(1);
		return s.error(HIP);
	};
	const double by_gravity = drift(Config{}.ins.pose_sigma_tilt);
	const double by_driver = drift(0.003);
	INFO(by_gravity << " m by gravity, " << by_driver << " m by the driver");
	CHECK(by_gravity < 0.12);
	CHECK(by_gravity < 0.5 * by_driver);
}

namespace {

//! Learned in an earlier session, by today's devices.
std::vector<Snapshot>
earlier()
{
	static const std::vector<Snapshot> samples = [] {
		Session s{Config{}};
		s.run(90);
		return s.est.learned();
	}();
	return samples;
}

} // namespace

TEST_CASE("fbt remembers earlier sessions")
{
	Session fresh{Config{}};
	fresh.run(5);
	CHECK(fresh.est.estimate(HIP).state == State::LEARNING);

	const bool changed = GENERATE(false, true);
	CAPTURE(changed);
	Session s{Config{}};
	s.t = 1300;
	std::vector<Snapshot> samples = earlier();
	REQUIRE(samples.size() > 300);
	if (changed) {
		// The feet were worn the other way round then.
		for (Snapshot &x : samples) {
			x = swapped(x, LEFT, RIGHT);
		}
	}
	s.est.set_memory(samples, HIP);
	s.run(6);
	for (int d : {HIP, LEFT, RIGHT}) {
		CAPTURE(d);
		CHECK(s.est.estimate(d).state == State::READY);
		CHECK(s.est.info(d).dropped == 0);
	}
	s.meddle = hide_all;
	s.run(3);
	for (int d : {HIP, LEFT, RIGHT}) {
		CAPTURE(d);
		CHECK(s.est.estimate(d).state == State::ESTIMATING);
		CHECK(s.error(d) < 0.12);
	}
	// And it is put right for the next time.
	const std::vector<Snapshot> left = s.est.remembered();
	REQUIRE(left.size() == samples.size());
	CHECK((left[50].p[LEFT] - earlier()[50].p[LEFT]).norm() < 1e-6f);
}

TEST_CASE("fbt memory of a tracker worn somewhere else")
{
	std::vector<Snapshot> samples = earlier();
	for (Snapshot &x : samples) {
		x.p[HIP] += Eigen::Vector3f(0, 0.55f, 0); // Around the neck.
	}
	Session s{Config{}};
	s.t = 1300;
	s.est.set_memory(samples, HIP);
	s.run(60);
	CHECK(s.est.info(HIP).dropped == 1);
	CHECK(s.est.info(LEFT).dropped == 0);
	s.meddle = hide_all;
	s.run(3);
	CHECK(s.error(HIP) < 0.12);
}

TEST_CASE("fbt goes by today rather than by memory")
{
	// Sitting there like always, but with a foot somewhere else than usual.
	auto sitting = [](int i, float foot) {
		Snapshot s;
		s.t = 100 + i;
		s.mask = (1u << kHmd) | (1u << HIP) | (1u << LEFT);
		const auto wobble = [i](int k) { return 0.02f * std::sin(0.7f * float(i) * float(k)); };
		s.q[kHmd] = turn(wobble(1), Vec3::UnitY()).cast<float>();
		s.p[kHmd] = Eigen::Vector3f(wobble(2), 0.95f + wobble(3), 0);
		s.q[HIP].setIdentity();
		s.p[HIP] = Eigen::Vector3f(wobble(4), 0.5f, 0.1f);
		s.q[LEFT].setIdentity();
		s.p[LEFT] = Eigen::Vector3f(foot, 0.05f, -0.4f);
		return s;
	};
	std::vector<Snapshot> before;
	for (int i = 0; i < 2000; i++) {
		before.push_back(sitting(i, -0.15f));
	}
	SampleStore store{ModelConfig{}};
	store.set_memory(before);
	const Snapshot now = sitting(500, 0.15f);
	const DeviceMask refs = 1u << HIP;
	CHECK(std::abs(store.fit(LEFT, refs, false, HIP, 200)->predict(now, Quat::Identity(), nullptr).x() + 0.15) <
	      0.03);
	for (int i = 0; i < 20; i++) {
		store.add(sitting(i, 0.15f));
	}
	const auto model = store.fit(LEFT, refs, false, HIP, 200);
	REQUIRE(model != nullptr);
	CHECK(std::abs(model->predict(now, Quat::Identity(), nullptr).x() - 0.15) < 0.03);
}

TEST_CASE("fbt keeps the memory in a file")
{
	const std::string path = (std::filesystem::temp_directory_path() / "tests_fbt_memory.bin").string();
	std::filesystem::remove(path);
	CHECK_FALSE(load_body_memory(path).has_value());

	Serials today;
	today[HIP] = "LHR-H";
	today[LEFT] = "LHR-L";
	today[RIGHT] = "LHR-R";
	BodyMemory memory;
	memory.update(today, earlier(), {}, HIP, 400);
	CHECK(memory.samples.size() <= 400);
	CHECK(memory.samples.size() > 200);
	REQUIRE(save_body_memory(path, memory));

	const std::optional<BodyMemory> back = load_body_memory(path);
	REQUIRE(back.has_value());
	CHECK(back->hip == "LHR-H");
	REQUIRE(back->samples.size() == memory.samples.size());

	// Switched on in another order, and one of them is at home.
	Serials next;
	next[7] = "LHR-L";
	next[2] = "LHR-H";
	const std::vector<Snapshot> mapped = back->as_devices(next);
	REQUIRE(mapped.size() == memory.samples.size());
	CHECK(mapped[5].mask == ((1u << kHmd) | (1u << 7) | (1u << 2)));
	int left = 0;
	for (size_t i = 1; i < memory.serials.size(); i++) {
		left = memory.serials[i] == "LHR-L" ? int(i) : left;
	}
	CHECK((mapped[5].p[7] - memory.samples[5].p[size_t(left)]).norm() < 1e-6f);

	// A session without it doesn't make it forgotten.
	BodyMemory after = *back;
	after.update(next, mapped, mapped, 2, 1000);
	Serials all;
	all[1] = "LHR-R";
	CHECK(after.as_devices(all).size() == memory.samples.size());
	CHECK(after.samples.size() <= 1000);
	CHECK(back->as_devices({}).empty());

	SECTION("cut off")
	{
		std::filesystem::resize_file(path, std::filesystem::file_size(path) - 3);
		CHECK_FALSE(load_body_memory(path).has_value());
	}
	SECTION("something else")
	{
		std::FILE *f = std::fopen(path.c_str(), "r+b");
		REQUIRE(f != nullptr);
		std::fputs("nonsense", f);
		std::fclose(f);
		CHECK_FALSE(load_body_memory(path).has_value());
	}
	SECTION("broken numbers")
	{
		std::FILE *f = std::fopen(path.c_str(), "r+b");
		REQUIRE(f != nullptr);
		std::fseek(f, -8, SEEK_END);
		const float bad = NAN;
		std::fwrite(&bad, sizeof(bad), 1, f);
		std::fclose(f);
		CHECK_FALSE(load_body_memory(path).has_value());
	}
	std::filesystem::remove(path);
}

TEST_CASE("fbt remembers rare postures")
{
	std::vector<Snapshot> samples;
	for (int i = 0; i < 5000; i++) {
		Snapshot s;
		s.t = i;
		s.mask = (1u << kHmd) | (1u << HIP);
		const bool lying = i >= 3000 && i < 3010;
		s.q[kHmd] = turn(lying ? 1.4 : 0, Vec3::UnitX()).cast<float>();
		s.p[kHmd] = Eigen::Vector3f(0, lying ? 0.5f : 1.6f, 0);
		s.q[HIP].setIdentity();
		s.p[HIP] = Eigen::Vector3f(0, lying ? 0.5f : 0.9f, 0);
		samples.push_back(s);
	}
	const std::vector<Snapshot> kept = pick_memory(samples, samples, 1000);
	CHECK(kept.size() <= 1000);
	CHECK(kept.size() > 900);
	CHECK(std::count_if(kept.begin(), kept.end(), [](const Snapshot &s) { return s.p[kHmd].y() < 1; }) == 20);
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

/*
 *
 * Room level
 *
 */

namespace {

//! The headset and both feet, seen in a driver world that leans.
struct LevelSession
{
	LevelSensor sensor{LevelConfig{}};
	double t{1000};
	//! From the level world to the driver's.
	std::function<Quat(int, double)> lean;
	std::function<Track(int, double)> track;
	std::array<Sensor, kMaxDevices> sensors{};

	LevelSession()
	{
		sensor.set_device(kHmd, Kind::HMD);
		sensor.set_device(LEFT, Kind::CONTROLLER);
		sensor.set_device(RIGHT, Kind::TRACKER);
		sensors[kHmd].offset = Vec3(0.02, -0.2, 0.18);
		sensors[kHmd].axes << 0, 0, 1, 1, 0, 0, 0, 1, 0;
		sensors[LEFT].offset = Vec3(-0.13, -0.16, 0.02);
		sensors[RIGHT].offset = Vec3(0.1, 0.25, -0.2);
	}

	void
	run(double seconds)
	{
		for (int i = 0; i < int(seconds * 500); i++) {
			t += 0.002;
			for (int d : {kHmd, LEFT, RIGHT}) {
				sensor.on_imu(sample(d, t, sensors[size_t(d)]));
				if (i % 2 == 0) {
					PoseEvent ev = pose(d, t, track ? track(d, t) : Track::OK);
					const Quat q = lean(d, t);
					ev.q = q * ev.q;
					ev.p = q * ev.p;
					ev.v = q * ev.v;
					ev.w = q * ev.w;
					sensor.on_pose(ev);
				}
			}
			sensor.tick(int64_t(t * 1e9));
		}
	}
};

double
degrees_between(const Vec3 &a, const Vec3 &b)
{
	return std::atan2(a.cross(b).norm(), a.dot(b)) * 180 / M_PI;
}

//! A room with two stations, and a driver that levels it by a guess.
struct Driver
{
	//! Truth: the level world around the reference station.
	Quat reference_hangs{turn(0.6, Vec3(1, 0.3, 0))};
	Rigid other{turn(2.0, Vec3(0.3, 1, 0.1)), Vec3(3.4, 0.1, -2.7)};
	Quat guess{Quat::Identity()}; //!< From the level world to the driver's.

	//! The station a device is tracked by, in the driver's world.
	Rigid
	base(bool by_other) const
	{
		return by_other ? Rigid{guess * other.q, guess * other.p}
		                : Rigid{guess * reference_hangs, Vec3::Zero()};
	}
	//! What ends up in the room, for something at this place in the level world.
	Vec3
	shown(RoomFrame &frame, int dev, const Vec3 &at, double now) const
	{
		const Rigid b = base(dev != kHmd);
		const RoomFrame::Frames f = frame.follow(dev, b.q, b.p, now);
		return f.q * (guess * at) + f.p;
	}
};

const Quat ROOM_Q = turn(0.89, Vec3::UnitY());
const Vec3 ROOM_P(0.7, 2.3, 0.75);
const Vec3 SPOTS[] = {Vec3(1, -2.3, 0.5), Vec3(3, -1.0, -2), Vec3(-0.5, -0.4, 1.4)};

LevelSensor::Up
measured(const Driver &d)
{
	return {ROOM_Q * (d.guess * Vec3::UnitY()), 0.12};
}

//! Everything that belongs to one evening.
void
evening(RoomFrame &frame, Driver &driver, double &now, double seconds, bool know)
{
	// What is measured is in the steady space, which the level at the start defines.
	const LevelSensor::Up up = measured(driver);
	for (int i = 0; i < int(seconds * 50); i++) {
		now += 0.02;
		driver.shown(frame, kHmd, SPOTS[0], now);
		driver.shown(frame, LEFT, SPOTS[1], now);
		frame.advance(now, know ? std::optional(up) : std::nullopt, std::nullopt);
	}
}

} // namespace

TEST_CASE("fbt finds out which way is up")
{
	LevelSession s;
	const Quat lean = turn(2.8 * M_PI / 180, Vec3(1, 0, -0.7));
	s.lean = [&](int, double) { return lean; };
	s.run(15);
	REQUIRE(s.sensor.up().has_value());
	CHECK(degrees_between(s.sensor.up()->dir, lean * Vec3::UnitY()) < 0.5);
	s.run(60);
	CHECK(s.sensor.sources() == 3);
	REQUIRE(s.sensor.up().has_value());
	CHECK(degrees_between(s.sensor.up()->dir, lean * Vec3::UnitY()) < 0.2);
	REQUIRE(s.sensor.up_here().has_value());
	CHECK(degrees_between(s.sensor.up_here()->dir, lean * Vec3::UnitY()) < 0.3);

	// The stations disagree, and the other one has it now.
	const Quat there = turn(3.0 * M_PI / 180, Vec3(0, 0, 1)) * lean;
	s.lean = [&](int, double) { return there; };
	s.run(60);
	REQUIRE(s.sensor.up_here().has_value());
	CHECK(degrees_between(s.sensor.up_here()->dir, there * Vec3::UnitY()) < 0.6);

	s.sensor.clear();
	CHECK_FALSE(s.sensor.up().has_value());
	CHECK(s.sensor.sources() == 0);
}

TEST_CASE("fbt doesn't guess the level without motion")
{
	// A headset on a desk can't tell a leaning room from a sensor that is off.
	LevelSession s;
	s.lean = [](int, double) { return Quat::Identity(); };
	for (int i = 0; i < 20 * 500; i++) {
		s.t += 0.002;
		ImuEvent imu = sample(kHmd, 1000, s.sensors[kHmd]);
		imu.arrival_ns = int64_t((s.t + 0.002) * 1e9);
		imu.sample_time = s.t - 500;
		s.sensor.on_imu(imu);
		PoseEvent ev = pose(kHmd, 1000, Track::OK);
		ev.t_ns = int64_t(s.t * 1e9);
		ev.arrival_ns = ev.t_ns + 4000000;
		s.sensor.on_pose(ev);
		s.sensor.tick(int64_t(s.t * 1e9));
	}
	CHECK_FALSE(s.sensor.up().has_value());
}

TEST_CASE("fbt room frame off")
{
	// Exactly what it was before.
	Driver driver;
	driver.guess = turn(0.05, Vec3(1, 0, 1));
	RoomFrame frame;
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	double now = 100;
	evening(frame, driver, now, 100, true);
	driver.guess = turn(0.02, Vec3(1, 0, 0));
	for (const Vec3 &at : SPOTS) {
		CHECK((driver.shown(frame, kHmd, at, now) - (ROOM_Q * (driver.guess * at) + ROOM_P)).norm() < 1e-9);
	}
	CHECK(frame.lean_deg() == 0);
	CHECK_FALSE(frame.level());
	CHECK_FALSE(frame.saved().centre.has_value());
}

TEST_CASE("fbt room is the same every evening")
{
	double now = 100;
	SavedLevel saved;
	Vec3 first[3];
	{
		Driver driver;
		driver.guess = turn(0.05, Vec3(1, 0, 0.4));
		RoomFrame frame;
		frame.set_room("1", ROOM_Q, ROOM_P, false);
		// The middle of the room, by a room setup made in this very world.
		const Vec3 middle = driver.guess.conjugate() * -(ROOM_Q.conjugate() * ROOM_P);
		CHECK(driver.shown(frame, kHmd, middle, now).norm() < 1e-9);
		frame.set_enabled(true);

		double worst = 0;
		Vec3 last = driver.shown(frame, kHmd, SPOTS[0], now);
		const LevelSensor::Up up = measured(driver);
		for (int i = 0; i < 100 * 50; i++) {
			now += 0.02;
			const Vec3 at = driver.shown(frame, kHmd, SPOTS[0], now);
			driver.shown(frame, LEFT, SPOTS[1], now);
			driver.shown(frame, RIGHT, SPOTS[2], now);
			worst = std::max(worst, (at - last).norm());
			last = at;
			frame.advance(now, up, std::nullopt);
		}
		CHECK(worst < 0.001); // Nobody sees it move from one frame to the next.
		CHECK(frame.level());
		CHECK(std::abs(frame.lean_deg() - 0.05 * 180 / M_PI) < 0.03);
		// Levelled around the middle, which stays where it was.
		CHECK(driver.shown(frame, kHmd, middle, now).norm() < 0.001);
		for (int i = 0; i < 3; i++) {
			first[i] = driver.shown(frame, kHmd, SPOTS[i], now);
		}
		// Level means same height there, same height here.
		CHECK(std::abs((first[1] - first[0]).y() - 1.3) < 0.002);
		REQUIRE(frame.take_changed());
		CHECK_FALSE(frame.take_changed());
		saved = frame.saved();
		CHECK(saved.enabled);
		CHECK(saved.stations.size() == 2);
	}

	// Another evening, another guess.
	const bool remembers = GENERATE(true, false);
	const bool learns = GENERATE(true, false);
	CAPTURE(remembers, learns);
	if (!remembers) {
		saved.stations.clear();
	}
	Driver driver;
	driver.guess = turn(-0.04, Vec3(0.2, 0, 1));
	RoomFrame frame;
	frame.load(saved);
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	frame.set_enabled(saved.enabled);
	const Vec3 at_once = driver.shown(frame, kHmd, SPOTS[0], now);
	if (remembers) {
		CHECK((at_once - first[0]).norm() < 0.003);
		CHECK(frame.level());
	} else {
		CHECK_FALSE(frame.level());
	}
	if (remembers || learns) {
		evening(frame, driver, now, 60, learns);
		if (remembers && learns) {
			for (const StationUp &s : frame.saved().stations) {
				CHECK(s.sessions == 2);
			}
		}
		for (int i = 0; i < 3; i++) {
			CHECK((driver.shown(frame, kHmd, SPOTS[i], now) - first[i]).norm() < 0.005);
			CHECK((driver.shown(frame, LEFT, SPOTS[i], now) - first[i]).norm() < 0.005);
		}
	}
}

TEST_CASE("fbt a level room isn't moved on a hunch")
{
	Driver driver;
	RoomFrame frame;
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	frame.set_enabled(true);
	double now = 100;
	evening(frame, driver, now, 60, true);
	REQUIRE(frame.level());
	LevelSensor::Up rough = measured(driver);
	rough.dir = turn(0.007, Vec3(0, 0, 1)) * rough.dir;
	rough.sigma_deg = 0.45;
	for (int i = 0; i < 20 * 50; i++) {
		frame.advance(now += 0.02, rough, std::nullopt);
	}
	CHECK(frame.lean_deg() < 0.01);
	rough.sigma_deg = 0.12;
	for (int i = 0; i < 20 * 50; i++) {
		frame.advance(now += 0.02, rough, std::nullopt);
	}
	CHECK(frame.lean_deg() > 0.35);
}

TEST_CASE("fbt nobody notices when the driver changes its mind")
{
	Driver driver;
	driver.guess = turn(0.05, Vec3(1, 0, 0.4));
	RoomFrame frame;
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	frame.set_enabled(true);
	double now = 100;
	evening(frame, driver, now, 60, true);
	const Vec3 a = driver.shown(frame, kHmd, SPOTS[0], now);
	const Vec3 b = driver.shown(frame, LEFT, SPOTS[1], now);
	const Vec3 c = driver.shown(frame, RIGHT, SPOTS[2], now);

	const LevelSensor::Up before = measured(driver);
	driver.guess = turn(-0.01, Vec3(0, 0, 1));
	// In any order.
	CHECK((driver.shown(frame, LEFT, SPOTS[1], now + 0.001) - b).norm() < 1e-6);
	CHECK((driver.shown(frame, kHmd, SPOTS[0], now + 0.002) - a).norm() < 1e-6);
	CHECK((driver.shown(frame, RIGHT, SPOTS[2], now + 0.003) - c).norm() < 1e-6);
	CHECK(frame.relevels() == 1);
	for (int i = 0; i < 300; i++) {
		now += 0.02;
		frame.advance(now, before, std::nullopt);
		CHECK((driver.shown(frame, LEFT, SPOTS[1], now) - b).norm() < 1e-6);
		CHECK((driver.shown(frame, kHmd, SPOTS[0], now) - a).norm() < 1e-6);
	}
	// A device that comes on later gets it right, too.
	CHECK((driver.shown(frame, HIP, SPOTS[2], now) - c).norm() < 1e-6);

	// A station that turns out to hang a little different is something else.
	driver.other.q = turn(0.02, Vec3(1, 1, 0)) * driver.other.q;
	driver.other.p += Vec3(0.01, 0, 0);
	driver.shown(frame, LEFT, SPOTS[1], now + 0.02);
	CHECK(frame.relevels() == 1);
	CHECK((driver.shown(frame, LEFT, SPOTS[1], now + 0.04) - b).norm() < 1e-6);
}

TEST_CASE("fbt room setup in a level room")
{
	Driver driver;
	driver.guess = turn(0.05, Vec3(1, 0, 0.4));
	RoomFrame frame;
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	frame.set_enabled(true);
	double now = 100;
	evening(frame, driver, now, 60, true);

	// What Monadeck does: take the shown pose, undo the room setup, and put that
	// spot in the middle.
	const Vec3 spot(1.4, -2.27, 0.9);
	const Vec3 raw = ROOM_Q.conjugate() * (driver.shown(frame, kHmd, spot, now) - ROOM_P);
	const Quat q = turn(-0.3, Vec3::UnitY());
	frame.set_room("1", q, q * -raw, true);
	CHECK(driver.shown(frame, kHmd, spot, now).norm() < 1e-6);
	const Vec3 other = driver.shown(frame, kHmd, spot + Vec3(0, 1.5, 0), now);
	CHECK((other - Vec3(0, 1.5, 0)).norm() < 0.002);
	REQUIRE(frame.take_changed());

	// And it is still there the next evening.
	RoomFrame next;
	next.load(frame.saved());
	next.set_room("1", q, q * -raw, false);
	next.set_enabled(true);
	driver.guess = turn(0.03, Vec3(-1, 0, 0.1));
	CHECK(driver.shown(next, kHmd, spot, now + 100).norm() < 0.003);

	// One that was made elsewhere in the meantime counts as it is.
	RoomFrame changed;
	changed.load(frame.saved());
	changed.set_room("1", ROOM_Q, ROOM_P, false);
	changed.set_enabled(true);
	const Vec3 middle = driver.guess.conjugate() * -(ROOM_Q.conjugate() * ROOM_P);
	CHECK(driver.shown(changed, kHmd, middle, now + 100).norm() < 1e-6);
	CHECK_FALSE(changed.saved().centre.has_value());
}

TEST_CASE("fbt estimates end up in the same room")
{
	Driver driver;
	driver.guess = turn(0.05, Vec3(1, 0, 0.4));
	RoomFrame frame;
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	frame.set_enabled(GENERATE(true, false));
	double now = 100;
	evening(frame, driver, now, 60, true);
	driver.guess = turn(0.08, Vec3(0, 0, 1));
	const Rigid b = driver.base(false);
	const RoomFrame::Frames f = frame.follow(kHmd, b.q, b.p, now);
	Quat q = f.steady_q;
	Vec3 p = f.steady_q * SPOTS[1] + f.steady_p;
	frame.steady_to_shown(q, p);
	CHECK((p - (f.q * SPOTS[1] + f.p)).norm() < 1e-9);
	CHECK(q.angularDistance(f.q) < 1e-7);
}

namespace {

//! How far the headset's poses lean, as the driver has them, and with its own level on top.
struct Sway
{
	double before{0};
	double after{0};
	double worst{0};
	double fastest{0}; //!< Degrees per second.
};

//! Keeps a room level that leans differently for the headset all the time.
Sway
watch_head(LevelSession &s, RoomFrame &frame, double seconds)
{
	Sway sway;
	Quat last = frame.head_turn();
	for (int i = 0; i < int(seconds * 50); i++) {
		s.run(0.02);
		frame.advance(s.t, s.sensor.up(), s.sensor.up_here(), s.sensor.up_head());
		const Quat wrong = frame.steady_turn() * s.lean(kHmd, s.t);
		sway.before = std::max(sway.before, degrees_between(wrong * Vec3::UnitY(), Vec3::UnitY()));
		const double off = degrees_between(frame.head_turn() * wrong * Vec3::UnitY(), Vec3::UnitY());
		sway.after += off * off;
		sway.worst = std::max(sway.worst, off);
		sway.fastest = std::max(sway.fastest, last.angularDistance(frame.head_turn()) * 180 / M_PI / 0.02);
		last = frame.head_turn();
	}
	sway.after = std::sqrt(sway.after / (seconds * 50));
	return sway;
}

//! Two stations that don't agree, taking turns.
Quat
taking_turns(int dev, double t)
{
	const Quat one = turn(2.9 * M_PI / 180, Vec3(1, 0, -0.3));
	const double other = dev == kHmd ? 0.5 + 0.5 * std::tanh(3 * std::sin(0.4 * t) - 1.5) : 0;
	return turn(other * 2.2 * M_PI / 180, Vec3(0.3, 0, 1)) * one;
}

} // namespace

TEST_CASE("fbt headset stays straight between two stations")
{
	LevelSession s;
	s.lean = taking_turns;
	// Never mounted quite straight.
	s.sensors[kHmd].axes = s.sensors[kHmd].axes * turn(0.035, Vec3(1, -1, 0.3)).toRotationMatrix();
	RoomFrame frame;
	frame.set_room("1", Quat::Identity(), Vec3::Zero(), false);
	frame.set_enabled(true);

	watch_head(s, frame, 150);
	const Sway sway = watch_head(s, frame, 60);
	CHECK(sway.before > 1.5);
	CHECK(sway.after < 0.2);
	CHECK(sway.worst < 0.6);
	CHECK(sway.fastest < 5.1);

	SECTION("lost for a while")
	{
		s.track = [](int dev, double) { return dev == kHmd ? Track::DEGRADED : Track::OK; };
		watch_head(s, frame, 5);
		s.track = nullptr;
		CHECK(watch_head(s, frame, 30).worst < 0.8);
	}
	SECTION("switched off")
	{
		frame.set_enabled(false);
		CHECK(frame.head_turn().angularDistance(Quat::Identity()) == 0);
	}
	SECTION("no more samples")
	{
		s.sensor.clear();
		const Quat last = frame.head_turn();
		frame.advance(s.t += 0.02, std::nullopt, std::nullopt, std::nullopt);
		CHECK(last.angularDistance(frame.head_turn()) < 0.001); // Not all at once.
		for (int i = 0; i < 300; i++) {
			frame.advance(s.t += 0.02, std::nullopt, std::nullopt, std::nullopt);
		}
		CHECK(frame.head_turn().angularDistance(Quat::Identity()) == 0);
	}
	SECTION("next evening")
	{
		const std::optional<HeadSensor> sensor = s.sensor.head_sensor();
		REQUIRE(sensor.has_value());
		LevelSession next;
		next.lean = taking_turns;
		next.sensors = s.sensors;
		next.sensor.restore_head(*sensor);
		RoomFrame other;
		other.set_room("1", Quat::Identity(), Vec3::Zero(), false);
		other.set_enabled(true);
		watch_head(next, other, 25);
		const Sway early = watch_head(next, other, 30);
		CHECK(early.before > 1.9);
		CHECK(early.after < 0.45);
		CHECK(early.worst < 0.8);
	}
}

TEST_CASE("fbt headset level doesn't make anything up")
{
	// Stations that agree, nothing to do.
	LevelSession s;
	s.lean = [](int, double) { return turn(2.9 * M_PI / 180, Vec3(1, 0, -0.3)); };
	RoomFrame frame;
	frame.set_room("1", Quat::Identity(), Vec3::Zero(), false);
	frame.set_enabled(true);
	watch_head(s, frame, 150);
	const Sway sway = watch_head(s, frame, 60);
	CHECK(sway.worst < 0.35);
	CHECK(frame.head_turn().angularDistance(Quat::Identity()) * 180 / M_PI < 0.35);
	// Something is badly wrong. Better leave it.
	const Vec3 up = frame.steady_turn().conjugate() * (turn(0.4, Vec3::UnitX()) * Vec3::UnitY());
	for (int i = 0; i < 300; i++) {
		frame.advance(s.t += 0.02, std::nullopt, std::nullopt, up);
	}
	CHECK(frame.head_turn().angularDistance(Quat::Identity()) == 0);
}

TEST_CASE("fbt levels where the user is")
{
	Driver driver;
	driver.guess = turn(0.05, Vec3(1, 0, 0.4));
	RoomFrame frame;
	frame.set_room("1", ROOM_Q, ROOM_P, false);
	frame.set_enabled(true);
	double now = 100;
	evening(frame, driver, now, 60, true);
	const Vec3 middle = driver.guess.conjugate() * -(ROOM_Q.conjugate() * ROOM_P);

	const LevelSensor::Up all = measured(driver);
	LevelSensor::Up here = all;
	here.dir = turn(0.04, Vec3(0, 0, 1)) * here.dir;
	for (int i = 0; i < 10 * 50; i++) {
		frame.advance(now += 0.02, all, here);
	}
	CHECK(std::abs(frame.lean_deg() - 0.05 * 180 / M_PI) < 0.05); // Give it some time.
	for (int i = 0; i < 90 * 50; i++) {
		frame.advance(now += 0.02, all, here);
	}
	const Quat back = ROOM_Q.conjugate();
	CHECK(std::abs(frame.lean_deg() - degrees_between(back * here.dir, Vec3::UnitY())) < 0.05);
	CHECK(driver.shown(frame, kHmd, middle, now).norm() < 0.001);
	// Falls asleep there.
	for (int i = 0; i < 90 * 50; i++) {
		frame.advance(now += 0.02, all, std::nullopt);
	}
	CHECK(std::abs(frame.lean_deg() - degrees_between(back * here.dir, Vec3::UnitY())) < 0.05);
	for (int i = 0; i < 90 * 50; i++) {
		frame.advance(now += 0.02, all, all);
	}
	CHECK(std::abs(frame.lean_deg() - 0.05 * 180 / M_PI) < 0.3);
}
