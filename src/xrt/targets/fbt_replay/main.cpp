// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Runs tracker recordings through the hidden tracker estimation.
 *
 * `info` says what is in a recording, `eval` hides trackers that were in plain
 * sight and measures how far off the estimates are, `run` replays it as it was,
 * `level` works out which way is up.
 * `learn` makes a memory for the service out of recordings.
 */

#include "fbt/fbt_estimator.hpp"
#include "fbt/fbt_level.hpp"
#include "fbt/fbt_memory.hpp"
#include "fbt/fbt_record.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

using namespace xrt::auxiliary::fbt;

namespace {

struct Options
{
	std::string command;
	std::string file;
	Config config;
	std::vector<double> lengths{3, 10, 30};
	std::vector<std::string> drops{"hip", "foot", "feet", "all"};
	int phases{4};
	double warmup{60};
	std::string csv;
	std::string out;
	double from{0};
	double to{1e18};
	bool with_rotation{false};
	//! Hidden trackers lose their radio link too: no samples, no poses.
	bool radio{false};
	bool list{false};
	//! Instead of hiding, make the pose jump this far while it claims to be tracked.
	double jump{0};
	//! Print every window whose typical error is above this, in cm.
	double worse{1e9};
	unsigned threads{14};
};

//! Recordings hold millions of these, so only what a type needs is kept.
struct Item
{
	RecordType type;
	int dev;
	int64_t arrival_ns;
	size_t index; //!< Into the list of its type.
};

struct Loaded
{
	std::vector<Item> records;
	std::vector<PoseEvent> poses;
	std::vector<ImuEvent> imus;
	std::vector<std::string> texts;
	std::map<int, RecordDevice> devices;
	int64_t t0{0};
	int64_t t1{0};
};

bool
load(const std::string &path, Loaded &out)
{
	const bool ok = read_recording(path, [&](const Record &r) {
		if (r.type == RecordType::DEVICE) {
			out.devices[r.dev] = r.device;
		}
		Item item = {r.type, r.dev, r.arrival_ns, 0};
		switch (r.type) {
		case RecordType::POSE:
			item.index = out.poses.size();
			out.poses.push_back(r.pose);
			break;
		case RecordType::IMU:
			item.index = out.imus.size();
			out.imus.push_back(r.imu);
			break;
		case RecordType::MARK:
			item.index = out.texts.size();
			out.texts.push_back(r.text);
			break;
		default: break;
		}
		out.records.push_back(item);
	});
	if (!ok || out.records.empty()) {
		std::fprintf(stderr, "Can't read %s\n", path.c_str());
		return false;
	}
	out.t0 = out.records.front().arrival_ns;
	out.t1 = out.records.back().arrival_ns;
	return true;
}

double
percentile(std::vector<double> v, double p)
{
	if (v.empty()) {
		return NAN;
	}
	const size_t k = std::min(v.size() - 1, size_t(p * double(v.size())));
	std::nth_element(v.begin(), v.begin() + long(k), v.end());
	return v[k];
}

/*
 *
 * info
 *
 */

const char *
track_name(Track t)
{
	switch (t) {
	case Track::OFF: return "off";
	case Track::INVALID: return "invalid";
	case Track::DEGRADED: return "degraded";
	case Track::OK: return "tracked";
	}
	return "?";
}

int
do_info(const Options &opt, const Loaded &rec)
{
	const double total = double(rec.t1 - rec.t0) * 1e-9;
	std::printf("%.1f s, %zu records, %zu devices\n", total, rec.records.size(), rec.devices.size());

	struct Stat
	{
		size_t poses{0};
		size_t imus{0};
		std::map<int, size_t> by_result;
		double in_state[4]{};
		int64_t last{0};
		Track track{Track::OFF};
		std::vector<double> offsets;
		struct Loss
		{
			double at;
			double length;
			double jump;
			double speed;
			double moved_while_degraded;
		};
		std::vector<Loss> losses;
		Vec3 last_ok_p{Vec3::Zero()};
		double last_ok_speed{0};
		int64_t loss_start{0};
		double drift{0};
		ImuCalibration cal;
		SampleClock clock;
		std::vector<ImuCalibration::Result> cals;
		double next_cal{0};
		std::vector<double> arrival_lag;
		size_t offscale{0};
		size_t misdated{0};
	};
	std::map<int, Stat> stats;
	for (const Item &r : rec.records) {
		if (r.type == RecordType::MARK) {
			std::printf("  mark at %.1f s: %s\n", double(r.arrival_ns - rec.t0) * 1e-9, rec.texts[r.index].c_str());
		} else if (r.type == RecordType::ROOM) {
			std::printf("  room setup changed at %.1f s\n", double(r.arrival_ns - rec.t0) * 1e-9);
		} else if (r.type == RecordType::IMU) {
			Stat &s = stats[r.dev];
			s.imus++;
			s.offscale += rec.imus[r.index].off_scale != 0;
			const double at = double(r.arrival_ns) * 1e-9;
			const std::optional<double> stamp = s.clock.map(rec.imus[r.index].sample_time, at);
			if (!stamp) {
				s.misdated++;
				continue;
			}
			const double t = *stamp;
			if (s.imus % 16 == 0) {
				s.arrival_lag.push_back(at - t);
			}
			s.cal.add_imu(t, rec.imus[r.index].acc, rec.imus[r.index].gyr);
			if (at > s.next_cal && s.cal.worth_trying()) {
				s.next_cal = at + 20;
				s.cals.push_back(s.cal.solve(false));
			}
		} else if (r.type == RecordType::POSE) {
			Stat &s = stats[r.dev];
			const PoseEvent &p = rec.poses[r.index];
			s.poses++;
			s.by_result[p.result]++;
			if (s.last != 0) {
				s.in_state[int(s.track)] += double(r.arrival_ns - s.last) * 1e-9;
			}
			if (s.poses % 16 == 0) {
				s.offsets.push_back(double(p.t_ns - p.arrival_ns) * 1e-9);
			}
			if (p.track == Track::OK) {
				if (s.track != Track::OK && s.loss_start != 0) {
					s.losses.push_back({double(s.loss_start - rec.t0) * 1e-9,
					                    double(r.arrival_ns - s.loss_start) * 1e-9,
					                    (p.p - s.last_ok_p).norm(), s.last_ok_speed, s.drift});
				}
				s.last_ok_p = p.p;
				s.last_ok_speed = p.v.norm();
				s.cal.add_pose(double(p.t_ns) * 1e-9, p.q, p.p);
			} else {
				if (s.track == Track::OK) {
					s.loss_start = r.arrival_ns;
					s.drift = 0;
					s.cal.gap();
				}
				if (p.track == Track::DEGRADED) {
					s.drift = std::max(s.drift, (p.p - s.last_ok_p).norm());
				}
			}
			s.track = p.track;
			s.last = r.arrival_ns;
		}
	}

	for (auto &[dev, s] : stats) {
		const auto it = rec.devices.find(dev);
		std::printf("\n[%d] %s %s\n", dev, it != rec.devices.end() ? it->second.serial : "?",
		            it != rec.devices.end() ? it->second.model : "");
		std::printf("    poses %.0f/s", double(s.poses) / total);
		for (int k = 3; k >= 0; k--) {
			if (s.in_state[k] > 0) {
				std::printf(", %s %.1f%%", track_name(Track(k)), 100 * s.in_state[k] / total);
			}
		}
		std::printf(", driver results");
		for (const auto &[res, n] : s.by_result) {
			std::printf(" %d:%zu", res, n);
		}
		std::printf("\n    pose time offset median %.1f ms (5%% %.1f, 95%% %.1f)\n", 1e3 * percentile(s.offsets, 0.5),
		            1e3 * percentile(s.offsets, 0.05), 1e3 * percentile(s.offsets, 0.95));
		if (s.imus > 0) {
			std::printf(
			    "    motion samples %.0f/s, lateness median %.1f ms, 95%% %.1f ms, off scale %zu, wrong "
			    "stamps %zu\n",
			    double(s.imus) / total, 1e3 * percentile(s.arrival_lag, 0.5),
			    1e3 * percentile(s.arrival_lag, 0.95), s.offscale, s.misdated);
			for (size_t i = 0; i < s.cals.size(); i += std::max<size_t>(1, s.cals.size() / 4)) {
				const auto &c = s.cals[i];
				std::printf("    calibration: correlation %.4f, delay %+.1f ms, gyro x%.4f, accel x%.4f, "
				            "tilt %.2f deg, axes turned %.2f deg%s\n",
				            c.correlation, 1e3 * c.delay_s, c.gyro_scale, c.accel_scale, c.tilt_deg,
				            Eigen::AngleAxisd(c.axes).angle() * 180 / M_PI, c.valid ? "" : "  NOT VALID");
			}
		} else {
			std::printf("    no motion samples\n");
		}
		if (!s.losses.empty()) {
			std::vector<double> len;
			std::vector<double> jump;
			for (const auto &l : s.losses) {
				len.push_back(l.length);
				jump.push_back(l.jump);
			}
			std::printf("    lost %zu times, length median %.2f s, longest %.1f s, jump on return median %.0f cm, "
			            "worst %.0f cm\n",
			            s.losses.size(), percentile(len, 0.5), percentile(len, 1), 100 * percentile(jump, 0.5),
			            100 * percentile(jump, 1));
			if (opt.list) {
				for (const auto &l : s.losses) {
					std::printf("      at %8.2f s for %6.2f s, speed before %.2f m/s, driver's own pose moved %.0f "
					            "cm, back %.0f cm away\n",
					            l.at, l.length, l.speed, 100 * l.moved_while_degraded, 100 * l.jump);
				}
			}
		}
	}
	return 0;
}

/*
 *
 * eval
 *
 */

struct Window
{
	int dev;
	std::string part;
	double length;
	double hold_max, hold_mean;
	double mean, end, max;
	double rough;      //!< Extra shake compared to the truth, m/s^2.
	double true_rough;
	bool taken;        //!< The estimator did stand in.
	double at;
};

struct Pass
{
	std::string drop;
	double length;
	double phase;
};

std::map<int, std::string>
find_parts(const Options &opt, const Loaded &rec)
{
	// Let the estimator itself find the hips, the lower two others are feet.
	Estimator est(opt.config, false);
	std::map<int, std::string> parts;
	std::map<int, std::vector<double>> heights;
	int hip = 0;
	for (const auto &[dev, d] : rec.devices) {
		est.set_device(dev, Kind(d.kind));
	}
	int64_t next = 0;
	for (const Item &r : rec.records) {
		if (r.type != RecordType::POSE) {
			continue;
		}
		est.on_pose(rec.poses[r.index]);
		if (rec.poses[r.index].track == Track::OK && r.arrival_ns % 7 == 0) {
			heights[r.dev].push_back(rec.poses[r.index].p.y());
		}
		if (r.arrival_ns > next) {
			next = r.arrival_ns + 100'000'000;
			est.tick(r.arrival_ns);
			if (est.hip() != 0) {
				hip = est.hip();
			}
		}
	}
	std::vector<std::pair<double, int>> low;
	for (const auto &[dev, d] : rec.devices) {
		if (Kind(d.kind) != Kind::TRACKER || heights[dev].empty()) {
			continue;
		}
		if (dev == hip) {
			parts[dev] = "hip";
		} else {
			low.emplace_back(percentile(heights[dev], 0.5), dev);
		}
	}
	std::sort(low.begin(), low.end());
	for (size_t i = 0; i < low.size(); i++) {
		parts[low[i].second] = i < 2 ? "foot" : "other";
	}
	return parts;
}

void
run_pass(const Options &opt, const Loaded &rec, const std::map<int, std::string> &parts, const Pass &pass, std::vector<Window> &out, std::FILE *csv)
{
	Estimator est(opt.config, false);
	for (const auto &[dev, d] : rec.devices) {
		est.set_device(dev, Kind(d.kind));
	}

	// Hidden for `length`, then in sight for long enough to settle.
	const double period = pass.length + std::max(6.0, 0.5 * pass.length);
	struct Track3
	{
		std::vector<Vec3> truth, guess;
		std::vector<double> ts;
		std::vector<double> sigmas;
		Vec3 hold;
		bool taken{false};
	};
	std::map<int, Track3> open;
	int open_index = -1;
	std::map<int, PoseEvent> last_ok;
	std::map<int, bool> clean; // optical truth held for the whole window

	auto finish = [&]() {
		for (auto &[dev, t] : open) {
			for (size_t i = 0; csv != nullptr && i < t.ts.size(); i++) {
				std::fprintf(csv, "%.4f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", t.ts[i], dev, int(t.taken),
				             t.truth[i].x(), t.truth[i].y(), t.truth[i].z(), t.guess[i].x(), t.guess[i].y(),
				             t.guess[i].z(), t.sigmas[i]);
			}
			if (!clean[dev] || t.truth.size() < 20) {
				continue;
			}
			Window w = {};
			w.dev = dev;
			w.part = parts.at(dev);
			w.length = pass.length;
			w.taken = t.taken;
			w.at = t.ts.front();
			for (size_t i = 0; i < t.truth.size(); i++) {
				const double e = (t.guess[i] - t.truth[i]).norm();
				const double h = (t.hold - t.truth[i]).norm();
				w.mean += e;
				w.max = std::max(w.max, e);
				w.hold_mean += h;
				w.hold_max = std::max(w.hold_max, h);
				w.end = e;
			}
			w.mean /= double(t.truth.size());
			w.hold_mean /= double(t.truth.size());
			// Second differences over 30 ms steps show the shake.
			std::vector<Vec3> a, b;
			double next = t.ts.front();
			for (size_t i = 0; i < t.ts.size(); i++) {
				if (t.ts[i] >= next) {
					a.push_back(t.guess[i]);
					b.push_back(t.truth[i]);
					next = t.ts[i] + 0.0295;
				}
			}
			double ra = 0, rb = 0;
			for (size_t i = 2; i < a.size(); i++) {
				ra += (a[i] - 2 * a[i - 1] + a[i - 2]).squaredNorm();
				rb += (b[i] - 2 * b[i - 1] + b[i - 2]).squaredNorm();
			}
			if (a.size() > 3) {
				w.rough = std::sqrt(ra / double(a.size() - 2)) / 0.0009;
				w.true_rough = std::sqrt(rb / double(a.size() - 2)) / 0.0009;
			}
			out.push_back(w);
		}
		open.clear();
	};

	auto hits = [&](int dev) {
		const auto it = parts.find(dev);
		if (it == parts.end()) {
			return false;
		}
		if (pass.drop == "all") {
			return it->second == "hip" || it->second == "foot";
		}
		if (pass.drop == "feet") {
			return it->second == "foot";
		}
		if (pass.drop == "foot") {
			// Alternate between the two.
			int first = 0;
			for (const auto &[d, name] : parts) {
				if (name == "foot") {
					first = d;
					break;
				}
			}
			return it->second == "foot" && ((open_index % 2 == 0) == (dev == first));
		}
		return it->second == pass.drop;
	};

	int64_t next_tick = 0;
	for (const Item &r : rec.records) {
		const double t = double(r.arrival_ns - rec.t0) * 1e-9;
		while (next_tick != 0 && next_tick <= r.arrival_ns) {
			est.tick(next_tick);
			next_tick += 4'000'000;
		}
		if (next_tick == 0) {
			next_tick = r.arrival_ns + 4'000'000;
		}

		const double s = t - opt.warmup - pass.phase * period;
		const int index = s < 0 ? -1 : int(s / period);
		const bool hidden = s >= 0 && s - index * period < pass.length;
		if (hidden && index != open_index) {
			finish();
			open_index = index;
			for (const auto &[dev, name] : parts) {
				if (hits(dev) && last_ok.count(dev) != 0) {
					open[dev].hold = last_ok[dev].p;
					clean[dev] = last_ok[dev].arrival_ns > r.arrival_ns - 50'000'000;
				}
			}
		} else if (!hidden && !open.empty()) {
			finish();
		}

		if (r.type == RecordType::IMU) {
			if (opt.radio && hidden && open.count(r.dev) != 0) {
				continue;
			}
			est.on_imu(rec.imus[r.index]);
		} else if (r.type == RecordType::ROOM) {
			est.room_changed();
		} else if (r.type == RecordType::POSE) {
			PoseEvent p = rec.poses[r.index];
			const PoseEvent r_pose = p;
			if (p.track == Track::OK) {
				last_ok[r.dev] = p;
			}
			auto it = open.find(r.dev);
			if (hidden && it != open.end()) {
				if (p.track != Track::OK) {
					clean[r.dev] = false;
				}
				const Estimate &e = est.estimate(r.dev);
				const bool standing_in = e.state == State::ESTIMATING || e.state == State::HOLDING;
				it->second.taken |= standing_in;
				const double ahead = std::clamp(double(p.t_ns - e.t_ns) * 1e-9, -0.03, 0.03);
				if (p.track == Track::OK) {
					it->second.truth.push_back(p.p);
					it->second.guess.push_back(standing_in ? Vec3(e.p + e.v * ahead) : it->second.hold);
					it->second.ts.push_back(t);
					it->second.sigmas.push_back(e.sigma);
				}
				p.track = opt.with_rotation ? Track::DEGRADED : Track::INVALID;
				if (!opt.with_rotation) {
					p.q = Quat::Identity();
				}
				p.p = it->second.hold;
				p.v.setZero();
				if (opt.radio) {
					if (s - index * period < 3) {
						continue; // It takes the driver a while to notice.
					}
					p.track = Track::OFF;
				}
				if (opt.jump > 0) {
					// A reflection: a wrong place that moves along, a bit unsteady.
					p = r_pose;
					const double a = 2.4 * index + r.dev;
					p.p += opt.jump * Vec3(std::cos(a), 0.4 * std::sin(1.7 * a), std::sin(a));
					p.p += 0.02 * Vec3(std::sin(40 * t), std::cos(33 * t), std::sin(27 * t));
					if (!standing_in && p.track == Track::OK) {
						it->second.guess.back() = p.p; // Nobody stopped it.
					}
				}
			}
			est.on_pose(p);
		}
	}
	finish();
}

void
print_windows(const char *title, const std::vector<const Window *> &w)
{
	if (w.empty()) {
		return;
	}
	auto col = [&](auto get) {
		std::vector<double> v;
		for (const Window *x : w) {
			v.push_back(100 * get(*x));
		}
		return v;
	};
	const auto hold = col([](const Window &x) { return x.hold_mean; });
	const auto mean = col([](const Window &x) { return x.mean; });
	const auto worst = col([](const Window &x) { return x.max; });
	const auto end = col([](const Window &x) { return x.end; });
	const auto rough = col([](const Window &x) { return x.rough * 0.01; });
	const auto trough = col([](const Window &x) { return x.true_rough * 0.01; });
	std::printf("  %-22s %4zu | freeze %5.1f %6.1f | estimate %5.1f %5.1f %5.1f | peak %5.1f %5.1f | end %5.1f %5.1f | shake %4.1f (true "
	            "%4.1f)\n",
	            title, w.size(), percentile(hold, .5), percentile(hold, .9), percentile(mean, .5),
	            percentile(mean, .9), percentile(mean, .95), percentile(worst, .5), percentile(worst, .9),
	            percentile(end, .5), percentile(end, .9), percentile(rough, .5), percentile(trough, .5));
}

int
do_eval(const Options &opt, const std::vector<Loaded> &recs)
{
	std::printf("Errors in cm: typical (half of the windows are better), then 90%%, then 95%%.\n");
	std::vector<Window> all;
	std::map<std::string, std::vector<Window>> by_drop;

	struct Job
	{
		const Loaded *rec;
		const std::map<int, std::string> *parts;
		Pass pass;
		std::vector<Window> out;
	};
	std::vector<std::map<int, std::string>> parts(recs.size());
	{
		std::vector<std::thread> threads;
		for (size_t i = 0; i < recs.size(); i++) {
			threads.emplace_back([&, i] { parts[i] = find_parts(opt, recs[i]); });
		}
		for (auto &t : threads) {
			t.join();
		}
	}
	std::vector<Job> jobs;
	for (size_t i = 0; i < recs.size(); i++) {
		if (opt.list) {
			for (const auto &[dev, name] : parts[i]) {
				std::printf("  recording %zu: device %d is the %s\n", i, dev, name.c_str());
			}
		}
		for (const std::string &drop : opt.drops) {
			for (double len : opt.lengths) {
				for (int ph = 0; ph < opt.phases; ph++) {
					jobs.push_back({&recs[i], &parts[i], {drop, len, double(ph) / opt.phases}, {}});
				}
			}
		}
	}
	// Only of the first pass, so ask for a single one.
	std::FILE *csv = opt.csv.empty() ? nullptr : std::fopen(opt.csv.c_str(), "w");
	std::atomic<size_t> next{0};
	std::vector<std::thread> threads;
	const unsigned n = std::max(1u, std::min(opt.threads, std::thread::hardware_concurrency()));
	for (unsigned k = 0; k < n; k++) {
		threads.emplace_back([&] {
			for (size_t j = next++; j < jobs.size(); j = next++) {
				run_pass(opt, *jobs[j].rec, *jobs[j].parts, jobs[j].pass, jobs[j].out, j == 0 ? csv : nullptr);
			}
		});
	}
	for (auto &t : threads) {
		t.join();
	}
	if (csv != nullptr) {
		std::fclose(csv);
	}

	for (const std::string &drop : opt.drops) {
		for (double len : opt.lengths) {
			for (const char *part : {"hip", "foot"}) {
				std::vector<const Window *> moved, still;
				size_t missed = 0;
				for (const Job &j : jobs) {
					if (j.pass.drop != drop || j.pass.length != len) {
						continue;
					}
					for (const Window &w : j.out) {
						if (w.part != part) {
							continue;
						}
						if (100 * w.mean > opt.worse) {
							std::printf("    recording %zu at %.1f s, %g s, device %d (%s): %.0f cm, freeze %.0f cm%s\n",
							            size_t(j.rec - recs.data()), w.at, w.length, w.dev, part,
							            100 * w.mean, 100 * w.hold_mean, w.taken ? "" : ", NOT STARTED");
						}
						if (!w.taken && opt.jump == 0) {
							missed++;
							continue;
						}
						if (w.hold_max > 0.10) {
							moved.push_back(&w);
						} else {
							still.push_back(&w);
						}
					}
				}
				if (moved.empty() && still.empty()) {
					continue;
				}
				char title[64];
				std::snprintf(title, sizeof(title), "hide %s, %g s: %s", drop.c_str(), len, part);
				print_windows(title, moved);
				if (!still.empty() && opt.list) {
					std::snprintf(title, sizeof(title), "   while still: %s", part);
					print_windows(title, still);
				}
				if (missed > 0) {
					std::printf("    (%zu windows where the estimate did not start)\n", missed);
				}
			}
		}
	}
	return 0;
}

/*
 *
 * run
 *
 */

int
do_run(const Options &opt, const Loaded &rec)
{
	Estimator est(opt.config, false);
	for (const auto &[dev, d] : rec.devices) {
		est.set_device(dev, Kind(d.kind));
	}
	std::FILE *csv = nullptr;
	if (!opt.csv.empty()) {
		csv = std::fopen(opt.csv.c_str(), "w");
		if (csv == nullptr) {
			std::fprintf(stderr, "Can't write %s\n", opt.csv.c_str());
			return 1;
		}
		std::fprintf(csv, "t,dev,track,state,px,py,pz,ex,ey,ez,sigma\n");
	}
	std::map<int, PoseEvent> last;
	std::map<int, State> state;
	int64_t next_tick = rec.t0;
	int k = 0;
	for (const Item &r : rec.records) {
		while (next_tick <= r.arrival_ns) {
			est.tick(next_tick);
			const double t = double(next_tick - rec.t0) * 1e-9;
			k++;
			for (const auto &[dev, d] : rec.devices) {
				const Estimate &e = est.estimate(dev);
				if (state[dev] != e.state) {
					if (e.state != State::NONE) {
						static const char *const names[] = {"-", "learning", "ready", "ESTIMATING", "HOLDING"};
						std::printf("%9.2f s  [%d] %s\n", t, dev, names[int(e.state)]);
					}
					state[dev] = e.state;
				}
				if (csv != nullptr && k % 4 == 0 && t >= opt.from && t <= opt.to && last.count(dev) != 0) {
					const PoseEvent &p = last[dev];
					std::fprintf(csv, "%.4f,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", t, dev, int(p.track),
					             int(e.state), p.p.x(), p.p.y(), p.p.z(), e.p.x(), e.p.y(), e.p.z(), e.sigma);
				}
			}
			next_tick += 4'000'000;
		}
		switch (r.type) {
		case RecordType::POSE:
			last[r.dev] = rec.poses[r.index];
			est.on_pose(rec.poses[r.index]);
			break;
		case RecordType::IMU: est.on_imu(rec.imus[r.index]); break;
		case RecordType::ROOM: est.room_changed(); break;
		default: break;
		}
	}
	if (csv != nullptr) {
		std::fclose(csv);
	}
	std::printf("\nHip tracker: device %d, room tilted by %.1f deg\n", est.hip(), est.room_tilt_deg());
	for (const auto &[dev, d] : rec.devices) {
		const Estimator::Info i = est.info(dev);
		if (i.kind != Kind::TRACKER) {
			continue;
		}
		std::printf("[%d] %s: %d samples, model error %.1f cm, recent %.1f cm, motion sensor %s (%.0f/s, delay %.1f ms), hidden "
		            "%d times, jumps caught %d, relearned %d times\n",
		            dev, d.serial, i.samples, 100 * i.model_sigma, 100 * i.recent_error, i.imu.valid ? "ok" : "NOT USABLE",
		            i.imu_rate, 1e3 * i.imu.delay_s, i.losses, i.guards, i.dropped);
	}
	return 0;
}

/*!
 * How the room level comes together over a recording, and whether it is the same
 * for every device alone.
 */
int
do_level(const std::string &path)
{
	struct Run
	{
		std::string name;
		int only; //!< Device, -1 for all.
		LevelSensor sensor{LevelConfig{}};
	};
	std::vector<Run> runs;
	runs.push_back({"all", -1});
	std::vector<Record> events;
	if (!read_recording(path, [&](const Record &r) { events.push_back(r); }) || events.empty()) {
		std::fprintf(stderr, "Can't read %s\n", path.c_str());
		return 1;
	}
	std::map<int, int> samples;
	std::map<int, RecordDevice> devices;
	for (const Record &r : events) {
		if (r.type == RecordType::DEVICE) {
			devices[r.dev] = r.device;
		} else if (r.type == RecordType::IMU) {
			samples[r.dev]++;
		}
	}
	for (const auto &[dev, count] : samples) {
		runs.push_back({devices[dev].serial, dev});
	}
	for (Run &run : runs) {
		for (const auto &[dev, info] : devices) {
			if (run.only < 0 || run.only == dev) {
				run.sensor.set_device(dev, Kind(info.kind));
			}
		}
	}

	auto print = [](const std::optional<LevelSensor::Up> &up) {
		if (up) {
			std::printf("  %5.2f %5.2f +-%.2f", up->dir.x() / up->dir.y() * 180 / M_PI,
			            up->dir.z() / up->dir.y() * 180 / M_PI, up->sigma_deg);
		} else {
			std::printf("       -           ");
		}
	};
	auto print_head = [](const std::optional<Vec3> &up) {
		if (up) {
			std::printf("  %5.2f %5.2f", up->x() / up->y() * 180 / M_PI, up->z() / up->y() * 180 / M_PI);
		} else {
			std::printf("       -     ");
		}
	};
	std::printf("Up, degrees off along x and z\n   time             all              lately       headset now");
	for (size_t i = 1; i < runs.size(); i++) {
		std::printf("  %18s", runs[i].name.c_str());
	}
	std::printf("\n");
	const int64_t t0 = events.front().arrival_ns;
	int64_t next_tick = t0;
	double next_print = 5;
	bool known = false;
	for (const Record &r : events) {
		if (r.type == RecordType::MARK && r.text.rfind("driver: ", 0) != 0) {
			std::printf("%7.1f  %s\n", double(r.arrival_ns - t0) * 1e-9, r.text.c_str());
		}
		while (r.arrival_ns >= next_tick) {
			for (Run &run : runs) {
				run.sensor.tick(next_tick);
			}
			next_tick += 4000000;
			const double t = double(next_tick - t0) * 1e-9;
			const bool first = !known && runs[0].sensor.up().has_value();
			known = known || first;
			if (first || t >= next_print) {
				next_print = first ? next_print : next_print + (t < 60 ? 5 : 15);
				std::printf("%7.1f", t);
				print(runs[0].sensor.up());
				print(runs[0].sensor.up_here());
				print_head(runs[0].sensor.up_head());
				for (size_t i = 1; i < runs.size(); i++) {
					print(runs[i].sensor.up());
				}
				std::printf("\n");
			}
		}
		for (Run &run : runs) {
			if (r.type == RecordType::POSE) {
				run.sensor.on_pose(r.pose);
			} else if (r.type == RecordType::IMU) {
				run.sensor.on_imu(r.imu);
			} else if (r.type == RecordType::ROOM) {
				run.sensor.clear();
			}
		}
	}
	return 0;
}

/*!
 * What the service would remember after these sessions, oldest first.
 */
int
do_learn(const Options &opt, const std::vector<std::string> &files)
{
	BodyMemory memory;
	for (const std::string &file : files) {
		Loaded rec;
		if (!load(file, rec)) {
			return 1;
		}
		Estimator est(opt.config, false);
		Serials trackers;
		for (const auto &[dev, d] : rec.devices) {
			est.set_device(dev, Kind(d.kind));
			if (Kind(d.kind) == Kind::TRACKER) {
				trackers[size_t(dev)] = d.serial;
			}
		}
		if (std::vector<Snapshot> before = memory.as_devices(trackers); !before.empty()) {
			int hip = 0;
			for (size_t i = 1; i < trackers.size(); i++) {
				hip = !trackers[i].empty() && trackers[i] == memory.hip ? int(i) : hip;
			}
			est.set_memory(std::move(before), hip);
		}
		int64_t next_tick = rec.t0;
		for (const Item &r : rec.records) {
			for (; next_tick <= r.arrival_ns; next_tick += 4'000'000) {
				est.tick(next_tick);
			}
			switch (r.type) {
			case RecordType::POSE: est.on_pose(rec.poses[r.index]); break;
			case RecordType::IMU: est.on_imu(rec.imus[r.index]); break;
			case RecordType::ROOM: est.room_changed(); break;
			default: break;
			}
		}
		const size_t learned = est.learned().size();
		memory.update(trackers, est.learned(), est.remembered(), est.hip(), 3000);
		std::printf("%s: %zu new moments, remembers %zu\n", file.c_str(), learned, memory.samples.size());
	}
	if (opt.out.empty() || !save_body_memory(opt.out, memory)) {
		std::fprintf(stderr, "Can't write %s\n", opt.out.empty() ? "without --out" : opt.out.c_str());
		return 1;
	}
	return 0;
}

int
usage()
{
	std::fprintf(stderr,
	             "monado-fbt-replay info <recording> [--list]\n"
	             "monado-fbt-replay eval <recording>... [--drop hip,foot,feet,all] [--len 3,10,30]\n"
	             "                  [--phases 4] [--warmup 60] [--rotation] [--radio] [--list] [--set name=value]\n"
	             "monado-fbt-replay run <recording> [--csv out.csv] [--from s] [--to s] [--set name=value]\n"
	             "monado-fbt-replay level <recording>\n"
	             "monado-fbt-replay learn <recording>... --out body-memory.bin\n");
	return 1;
}

std::vector<std::string>
split(const std::string &s)
{
	std::vector<std::string> out;
	size_t at = 0;
	while (at <= s.size()) {
		const size_t c = std::min(s.find(',', at), s.size());
		if (c > at) {
			out.push_back(s.substr(at, c - at));
		}
		at = c + 1;
	}
	return out;
}

} // namespace

int
main(int argc, char **argv)
{
	if (argc < 3) {
		return usage();
	}
	Options opt;
	opt.command = argv[1];
	std::vector<std::string> files;
	for (int i = 2; i < argc; i++) {
		const std::string a = argv[i];
		auto value = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
		if (a == "--drop") {
			opt.drops = split(value());
		} else if (a == "--len") {
			opt.lengths.clear();
			for (const std::string &s : split(value())) {
				opt.lengths.push_back(std::atof(s.c_str()));
			}
		} else if (a == "--phases") {
			opt.phases = std::max(1, std::atoi(value().c_str()));
		} else if (a == "--warmup") {
			opt.warmup = std::atof(value().c_str());
		} else if (a == "--csv") {
			opt.csv = value();
		} else if (a == "--out") {
			opt.out = value();
		} else if (a == "--from") {
			opt.from = std::atof(value().c_str());
		} else if (a == "--to") {
			opt.to = std::atof(value().c_str());
		} else if (a == "--jump") {
			opt.jump = std::atof(value().c_str());
		} else if (a == "--worse") {
			opt.worse = std::atof(value().c_str());
		} else if (a == "--threads") {
			opt.threads = unsigned(std::max(1, std::atoi(value().c_str())));
		} else if (a == "--rotation") {
			opt.with_rotation = true;
		} else if (a == "--radio") {
			opt.radio = true;
		} else if (a == "--list") {
			opt.list = true;
		} else if (a == "--set") {
			const std::string kv = value();
			const size_t eq = kv.find('=');
			if (eq == std::string::npos || !opt.config.set(kv.substr(0, eq), std::atof(kv.c_str() + eq + 1))) {
				std::fprintf(stderr, "Unknown setting %s\n", kv.c_str());
				return 1;
			}
		} else if (a.rfind("--", 0) == 0) {
			return usage();
		} else {
			files.push_back(a);
		}
	}
	if (files.empty()) {
		return usage();
	}
	if (opt.command == "level") {
		return do_level(files[0]);
	}
	if (opt.command == "learn") {
		return do_learn(opt, files);
	}
	std::vector<Loaded> recs(files.size());
	for (size_t i = 0; i < files.size(); i++) {
		if (!load(files[i], recs[i])) {
			return 1;
		}
	}
	if (opt.command == "info") {
		return do_info(opt, recs[0]);
	}
	if (opt.command == "eval") {
		return do_eval(opt, recs);
	}
	if (opt.command == "run") {
		return do_run(opt, recs[0]);
	}
	return usage();
}
