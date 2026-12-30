// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tracker recordings, writing and reading.
 * @ingroup aux_fbt
 */

#include "fbt_record.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

namespace xrt::auxiliary::fbt {

namespace {
void
store(float *out, const Vec3 &v)
{
	for (int i = 0; i < 3; i++) {
		out[i] = float(v[i]);
	}
}

void
store(float *out, const Quat &q)
{
	out[0] = float(q.x());
	out[1] = float(q.y());
	out[2] = float(q.z());
	out[3] = float(q.w());
}

Vec3
load3(const float *in)
{
	return Vec3(in[0], in[1], in[2]);
}

Quat
load4(const float *in)
{
	return Quat(in[3], in[0], in[1], in[2]).normalized();
}
} // namespace

Recorder::~Recorder()
{
	stop();
}

bool
Recorder::start(const std::string &path, uint64_t max_bytes)
{
	stop();

	std::FILE *f = std::fopen(path.c_str(), "wb");
	if (f == nullptr) {
		return false;
	}
	if (std::fwrite(kRecordMagic, 1, sizeof(kRecordMagic), f) != sizeof(kRecordMagic)) {
		std::fclose(f);
		return false;
	}

	std::lock_guard lk(mutex);
	file = f;
	file_path = path;
	limit = max_bytes;
	written = sizeof(kRecordMagic);
	stop_requested = false;
	pending.clear();
	last_pose_ns.fill(0);
	last_track.fill(Track::OFF);
	thread = std::thread([this] { run(); });
	running = true;
	return true;
}

void
Recorder::stop()
{
	{
		std::lock_guard lk(mutex);
		running = false;
		stop_requested = true;
	}
	cv.notify_all();
	if (thread.joinable()) {
		thread.join();
	}
	if (file != nullptr) {
		std::fclose(file);
		file = nullptr;
	}
}

std::string
Recorder::path()
{
	std::lock_guard lk(mutex);
	return file_path;
}

void
Recorder::run()
{
	std::vector<uint8_t> batch;
	bool done = false;
	while (!done) {
		{
			std::unique_lock lk(mutex);
			cv.wait_for(lk, std::chrono::milliseconds(200), [this] { return stop_requested; });
			done = stop_requested;
			batch.swap(pending);
		}
		if (batch.empty()) {
			continue;
		}
		const bool ok = std::fwrite(batch.data(), 1, batch.size(), file) == batch.size();
		std::fflush(file);
		written += batch.size();
		batch.clear();
		if (!ok || written >= limit) {
			// Full disk or long enough, either way what is there stays readable.
			running = false;
		}
	}
}

void
Recorder::push(RecordType type, int64_t arrival_ns, int dev, const void *payload, size_t size)
{
	RecordHeader h;
	h.type = uint16_t(type);
	h.size = uint16_t(size);
	h.dev = uint32_t(dev);
	h.arrival_ns = arrival_ns;

	std::lock_guard lk(mutex);
	if (!running) {
		return;
	}
	const auto *hb = reinterpret_cast<const uint8_t *>(&h);
	const auto *pb = static_cast<const uint8_t *>(payload);
	pending.insert(pending.end(), hb, hb + sizeof(h));
	pending.insert(pending.end(), pb, pb + size);
}

void
Recorder::add_device(int64_t arrival_ns, int dev, const RecordDevice &info)
{
	push(RecordType::DEVICE, arrival_ns, dev, &info, sizeof(info));
}

void
Recorder::add_pose(const PoseEvent &ev)
{
	if (!active() || ev.dev < 0 || ev.dev >= kMaxDevices) {
		return;
	}
	{
		std::lock_guard lk(mutex);
		const bool changed = last_track[ev.dev] != ev.track;
		if (!changed && ev.arrival_ns - last_pose_ns[ev.dev] < 2'900'000) {
			return;
		}
		last_track[ev.dev] = ev.track;
		last_pose_ns[ev.dev] = ev.arrival_ns;
	}

	RecordPose r = {};
	r.result = ev.result;
	r.track = uint32_t(ev.track);
	r.time_offset = float(double(ev.t_ns - ev.arrival_ns) * 1e-9);
	store(r.q, ev.q);
	store(r.p, ev.p);
	store(r.v, ev.v);
	store(r.w, ev.w);
	push(RecordType::POSE, ev.arrival_ns, ev.dev, &r, sizeof(r));
}

void
Recorder::add_imu(const ImuEvent &ev)
{
	RecordImu r = {};
	r.sample_time = ev.sample_time;
	store(r.acc, ev.acc);
	store(r.gyr, ev.gyr);
	r.off_scale = ev.off_scale;
	push(RecordType::IMU, ev.arrival_ns, ev.dev, &r, sizeof(r));
}

void
Recorder::add_room(int64_t arrival_ns)
{
	push(RecordType::ROOM, arrival_ns, 0, nullptr, 0);
}

void
Recorder::add_estimate(int64_t arrival_ns, int dev, const Estimate &est)
{
	RecordEstimate r = {};
	r.state = uint32_t(est.state);
	r.sigma = float(est.sigma);
	store(r.q, est.q);
	store(r.p, est.p);
	store(r.v, est.v);
	r.t_ns = est.t_ns;
	push(RecordType::ESTIMATE, arrival_ns, dev, &r, sizeof(r));
}

void
Recorder::add_mark(int64_t arrival_ns, const std::string &text)
{
	push(RecordType::MARK, arrival_ns, 0, text.data(), std::min<size_t>(text.size(), 1000));
}

void
Recorder::add_base(int64_t arrival_ns, int dev, const Quat &q, const Vec3 &p)
{
	const RecordBase r = {{q.x(), q.y(), q.z(), q.w()}, {p.x(), p.y(), p.z()}};
	push(RecordType::BASE, arrival_ns, dev, &r, sizeof(r));
}

void
Recorder::add_shown(int64_t arrival_ns, const Quat &q, const Vec3 &p, const Quat &head)
{
	const RecordShown r = {{float(q.x()), float(q.y()), float(q.z()), float(q.w())},
	                       {float(p.x()), float(p.y()), float(p.z())},
	                       {float(head.x()), float(head.y()), float(head.z()), float(head.w())}};
	push(RecordType::SHOWN, arrival_ns, 0, &r, sizeof(r));
}

bool
read_recording(const std::string &path, const std::function<void(const Record &)> &on_record)
{
	std::FILE *f = std::fopen(path.c_str(), "rb");
	if (f == nullptr) {
		return false;
	}
	std::vector<char> io_buffer(1 << 20);
	std::setvbuf(f, io_buffer.data(), _IOFBF, io_buffer.size());

	char magic[sizeof(kRecordMagic)];
	if (std::fread(magic, 1, sizeof(magic), f) != sizeof(magic) ||
	    std::memcmp(magic, kRecordMagic, sizeof(magic)) != 0) {
		std::fclose(f);
		return false;
	}

	RecordHeader h;
	std::vector<uint8_t> payload;
	while (std::fread(&h, sizeof(h), 1, f) == 1) {
		payload.resize(h.size);
		if (h.size > 0 && std::fread(payload.data(), 1, h.size, f) != h.size) {
			break;
		}
		if (h.dev >= uint32_t(kMaxDevices)) {
			continue;
		}

		Record rec = {};
		rec.type = RecordType(h.type);
		rec.arrival_ns = h.arrival_ns;
		rec.dev = int(h.dev);
		auto take = [&](auto &out) {
			if (payload.size() < sizeof(out)) {
				return false;
			}
			std::memcpy(&out, payload.data(), sizeof(out));
			return true;
		};

		switch (rec.type) {
		case RecordType::DEVICE:
			if (!take(rec.device)) {
				continue;
			}
			rec.device.serial[sizeof(rec.device.serial) - 1] = 0;
			rec.device.model[sizeof(rec.device.model) - 1] = 0;
			break;
		case RecordType::POSE: {
			RecordPose r;
			if (!take(r) || r.track > uint32_t(Track::OK)) {
				continue;
			}
			rec.pose.arrival_ns = h.arrival_ns;
			rec.pose.t_ns = h.arrival_ns + int64_t(double(r.time_offset) * 1e9);
			rec.pose.dev = rec.dev;
			rec.pose.track = Track(r.track);
			rec.pose.result = r.result;
			rec.pose.q = load4(r.q);
			rec.pose.p = load3(r.p);
			rec.pose.v = load3(r.v);
			rec.pose.w = load3(r.w);
			break;
		}
		case RecordType::IMU: {
			RecordImu r;
			if (!take(r)) {
				continue;
			}
			rec.imu.arrival_ns = h.arrival_ns;
			rec.imu.sample_time = r.sample_time;
			rec.imu.dev = rec.dev;
			rec.imu.acc = load3(r.acc);
			rec.imu.gyr = load3(r.gyr);
			rec.imu.off_scale = r.off_scale;
			break;
		}
		case RecordType::ESTIMATE: {
			RecordEstimate r;
			if (!take(r) || r.state > uint32_t(State::HOLDING)) {
				continue;
			}
			rec.estimate.state = State(r.state);
			rec.estimate.sigma = r.sigma;
			rec.estimate.q = load4(r.q);
			rec.estimate.p = load3(r.p);
			rec.estimate.v = load3(r.v);
			rec.estimate.t_ns = r.t_ns;
			break;
		}
		case RecordType::MARK: rec.text.assign(payload.begin(), payload.end()); break;
		case RecordType::BASE:
			if (!take(rec.base)) {
				continue;
			}
			break;
		case RecordType::SHOWN:
			if (!take(rec.shown)) {
				continue;
			}
			break;
		case RecordType::ROOM: break;
		default: continue;
		}
		on_record(rec);
	}
	std::fclose(f);
	return true;
}

} // namespace xrt::auxiliary::fbt
