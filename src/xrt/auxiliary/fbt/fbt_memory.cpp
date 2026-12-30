// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  What was learned about how trackers are worn, from one session to the next.
 * @ingroup aux_fbt
 */

#include "fbt_memory.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

namespace xrt::auxiliary::fbt {

namespace {
	constexpr char kMagic[8] = {'M', 'N', 'D', 'B', 'O', 'D', 'Y', '1'};
	constexpr uint32_t kMostSamples = 100'000;
	constexpr size_t kSerial = 32;

	using File = std::unique_ptr<std::FILE, int (*)(std::FILE *)>;

	//! @param to  New index by old index, -1 to leave it out.
	Snapshot
	moved(const Snapshot &s, const std::array<int, kMaxDevices> &to)
	{
		Snapshot out;
		out.t = s.t;
		for (int i = 0; i < kMaxDevices; i++) {
			if (s.has(i) && to[size_t(i)] >= 0) {
				out.mask |= 1u << to[size_t(i)];
				out.q[size_t(to[size_t(i)])] = s.q[size_t(i)];
				out.p[size_t(to[size_t(i)])] = s.p[size_t(i)];
			}
		}
		return out;
	}

	std::array<int, kMaxDevices>
	translate(const Serials &from, const Serials &to)
	{
		std::array<int, kMaxDevices> map;
		map.fill(-1);
		map[kHmd] = kHmd;
		for (int i = 1; i < kMaxDevices; i++) {
			for (int j = 1; j < kMaxDevices && !from[size_t(i)].empty(); j++) {
				if (from[size_t(i)] == to[size_t(j)]) {
					map[size_t(i)] = j;
				}
			}
		}
		return map;
	}

	bool
	sane(const Eigen::Quaternionf &q, const Eigen::Vector3f &p)
	{
		return q.coeffs().allFinite() && std::abs(q.norm() - 1) < 0.01f && p.allFinite() && p.norm() < 1000;
	}
} // namespace

std::vector<Snapshot>
BodyMemory::as_devices(const Serials &now) const
{
	const std::array<int, kMaxDevices> to = translate(serials, now);
	std::vector<Snapshot> out;
	for (const Snapshot &s : samples) {
		const Snapshot m = moved(s, to);
		if (m.has(kHmd) && std::popcount(m.mask) > 1) {
			out.push_back(m);
		}
	}
	return out;
}

void
BodyMemory::update(const Serials &now,
                   const std::vector<Snapshot> &learned,
                   const std::vector<Snapshot> &used,
                   int hip_dev,
                   size_t most)
{
	// Today's trackers first. Whoever isn't there today keeps its place, if there is one left.
	Serials all;
	size_t n = 1;
	DeviceMask absent = 0;
	const Serials &before = serials;
	for (const Serials *list : {&now, &before}) {
		for (size_t i = 1; i < list->size(); i++) {
			const std::string &s = (*list)[i];
			if (!s.empty() && n < all.size() && std::find(all.begin(), all.end(), s) == all.end()) {
				if (list == &before) {
					absent |= 1u << n;
				}
				all[n++] = s;
			}
		}
	}

	std::vector<Snapshot> newer;
	std::vector<Snapshot> older;
	const std::array<int, kMaxDevices> from_today = translate(now, all);
	for (const Snapshot &s : samples) {
		const Snapshot m = moved(s, translate(serials, all));
		if ((m.mask & absent) != 0) {
			older.push_back(m);
		}
	}
	for (const Snapshot &s : used) {
		older.push_back(moved(s, from_today));
	}
	for (const Snapshot &s : learned) {
		newer.push_back(moved(s, from_today));
	}
	samples = pick_memory(newer, older, most);
	if (hip_dev > 0 && hip_dev < kMaxDevices && !now[size_t(hip_dev)].empty()) {
		hip = now[size_t(hip_dev)];
	}
	serials = all;
}

std::optional<BodyMemory>
load_body_memory(const std::string &path)
{
	const File f(std::fopen(path.c_str(), "rb"), std::fclose);
	if (!f) {
		return std::nullopt;
	}
	auto read = [&](void *to, size_t size) { return std::fread(to, 1, size, f.get()) == size; };
	auto text = [](const char *s) { return std::string(s, strnlen(s, kSerial)); };

	char magic[sizeof(kMagic)];
	char serial[kSerial];
	uint32_t count = 0;
	BodyMemory m;
	if (!read(magic, sizeof(magic)) || std::memcmp(magic, kMagic, sizeof(magic)) != 0 || !read(serial, kSerial)) {
		return std::nullopt;
	}
	m.hip = text(serial);
	for (size_t i = 1; i < m.serials.size(); i++) {
		if (!read(serial, kSerial)) {
			return std::nullopt;
		}
		m.serials[i] = text(serial);
	}
	if (!read(&count, sizeof(count)) || count > kMostSamples) {
		return std::nullopt;
	}
	for (uint32_t i = 0; i < count; i++) {
		Snapshot s;
		if (!read(&s.mask, sizeof(s.mask)) || (s.mask >> kMaxDevices) != 0) {
			return std::nullopt;
		}
		for (size_t d = 0; d < size_t(kMaxDevices); d++) {
			if (!s.has(int(d))) {
				continue;
			}
			float v[7];
			if (!read(v, sizeof(v))) {
				return std::nullopt;
			}
			s.q[d] = Eigen::Quaternionf(v[3], v[0], v[1], v[2]);
			s.p[d] = Eigen::Vector3f(v[4], v[5], v[6]);
			if (!sane(s.q[d], s.p[d])) {
				return std::nullopt;
			}
		}
		m.samples.push_back(s);
	}
	return m;
}

bool
save_body_memory(const std::string &path, const BodyMemory &memory)
{
	const std::string tmp = path + ".new";
	{
		File f(std::fopen(tmp.c_str(), "wb"), std::fclose);
		if (!f) {
			return false;
		}
		bool ok = true;
		auto write = [&](const void *from, size_t size) {
			ok = ok && std::fwrite(from, 1, size, f.get()) == size;
		};
		auto text = [&](const std::string &s) {
			char buf[kSerial] = {};
			std::memcpy(buf, s.data(), std::min(s.size(), kSerial - 1));
			write(buf, kSerial);
		};
		write(kMagic, sizeof(kMagic));
		text(memory.hip);
		for (size_t i = 1; i < memory.serials.size(); i++) {
			text(memory.serials[i]);
		}
		const uint32_t count = uint32_t(std::min<size_t>(memory.samples.size(), kMostSamples));
		write(&count, sizeof(count));
		for (uint32_t i = 0; i < count; i++) {
			const Snapshot &s = memory.samples[i];
			write(&s.mask, sizeof(s.mask));
			for (size_t d = 0; d < size_t(kMaxDevices); d++) {
				if (s.has(int(d))) {
					const float v[7] = {s.q[d].x(), s.q[d].y(), s.q[d].z(), s.q[d].w(),
					                    s.p[d].x(), s.p[d].y(), s.p[d].z()};
					write(v, sizeof(v));
				}
			}
		}
		ok = std::fflush(f.get()) == 0 && ok;
		ok = std::fclose(f.release()) == 0 && ok;
		if (!ok) {
			std::remove(tmp.c_str());
			return false;
		}
	}
	// In one go, so that there is always a whole one.
	return std::rename(tmp.c_str(), path.c_str()) == 0;
}

} // namespace xrt::auxiliary::fbt
