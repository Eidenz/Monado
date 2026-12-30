// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Remembers the room level from one start to the next.
 * @ingroup drv_steamvr_lh
 */

#include "room_level.hpp"

#include "util/u_json.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <locale>
#include <sstream>

using namespace xrt::auxiliary::fbt;
using xrt::auxiliary::util::json::JSONNode;

namespace {

std::filesystem::path
level_file()
{
	return lighthouse_state_dir() / "room-level.json";
}

bool
read_numbers(const JSONNode &node, double *out, size_t count)
{
	if (node.isInvalid() || !node.isArray()) {
		return false;
	}
	const auto values = node.asArray();
	if (values.size() != count) {
		return false;
	}
	for (size_t i = 0; i < count; i++) {
		out[i] = values[i].asDouble(NAN);
		if (!std::isfinite(out[i])) {
			return false;
		}
	}
	return true;
}

} // namespace

std::filesystem::path
lighthouse_state_dir()
{
	if (const char *state = std::getenv("XDG_STATE_HOME"); state != nullptr && state[0] == '/') {
		return std::filesystem::path(state) / "monado";
	}
	const char *home = std::getenv("HOME");
	return std::filesystem::path(home != nullptr ? home : "/tmp") / ".local/state/monado";
}

SavedLevel
load_room_level()
{
	SavedLevel out;
	std::error_code ec;
	if (!std::filesystem::is_regular_file(level_file(), ec)) {
		return out;
	}
	try {
		const JSONNode root = JSONNode::loadFromFile(level_file());
		if (root.isInvalid() || root["version"].asInt() != 1) {
			return out;
		}
		out.enabled = root["enabled"].asBool();
		double q[4];
		double p[3];
		if (!read_numbers(root["room_q"], q, 4) || !read_numbers(root["room_p"], p, 3)) {
			return out;
		}
		out.universe = root["universe"].asString();
		out.room_q = Quat(q[3], q[0], q[1], q[2]);
		out.room_p = Vec3(p[0], p[1], p[2]);
		if (read_numbers(root["centre"], p, 3)) {
			out.centre = Vec3(p[0], p[1], p[2]);
		}
		for (const JSONNode &s : root["stations"].asArray()) {
			StationUp station;
			station.distance = s["distance"].asDouble(-1);
			station.sessions = s["sessions"].asInt(1);
			if (station.distance < 0 || !read_numbers(s["up"], p, 3)) {
				continue;
			}
			station.up = Vec3(p[0], p[1], p[2]);
			if (std::abs(station.up.norm() - 1) < 0.01) {
				out.stations.push_back(station);
			}
		}
		const JSONNode head = root["headset"];
		double m[9];
		HeadSensor h;
		if (!head.isInvalid() && read_numbers(head["gyro"], m, 9) && read_numbers(head["gyro_offset"], p, 3)) {
			h.gyro.axes = Eigen::Map<const Mat3>(m); // Column by column.
			h.gyro.offset = Vec3(p[0], p[1], p[2]);
			h.gyro.unsure = head["gyro_unsure"].asDouble(1);
			h.serial = head["serial"].asString();
			if (read_numbers(head["accel"], m, 9) && read_numbers(head["accel_offset"], p, 3)) {
				h.accel.axes = Eigen::Map<const Mat3>(m);
				h.accel.offset = Vec3(p[0], p[1], p[2]);
				h.accel.unsure = head["accel_unsure"].asDouble(1);
				h.delay = head["sample_delay"].asDouble(1);
				// Anything else isn't a sensor anybody would sell.
				if (h.gyro.axes.cwiseAbs().maxCoeff() < 0.15 && h.gyro.offset.norm() < 0.3 &&
				    h.accel.axes.cwiseAbs().maxCoeff() < 0.15 && h.accel.offset.norm() < 2 &&
				    std::abs(h.delay) < 0.05) {
					out.head = h;
				}
			}
		}
	} catch (const std::exception &) {
		// Broken, it will be measured again.
		const bool enabled = out.enabled;
		out = {};
		out.enabled = enabled;
	}
	return out;
}

bool
save_room_level(const SavedLevel &saved)
{
	std::ostringstream o;
	o.imbue(std::locale::classic());
	o.precision(9);
	auto vec = [&o](const Vec3 &v) { o << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]"; };
	o << "{\n\t\"version\": 1,\n\t\"enabled\": " << (saved.enabled ? "true" : "false");
	o << ",\n\t\"universe\": \"";
	for (const char c : saved.universe) {
		if (std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '-' || c == '_') {
			o << c;
		}
	}
	o << "\",\n\t\"room_q\": [" << saved.room_q.x() << ", " << saved.room_q.y() << ", " << saved.room_q.z() << ", "
	  << saved.room_q.w() << "],\n\t\"room_p\": ";
	vec(saved.room_p);
	if (saved.centre) {
		o << ",\n\t\"centre\": ";
		vec(*saved.centre);
	}
	o << ",\n\t\"stations\": [";
	for (size_t i = 0; i < saved.stations.size(); i++) {
		const StationUp &s = saved.stations[i];
		o << (i > 0 ? "," : "") << "\n\t\t{\"distance\": " << s.distance << ", \"up\": ";
		vec(s.up);
		o << ", \"sessions\": " << s.sessions << "}";
	}
	o << "\n\t]";
	if (saved.head) {
		const HeadSensor &h = *saved.head;
		auto matrix = [&o](const Mat3 &m) {
			for (int i = 0; i < 9; i++) {
				o << (i > 0 ? ", " : "[") << m.data()[i];
			}
			o << "]";
		};
		o << ",\n\t\"headset\": {\n\t\t\"serial\": \"";
		for (const char c : h.serial) {
			if (std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '-' || c == '_') {
				o << c;
			}
		}
		o << "\",\n\t\t\"gyro\": ";
		matrix(h.gyro.axes);
		o << ",\n\t\t\"gyro_offset\": ";
		vec(h.gyro.offset);
		o << ",\n\t\t\"gyro_unsure\": " << h.gyro.unsure << ",\n\t\t\"accel\": ";
		matrix(h.accel.axes);
		o << ",\n\t\t\"accel_offset\": ";
		vec(h.accel.offset);
		o << ",\n\t\t\"accel_unsure\": " << h.accel.unsure << ",\n\t\t\"sample_delay\": " << h.delay;
		o << "\n\t}";
	}
	o << "\n}\n";

	const std::filesystem::path path = level_file();
	std::filesystem::path tmp = path;
	tmp += ".new";
	std::error_code ec;
	std::filesystem::create_directories(path.parent_path(), ec);
	{
		std::ofstream f(tmp, std::ios::trunc);
		f << o.str();
		f.flush();
		if (!f) {
			return false;
		}
	}
	std::filesystem::rename(tmp, path, ec);
	return !ec;
}
