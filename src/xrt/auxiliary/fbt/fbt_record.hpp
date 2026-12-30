// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  File format of tracker recordings, see @ref xrt::auxiliary::fbt::Recorder.
 * @ingroup aux_fbt
 */

#pragma once

#include "fbt_types.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace xrt::auxiliary::fbt {

constexpr char kRecordMagic[8] = {'M', 'N', 'D', 'F', 'B', 'T', '0', '1'};

enum class RecordType : uint16_t
{
	DEVICE = 1,
	POSE = 2,
	IMU = 3,
	ROOM = 4,     //!< The room setup changed, positions before and after don't compare.
	ESTIMATE = 5, //!< What the live estimation answered.
	MARK = 6,     //!< Free text.
	BASE = 7,     //!< From where the driver tracks a device to its world, whenever it changes.
	SHOWN = 8,    //!< From the recorded poses to what apps get, while the room is kept level.
};

#pragma pack(push, 1)
struct RecordHeader
{
	uint16_t type;
	uint16_t size; //!< Of the payload that follows.
	uint32_t dev;
	int64_t arrival_ns;
};
static_assert(sizeof(RecordHeader) == 16);

struct RecordDevice
{
	uint32_t kind;
	char serial[32];
	char model[64];
	//! From the motion sensor to the point apps see.
	float local_q[4];
	float local_p[3];
	//! Factory bias and scale: gyro bias, gyro scale, accel bias, accel scale.
	float imu_factory[12];
};

struct RecordPose
{
	int32_t result;
	uint32_t track;
	float time_offset;
	float q[4]; //!< x y z w
	float p[3];
	float v[3];
	float w[3];
};
static_assert(sizeof(RecordPose) == 64);

struct RecordImu
{
	double sample_time;
	float acc[3];
	float gyr[3];
	uint32_t off_scale;
	uint32_t pad;
};
static_assert(sizeof(RecordImu) == 40);

struct RecordEstimate
{
	uint32_t state;
	float sigma;
	float q[4];
	float p[3];
	float v[3];
	int64_t t_ns;
};

struct RecordBase
{
	double q[4];
	double p[3];
};

struct RecordShown
{
	float q[4];
	float p[3];
	float head_q[4]; //!< Turn of the headset on top.
};
#pragma pack(pop)

/*!
 * Writes everything the lighthouse driver says about the devices to a file.
 *
 * The add functions only copy into memory and may be called from the driver's
 * own threads, a thread of the recorder does the writing.
 */
class Recorder
{
public:
	~Recorder();

	/*!
	 * Start a new recording.
	 *
	 * @param max_bytes Stops by itself at this size.
	 * @return false if the file can't be created.
	 */
	bool
	start(const std::string &path, uint64_t max_bytes);

	void
	stop();

	bool
	active() const
	{
		return running.load(std::memory_order_relaxed);
	}

	std::string
	path();

	void
	add_device(int64_t arrival_ns, int dev, const RecordDevice &info);
	void
	add_pose(const PoseEvent &ev);
	void
	add_imu(const ImuEvent &ev);
	void
	add_room(int64_t arrival_ns);
	void
	add_estimate(int64_t arrival_ns, int dev, const Estimate &est);
	void
	add_mark(int64_t arrival_ns, const std::string &text);
	void
	add_base(int64_t arrival_ns, int dev, const Quat &q, const Vec3 &p);
	void
	add_shown(int64_t arrival_ns, const Quat &q, const Vec3 &p, const Quat &head);

private:
	void
	push(RecordType type, int64_t arrival_ns, int dev, const void *payload, size_t size);
	void
	run();

	std::atomic<bool> running{false};
	std::mutex mutex;
	std::condition_variable cv;
	bool stop_requested{false};
	std::vector<uint8_t> pending;
	uint64_t written{0};
	uint64_t limit{0};
	std::string file_path;
	std::FILE *file{nullptr};
	std::thread thread;
	//! Poses are thinned to around 300 a second per device, state changes always go in.
	std::array<int64_t, kMaxDevices> last_pose_ns{};
	std::array<Track, kMaxDevices> last_track{};
};

//! One entry of a recording, only the member that matches the type is filled.
struct Record
{
	RecordType type;
	int64_t arrival_ns;
	int dev;
	RecordDevice device;
	PoseEvent pose;
	ImuEvent imu;
	Estimate estimate;
	RecordBase base;
	RecordShown shown;
	std::string text;
};

/*!
 * Read a recording from start to end. A cut-off end, from a crash or a full
 * disk, is not an error.
 *
 * @return false if the file can't be read or isn't a recording.
 */
bool
read_recording(const std::string &path, const std::function<void(const Record &)> &on_record);

} // namespace xrt::auxiliary::fbt
