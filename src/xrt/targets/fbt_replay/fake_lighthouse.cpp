// Copyright 2026, Eidenz
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Stands in for Valve's lighthouse driver and plays a tracker recording.
 *
 * Built into a folder laid out like SteamVR, so the whole service can run on a
 * recording without a headset:
 *
 *   HOME=<empty folder> STEAMVR_PATH=<build>/fake_steamvr STEAMVR_LH_ENABLE=1 \
 *   XRT_COMPOSITOR_NULL=1 FAKE_LIGHTHOUSE_RECORDING=session.fbt monado-service
 *
 * FAKE_LIGHTHOUSE_HIDE="4:70-80,5:75-90" hides devices for some seconds, the
 * way the real one does it: out of range at first, then no valid pose.
 * FAKE_LIGHTHOUSE_LEAN="2,-1.5" leans the world by that many degrees along x and
 * z, "2,-1.5;60:0,0" changes that after a minute. The headset is then tracked by
 * the reference station and everything else by another one.
 * FAKE_LIGHTHOUSE_SPEED=4 plays faster (sample times keep their real spacing).
 */

#include "fbt/fbt_record.hpp"

#include "openvr_driver.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace xrt::auxiliary::fbt;

namespace {

int64_t
now_ns()
{
	timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

class FakeDisplay : public vr::IVRDisplayComponent
{
public:
	void
	GetWindowBounds(int32_t *x, int32_t *y, uint32_t *w, uint32_t *h) override
	{
		*x = *y = 0;
		*w = 2000;
		*h = 1000;
	}
	bool
	IsDisplayOnDesktop() override
	{
		return false;
	}
	bool
	IsDisplayRealDisplay() override
	{
		return true;
	}
	void
	GetRecommendedRenderTargetSize(uint32_t *w, uint32_t *h) override
	{
		*w = *h = 1000;
	}
	void
	GetEyeOutputViewport(vr::EVREye eye, uint32_t *x, uint32_t *y, uint32_t *w, uint32_t *h) override
	{
		*x = eye == vr::Eye_Left ? 0 : 1000;
		*y = 0;
		*w = *h = 1000;
	}
	void
	GetProjectionRaw(vr::EVREye, float *l, float *r, float *t, float *b) override
	{
		*l = *t = -1;
		*r = *b = 1;
	}
	vr::DistortionCoordinates_t
	ComputeDistortion(vr::EVREye, float u, float v) override
	{
		return {{u, v}, {u, v}, {u, v}};
	}
	bool
	ComputeInverseDistortion(vr::HmdVector2_t *, vr::EVREye, uint32_t, float, float) override
	{
		return false;
	}
};

class FakeDevice : public vr::ITrackedDeviceServerDriver
{
public:
	Kind kind;
	std::string serial;
	uint32_t index{vr::k_unTrackedDeviceIndexInvalid};
	std::atomic<bool> active{false};
	vr::IOBufferHandle_t samples{vr::k_ulInvalidIOBufferHandle};
	FakeDisplay display;
	//! Where the device's origin is, seen from its sensor.
	vr::HmdQuaternion_t local_q{1, 0, 0, 0};
	double local_p[3]{0, 0, 0};

	vr::EVRInitError
	Activate(uint32_t id) override
	{
		index = id;
		auto *props = vr::VRProperties();
		const vr::PropertyContainerHandle_t c = props->TrackedDeviceToPropertyContainer(id);
		props->SetStringProperty(c, vr::Prop_ManufacturerName_String, "Fake");
		if (kind == Kind::HMD) {
			props->SetStringProperty(c, vr::Prop_ModelNumber_String, "Fake HMD");
			props->SetFloatProperty(c, vr::Prop_DisplayFrequency_Float, 90.f);
			props->SetFloatProperty(c, vr::Prop_SecondsFromVsyncToPhotons_Float, 0.01f);
		} else if (kind == Kind::TRACKER) {
			props->SetStringProperty(c, vr::Prop_ModelNumber_String, "Tundra Tracker");
			props->SetStringProperty(c, vr::Prop_InputProfilePath_String,
			                         "{tundra}/input/tundra_tracker_profile.json");
			props->SetInt32Property(c, vr::Prop_ControllerRoleHint_Int32, vr::TrackedControllerRole_OptOut);
		} else {
			props->SetStringProperty(c, vr::Prop_ModelNumber_String, "Fake Knuckles");
			props->SetStringProperty(c, vr::Prop_InputProfilePath_String,
			                         "{indexcontroller}/input/index_controller_profile.json");
			props->SetInt32Property(c, vr::Prop_ControllerRoleHint_Int32, vr::TrackedControllerRole_Invalid);
		}

		// The same calls Valve's driver makes.
		auto *io = vr::VRIOBuffer();
		const std::string path = "/devices/lighthouse/" + serial + "/imu";
		const vr::EIOBufferError err =
		    io->Open(path.c_str(), vr::EIOBufferMode(vr::IOBufferMode_Create | vr::IOBufferMode_Write),
		             sizeof(vr::ImuSample_t), 512, &samples);
		if (err == vr::IOBuffer_Success && samples != vr::k_ulInvalidIOBufferHandle) {
			const vr::PropertyContainerHandle_t sc = io->PropertyContainer(samples);
			props->SetVec3Property(sc, vr::Prop_ImuFactoryGyroBias_Vector3, {0.01f, 0.02f, 0.03f});
		}
		active = true;
		return vr::VRInitError_None;
	}
	void
	Deactivate() override
	{
		active = false;
	}
	void
	EnterStandby() override
	{}
	void *
	GetComponent(const char *name) override
	{
		if (kind == Kind::HMD && std::strcmp(name, vr::IVRDisplayComponent_Version) == 0) {
			return static_cast<vr::IVRDisplayComponent *>(&display);
		}
		return nullptr;
	}
	void
	DebugRequest(const char *, char *out, uint32_t size) override
	{
		if (size > 0) {
			out[0] = 0;
		}
	}
	vr::DriverPose_t
	GetPose() override
	{
		return {};
	}
};

struct Hide
{
	int dev;
	double from;
	double to;
};

//! From some time on, how far the world leans.
struct Lean
{
	double from;
	double x;
	double z;
};

class FakeProvider : public vr::IServerTrackedDeviceProvider
{
public:
	vr::EVRInitError
	Init(vr::IVRDriverContext *context) override
	{
		VR_INIT_SERVER_DRIVER_CONTEXT(context);
		const char *path = std::getenv("FAKE_LIGHTHOUSE_RECORDING");
		if (path == nullptr || !read_recording(path, [this](const Record &r) {
			    if (r.type == RecordType::DEVICE && devices.count(r.dev) == 0) {
				    auto d = std::make_unique<FakeDevice>();
				    d->kind = Kind(r.device.kind);
				    d->serial = r.device.serial;
				    if (d->kind == Kind::TRACKER) {
					    // Something that would show if it got lost on the way.
					    d->local_q = {0.9238795, 0, 0.3826834, 0};
					    d->local_p[1] = 0.02;
					    d->local_p[2] = -0.03;
				    }
				    devices[r.dev] = std::move(d);
			    } else if (r.type == RecordType::POSE) {
				    events.push_back({r.arrival_ns, r.dev, true, poses.size()});
				    poses.push_back(r.pose);
			    } else if (r.type == RecordType::IMU) {
				    events.push_back({r.arrival_ns, r.dev, false, imus.size()});
				    imus.push_back(r.imu);
			    }
		    }) || events.empty()) {
			std::fprintf(stderr, "fake lighthouse: FAKE_LIGHTHOUSE_RECORDING is not a recording\n");
			return vr::VRInitError_Driver_Failed;
		}
		if (const char *h = std::getenv("FAKE_LIGHTHOUSE_HIDE")) {
			Hide one = {};
			int used = 0;
			while (std::sscanf(h, "%d:%lf-%lf%n", &one.dev, &one.from, &one.to, &used) == 3) {
				hides.push_back(one);
				h += used;
				if (*h != ',') {
					break;
				}
				h++;
			}
		}
		if (const char *s = std::getenv("FAKE_LIGHTHOUSE_SPEED")) {
			speed = std::max(0.1, std::atof(s));
		}
		if (const char *l = std::getenv("FAKE_LIGHTHOUSE_LEAN")) {
			std::string all = l;
			for (size_t at = 0; at <= all.size();) {
				const size_t end = std::min(all.find(';', at), all.size());
				const std::string one = all.substr(at, end - at);
				Lean lean = {};
				if (std::sscanf(one.c_str(), "%lf:%lf,%lf", &lean.from, &lean.x, &lean.z) == 3) {
					leans.push_back(lean);
				} else if (std::sscanf(one.c_str(), "%lf,%lf", &lean.x, &lean.z) == 2) {
					lean.from = 0;
					leans.push_back(lean);
				}
				at = end + 1;
			}
		}
		for (auto &[dev, d] : devices) {
			if (d->kind == Kind::HMD) {
				add(*d);
			}
		}
		for (auto &[dev, d] : devices) {
			if (d->kind != Kind::HMD) {
				add(*d);
			}
		}
		running = true;
		thread = std::thread([this] { play(); });
		return vr::VRInitError_None;
	}
	void
	Cleanup() override
	{
		running = false;
		if (thread.joinable()) {
			thread.join();
		}
		VR_CLEANUP_SERVER_DRIVER_CONTEXT();
	}
	const char *const *
	GetInterfaceVersions() override
	{
		return vr::k_InterfaceVersions;
	}
	void
	RunFrame() override
	{
		vr::VREvent_t ev;
		while (vr::VRServerDriverHost()->PollNextEvent(&ev, sizeof(ev))) {
		}
	}
	bool
	ShouldBlockStandbyMode() override
	{
		return false;
	}
	void
	EnterStandby() override
	{}
	void
	LeaveStandby() override
	{}

private:
	struct Event
	{
		int64_t at;
		int dev;
		bool pose;
		size_t index;
	};

	static void
	add(FakeDevice &d)
	{
		const vr::ETrackedDeviceClass c = d.kind == Kind::HMD       ? vr::TrackedDeviceClass_HMD
		                                  : d.kind == Kind::TRACKER ? vr::TrackedDeviceClass_GenericTracker
		                                                            : vr::TrackedDeviceClass_Controller;
		vr::VRServerDriverHost()->TrackedDeviceAdded(d.serial.c_str(), c, &d);
	}

	void
	play()
	{
		std::this_thread::sleep_for(std::chrono::seconds(1));
		const int64_t t0 = events.front().at;
		const int64_t start = now_ns();
		// Whoever compares the outcome needs to know when it began.
		if (const char *f = std::getenv("FAKE_LIGHTHOUSE_START_FILE")) {
			if (std::FILE *out = std::fopen(f, "w")) {
				std::fprintf(out, "%lld %lld\n", (long long)start, (long long)t0);
				std::fclose(out);
			}
		}
		std::fprintf(stderr, "fake lighthouse: playing %zu events\n", events.size());

		std::map<int, vr::DriverPose_t> frozen;
		for (const Event &e : events) {
			if (!running) {
				return;
			}
			const int64_t due = start + int64_t(double(e.at - t0) / speed);
			const int64_t wait = due - now_ns();
			if (wait > 200000) {
				std::this_thread::sleep_for(std::chrono::nanoseconds(wait));
			}
			const auto it = devices.find(e.dev);
			if (it == devices.end() || !it->second->active) {
				continue;
			}
			FakeDevice &d = *it->second;
			const double t = double(e.at - t0) * 1e-9;

			if (!e.pose) {
				const ImuEvent &s = imus[e.index];
				if (d.samples != 0 && vr::VRIOBuffer()->HasReaders(d.samples)) {
					vr::ImuSample_t out = {};
					out.fSampleTime = s.sample_time;
					for (int i = 0; i < 3; i++) {
						out.vAccel.v[i] = s.acc[i];
						out.vGyro.v[i] = s.gyr[i];
					}
					out.unOffScaleFlags = s.off_scale;
					vr::VRIOBuffer()->Write(d.samples, &out, sizeof(out));
				}
				continue;
			}

			const PoseEvent &s = poses[e.index];
			vr::DriverPose_t p = {};
			p.poseTimeOffset = double(s.t_ns - s.arrival_ns) * 1e-9;
			p.qWorldFromDriverRotation = {1, 0, 0, 0};
			p.qDriverFromHeadRotation = d.local_q;
			std::copy(d.local_p, d.local_p + 3, p.vecDriverFromHeadTranslation);
			p.qRotation = {s.q.w(), s.q.x(), s.q.y(), s.q.z()};
			for (int i = 0; i < 3; i++) {
				p.vecPosition[i] = s.p[i];
				p.vecVelocity[i] = s.v[i];
			}
			if (!leans.empty()) {
				Lean lean = {};
				for (const Lean &l : leans) {
					lean = t >= l.from ? l : lean;
				}
				if (lean.x != logged.x || lean.z != logged.z) {
					logged = lean;
					char text[100];
					std::snprintf(text, sizeof(text),
					              "lighthouse: Setting universe tilt: %.2f %.2f\n", lean.x, lean.z);
					vr::VRDriverLog()->Log(text);
				}
				const double deg = M_PI / 180;
				const Quat guess = Quat::FromTwoVectors(
				    Vec3::UnitY(),
				    Vec3(std::tan(lean.x * deg), 1, std::tan(lean.z * deg)).normalized());
				const bool other = d.kind != Kind::HMD;
				const Quat hangs = quat_exp(other ? Vec3(0.5, 1.2, 0.1) : Vec3(0.6, 0.1, 0));
				const Vec3 at = other ? Vec3(3.4, 0.1, -2.7) : Vec3::Zero();
				const Quat world = guess * hangs;
				const Vec3 world_p = guess * at;
				const Quat raw = hangs.conjugate() * s.q;
				const Vec3 raw_p = hangs.conjugate() * (s.p - at);
				const Vec3 raw_v = hangs.conjugate() * s.v;
				p.qWorldFromDriverRotation = {world.w(), world.x(), world.y(), world.z()};
				p.qRotation = {raw.w(), raw.x(), raw.y(), raw.z()};
				for (int i = 0; i < 3; i++) {
					p.vecWorldFromDriverTranslation[i] = world_p[i];
					p.vecPosition[i] = raw_p[i];
					p.vecVelocity[i] = raw_v[i];
				}
			}
			const Vec3 w = s.q.conjugate() * s.w; // The driver reports it in the device's own axes.
			for (int i = 0; i < 3; i++) {
				p.vecAngularVelocity[i] = w[i];
			}
			p.poseIsValid = s.track >= Track::DEGRADED;
			p.deviceIsConnected = s.track != Track::OFF;
			p.result = vr::ETrackingResult(s.result);

			bool hidden = false;
			for (const Hide &h : hides) {
				if (h.dev == e.dev && t >= h.from && t < h.to) {
					hidden = true;
					if (frozen.count(e.dev) == 0) {
						frozen[e.dev] = p;
					}
					const vr::DriverPose_t &f = frozen[e.dev];
					std::copy(f.vecPosition, f.vecPosition + 3, p.vecPosition);
					std::fill(p.vecVelocity, p.vecVelocity + 3, 0.0);
					p.result = vr::TrackingResult_Running_OutOfRange;
					p.poseIsValid = t < h.from + 1;
				}
			}
			if (!hidden) {
				frozen.erase(e.dev);
			}
			vr::VRServerDriverHost()->TrackedDevicePoseUpdated(d.index, p, sizeof(p));
		}
		std::fprintf(stderr, "fake lighthouse: end of the recording\n");
	}

	std::map<int, std::unique_ptr<FakeDevice>> devices;
	std::vector<Event> events;
	std::vector<PoseEvent> poses;
	std::vector<ImuEvent> imus;
	std::vector<Hide> hides;
	std::vector<Lean> leans;
	Lean logged{};
	double speed{1};
	std::atomic<bool> running{false};
	std::thread thread;
};

FakeProvider provider;

} // namespace

extern "C" __attribute__((visibility("default"))) void *
HmdDriverFactory(const char *name, int *out_error)
{
	if (std::strcmp(name, vr::IServerTrackedDeviceProvider_Version) == 0) {
		return static_cast<vr::IServerTrackedDeviceProvider *>(&provider);
	}
	if (out_error != nullptr) {
		*out_error = vr::VRInitError_Init_InterfaceNotFound;
	}
	return nullptr;
}
