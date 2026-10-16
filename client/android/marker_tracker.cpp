// SPDX-License-Identifier: GPL-3.0-or-later
#include "marker_tracker.h"

#include "android/permissions.h"
#include "application.h"
#include "qinda/marker_core.h"

#include <camera/NdkCameraCaptureSession.h>
#include <camera/NdkCameraDevice.h>
#include <camera/NdkCameraManager.h>
#include <camera/NdkCameraMetadata.h>
#include <camera/NdkCaptureRequest.h>
#include <media/NdkImage.h>
#include <media/NdkImageReader.h>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <spdlog/spdlog.h>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace qinda
{
namespace
{

using steady = std::chrono::steady_clock;

constexpr const char * headset_camera_permission = "horizonos.permission.HEADSET_CAMERA";
constexpr const char * camera_permission = "android.permission.CAMERA";

// Quest passthrough cameras are 50 (left) and 51 (right); any camera with
// intrinsics will do.
constexpr const char * preferred_cameras[] = {"50", "51"};
constexpr int wanted_width = 1280;
constexpr int wanted_height = 960;
// A camera that has delivered nothing for this long is gone: Horizon OS takes
// the camera away without a word when the headset comes off or the app
// leaves the foreground, and no device callback follows.
constexpr int64_t quiet_ms = 3000;

int64_t now_ms()
{
	return std::chrono::duration_cast<std::chrono::milliseconds>(steady::now().time_since_epoch()).count();
}

std::string json_number(double v, int decimals)
{
	char buf[32];
	std::snprintf(buf, sizeof buf, "%.*f", decimals, std::isfinite(v) ? v : 0.0);
	return buf;
}

} // namespace

struct marker_tracker::impl : std::enable_shared_from_this<impl>
{
	int socket = -1;
	sockaddr_storage destination{};
	socklen_t destination_length = 0;

	std::mutex mutex;
	std::condition_variable wake;
	bool stopping = false;
	bool permitted = false;
	bool running = false; // a capture session is up
	std::atomic<int64_t> last_frame_ms = 0; // the supervisor reopens a quiet camera
	std::string error;
	std::thread supervisor;

	ACameraManager * manager = nullptr;
	ACameraDevice * device = nullptr;
	ACaptureSessionOutputContainer * outputs = nullptr;
	ACaptureSessionOutput * output = nullptr;
	ACameraOutputTarget * target = nullptr;
	ACaptureRequest * request = nullptr;
	ACameraCaptureSession * session = nullptr;
	AImageReader * reader = nullptr;
	int reader_width = 0, reader_height = 0;
	std::string camera_id;
	markers::intrinsics k;
	// The camera's pose in the head's frame (x right, y up, z backward, like
	// OpenXR's view space; Meta's samples compose it with the head pose), so
	// what it sees can be placed in the world.
	bool has_lens_pose = false;
	glm::vec3 lens_position{};
	glm::quat lens_rotation{1, 0, 0, 0};
	bool timestamps_boottime = false; // frame timestamps on CLOCK_BOOTTIME, else CLOCK_MONOTONIC

	// Only the image callback touches these.
	markers::tracker tracker;
	uint32_t sequence = 0;
	steady::time_point stats_since = steady::now();
	int frames = 0, cube_frames = 0, board_frames = 0, pen_frames = 0;
	double detect_ms = 0, smallest_px = 0;
	float decimate = 1.0f;

	ACameraDevice_StateCallbacks device_callbacks{};
	ACameraCaptureSession_stateCallbacks session_callbacks{};
	AImageReader_ImageListener image_listener{};

	void send(const std::string & message)
	{
		if (socket >= 0)
			::sendto(socket, message.data(), message.size(), MSG_DONTWAIT, (const sockaddr *)&destination,
			         destination_length);
	}

	// Logged when it changes (the camera is retried every 5 s while the
	// headset is off) and again every minute of the same complaint.
	void fail(const std::string & why)
	{
		std::lock_guard lock(mutex);
		if (why != error || ++repeats % 12 == 0)
			spdlog::warn("qinda markers: {}", why);
		if (why != error)
			repeats = 0;
		error = why;
	}
	int repeats = 0;
	std::string described_camera; // choose_camera() logs each camera once

	// Picks a camera with intrinsics and a YUV stream near 1280x960, and the
	// intrinsics scaled to that stream (Android crops the sensor's active
	// array to the stream's aspect, centred, then scales).
	bool choose_camera()
	{
		ACameraIdList * ids = nullptr;
		if (ACameraManager_getCameraIdList(manager, &ids) != ACAMERA_OK || !ids)
		{
			fail("no camera list");
			return false;
		}
		std::vector<std::string> order;
		for (const char * id: preferred_cameras)
			for (int i = 0; i < ids->numCameras; ++i)
				if (std::strcmp(ids->cameraIds[i], id) == 0)
					order.push_back(id);
		for (int i = 0; i < ids->numCameras; ++i)
			if (std::find(order.begin(), order.end(), ids->cameraIds[i]) == order.end())
				order.push_back(ids->cameraIds[i]);
		ACameraManager_deleteCameraIdList(ids);

		for (const std::string & id: order)
		{
			ACameraMetadata * chars = nullptr;
			if (ACameraManager_getCameraCharacteristics(manager, id.c_str(), &chars) != ACAMERA_OK || !chars)
				continue;
			ACameraMetadata_const_entry intrinsic{}, array{}, configs{}, distortion{}, translation{};
			const bool has_intrinsics = ACameraMetadata_getConstEntry(chars, ACAMERA_LENS_INTRINSIC_CALIBRATION, &intrinsic) == ACAMERA_OK && intrinsic.count >= 4;
			const bool has_array = ACameraMetadata_getConstEntry(chars, ACAMERA_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE, &array) == ACAMERA_OK ||
			                       ACameraMetadata_getConstEntry(chars, ACAMERA_SENSOR_INFO_ACTIVE_ARRAY_SIZE, &array) == ACAMERA_OK;
			ACameraMetadata_getConstEntry(chars, ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, &configs);
			const bool has_distortion = ACameraMetadata_getConstEntry(chars, ACAMERA_LENS_DISTORTION, &distortion) == ACAMERA_OK && distortion.count >= 5;
			const bool has_translation = ACameraMetadata_getConstEntry(chars, ACAMERA_LENS_POSE_TRANSLATION, &translation) == ACAMERA_OK && translation.count >= 3;

			// The YUV output size closest to the one wanted.
			int width = 0, height = 0;
			for (uint32_t i = 0; i + 3 < configs.count; i += 4)
			{
				const int32_t format = configs.data.i32[i], w = configs.data.i32[i + 1], h = configs.data.i32[i + 2], input = configs.data.i32[i + 3];
				if (format != AIMAGE_FORMAT_YUV_420_888 || input)
					continue;
				if (!width || std::abs(w * h - wanted_width * wanted_height) < std::abs(width * height - wanted_width * wanted_height))
					width = w, height = h;
			}
			const bool describe = described_camera != id;
			if (describe)
				spdlog::info("qinda markers: camera {}: intrinsics {}, array {}, yuv {}x{}, distortion {}, pose x {}", id,
				             has_intrinsics, has_array, width, height, has_distortion,
				             has_translation ? translation.data.f[0] : 0.0f);
			if (!has_intrinsics || !has_array || !width)
			{
				ACameraMetadata_free(chars);
				continue;
			}

			const double sensor_w = array.data.i32[2], sensor_h = array.data.i32[3];
			double sx = width / sensor_w, sy = height / sensor_h;
			const double fit = std::max(sx, sy);
			sx /= fit, sy /= fit; // crop fractions, the larger is 1
			const double crop_x = sensor_w * (1 - sx) / 2, crop_y = sensor_h * (1 - sy) / 2;
			const double s = width / (sensor_w * sx);
			k = {};
			k.width = width;
			k.height = height;
			k.fx = intrinsic.data.f[0] * s;
			k.fy = intrinsic.data.f[1] * s;
			k.cx = (intrinsic.data.f[2] - crop_x) * s;
			k.cy = (intrinsic.data.f[3] - crop_y) * s;
			if (has_distortion)
			{
				k.k1 = distortion.data.f[0];
				k.k2 = distortion.data.f[1];
				k.k3 = distortion.data.f[2];
				k.p1 = distortion.data.f[3];
				k.p2 = distortion.data.f[4];
			}
			camera_id = id;
			if (describe)
				spdlog::info("qinda markers: using camera {} at {}x{}: f {:.1f},{:.1f} c {:.1f},{:.1f} k {:.4f},{:.4f},{:.4f}", id,
				             width, height, k.fx, k.fy, k.cx, k.cy, k.k1, k.k2, k.k3);

			ACameraMetadata_const_entry rotation{}, reference{}, clock{};
			has_lens_pose = has_translation &&
			                ACameraMetadata_getConstEntry(chars, ACAMERA_LENS_POSE_ROTATION, &rotation) == ACAMERA_OK && rotation.count >= 4;
			if (has_lens_pose)
			{
				// Android stores the quaternion as x, y, z, w, and defines it as
				// the rotation from the device's (head's) frame to the camera's;
				// the inverse takes camera vectors to the head. (Applied the
				// other way, a flat tablet read about twice the camera's 6
				// degree pitch from level.)
				lens_rotation = glm::conjugate(glm::normalize(glm::quat(rotation.data.f[3], rotation.data.f[0], rotation.data.f[1], rotation.data.f[2])));
				lens_position = glm::vec3(translation.data.f[0], translation.data.f[1], translation.data.f[2]);
			}
			const int pose_reference = ACameraMetadata_getConstEntry(chars, ACAMERA_LENS_POSE_REFERENCE, &reference) == ACAMERA_OK && reference.count
			                                   ? reference.data.u8[0]
			                                   : -1;
			timestamps_boottime = ACameraMetadata_getConstEntry(chars, ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE, &clock) == ACAMERA_OK && clock.count &&
			                      clock.data.u8[0] == ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME;
			if (describe)
				spdlog::info("qinda markers: camera {} in the head: pose {}, at {:.4f},{:.4f},{:.4f} m, rotation {:.4f},{:.4f},{:.4f},{:.4f} (reference {}), timestamps on {}",
				             id, has_lens_pose, lens_position.x, lens_position.y, lens_position.z,
				             lens_rotation.w, lens_rotation.x, lens_rotation.y, lens_rotation.z, pose_reference,
				             timestamps_boottime ? "boottime" : "monotonic");
			described_camera = id;
			ACameraMetadata_free(chars);
			return true;
		}
		fail("no camera with intrinsics and a YUV stream");
		return false;
	}

	bool open_camera()
	{
		if (!manager)
			manager = ACameraManager_create();
		if (!choose_camera())
			return false;
		// One reader for the tracker's life: deleting it waits for a callback
		// in flight, which must not hold up reopening the camera.
		if (reader && (reader_width != k.width || reader_height != k.height))
			release_reader();
		if (!reader)
		{
			if (AImageReader_new(k.width, k.height, AIMAGE_FORMAT_YUV_420_888, 3, &reader) != AMEDIA_OK)
			{
				reader = nullptr;
				fail("no image reader");
				return false;
			}
			reader_width = k.width;
			reader_height = k.height;
			image_listener = {this, [](void * context, AImageReader * r) { static_cast<impl *>(context)->on_image(r); }};
			AImageReader_setImageListener(reader, &image_listener);
		}
		ANativeWindow * window = nullptr;
		AImageReader_getWindow(reader, &window);

		device_callbacks = {this,
		                    [](void * context, ACameraDevice *) {
			                    static_cast<impl *>(context)->lost("camera disconnected");
		                    },
		                    [](void * context, ACameraDevice *, int error) {
			                    static_cast<impl *>(context)->lost("camera error " + std::to_string(error));
		                    }};
		if (const auto status = ACameraManager_openCamera(manager, camera_id.c_str(), &device_callbacks, &device); status != ACAMERA_OK)
		{
			fail("cannot open camera " + camera_id + ": " + std::to_string(status));
			return false;
		}
		ACaptureSessionOutputContainer_create(&outputs);
		ACaptureSessionOutput_create(window, &output);
		ACaptureSessionOutputContainer_add(outputs, output);
		ACameraOutputTarget_create(window, &target);
		ACameraDevice_createCaptureRequest(device, TEMPLATE_PREVIEW, &request);
		ACaptureRequest_addTarget(request, target);
		// Steady 30 fps: shorter exposures blur the pen less.
		const int32_t fps_range[2] = {30, 30};
		ACaptureRequest_setEntry_i32(request, ACAMERA_CONTROL_AE_TARGET_FPS_RANGE, 2, fps_range);
		session_callbacks = {this, nullptr, nullptr, nullptr};
		if (const auto status = ACameraDevice_createCaptureSession(device, outputs, &session_callbacks, &session); status != ACAMERA_OK)
		{
			fail("cannot start a capture session: " + std::to_string(status));
			return false;
		}
		if (const auto status = ACameraCaptureSession_setRepeatingRequest(session, nullptr, 1, &request, nullptr); status != ACAMERA_OK)
		{
			fail("cannot start capturing: " + std::to_string(status));
			return false;
		}
		spdlog::info("qinda markers: capturing from camera {}", camera_id);
		last_frame_ms = now_ms();
		std::lock_guard lock(mutex);
		error.clear();
		running = true;
		return true;
	}

	void close_camera()
	{
		if (session)
		{
			ACameraCaptureSession_stopRepeating(session);
			ACameraCaptureSession_close(session);
			session = nullptr;
		}
		if (request)
			ACaptureRequest_free(request), request = nullptr;
		if (target)
			ACameraOutputTarget_free(target), target = nullptr;
		if (outputs && output)
			ACaptureSessionOutputContainer_remove(outputs, output);
		if (output)
			ACaptureSessionOutput_free(output), output = nullptr;
		if (outputs)
			ACaptureSessionOutputContainer_free(outputs), outputs = nullptr;
		if (device)
			ACameraDevice_close(device), device = nullptr;
		std::lock_guard lock(mutex);
		running = false;
	}

	// Only when the tracker ends or the stream's size changes (see open_camera).
	void release_reader()
	{
		if (!reader)
			return;
		AImageReader_setImageListener(reader, nullptr);
		AImageReader_delete(reader);
		reader = nullptr;
	}

	// The camera went away (another app took it, the headset slept): the
	// supervisor reopens it.
	void lost(const std::string & why)
	{
		fail(why);
		std::lock_guard lock(mutex);
		running = false;
		wake.notify_all();
	}

	void on_image(AImageReader * r)
	{
		AImage * image = nullptr;
		if (AImageReader_acquireLatestImage(r, &image) != AMEDIA_OK || !image)
			return;
		{
			// Between a lost camera and its reopening (or at the end), frames
			// are only drained, so the reader's queue stays free.
			std::lock_guard lock(mutex);
			if (!running || stopping)
			{
				AImage_delete(image);
				return;
			}
		}
		last_frame_ms = now_ms();
		uint8_t * luma = nullptr;
		int length = 0;
		int32_t stride = 0, width = 0, height = 0;
		AImage_getPlaneData(image, 0, &luma, &length);
		AImage_getPlaneRowStride(image, 0, &stride);
		AImage_getWidth(image, &width);
		AImage_getHeight(image, &height);
		int64_t frame_ns = 0;
		AImage_getTimestamp(image, &frame_ns);
		const auto start = steady::now();
		const markers::observation o = tracker.process(luma, width, height, stride, k);
		const double ms = std::chrono::duration<double, std::milli>(steady::now() - start).count();
		AImage_delete(image);
		if (o.strip[0] || o.strip[1])
			send_board(o, frame_ns);

		++frames;
		detect_ms += ms;
		if (o.smallest_tag_px > 0)
			smallest_px = smallest_px == 0 ? o.smallest_tag_px : std::min(smallest_px, o.smallest_tag_px);
		const bool board = o.strip[0] || o.strip[1];
		cube_frames += o.cube.has_value();
		board_frames += board;
		if (o.cube && board)
		{
			std::vector<markers::quat> rotations;
			int strips = 0;
			for (const auto & strip: o.strip)
				if (strip)
					rotations.push_back(markers::cube_in_board(*o.cube, *strip)), ++strips;
			const markers::quat q = markers::average(rotations);
			++pen_frames;
			send("{\"t\":\"pen\",\"seq\":" + std::to_string(++sequence) + ",\"q\":[" + json_number(q[0], 6) + "," +
			     json_number(q[1], 6) + "," + json_number(q[2], 6) + "," + json_number(q[3], 6) +
			     "],\"err\":" + json_number(o.cube->error_px, 2) + ",\"faces\":" + std::to_string(o.cube->tags) +
			     ",\"strips\":" + std::to_string(strips) + ",\"px\":" + json_number(o.smallest_tag_px, 0) + "}");
		}

		const double seconds = std::chrono::duration<double>(steady::now() - stats_since).count();
		if (seconds >= 2)
		{
			const double average_ms = frames ? detect_ms / frames : 0;
			// Keep up with the camera: coarser quad search when slow.
			if (average_ms > 30 && decimate < 2)
				tracker.configure(decimate += 0.5f, 3);
			else if (average_ms < 12 && decimate > 1)
				tracker.configure(decimate -= 0.5f, 3);
			std::string why;
			{
				std::lock_guard lock(mutex);
				why = error;
			}
			send("{\"t\":\"stats\",\"camera\":\"" + camera_id + "\",\"w\":" + std::to_string(k.width) +
			     ",\"h\":" + std::to_string(k.height) + ",\"fps\":" + json_number(frames / seconds, 1) +
			     ",\"ms\":" + json_number(average_ms, 1) + ",\"decimate\":" + json_number(decimate, 1) +
			     ",\"cube\":" + json_number(frames ? double(cube_frames) / frames : 0, 2) +
			     ",\"board\":" + json_number(frames ? double(board_frames) / frames : 0, 2) +
			     ",\"pen\":" + json_number(frames ? double(pen_frames) / frames : 0, 2) +
			     ",\"px\":" + json_number(smallest_px, 0) + ",\"error\":\"" + why + "\"}");
			stats_since = steady::now();
			frames = cube_frames = board_frames = pen_frames = 0;
			detect_ms = smallest_px = 0;
		}
	}

	// The strips' poses in the head's frame as it is now, for QindaXR to lay
	// the canvas on the tablet. The head may have turned since the exposure,
	// so the pose is carried from the head's place at the exposure to its
	// place now (the runtime locates the view at both times); "moved" says
	// how far it turned, for QindaXR to prefer steady sightings.
	void send_board(const markers::observation & o, int64_t frame_ns)
	{
		// Without a visible session the head's place is unknown, and the
		// runtime is not asked anything from this thread (a call could wait
		// for the session to resume, and the camera's reopening with it).
		if (!has_lens_pose || !application::is_visible())
			return;
		timespec ts{};
		clock_gettime(timestamps_boottime ? CLOCK_BOOTTIME : CLOCK_MONOTONIC, &ts);
		const int64_t age_ns = (int64_t(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec) - frame_ns;
		glm::quat motion_q(1, 0, 0, 0);
		glm::vec3 motion_p(0);
		double moved_deg = -1;
		if (age_ns >= 0 && age_ns < 500'000'000)
		{
			const XrTime now = application::now();
			const XrSpace view = application::space(xr::spaces::view);
			const XrSpace world = application::space(xr::spaces::world);
			const auto head_now = application::locate_controller(view, world, now);
			const auto head_then = application::locate_controller(view, world, now - age_ns);
			if (head_now && head_then)
			{
				const glm::quat inverse_now = glm::conjugate(head_now->second);
				motion_q = glm::normalize(inverse_now * head_then->second);
				motion_p = inverse_now * (head_then->first - head_now->first);
				const double angle = glm::degrees(double(glm::angle(motion_q)));
				moved_deg = std::min(angle, 360.0 - angle);
			}
		}
		// Android's lens rotation takes the solver's camera frame (x right, y
		// down, z forward) straight to the head's (x right, y up, z backward):
		// on the Quest 3S it is a half-turn about x with a 6 degree pitch. (A
		// further half-turn put the first sighting above and behind the head.)
		// A camera-frame point (mm) in the head's frame now (cm).
		const auto to_head = [&](const markers::vec3 & point) {
			const glm::vec3 p_camera(point[0] / 1000.0, point[1] / 1000.0, point[2] / 1000.0);
			return (motion_p + motion_q * (lens_position + lens_rotation * p_camera)) * 100.0f;
		};
		const auto json_vec = [](const glm::vec3 & v) {
			return "[" + json_number(v.x, 2) + "," + json_number(v.y, 2) + "," + json_number(v.z, 2) + "]";
		};
		std::string strips;
		for (int side = 0; side < 2; ++side)
		{
			const auto & s = o.strip[side];
			if (!s)
				continue;
			glm::mat3 m;
			for (int r = 0; r < 3; ++r)
				for (int c = 0; c < 3; ++c)
					m[c][r] = float(s->r[r * 3 + c]);
			const glm::quat q = glm::normalize(motion_q * lens_rotation * glm::quat_cast(m));
			const glm::vec3 p = to_head(s->t);
			// The strip's tag centres too (lower id first): a small, nearly
			// flat pair of tags leaves the solved rotation with a two-fold
			// ambiguity at arm's length, while the centres are solid, so
			// QindaXR lays the tablet's plane through the four of them.
			std::array<markers::vec3, 2> centres{};
			std::array<int, 2> corners{};
			const int first_id = side == 0 ? markers::left_strip_ids[0] : markers::right_strip_ids[0];
			for (const markers::model_point & mp: markers::strip_model(side))
			{
				const int i = mp.id - first_id;
				if (i < 0 || i > 1)
					continue;
				for (int axis = 0; axis < 3; ++axis)
					centres[i][axis] += mp.point[axis];
				++corners[i];
			}
			std::string tag_centres;
			for (int i = 0; i < 2; ++i)
			{
				markers::vec3 c = centres[i];
				for (int axis = 0; axis < 3; ++axis)
					c[axis] = corners[i] ? c[axis] / corners[i] : 0;
				// Into the camera frame with the strip's pose.
				markers::vec3 in_camera{};
				for (int row = 0; row < 3; ++row)
					in_camera[row] = s->r[row * 3] * c[0] + s->r[row * 3 + 1] * c[1] + s->r[row * 3 + 2] * c[2] + s->t[row];
				tag_centres += std::string(i ? "," : "") + json_vec(to_head(in_camera));
			}
			strips += std::string(strips.empty() ? "" : ",") + "{\"i\":" + std::to_string(side) +
			          ",\"q\":[" + json_number(q.w, 6) + "," + json_number(q.x, 6) + "," + json_number(q.y, 6) + "," + json_number(q.z, 6) +
			          "],\"p\":" + json_vec(p) + ",\"c\":[" + tag_centres + "],\"err\":" + json_number(s->error_px, 2) +
			          ",\"tags\":" + std::to_string(s->tags) + "}";
		}
		send("{\"t\":\"board\",\"seq\":" + std::to_string(++sequence) + ",\"age\":" + json_number(age_ns / 1e6, 0) +
		     ",\"moved\":" + json_number(moved_deg, 2) + ",\"strips\":[" + strips + "]}");
	}

	// Opens the camera once permitted and reopens it after it is lost.
	void supervise()
	{
		std::unique_lock lock(mutex);
		while (!stopping)
		{
			if (permitted && !running)
			{
				lock.unlock();
				close_camera();
				if (!open_camera())
					close_camera();
				lock.lock();
				if (!running && !stopping)
				{
					// Tell QindaXR why, then retry in a while.
					const std::string why = error;
					lock.unlock();
					send("{\"t\":\"stats\",\"camera\":\"" + camera_id + "\",\"error\":\"" + why + "\"}");
					lock.lock();
					wake.wait_for(lock, std::chrono::seconds(5), [this] { return stopping; });
					continue;
				}
			}
			// Once a second, make sure the camera is still delivering.
			wake.wait_for(lock, std::chrono::seconds(1), [this] { return stopping || (permitted && !running); });
			if (running && !stopping && now_ms() - last_frame_ms > quiet_ms)
			{
				lock.unlock();
				fail("no frames for " + std::to_string(quiet_ms / 1000) + " s, reopening the camera");
				lock.lock();
				running = false;
			}
		}
		lock.unlock();
		close_camera();
		release_reader();
		if (manager)
			ACameraManager_delete(manager), manager = nullptr;
	}
};

marker_tracker::marker_tracker(std::variant<in_addr, in6_addr> server, uint16_t port) :
        d(std::make_shared<impl>())
{
	if (auto * v4 = std::get_if<in_addr>(&server))
	{
		auto & a = reinterpret_cast<sockaddr_in &>(d->destination);
		a.sin_family = AF_INET;
		a.sin_port = htons(port);
		a.sin_addr = *v4;
		d->destination_length = sizeof(sockaddr_in);
	}
	else
	{
		auto & a = reinterpret_cast<sockaddr_in6 &>(d->destination);
		a.sin6_family = AF_INET6;
		a.sin6_port = htons(port);
		a.sin6_addr = std::get<in6_addr>(server);
		d->destination_length = sizeof(sockaddr_in6);
	}
	d->socket = ::socket(d->destination.ss_family, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	d->supervisor = std::thread([impl = d] { impl->supervise(); });

	// Both permissions, one after the other; the camera opens once granted.
	std::weak_ptr<impl> weak = d;
	auto granted = [weak](bool ok) {
		if (auto impl = weak.lock())
		{
			if (!ok)
			{
				impl->fail("camera permission denied");
				impl->send("{\"t\":\"stats\",\"error\":\"camera permission denied\"}");
				return;
			}
			std::lock_guard lock(impl->mutex);
			impl->permitted = true;
			impl->wake.notify_all();
		}
	};
	request_permission(headset_camera_permission, [granted](bool ok) {
		if (!ok)
		{
			granted(false);
			return;
		}
		request_permission(camera_permission, granted);
	});
}

marker_tracker::~marker_tracker()
{
	{
		std::lock_guard lock(d->mutex);
		d->stopping = true;
		d->wake.notify_all();
	}
	if (d->supervisor.joinable())
		d->supervisor.join();
	if (d->socket >= 0)
		::close(d->socket);
}

} // namespace qinda
