// SPDX-License-Identifier: GPL-3.0-or-later
// QindaXR: the pen's orientation on a drawing tablet from printed AprilTags
// (tag25h9) seen by one headset camera. Platform-neutral; the Android
// capture is in client/android/marker_tracker.cpp.
//
// Markers (printed by QindaXR's tools/tablet/qindaxr-print-markers):
//  - Two strips on the tablet's side borders, two tags each (ids 0 and 1 on
//    the left strip, 2 and 3 on the right; the lower id towards the tablet's
//    top). Each strip's frame is the board frame: x to the tablet's right,
//    y towards the wearer (down the canvas), z into the tablet.
//  - A paper cube on the pen's top end, tags on four sides and the top
//    (ids 10-14). Cube frame: origin at its centre, z up the pen (away from
//    the tip); side tags print upright with their bottom towards the tip.
// Only the cube's rotation relative to a strip seen in the same image is
// needed for tilt and twist, so nothing here depends on the camera's pose
// in the world, its timing or the headset's tracking; marker_tracker.cpp
// adds those to place the strips (and so the canvas) in the world.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct apriltag_detector;
struct apriltag_family;

namespace qinda::markers
{

// tag25h9: 9 cells across with a 1-cell white border; AprilTag's tag size
// (the black square) is 7 cells.
constexpr double black_fraction = 7.0 / 9.0;

constexpr double strip_tag_mm = 26.0;     // printed tag, white border included
constexpr double strip_spacing_mm = 60.0; // between a strip's tag centres
constexpr double cube_mm = 24.0;          // cube edge; each face is one tag

constexpr int left_strip_ids[2] = {0, 1};
constexpr int right_strip_ids[2] = {2, 3};
constexpr int cube_first_id = 10; // +x, +y, -x, -y sides, then the top

using vec3 = std::array<double, 3>;
using mat3 = std::array<double, 9>; // row-major
using quat = std::array<double, 4>; // w, x, y, z

struct intrinsics
{
	int width = 0;
	int height = 0;
	double fx = 0, fy = 0, cx = 0, cy = 0;
	// Android LENS_DISTORTION: radial k1-k3, tangential p1, p2.
	double k1 = 0, k2 = 0, k3 = 0, p1 = 0, p2 = 0;
};

// An object's pose in the camera frame (x right, y down, z forward).
struct pose
{
	mat3 r{};
	vec3 t{}; // mm
	double error_px = 0; // RMS reprojection error
	int tags = 0;
};

struct observation
{
	std::optional<pose> cube;
	std::optional<pose> strip[2]; // left, right
	int detections = 0;
	double smallest_tag_px = 0; // the smallest detected tag's edge, a size guide
};

class tracker
{
public:
	tracker();
	~tracker();
	tracker(const tracker &) = delete;
	tracker & operator=(const tracker &) = delete;

	// AprilTag decimation (1 = full resolution, best for small tags) and
	// worker threads.
	void configure(float decimate, int threads);

	// Finds the markers in one 8-bit luminance image.
	observation process(const uint8_t * luma, int width, int height, int stride, const intrinsics & k);

private:
	apriltag_detector * detector = nullptr;
	apriltag_family * family = nullptr;
};

// The cube's rotation in a strip's (board) frame.
quat cube_in_board(const pose & cube, const pose & strip);

// Normalized, sign-fixed (w >= 0) average of rotations that agree.
quat average(const std::vector<quat> & rotations);

// Camera points for the model, for tests: the 3D corners (mm, object frame)
// of every tag of an object, as {id, corner index, point}.
struct model_point
{
	int id;
	int corner;
	vec3 point;
};
std::vector<model_point> strip_model(int strip);
std::vector<model_point> cube_model();

// Pixel position of a camera-frame point (with the lens distortion).
std::array<double, 2> project(const intrinsics & k, const vec3 & camera_point);

// The tag's cell pattern (9x9, true = white), for tests and printing.
std::vector<bool> tag_cells(int id);

} // namespace qinda::markers
