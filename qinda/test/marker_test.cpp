// SPDX-License-Identifier: GPL-3.0-or-later
// Desktop test of client/qinda/marker_core: renders camera images of the
// printed markers (a strip on a tablet and the pen cube) at known poses,
// runs the tracker and compares the cube's rotation in the board frame.
// Build and run: qinda/test/run (exit status = failures).
#include "../../client/qinda/marker_core.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <random>
#include <string>
#include <vector>

using namespace qinda::markers;

namespace
{

vec3 add(vec3 a, vec3 b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
vec3 sub(vec3 a, vec3 b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
vec3 scale(vec3 a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
double dot(vec3 a, vec3 b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
vec3 cross(vec3 a, vec3 b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
vec3 unit(vec3 a) { return scale(a, 1 / std::sqrt(dot(a, a))); }
vec3 rotate(const mat3 & m, vec3 v)
{
	return {m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]};
}
mat3 mul(const mat3 & a, const mat3 & b)
{
	mat3 r{};
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
			r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
	return r;
}
mat3 columns(vec3 x, vec3 y, vec3 z) { return {x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]}; }
mat3 axis_angle(vec3 a, double angle)
{
	a = unit(a);
	const double c = std::cos(angle), s = std::sin(angle), v = 1 - c;
	return {c + a[0] * a[0] * v, a[0] * a[1] * v - a[2] * s, a[0] * a[2] * v + a[1] * s,
	        a[1] * a[0] * v + a[2] * s, c + a[1] * a[1] * v, a[1] * a[2] * v - a[0] * s,
	        a[2] * a[0] * v - a[1] * s, a[2] * a[1] * v + a[0] * s, c + a[2] * a[2] * v};
}
mat3 quat_matrix(quat q)
{
	const double w = q[0], x = q[1], y = q[2], z = q[3];
	return {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
	        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
	        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
}
double angle_between(const mat3 & a, const mat3 & b)
{
	// angle of a^T b
	double trace = 0;
	for (int i = 0; i < 3; ++i)
		for (int k = 0; k < 3; ++k)
			trace += a[k * 3 + i] * b[k * 3 + i];
	return std::acos(std::clamp((trace - 1) / 2, -1.0, 1.0)) * 180 / M_PI;
}

// A printed square: its full face (tag with white border), with the tag's
// cell pattern.
struct face
{
	int id = -1; // -1: plain white paper
	vec3 centre;
	vec3 x, y; // unit, along the printed x (right) and y (down)
	double size; // mm, full printed square (or paper width/height)
	double height = 0; // paper only: size along y
};

struct scene
{
	std::vector<face> faces;
};

// The board (left strip) and a pen whose cube sits 130 mm up the pen from a
// tip at `tip` (board mm), tilted towards board +x by `tiltRight` and towards
// the wearer by `tiltNear` (degrees), turned by `twist` about its axis.
struct setup
{
	mat3 board_r; // board frame in camera
	vec3 board_t;
	mat3 cube_in_board;
	scene s;
};

setup make_setup(double boardTilt, vec3 boardOrigin, vec3 tip, double tiltRight, double tiltNear, double twist)
{
	setup su;
	const double a = boardTilt * M_PI / 180;
	// Board: x right, y towards the camera and down the image, z into the table.
	su.board_r = columns({1, 0, 0}, {0, std::cos(a), -std::sin(a)}, {0, std::sin(a), std::cos(a)});
	su.board_t = boardOrigin;
	// Pen direction (tip to top) in board coordinates: up out of the tablet is -z.
	const vec3 d = unit({std::tan(tiltRight * M_PI / 180), std::tan(tiltNear * M_PI / 180), -1});
	// Upright cube: z up the pen = -z board, x = board x.
	const mat3 upright = columns({1, 0, 0}, {0, -1, 0}, {0, 0, -1});
	const vec3 up{0, 0, -1};
	const vec3 axis = cross(up, d);
	const double s = std::sqrt(dot(axis, axis));
	const mat3 tilt = s < 1e-9 ? mat3{1, 0, 0, 0, 1, 0, 0, 0, 1} : axis_angle(axis, std::atan2(s, dot(up, d)));
	su.cube_in_board = mul(mul(tilt, upright), axis_angle({0, 0, 1}, -twist * M_PI / 180));
	const vec3 cube_centre_board = add(tip, scale(d, 130));

	auto to_camera = [&](vec3 p) { return add(rotate(su.board_r, p), su.board_t); };
	// Strip: white paper (a hair behind its tags) with two tags.
	su.s.faces.push_back({-1, to_camera({0, 0, 0.05}), rotate(su.board_r, {1, 0, 0}), rotate(su.board_r, {0, 1, 0}), 30, 92});
	for (int k = 0; k < 2; ++k)
	{
		const double y = (k == 0 ? -1 : 1) * strip_spacing_mm / 2;
		su.s.faces.push_back({left_strip_ids[k], to_camera({0, y, 0}), rotate(su.board_r, {1, 0, 0}), rotate(su.board_r, {0, 1, 0}), strip_tag_mm});
	}
	// Cube faces: the model's tag frames.
	const mat3 cube_r = mul(su.board_r, su.cube_in_board);
	const vec3 cube_t = to_camera(cube_centre_board);
	const auto model = cube_model();
	for (int id = cube_first_id; id < cube_first_id + 5; ++id)
	{
		vec3 c{0, 0, 0}, p0{}, p1{}, p3{};
		for (const auto & m : model)
		{
			if (m.id != id)
				continue;
			c = add(c, scale(m.point, 0.25));
			if (m.corner == 0) p0 = m.point;
			if (m.corner == 1) p1 = m.point;
			if (m.corner == 3) p3 = m.point;
		}
		// corner 0 (-1, +1) to corner 1 (+1, +1) runs along +x; corner 3
		// (-1, -1) to corner 0 runs along +y.
		const vec3 x = unit(sub(p1, p0)), y = unit(sub(p0, p3));
		su.s.faces.push_back({id, add(rotate(cube_r, c), cube_t), rotate(cube_r, x), rotate(cube_r, y), cube_mm});
	}
	return su;
}

std::vector<uint8_t> render(const scene & s, const intrinsics & k, double noise)
{
	std::vector<uint8_t> image(k.width * k.height);
	std::mt19937 rng(7);
	std::normal_distribution<double> gauss(0, noise);
	std::vector<std::vector<bool>> cells(64);
	for (const auto & f : s.faces)
		if (f.id >= 0 && cells[f.id].empty())
			cells[f.id] = tag_cells(f.id);
	const int ss = 3; // supersampling
	for (int v = 0; v < k.height; ++v)
	{
		for (int u = 0; u < k.width; ++u)
		{
			double sum = 0;
			for (int sy = 0; sy < ss; ++sy)
			{
				for (int sx = 0; sx < ss; ++sx)
				{
					// Distorted pixel -> ideal ray (invert the model by
					// iteration).
					const double xd = (u + (sx + 0.5) / ss - 0.5 - k.cx) / k.fx;
					const double yd = (v + (sy + 0.5) / ss - 0.5 - k.cy) / k.fy;
					double x = xd, y = yd;
					for (int it = 0; it < 10; ++it)
					{
						const double r2 = x * x + y * y;
						const double radial = 1 + r2 * (k.k1 + r2 * (k.k2 + r2 * k.k3));
						x = (xd - (2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x))) / radial;
						y = (yd - (2 * k.p2 * x * y + k.p1 * (r2 + 2 * y * y))) / radial;
					}
					const vec3 ray = unit({x, y, 1});
					double best = 1e18, value = 110; // desk grey
					for (const auto & f : s.faces)
					{
						const vec3 n = cross(f.x, f.y);
						const double denom = dot(n, ray);
						if (std::abs(denom) < 1e-9)
							continue;
						const double t = dot(n, f.centre) / denom;
						if (t <= 0 || t >= best)
							continue;
						const vec3 p = sub(scale(ray, t), f.centre);
						const double a = dot(p, f.x), b = dot(p, f.y);
						const double w = f.size / 2, h = (f.height > 0 ? f.height : f.size) / 2;
						if (std::abs(a) > w || std::abs(b) > h)
							continue;
						best = t;
						if (f.id < 0)
						{
							value = 225;
							continue;
						}
						const int cx = std::min(8, int((a + w) / f.size * 9));
						const int cy = std::min(8, int((b + h) / f.size * 9));
						value = cells[f.id][cy * 9 + cx] ? 225 : 30;
					}
					sum += value;
				}
			}
			image[v * k.width + u] = uint8_t(std::clamp(sum / (ss * ss) + gauss(rng), 0.0, 255.0));
		}
	}
	return image;
}

int failures = 0;

void check(bool ok, const std::string & what)
{
	std::printf("%s %s\n", ok ? "PASS" : "FAIL", what.c_str());
	if (!ok)
		++failures;
}

void run_case(const char * name, const intrinsics & k, double boardTilt, vec3 boardOrigin, vec3 tip, double tiltRight,
              double tiltNear, double twist, double tolerance)
{
	setup su = make_setup(boardTilt, boardOrigin, tip, tiltRight, tiltNear, twist);
	const auto image = render(su.s, k, 2.0);
	if (const char * dump = std::getenv("MARKER_TEST_DUMP"))
	{
		// PGM for a look.
		const std::string path = std::string(dump) + "/" + name + ".pgm";
		if (FILE * f = std::fopen(path.c_str(), "wb"))
		{
			std::fprintf(f, "P5\n%d %d\n255\n", k.width, k.height);
			std::fwrite(image.data(), 1, image.size(), f);
			std::fclose(f);
		}
	}
	tracker t;
	const observation o = t.process(image.data(), k.width, k.height, k.width, k);
	char line[256];
	std::snprintf(line, sizeof line, "%s: %d tags, smallest %.0f px, cube %s (%d faces, %.2f px), strip %s (%.2f px)", name,
	              o.detections, o.smallest_tag_px, o.cube ? "seen" : "missed", o.cube ? o.cube->tags : 0,
	              o.cube ? o.cube->error_px : 0.0, o.strip[0] ? "seen" : "missed",
	              o.strip[0] ? o.strip[0]->error_px : 0.0);
	std::printf("     %s\n", line);
	if (!o.cube || !o.strip[0])
	{
		check(false, std::string(name) + ": markers found");
		return;
	}
	// Board pose against the truth.
	check(angle_between(o.strip[0]->r, su.board_r) < tolerance,
	      std::string(name) + ": board orientation, " + std::to_string(angle_between(o.strip[0]->r, su.board_r)) + "°");
	const mat3 measured = quat_matrix(cube_in_board(*o.cube, *o.strip[0]));
	const double error = angle_between(measured, su.cube_in_board);
	check(error < tolerance, std::string(name) + ": pen orientation on the tablet within " + std::to_string(tolerance) +
	                             "°, " + std::to_string(error) + "°");
	// Tilt as QindaXR computes it: the pen's top in board coordinates.
	const vec3 top = rotate(measured, {0, 0, 1});
	const double tx = std::atan2(top[0], -top[2]) * 180 / M_PI;
	const double ty = std::atan2(top[1], -top[2]) * 180 / M_PI;
	const double ex = std::atan2(std::tan(tiltRight * M_PI / 180), 1) * 180 / M_PI;
	const double ey = std::atan2(std::tan(tiltNear * M_PI / 180), 1) * 180 / M_PI;
	check(std::abs(tx - ex) < tolerance && std::abs(ty - ey) < tolerance,
	      std::string(name) + ": tilt " + std::to_string(tx) + "°, " + std::to_string(ty) + "°");
}

} // namespace

int main()
{
	intrinsics k;
	k.width = 1280;
	k.height = 960;
	k.fx = k.fy = 620;
	k.cx = 640;
	k.cy = 480;
	// A tablet 42 cm ahead, seen 50° from straight down; the tip 8 cm right
	// of the strip.
	run_case("upright", k, 50, {-60, 40, 420}, {90, 10, 0}, 0, 0, 0, 1.0);
	run_case("tilted", k, 50, {-60, 40, 420}, {90, 10, 0}, 25, 15, 30, 1.0);
	run_case("left-and-away", k, 50, {-60, 40, 420}, {90, 30, 0}, -20, -10, -60, 1.0);
	run_case("steep", k, 50, {-60, 40, 420}, {120, 0, 0}, 40, 30, 120, 1.5);
	intrinsics d = k;
	d.k1 = -0.08;
	d.k2 = 0.01;
	run_case("distorted", d, 50, {-60, 40, 420}, {90, 10, 0}, 25, 15, 30, 1.0);
	run_case("farther", k, 45, {-70, 60, 520}, {90, 10, 0}, 15, 20, 45, 1.5);
	std::printf("failures %d\n", failures);
	return failures;
}
