// SPDX-License-Identifier: GPL-3.0-or-later
#include "marker_core.h"

extern "C" {
#include "apriltag.h"
#include "tag25h9.h"
}

#include <algorithm>
#include <cmath>

namespace qinda::markers
{
namespace
{

// AprilTag reports a tag's corners at these tag coordinates (apriltag.c):
// corner i at (tcx[i], tcy[i]) * half the tag size, x right and y down as
// the tag is printed, z into the tag.
constexpr int tcx[4] = {-1, 1, 1, -1};
constexpr int tcy[4] = {1, 1, -1, -1};

// ---- small linear algebra ---------------------------------------------------

vec3 add(const vec3 & a, const vec3 & b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

vec3 sub(const vec3 & a, const vec3 & b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

vec3 scale(const vec3 & a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}

double dot(const vec3 & a, const vec3 & b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

vec3 cross(const vec3 & a, const vec3 & b)
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

vec3 normalized(const vec3 & a)
{
	const double n = std::sqrt(dot(a, a));
	return n > 0 ? scale(a, 1 / n) : a;
}

vec3 mul(const mat3 & m, const vec3 & v)
{
	return {m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
	        m[6] * v[0] + m[7] * v[1] + m[8] * v[2]};
}

mat3 mul(const mat3 & a, const mat3 & b)
{
	mat3 r{};
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
			r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
	return r;
}

mat3 transposed(const mat3 & m)
{
	return {m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]};
}

// The rotation with these columns.
mat3 from_columns(const vec3 & x, const vec3 & y, const vec3 & z)
{
	return {x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]};
}

// Nearest rotation (Gram-Schmidt on the first two columns).
mat3 orthonormalized(const mat3 & m)
{
	const vec3 x = normalized({m[0], m[3], m[6]});
	vec3 y = {m[1], m[4], m[7]};
	y = normalized(sub(y, scale(x, dot(x, y))));
	return from_columns(x, y, cross(x, y));
}

// exp of a rotation vector (Rodrigues).
mat3 exp_so3(const vec3 & w)
{
	const double theta = std::sqrt(dot(w, w));
	if (theta < 1e-12)
		return {1, 0, 0, 0, 1, 0, 0, 0, 1};
	const vec3 a = scale(w, 1 / theta);
	const double c = std::cos(theta), s = std::sin(theta), v = 1 - c;
	return {c + a[0] * a[0] * v,        a[0] * a[1] * v - a[2] * s, a[0] * a[2] * v + a[1] * s,
	        a[1] * a[0] * v + a[2] * s, c + a[1] * a[1] * v,        a[1] * a[2] * v - a[0] * s,
	        a[2] * a[0] * v - a[1] * s, a[2] * a[1] * v + a[0] * s, c + a[2] * a[2] * v};
}

// Solves A x = b for a small dense system (Gaussian elimination, partial
// pivoting). A is n x n row-major. Returns false when singular.
bool solve(std::vector<double> a, std::vector<double> b, int n, std::vector<double> & x)
{
	for (int c = 0; c < n; ++c)
	{
		int pivot = c;
		for (int r = c + 1; r < n; ++r)
			if (std::abs(a[r * n + c]) > std::abs(a[pivot * n + c]))
				pivot = r;
		if (std::abs(a[pivot * n + c]) < 1e-14)
			return false;
		if (pivot != c)
		{
			for (int k = 0; k < n; ++k)
				std::swap(a[c * n + k], a[pivot * n + k]);
			std::swap(b[c], b[pivot]);
		}
		for (int r = c + 1; r < n; ++r)
		{
			const double f = a[r * n + c] / a[c * n + c];
			for (int k = c; k < n; ++k)
				a[r * n + k] -= f * a[c * n + k];
			b[r] -= f * b[c];
		}
	}
	x.assign(n, 0);
	for (int r = n - 1; r >= 0; --r)
	{
		double s = b[r];
		for (int k = r + 1; k < n; ++k)
			s -= a[r * n + k] * x[k];
		x[r] = s / a[r * n + r];
	}
	return true;
}

quat to_quat(const mat3 & m)
{
	const double trace = m[0] + m[4] + m[8];
	quat q;
	if (trace > 0)
	{
		const double s = std::sqrt(trace + 1) * 2;
		q = {0.25 * s, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s};
	}
	else if (m[0] > m[4] && m[0] > m[8])
	{
		const double s = std::sqrt(1 + m[0] - m[4] - m[8]) * 2;
		q = {(m[7] - m[5]) / s, 0.25 * s, (m[1] + m[3]) / s, (m[2] + m[6]) / s};
	}
	else if (m[4] > m[8])
	{
		const double s = std::sqrt(1 + m[4] - m[0] - m[8]) * 2;
		q = {(m[2] - m[6]) / s, (m[1] + m[3]) / s, 0.25 * s, (m[5] + m[7]) / s};
	}
	else
	{
		const double s = std::sqrt(1 + m[8] - m[0] - m[4]) * 2;
		q = {(m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, 0.25 * s};
	}
	if (q[0] < 0)
		q = {-q[0], -q[1], -q[2], -q[3]};
	return q;
}

// ---- the printed markers ------------------------------------------------------

// A tag's frame in its object's frame: object point = r * tag point + c.
struct placement
{
	int id;
	mat3 r;
	vec3 c;
	double half; // half the black square, mm
};

std::vector<placement> strip_tags(int strip)
{
	const double half = strip_tag_mm * black_fraction / 2;
	const int * ids = strip == 0 ? left_strip_ids : right_strip_ids;
	const mat3 identity{1, 0, 0, 0, 1, 0, 0, 0, 1};
	return {{ids[0], identity, {0, -strip_spacing_mm / 2, 0}, half},
	        {ids[1], identity, {0, strip_spacing_mm / 2, 0}, half}};
}

std::vector<placement> cube_tags()
{
	const double half = cube_mm * black_fraction / 2;
	const double e = cube_mm / 2;
	std::vector<placement> tags;
	for (int k = 0; k < 4; ++k)
	{
		const double a = k * M_PI / 2;
		const double c = std::round(std::cos(a)), s = std::round(std::sin(a));
		// Outward normal n; the tag's x along the side, its y down to the
		// tip, its z into the cube.
		const vec3 x{-s, c, 0}, y{0, 0, -1}, z{-c, -s, 0};
		tags.push_back({cube_first_id + k, from_columns(x, y, z), {c * e, s * e, 0}, half});
	}
	tags.push_back({cube_first_id + 4, from_columns({1, 0, 0}, {0, -1, 0}, {0, 0, -1}), {0, 0, e}, half});
	return tags;
}

vec3 corner(const placement & p, int i)
{
	return add(mul(p.r, vec3{p.half * tcx[i], p.half * tcy[i], 0}), p.c);
}

// ---- camera model --------------------------------------------------------------

// Normalized, undistorted coordinates of a pixel.
std::array<double, 2> undistort(const intrinsics & k, double u, double v)
{
	const double xd = (u - k.cx) / k.fx, yd = (v - k.cy) / k.fy;
	if (k.k1 == 0 && k.k2 == 0 && k.k3 == 0 && k.p1 == 0 && k.p2 == 0)
		return {xd, yd};
	double x = xd, y = yd;
	for (int it = 0; it < 12; ++it)
	{
		const double r2 = x * x + y * y;
		const double radial = 1 + r2 * (k.k1 + r2 * (k.k2 + r2 * k.k3));
		const double dx = 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x);
		const double dy = 2 * k.p2 * x * y + k.p1 * (r2 + 2 * y * y);
		x = (xd - dx) / radial;
		y = (yd - dy) / radial;
	}
	return {x, y};
}

struct correspondence
{
	vec3 model;                 // object frame, mm
	std::array<double, 2> seen; // normalized, undistorted
};

// Pose of a plane (z = 0 in `tag` coordinates) from 4 corners: homography,
// then [r1 r2 t].
std::optional<pose> pose_from_square(const std::array<correspondence, 4> & c)
{
	// h33 = 1: 8 equations.
	std::vector<double> a(64, 0), b(8, 0), h;
	for (int i = 0; i < 4; ++i)
	{
		const double X = c[i].model[0], Y = c[i].model[1];
		const double x = c[i].seen[0], y = c[i].seen[1];
		double * r0 = &a[(2 * i) * 8];
		double * r1 = &a[(2 * i + 1) * 8];
		r0[0] = X, r0[1] = Y, r0[2] = 1, r0[6] = -x * X, r0[7] = -x * Y;
		r1[3] = X, r1[4] = Y, r1[5] = 1, r1[6] = -y * X, r1[7] = -y * Y;
		b[2 * i] = x;
		b[2 * i + 1] = y;
	}
	if (!solve(a, b, 8, h))
		return std::nullopt;
	vec3 h1{h[0], h[3], h[6]}, h2{h[1], h[4], h[7]}, h3{h[2], h[5], 1};
	double lambda = 1 / std::sqrt(dot(h1, h1));
	if (h3[2] * lambda < 0)
		lambda = -lambda; // in front of the camera
	const vec3 r1 = scale(h1, lambda), r2 = scale(h2, lambda);
	pose p;
	p.r = orthonormalized(from_columns(r1, r2, cross(r1, r2)));
	p.t = scale(h3, lambda);
	return p;
}

// Gauss-Newton on the reprojection error of all correspondences, in
// normalized image coordinates.
pose refine(pose p, const std::vector<correspondence> & cs, int iterations = 12)
{
	for (int it = 0; it < iterations; ++it)
	{
		std::vector<double> jtj(36, 0), jtr(6, 0);
		for (const auto & c : cs)
		{
			const vec3 q = mul(p.r, c.model);
			const vec3 pc = add(q, p.t);
			if (pc[2] <= 1e-6)
				continue;
			const double iz = 1 / pc[2];
			const double rx = pc[0] * iz - c.seen[0], ry = pc[1] * iz - c.seen[1];
			// d(proj)/dP
			const double a00 = iz, a02 = -pc[0] * iz * iz, a11 = iz, a12 = -pc[1] * iz * iz;
			// dP/dw = -[q]x, dP/dt = I
			const double dpdw[3][3] = {{0, q[2], -q[1]}, {-q[2], 0, q[0]}, {q[1], -q[0], 0}};
			double jx[6], jy[6];
			for (int k = 0; k < 3; ++k)
			{
				jx[k] = a00 * dpdw[0][k] + a02 * dpdw[2][k];
				jy[k] = a11 * dpdw[1][k] + a12 * dpdw[2][k];
			}
			jx[3] = a00, jx[4] = 0, jx[5] = a02;
			jy[3] = 0, jy[4] = a11, jy[5] = a12;
			for (int i = 0; i < 6; ++i)
			{
				jtr[i] += jx[i] * rx + jy[i] * ry;
				for (int j = 0; j < 6; ++j)
					jtj[i * 6 + j] += jx[i] * jx[j] + jy[i] * jy[j];
			}
		}
		std::vector<double> delta;
		for (double & v : jtr)
			v = -v;
		if (!solve(jtj, jtr, 6, delta))
			break;
		p.r = orthonormalized(mul(exp_so3({delta[0], delta[1], delta[2]}), p.r));
		p.t = add(p.t, {delta[3], delta[4], delta[5]});
		if (std::abs(delta[0]) + std::abs(delta[1]) + std::abs(delta[2]) < 1e-9 &&
		    std::abs(delta[3]) + std::abs(delta[4]) + std::abs(delta[5]) < 1e-6)
			break;
	}
	return p;
}

double rms_error_px(const pose & p, const std::vector<correspondence> & cs, const intrinsics & k)
{
	double sum = 0;
	for (const auto & c : cs)
	{
		const vec3 pc = add(mul(p.r, c.model), p.t);
		const double dx = (pc[0] / pc[2] - c.seen[0]) * k.fx;
		const double dy = (pc[1] / pc[2] - c.seen[1]) * k.fy;
		sum += dx * dx + dy * dy;
	}
	return cs.empty() ? 0 : std::sqrt(sum / cs.size());
}

// The object's pose from the tags of it that were seen: a start from each
// tag's own square, refined on every corner; the best fit wins (it also
// settles the two-way ambiguity of a single small square).
std::optional<pose> solve_object(const std::vector<placement> & tags, const zarray_t * detections,
                                 const intrinsics & k)
{
	std::vector<correspondence> all;
	std::vector<std::pair<const placement *, std::array<correspondence, 4>>> squares;
	for (int i = 0; i < zarray_size(detections); ++i)
	{
		apriltag_detection_t * det;
		zarray_get(detections, i, &det);
		const auto it = std::find_if(tags.begin(), tags.end(), [&](const placement & p) { return p.id == det->id; });
		if (it == tags.end())
			continue;
		std::array<correspondence, 4> square;
		for (int c = 0; c < 4; ++c)
		{
			square[c] = {vec3{it->half * tcx[c], it->half * tcy[c], 0}, undistort(k, det->p[c][0], det->p[c][1])};
			all.push_back({corner(*it, c), square[c].seen});
		}
		squares.emplace_back(&*it, square);
	}
	if (squares.empty())
		return std::nullopt;
	std::optional<pose> best;
	for (const auto & [tag, square] : squares)
	{
		auto start = pose_from_square(square);
		if (!start)
			continue;
		// Tag pose in camera -> object pose: T_co = T_ct * inverse(T_ot).
		const mat3 rt = transposed(tag->r);
		pose object;
		object.r = mul(start->r, rt);
		object.t = add(mul(object.r, scale(tag->c, -1)), start->t);
		// Both planar solutions: the square's, and the one mirrored about
		// the line of sight (refinement on all corners picks).
		for (int flip = 0; flip < 2; ++flip)
		{
			pose candidate = object;
			if (flip)
			{
				// The other planar solution: the tag's outward normal
				// mirrored about the line of sight to its centre.
				const vec3 centre = add(mul(object.r, tag->c), object.t);
				const vec3 towards = normalized(scale(centre, -1));
				const vec3 normal = scale(mul(object.r, mul(tag->r, vec3{0, 0, 1})), -1);
				const vec3 mirrored = sub(scale(towards, 2 * dot(normal, towards)), normal);
				const vec3 axis = cross(normal, mirrored);
				const double s = std::sqrt(dot(axis, axis));
				if (s < 1e-9)
					continue; // seen square-on: no second solution
				const mat3 turn = exp_so3(scale(axis, std::atan2(s, dot(normal, mirrored)) / s));
				candidate.r = mul(turn, object.r);
				candidate.t = sub(centre, mul(candidate.r, tag->c));
			}
			candidate = refine(candidate, all);
			candidate.error_px = rms_error_px(candidate, all, k);
			candidate.tags = int(squares.size());
			if (!best || candidate.error_px < best->error_px)
				best = candidate;
		}
	}
	return best;
}

} // namespace

std::vector<model_point> strip_model(int strip)
{
	std::vector<model_point> points;
	for (const auto & p : strip_tags(strip))
		for (int i = 0; i < 4; ++i)
			points.push_back({p.id, i, corner(p, i)});
	return points;
}

std::vector<model_point> cube_model()
{
	std::vector<model_point> points;
	for (const auto & p : cube_tags())
		for (int i = 0; i < 4; ++i)
			points.push_back({p.id, i, corner(p, i)});
	return points;
}

std::array<double, 2> project(const intrinsics & k, const vec3 & pc)
{
	const double x = pc[0] / pc[2], y = pc[1] / pc[2];
	const double r2 = x * x + y * y;
	const double radial = 1 + r2 * (k.k1 + r2 * (k.k2 + r2 * k.k3));
	const double xd = x * radial + 2 * k.p1 * x * y + k.p2 * (r2 + 2 * x * x);
	const double yd = y * radial + 2 * k.p2 * x * y + k.p1 * (r2 + 2 * y * y);
	return {k.fx * xd + k.cx, k.fy * yd + k.cy};
}

std::vector<bool> tag_cells(int id)
{
	apriltag_family_t * tf = tag25h9_create();
	image_u8_t * im = apriltag_to_image(tf, id);
	std::vector<bool> cells(im->width * im->height);
	for (int y = 0; y < im->height; ++y)
		for (int x = 0; x < im->width; ++x)
			cells[y * im->width + x] = im->buf[y * im->stride + x] != 0;
	image_u8_destroy(im);
	tag25h9_destroy(tf);
	return cells;
}

tracker::tracker()
{
	detector = apriltag_detector_create();
	family = tag25h9_create();
	// One corrected bit at most: few ids are in use, false tags cost more.
	apriltag_detector_add_family_bits(detector, family, 1);
	configure(1.0f, 2);
	detector->refine_edges = true;
	detector->decode_sharpening = 0.25;
}

tracker::~tracker()
{
	apriltag_detector_remove_family(detector, family);
	tag25h9_destroy(family);
	apriltag_detector_destroy(detector);
}

void tracker::configure(float decimate, int threads)
{
	detector->quad_decimate = std::max(1.0f, decimate);
	detector->nthreads = std::max(1, threads);
}

observation tracker::process(const uint8_t * luma, int width, int height, int stride, const intrinsics & k)
{
	image_u8_t image{width, height, stride, const_cast<uint8_t *>(luma)};
	zarray_t * detections = apriltag_detector_detect(detector, &image);
	observation o;
	o.detections = zarray_size(detections);
	for (int i = 0; i < o.detections; ++i)
	{
		apriltag_detection_t * det;
		zarray_get(detections, i, &det);
		const double edge = std::hypot(det->p[0][0] - det->p[1][0], det->p[0][1] - det->p[1][1]);
		if (o.smallest_tag_px == 0 || edge < o.smallest_tag_px)
			o.smallest_tag_px = edge;
	}
	o.cube = solve_object(cube_tags(), detections, k);
	o.strip[0] = solve_object(strip_tags(0), detections, k);
	o.strip[1] = solve_object(strip_tags(1), detections, k);
	apriltag_detections_destroy(detections);
	return o;
}

quat cube_in_board(const pose & cube, const pose & strip)
{
	return to_quat(mul(transposed(strip.r), cube.r));
}

quat average(const std::vector<quat> & rotations)
{
	quat sum{0, 0, 0, 0};
	for (quat q : rotations)
	{
		if (q[0] * rotations[0][0] + q[1] * rotations[0][1] + q[2] * rotations[0][2] + q[3] * rotations[0][3] < 0)
			q = {-q[0], -q[1], -q[2], -q[3]};
		for (int i = 0; i < 4; ++i)
			sum[i] += q[i];
	}
	const double n = std::sqrt(sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2] + sum[3] * sum[3]);
	if (n == 0)
		return {1, 0, 0, 0};
	quat q{sum[0] / n, sum[1] / n, sum[2] / n, sum[3] / n};
	if (q[0] < 0)
		q = {-q[0], -q[1], -q[2], -q[3]};
	return q;
}

} // namespace qinda::markers
