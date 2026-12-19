// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_raytrace.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace regolith::talus {

namespace {

// items per leaf of either hierarchy
constexpr uint32_t LEAF_ITEMS = 4;
// deeper than a median split over 2^32 items can go
constexpr int STACK_DEPTH = 64;

using Box = RayScene::Box;
using Node = RayScene::Node;

// A hierarchy over p_boxes by median splits along the longest axis of
// their centres; r_order lists the items in leaf order.
std::vector<Node> build_hierarchy(const std::vector<Box> &p_boxes, std::vector<uint32_t> &r_order) {
	r_order.resize(p_boxes.size());
	std::iota(r_order.begin(), r_order.end(), 0u);
	std::vector<Node> nodes(1);
	struct Task {
		uint32_t node, first, count;
	};
	std::vector<Task> tasks = { { 0, 0, uint32_t(p_boxes.size()) } };
	const auto centre = [&](uint32_t p_i, int p_axis) { return p_boxes[p_i].lo[p_axis] + p_boxes[p_i].hi[p_axis]; };
	while (!tasks.empty()) {
		const Task t = tasks.back();
		tasks.pop_back();
		Box box, centres;
		for (uint32_t i = t.first; i < t.first + t.count; ++i) {
			box.grow(p_boxes[r_order[i]]);
			const float c[3] = { centre(r_order[i], 0), centre(r_order[i], 1), centre(r_order[i], 2) };
			centres.grow(c);
		}
		nodes[t.node].box = box;
		if (t.count <= LEAF_ITEMS) {
			nodes[t.node].first = t.first;
			nodes[t.node].count = t.count;
			continue;
		}
		int axis = 0;
		for (int a = 1; a < 3; ++a) {
			axis = centres.hi[a] - centres.lo[a] > centres.hi[axis] - centres.lo[axis] ? a : axis;
		}
		const uint32_t half = t.count / 2;
		std::nth_element(r_order.begin() + t.first, r_order.begin() + t.first + half, r_order.begin() + t.first + t.count,
				[&](uint32_t p_a, uint32_t p_b) { return centre(p_a, axis) < centre(p_b, axis); });
		const uint32_t left = uint32_t(nodes.size());
		nodes.resize(nodes.size() + 2);
		nodes[t.node].first = left;
		nodes[t.node].count = 0;
		tasks.push_back({ left, t.first, half });
		tasks.push_back({ left + 1, t.first + half, t.count - half });
	}
	return nodes;
}

// The ray's entry and exit of p_box, within [t_min, t_max]; false if it misses.
bool slab(const Box &p_box, const float p_origin[3], const float p_inverse_direction[3], float p_t_min, float p_t_max) {
	for (int a = 0; a < 3; ++a) {
		float t0 = (p_box.lo[a] - p_origin[a]) * p_inverse_direction[a];
		float t1 = (p_box.hi[a] - p_origin[a]) * p_inverse_direction[a];
		if (t0 > t1) {
			std::swap(t0, t1);
		}
		p_t_min = std::max(p_t_min, t0);
		p_t_max = std::min(p_t_max, t1);
	}
	return p_t_min <= p_t_max;
}

void inverse_direction(const float p_direction[3], float r_inverse[3]) {
	for (int a = 0; a < 3; ++a) {
		const float d = std::fabs(p_direction[a]) < 1e-20f ? std::copysign(1e-20f, p_direction[a]) : p_direction[a];
		r_inverse[a] = 1.0f / d;
	}
}

void apply(const float p_m[12], const float *p_v, float p_w, float *r_out) {
	for (int r = 0; r < 3; ++r) {
		r_out[r] = p_m[4 * r] * p_v[0] + p_m[4 * r + 1] * p_v[1] + p_m[4 * r + 2] * p_v[2] + p_m[4 * r + 3] * p_w;
	}
}

void invert(const float p_m[12], float r_inverse[12]) {
	const float a = p_m[0], b = p_m[1], c = p_m[2], d = p_m[4], e = p_m[5], f = p_m[6], g = p_m[8], h = p_m[9], i = p_m[10];
	const float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
	const float s = std::fabs(det) > 1e-30f ? 1.0f / det : 0.0f;
	const float r[9] = { (e * i - f * h) * s, (c * h - b * i) * s, (b * f - c * e) * s, (f * g - d * i) * s, (a * i - c * g) * s,
		(c * d - a * f) * s, (d * h - e * g) * s, (b * g - a * h) * s, (a * e - b * d) * s };
	for (int row = 0; row < 3; ++row) {
		for (int col = 0; col < 3; ++col) {
			r_inverse[4 * row + col] = r[3 * row + col];
		}
		r_inverse[4 * row + 3] = -(r[3 * row] * p_m[3] + r[3 * row + 1] * p_m[7] + r[3 * row + 2] * p_m[11]);
	}
}

// Moller-Trumbore; the hit's t, b1 and b2 if within [t_min, r_hit.t)
bool triangle(const float *p_v0, const float *p_v1, const float *p_v2, const Ray &p_ray, Hit &r_hit) {
	const float e1[3] = { p_v1[0] - p_v0[0], p_v1[1] - p_v0[1], p_v1[2] - p_v0[2] };
	const float e2[3] = { p_v2[0] - p_v0[0], p_v2[1] - p_v0[1], p_v2[2] - p_v0[2] };
	const float *d = p_ray.direction;
	const float p[3] = { d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2], d[0] * e2[1] - d[1] * e2[0] };
	const float det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
	if (std::fabs(det) < 1e-20f) {
		return false;
	}
	const float inv = 1.0f / det;
	const float s[3] = { p_ray.origin[0] - p_v0[0], p_ray.origin[1] - p_v0[1], p_ray.origin[2] - p_v0[2] };
	const float u = (s[0] * p[0] + s[1] * p[1] + s[2] * p[2]) * inv;
	if (u < 0.0f || u > 1.0f) {
		return false;
	}
	const float q[3] = { s[1] * e1[2] - s[2] * e1[1], s[2] * e1[0] - s[0] * e1[2], s[0] * e1[1] - s[1] * e1[0] };
	const float v = (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]) * inv;
	if (v < 0.0f || u + v > 1.0f) {
		return false;
	}
	const float t = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * inv;
	if (t < p_ray.t_min || t >= r_hit.t) {
		return false;
	}
	r_hit.t = t;
	r_hit.b1 = u;
	r_hit.b2 = v;
	return true;
}

} // namespace

bool AlphaMask::covers(const float p_uv[2]) const {
	if (width <= 0 || height <= 0 || alpha.size() != size_t(width) * size_t(height)) {
		return true; // no usable mask: solid
	}
	// the texel under the uv, the texture repeating
	const float u = p_uv[0] - std::floor(p_uv[0]), v = p_uv[1] - std::floor(p_uv[1]);
	const int x = std::min(int(u * float(width)), width - 1), y = std::min(int(v * float(height)), height - 1);
	return float(alpha[size_t(y) * size_t(width) + size_t(x)]) / 255.0f >= threshold;
}

void RayScene::Box::grow(const float *p_point) {
	for (int a = 0; a < 3; ++a) {
		lo[a] = std::min(lo[a], p_point[a]);
		hi[a] = std::max(hi[a], p_point[a]);
	}
}

void RayScene::Box::grow(const Box &p_box) {
	grow(p_box.lo);
	grow(p_box.hi);
}

uint32_t RayScene::add_triangles(const Geometry &p_geometry) {
	TriangleSet set;
	set.geometry = &p_geometry;
	std::vector<Box> boxes(p_geometry.indices.size() / 3);
	for (size_t t = 0; t < boxes.size(); ++t) {
		for (int k = 0; k < 3; ++k) {
			boxes[t].grow(&p_geometry.positions[3 * p_geometry.indices[3 * t + k]]);
		}
		set.box.grow(boxes[t]);
	}
	set.nodes = build_hierarchy(boxes, set.order);
	sets_.push_back(std::move(set));
	return uint32_t(sets_.size() - 1);
}

uint32_t RayScene::add_instance(uint32_t p_set, const float p_rows[12]) {
	Instance inst;
	inst.set = p_set;
	std::copy(p_rows, p_rows + 12, inst.rows);
	invert(p_rows, inst.inverse);
	const Box &b = sets_[p_set].box;
	for (int k = 0; k < 8; ++k) {
		const float corner[3] = { (k & 1) ? b.hi[0] : b.lo[0], (k & 2) ? b.hi[1] : b.lo[1], (k & 4) ? b.hi[2] : b.lo[2] };
		float placed[3];
		apply(p_rows, corner, 1.0f, placed);
		inst.box.grow(placed);
	}
	instances_.push_back(inst);
	return uint32_t(instances_.size() - 1);
}

void RayScene::build() {
	std::vector<Box> boxes;
	for (const Instance &inst : instances_) {
		boxes.push_back(inst.box);
	}
	nodes_ = build_hierarchy(boxes, order_);
}

bool RayScene::intersect_set(const TriangleSet &p_set, const Ray &p_ray, Hit &r_hit) const {
	if (p_set.order.empty()) {
		return false; // no triangles: its root is no node to walk
	}
	float inv[3];
	inverse_direction(p_ray.direction, inv);
	uint32_t stack[STACK_DEPTH];
	int top = 0;
	stack[top++] = 0;
	bool hit = false;
	while (top > 0) {
		const Node &n = p_set.nodes[stack[--top]];
		if (!slab(n.box, p_ray.origin, inv, p_ray.t_min, r_hit.t)) {
			continue;
		}
		if (n.count == 0) {
			stack[top++] = n.first;
			stack[top++] = n.first + 1;
			continue;
		}
		for (uint32_t i = n.first; i < n.first + n.count; ++i) {
			hit = hit_triangle(p_set, p_set.order[i], p_ray, r_hit) || hit;
		}
	}
	return hit;
}

// Triangle p_triangle of p_set, where its mask (if any) covers the hit; r_hit kept otherwise.
bool RayScene::hit_triangle(const TriangleSet &p_set, uint32_t p_triangle, const Ray &p_ray, Hit &r_hit) const {
	const Geometry &g = *p_set.geometry;
	const uint32_t *idx = &g.indices[3 * p_triangle];
	Hit candidate = r_hit;
	if (!triangle(&g.positions[3 * idx[0]], &g.positions[3 * idx[1]], &g.positions[3 * idx[2]], p_ray, candidate)) {
		return false;
	}
	candidate.triangle = p_triangle;
	if (g.mask && !g.attributes.empty()) {
		const VertexAttributes a = interpolate(g, candidate);
		if (!g.mask->covers(a.uv)) {
			return false; // a cut-out part of the card: the ray goes on
		}
	}
	r_hit = candidate;
	return true;
}

bool RayScene::intersect(const Ray &p_ray, Hit &r_hit) const {
	if (instances_.empty()) {
		return false;
	}
	r_hit.t = p_ray.t_max;
	float inv[3];
	inverse_direction(p_ray.direction, inv);
	uint32_t stack[STACK_DEPTH];
	int top = 0;
	stack[top++] = 0;
	bool hit = false;
	while (top > 0) {
		const Node &n = nodes_[stack[--top]];
		if (!slab(n.box, p_ray.origin, inv, p_ray.t_min, r_hit.t)) {
			continue;
		}
		if (n.count == 0) {
			stack[top++] = n.first;
			stack[top++] = n.first + 1;
			continue;
		}
		for (uint32_t i = n.first; i < n.first + n.count; ++i) {
			const Instance &inst = instances_[order_[i]];
			// the same ray in the set's frame: an affine map keeps t
			Ray local = p_ray;
			apply(inst.inverse, p_ray.origin, 1.0f, local.origin);
			apply(inst.inverse, p_ray.direction, 0.0f, local.direction);
			if (intersect_set(sets_[inst.set], local, r_hit)) {
				r_hit.instance = order_[i];
				hit = true;
			}
		}
	}
	return hit;
}

// p_hit's attributes across its triangle of p_geometry
VertexAttributes RayScene::interpolate(const Geometry &p_geometry, const Hit &p_hit) {
	const uint32_t *idx = &p_geometry.indices[3 * p_hit.triangle];
	const float w[3] = { 1.0f - p_hit.b1 - p_hit.b2, p_hit.b1, p_hit.b2 };
	VertexAttributes out;
	float *fields[] = { out.tangent, out.uv, out.uv2, out.color };
	const int sizes[] = { 4, 2, 2, 4 };
	for (int f = 0; f < 4; ++f) {
		for (int c = 0; c < sizes[f]; ++c) {
			fields[f][c] = 0.0f;
		}
	}
	for (int k = 0; k < 3; ++k) {
		const VertexAttributes &v = p_geometry.attributes[idx[k]];
		const float *from[] = { v.tangent, v.uv, v.uv2, v.color };
		for (int f = 0; f < 4; ++f) {
			for (int c = 0; c < sizes[f]; ++c) {
				fields[f][c] += from[f][c] * w[k];
			}
		}
	}
	return out;
}

VertexAttributes RayScene::hit_attributes(const Hit &p_hit) const {
	const Geometry &g = *sets_[instances_[p_hit.instance].set].geometry;
	return g.attributes.empty() ? VertexAttributes() : interpolate(g, p_hit);
}

void RayScene::hit_normal(const Hit &p_hit, float r_normal[3]) const {
	const Instance &inst = instances_[p_hit.instance];
	const Geometry &g = *sets_[inst.set].geometry;
	const uint32_t *idx = &g.indices[3 * p_hit.triangle];
	const float b0 = 1.0f - p_hit.b1 - p_hit.b2;
	float n[3];
	for (int a = 0; a < 3; ++a) {
		n[a] = g.normals[3 * idx[0] + a] * b0 + g.normals[3 * idx[1] + a] * p_hit.b1 + g.normals[3 * idx[2] + a] * p_hit.b2;
	}
	// normals take the inverse transpose; scale is near uniform here, the rotation is what matters
	float out[3];
	for (int r = 0; r < 3; ++r) {
		out[r] = inst.inverse[r] * n[0] + inst.inverse[4 + r] * n[1] + inst.inverse[8 + r] * n[2];
	}
	const float len = std::max(std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]), 1e-20f);
	for (int a = 0; a < 3; ++a) {
		r_normal[a] = out[a] / len;
	}
}

} // namespace regolith::talus
