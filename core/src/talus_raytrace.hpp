// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <vector>

#include "regolith/talus.hpp"

// Rays against a mesh's full-detail triangles while it is built: triangle
// sets (each with its own hierarchy) drawn at instances, found through a
// hierarchy over the instances.
namespace regolith::talus {

struct Ray {
	float origin[3];
	float direction[3]; // need not be unit: t is in its lengths
	float t_min, t_max;
};

struct Hit {
	uint32_t instance = 0;
	uint32_t triangle = 0; // within its triangle set
	float b1 = 0.0f, b2 = 0.0f; // barycentrics of vertices 1 and 2
	float t = 0.0f;
};

class RayScene {
public:
	// A triangle set: p_geometry's triangles, which must outlive the scene;
	// where it has a mask, a ray passes where the mask doesn't cover. Its id.
	uint32_t add_triangles(const Geometry &p_geometry);
	// The set p_set drawn with p_rows (a 3x4, set to scene). Its instance index.
	uint32_t add_instance(uint32_t p_set, const float p_rows[12]);
	// Once every set and instance is in, before any ray.
	void build();
	// The nearest hit within the ray's [t_min, t_max]; false for none.
	bool intersect(const Ray &p_ray, Hit &r_hit) const;
	// The hit's interpolated normal, in the scene, unit.
	void hit_normal(const Hit &p_hit, float r_normal[3]) const;
	// The hit's interpolated attributes (the geometry's own frame), or the defaults where it has none.
	VertexAttributes hit_attributes(const Hit &p_hit) const;
	bool empty() const { return instances_.empty(); }

	struct Box {
		float lo[3] = { 3e38f, 3e38f, 3e38f }, hi[3] = { -3e38f, -3e38f, -3e38f };
		void grow(const float *p_point);
		void grow(const Box &p_box);
	};
	// A hierarchy over boxes: a node's children are nodes [first, first + 2)
	// when count is 0, else it holds items [first, first + count).
	struct Node {
		Box box;
		uint32_t first = 0;
		uint32_t count = 0;
	};

private:
	struct TriangleSet {
		const Geometry *geometry = nullptr;
		std::vector<Node> nodes;
		std::vector<uint32_t> order; // triangles in leaf order
		Box box;
	};
	struct Instance {
		uint32_t set = 0;
		float rows[12]; // set to scene
		float inverse[12]; // scene to set
		Box box; // in the scene
	};

	bool intersect_set(const TriangleSet &p_set, const Ray &p_ray, Hit &r_hit) const;
	bool hit_triangle(const TriangleSet &p_set, uint32_t p_triangle, const Ray &p_ray, Hit &r_hit) const;
	static VertexAttributes interpolate(const Geometry &p_geometry, const Hit &p_hit);

	std::vector<TriangleSet> sets_;
	std::vector<Instance> instances_;
	std::vector<Node> nodes_;
	std::vector<uint32_t> order_; // instances in leaf order
};

} // namespace regolith::talus
