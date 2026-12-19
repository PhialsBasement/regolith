#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The chosen clusters into the visibility image, in compute: one cluster
// per workgroup at a time, one triangle per thread. Each covered pixel
// keeps the nearest triangle by one 64-bit atomic max of its depth (high
// bits, reverse-z: larger is nearer) and its id (low bits). Triangles
// crossing the near plane or large on screen go to the hardware list.
// A voxel cluster traces its bricks instead: each pixel of a brick's
// screen rectangle casts a ray through it and steps voxel to voxel to the
// first one set. In a shadow pass the same goes into the sun's clipmap
// pages instead. Vertices are where their material's vertex() moves them,
// and a masked material is drawn only where its mask covers.

layout(local_size_x = 128, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"
#include "regolith_talus_raster_kind.glsli"

// the cluster's vertices, transformed once and shared by its triangles:
// on the target (pixels x
// and y, depth), or in a voxel pass the voxels; and (a masked material)
// their uv. No clip w: it would cost occupancy, and depth gives 1 / w.
shared vec3 cluster_target[255];
shared vec2 cluster_uv[255];

// the depth of a vertex nearer the camera than its near plane: its
// triangle goes to the hardware, which clips it (real depths are at most 1)
const float NEAR_CROSSED = 2.0;

// A triangle to draw: its vertices on the target (x, y, depth), or in a
// voxel pass in the voxels; and their uv.
struct Triangle {
	vec3 v[3];
	vec2 uv[3];
};

// a shadow entry's window of the page table, read once and shared by its
// pixels
shared uint window_pages[RASTER_WINDOW_PAGES * RASTER_WINDOW_PAGES];
shared ivec2 window_first_texel;

// Thread p_thread's share of the window's page table into window_pages;
// read after the next barrier.
void cache_window(uint p_instance, uint p_slot, uint p_thread) {
	if (p_thread >= RASTER_WINDOW_PAGES * RASTER_WINDOW_PAGES) {
		return;
	}
	ivec4 rect = entry_rect(p_slot) / int(VSM_PAGE_SIZE);
	ivec2 page = rect.xy + ivec2(p_thread % RASTER_WINDOW_PAGES, p_thread / RASTER_WINDOW_PAGES);
	uint level = instance_level(p_instance);
	// a page kept from last frame holds what doesn't move already; what moves goes into every page
	bool drawn = instance_wind(p_instance) || page_drawn(level, uvec2(page));
	bool inside = all(lessThanEqual(page, rect.zw)) && drawn;
	window_pages[p_thread] = inside ? page_table[page_index(level, uvec2(page))] : NO_PAGE;
	if (p_thread == 0u) {
		window_first_texel = rect.xy * int(VSM_PAGE_SIZE);
	}
}

// the pool texel of p_pixel through the cached window, or -1 where unmapped
ivec2 window_texel(ivec2 p_pixel) {
	ivec2 local = p_pixel - window_first_texel;
	uint page = window_pages[uint(local.y) / VSM_PAGE_SIZE * RASTER_WINDOW_PAGES + uint(local.x) / VSM_PAGE_SIZE];
	if (page == NO_PAGE) {
		return ivec2(-1);
	}
	uvec2 corner = uvec2(page % shadow.pool.y, page / shadow.pool.y) * VSM_PAGE_SIZE;
	return ivec2(corner + uvec2(local) % VSM_PAGE_SIZE);
}

// A covered pixel: the visibility image, or (a shadow pass) its depth into
// its page through the cached window, if mapped: into the layer of what
// moves, or of what doesn't.
void raster_pixel(uint p_instance, ivec2 p_pixel, float p_depth, uint p_id) {
	if (!shadow_pass()) {
		imageAtomicMax(vis_image, p_pixel, vis_value(p_depth, p_id));
		return;
	}
	ivec2 texel = window_texel(p_pixel);
	if (texel.x < 0) {
		return;
	}
	uint depth = floatBitsToUint(clamp(p_depth, 0.0, 1.0));
	if (instance_wind(p_instance)) {
		imageAtomicMax(shadow_dynamic, texel, depth);
	} else {
		imageAtomicMax(shadow_pool, texel, depth);
	}
}

// Something nearer than p_depth is already drawn at the pixel, or (a
// shadow pass) its page is unmapped.
bool already_hidden(uint p_instance, ivec2 p_pixel, float p_depth) {
	if (!shadow_pass()) {
		return uintBitsToFloat(uint(imageLoad(vis_image, p_pixel).x >> 32)) >= p_depth;
	}
	ivec2 texel = window_texel(p_pixel);
	return texel.x < 0 || pool_depth(texel) >= clamp(p_depth, 0.0, 1.0);
}

float edge(vec2 p_a, vec2 p_b, vec2 p_p) {
	return (p_b.x - p_a.x) * (p_p.y - p_a.y) - (p_b.y - p_a.y) * (p_p.x - p_a.x);
}

void to_hardware(uint p_id) {
	uint slot = atomicAdd(draw_vertex_count, 3u) / 3u;
	if (slot < uint(params.hardware.x)) {
		hardware[slot] = p_id;
	} else {
		atomicAdd(dropped_count, 1u);
	}
}

// The triangle's uv at barycentrics p_b on the target (perspective-correct
// by p_inv_w, each vertex's 1 / w times one common factor): the masked material is drawn there.
bool covers(Material p_m, Triangle p_t, vec3 p_b, vec3 p_inv_w) {
	vec3 w = p_b * p_inv_w;
	vec2 uv = (w.x * p_t.uv[0] + w.y * p_t.uv[1] + w.z * p_t.uv[2]) / (w.x + w.y + w.z);
	return mask_covers(p_m, uv);
}

// The pixels (x offsets from the row's first, inclusive) of a row where
// every barycentric is at least 0: each, p_b at the first pixel stepping
// p_step per pixel, bounds x from below where it grows, from above where
// it shrinks (RasterizeTri_Scanline). Empty (x > y) where the row misses.
ivec2 row_span(vec3 p_b, vec3 p_step, int p_width) {
	float lo = 0.0, hi = float(p_width);
	for (int k = 0; k < 3; k++) {
		if (p_step[k] == 0.0) {
			hi = p_b[k] < 0.0 ? -1.0 : hi;
			continue;
		}
		float cross_x = -p_b[k] / p_step[k];
		if (p_step[k] > 0.0) {
			lo = max(lo, cross_x);
		} else {
			hi = min(hi, cross_x);
		}
	}
	// a near-parallel edge crosses far away: kept within the row before it becomes an int
	return ivec2(int(ceil(clamp(lo, 0.0, float(p_width + 1)))), int(floor(clamp(hi, -1.0, float(p_width)))));
}

// p_front_sign: the sign of a front face's area on the target (its
// projection may mirror it). The triangle's vertices are on the target.
void draw_triangle(uint p_instance, Triangle p_t, uint p_id, Material p_material, ivec4 p_rect, float p_front_sign) {
	vec3 s0 = p_t.v[0], s1 = p_t.v[1], s2 = p_t.v[2];
	vec3 depths = vec3(s0.z, s1.z, s2.z);
	// the hardware clips what reaches the camera's near plane
	if (!shadow_pass() && max(max(depths.x, depths.y), depths.z) >= NEAR_CROSSED) {
		to_hardware(p_id);
		return;
	}
	float area = edge(s0.xy, s1.xy, s2.xy);
	// facing away (by its area's sign), unless both sides are drawn
	if (abs(area) < 1e-12 || (p_material.flags.x == 0u && area * p_front_sign <= 0.0)) {
		return;
	}
	bool is_masked = masked(p_material);
	// perspective: depth = -P22 + P32 / w, so 1 / w is depth + P22 over P32
	// (common to all three); orthographic (a shadow): w is 1
	vec3 inv_w = is_masked && !shadow_pass() ? depths + params.proj[2][2] : vec3(1.0);
	// pixel centres sit at +0.5; only the entry's pixels (a shadow entry's page)
	ivec2 lo = max(ivec2(ceil(min(min(s0.xy, s1.xy), s2.xy) - 0.5)), p_rect.xy);
	ivec2 hi = min(ivec2(floor(max(max(s0.xy, s1.xy), s2.xy) - 0.5)), p_rect.zw);
	if (any(greaterThan(lo, hi))) {
		return;
	}
	if (max(hi.x - lo.x, hi.y - lo.y) + 1 > int(params.hardware.y)) {
		to_hardware(p_id);
		return;
	}
	// scanline raster: the barycentrics at the first pixel of the bounding
	// box and their steps per pixel across and down; each row's covered span
	// solved from them, its pixels stepped through
	float inv_area = 1.0 / area;
	vec2 first = vec2(lo) + 0.5;
	vec3 row_b = vec3(edge(s1.xy, s2.xy, first), edge(s2.xy, s0.xy, first), edge(s0.xy, s1.xy, first)) * inv_area;
	vec3 step_x = vec3(s1.y - s2.y, s2.y - s0.y, s0.y - s1.y) * inv_area;
	vec3 step_y = vec3(s2.x - s1.x, s0.x - s2.x, s1.x - s0.x) * inv_area;
	int width = hi.x - lo.x;
	for (int y = lo.y; y <= hi.y; y++, row_b += step_y) {
		ivec2 span = row_span(row_b, step_x, width);
		vec3 b = row_b + step_x * float(span.x);
		for (int x = span.x; x <= span.y; x++, b += step_x) {
			if (min(min(b.x, b.y), b.z) < 0.0) {
				continue; // rounding at the span's ends
			}
			float depth = dot(b, depths);
			if (depth <= 0.0 && !shadow_pass()) {
				continue; // past the camera's far plane
			}
			if (is_masked && !covers(p_material, p_t, b, inv_w)) {
				continue;
			}
			raster_pixel(p_instance, ivec2(lo.x + x, y), depth, p_id);
		}
	}
}

// ---- a voxel pass: into Godot's SDFGI voxels ----

// The triangle (in the cascade's voxels) seen along its instance's axis:
// each voxel column whose centre it covers gets the voxel at its depth
// there (as SDFGI's own three orthographic passes).
void voxelize_triangle(uint p_instance, Triangle p_t, Material p_material, ivec4 p_rect) {
	uint axis = instance_level(p_instance);
	vec3 v0 = p_t.v[0].xyz, v1 = p_t.v[1].xyz, v2 = p_t.v[2].xyz;
	vec3 s0 = voxel_swizzle(v0, axis), s1 = voxel_swizzle(v1, axis), s2 = voxel_swizzle(v2, axis);
	float area = edge(s0.xy, s1.xy, s2.xy);
	if (abs(area) < 1e-12) {
		return; // edge-on along this axis: the other two see it
	}
	uint albedo = voxel_albedo_bits(p_material.albedo.rgb);
	uint facing = voxel_facing_bits(cross(v1 - v0, v2 - v0), p_material.flags.x != 0u);
	ivec2 lo = max(ivec2(ceil(min(min(s0.xy, s1.xy), s2.xy) - 0.5)), p_rect.xy);
	ivec2 hi = min(ivec2(floor(max(max(s0.xy, s1.xy), s2.xy) - 0.5)), p_rect.zw);
	float inv_area = 1.0 / area;
	for (int y = lo.y; y <= hi.y; y++) {
		for (int x = lo.x; x <= hi.x; x++) {
			vec2 p = vec2(x, y) + 0.5;
			float b0 = edge(s1.xy, s2.xy, p) * inv_area;
			float b1 = edge(s2.xy, s0.xy, p) * inv_area;
			float b2 = 1.0 - b0 - b1;
			if (b0 < 0.0 || b1 < 0.0 || b2 < 0.0) {
				continue;
			}
			if (!covers(p_material, p_t, vec3(b0, b1, b2), vec3(1.0))) {
				continue;
			}
			float along = b0 * s0.z + b1 * s1.z + b2 * s2.z;
			write_voxel(voxel_unswizzle(ivec3(x, y, int(floor(along))), axis), albedo, facing);
		}
	}
}

// A voxel cluster's voxels, each into the SDFGI voxel holding its centre,
// once (from the first axis view): one brick per thread.
void voxelize_bricks(uint p_instance, Cluster p_c, uint p_thread, uint p_albedo) {
	if (instance_level(p_instance) != 0u || p_thread >= p_c.bricks.y) {
		return;
	}
	Brick brick = bricks[p_c.bricks.x + p_thread];
	float size = p_c.errors.x;
	vec3 offset = brick_offset(p_instance, p_c, brick);
	for (uint v = 0u; v < 64u; v++) {
		if (!brick_has(brick, v)) {
			continue;
		}
		vec3 centre = (vec3(brick.start.xyz) + vec3(v & 3u, (v >> 2) & 3u, v >> 4) + 0.5) * size;
		vec3 voxel = to_view(p_instance, centre) + offset;
		// a voxel's normal is an axis without a sign: both sides face out
		vec3 normal = normal_to_view(p_instance, brick_voxel(brick, v).normal.xyz);
		write_voxel(ivec3(floor(voxel)), p_albedo, voxel_facing_bits(normal, true));
	}
}

// a brick's screen rectangle is cut to this many pixels a side
const int BRICK_RECT_MAX_PX = 128;
// of a voxel, how far into the brick's box a ray starts and stops short
const float BRICK_BIAS_VOXELS = 0.04;
// a ray crosses at most 3 * 3 voxels of a 4x4x4 brick after the first
const uint BRICK_DDA_TESTS = 3u * 3u + 1u;
// keeps 1 / direction finite
const float DIRECTION_EPSILON = 1e-8;

// The view ray through pixel centre p_pixel of the instance's target, from
// its near plane (reverse-z depth 1) to its far one (0): origin, and the
// direction reaching the far plane at 1.
void pixel_ray(mat4 p_inv_proj, vec2 p_pixel, out vec3 r_origin, out vec3 r_direction) {
	vec2 ndc = p_pixel / view_size() * 2.0 - 1.0;
	vec4 near = p_inv_proj * vec4(ndc, 1.0, 1.0);
	vec4 far = p_inv_proj * vec4(ndc, 0.0, 1.0);
	r_origin = near.xyz / near.w;
	r_direction = far.xyz / far.w - r_origin;
}

// the ray's entry and exit of the box at p_centre, half size p_extent
vec2 box_span(vec3 p_origin, vec3 p_inv_direction, vec3 p_centre, vec3 p_extent) {
	vec3 centre = (p_centre - p_origin) * p_inv_direction;
	vec3 reach = abs(p_inv_direction) * p_extent;
	vec3 lo = centre - reach, hi = centre + reach;
	return vec2(max(max(lo.x, lo.y), lo.z), min(min(hi.x, hi.y), hi.z));
}

// The ray (in the brick's voxels) to its first set voxel; the ray's
// parameter at the middle of that voxel's span, or -1 for none.
float trace_brick(Brick p_brick, vec3 p_origin, vec3 p_direction) {
	vec3 direction = mix(p_direction, vec3(DIRECTION_EPSILON), lessThan(abs(p_direction), vec3(DIRECTION_EPSILON)));
	vec3 inv = 1.0 / direction;
	vec3 extent = vec3(brick_extent(p_brick)) * 0.5;
	vec2 span = box_span(p_origin, inv, extent, extent);
	span = vec2(max(span.x, 0.0), span.y);
	if (span.x >= span.y) {
		return -1.0;
	}
	float bias = BRICK_BIAS_VOXELS / length(p_direction);
	span += vec2(bias, -bias);
	vec3 at = p_origin + direction * span.x;
	ivec3 voxel = ivec3(floor(at));
	ivec3 step_index = ivec3(1, 4, 16) * ivec3(sign(direction));
	int index = voxel.x + 4 * voxel.y + 16 * voxel.z;
	vec3 next = span.x + (vec3(greaterThanEqual(direction, vec3(0.0))) - fract(at)) * inv;
	for (uint test = 0u; test < BRICK_DDA_TESTS; test++) {
		float leave = min(min(next.x, next.y), next.z);
		if (uint(index) < 64u && brick_has(p_brick, uint(index))) {
			return 0.5 * (span.x + leave);
		}
		span.x = leave;
		if (span.x >= span.y) {
			break;
		}
		int axis = next.x == leave ? 0 : (next.y == leave ? 1 : 2);
		next[axis] += abs(inv[axis]);
		index += step_index[axis];
	}
	return -1.0;
}

// The brick's box (moved by p_offset, view space) on the target: (min x,
// min y, max x, max y) in pixels, or empty if any corner reaches the
// camera's near plane, and its nearest depth. Voxels are only chosen where
// one is about the error threshold on screen, far from the near plane.
vec4 brick_rect(uint p_instance, vec3 p_low, vec3 p_high, vec3 p_offset, out float r_nearest) {
	vec2 lo = vec2(1e30), hi = vec2(-1e30);
	r_nearest = 0.0;
	for (int k = 0; k < 8; k++) {
		vec3 corner = mix(p_low, p_high, vec3(k & 1, (k >> 1) & 1, (k >> 2) & 1));
		vec3 view = to_view(p_instance, corner) + p_offset;
		if (!shadow_pass() && view.z > -params.lod.z) {
			return vec4(0.0, 0.0, -1.0, -1.0);
		}
		vec3 target = view_to_target(p_instance, view);
		vec2 screen = target.xy;
		r_nearest = max(r_nearest, target.z);
		lo = min(lo, screen);
		hi = max(hi, screen);
	}
	return vec4(lo, hi);
}

// a voxel cluster's bricks on screen, shared so its pixels are spread over
// every thread: each brick's rectangle (x, y, width) and the running total
// of pixels through it
shared ivec3 brick_rects[gl_WorkGroupSize.x];
shared vec3 brick_offsets[gl_WorkGroupSize.x]; // each brick moved by its material (view space)
shared float brick_nearest[gl_WorkGroupSize.x]; // each brick's nearest depth (reverse-z: largest)
shared uint brick_pixels_end[gl_WorkGroupSize.x];

// the brick's screen rectangle, cut to the entry's and BRICK_RECT_MAX_PX: (x, y, width), and its pixel count
uint brick_pixels(uint p_instance, Cluster p_c, uint p_brick, ivec4 p_rect, vec3 p_offset, out ivec3 r_rect, out float r_nearest) {
	Brick brick = bricks[p_c.bricks.x + p_brick];
	float size = p_c.errors.x;
	vec3 low = vec3(brick.start.xyz) * size;
	vec4 rect = brick_rect(p_instance, low, low + vec3(brick_extent(brick)) * size, p_offset, r_nearest);
	ivec2 lo = max(ivec2(floor(rect.xy + 0.5)), p_rect.xy);
	ivec2 hi = min(ivec2(floor(rect.zw - 0.5)), p_rect.zw);
	hi = min(hi, lo + BRICK_RECT_MAX_PX);
	ivec2 extent = max(hi - lo + 1, ivec2(0));
	r_rect = ivec3(lo, extent.x);
	return uint(extent.x * extent.y);
}

// each subgroup's total of brick pixels, for the sum across subgroups
shared uint subgroup_pixels[gl_WorkGroupSize.x];

// brick_pixels_end as an inclusive prefix sum of p_count over the threads:
// within each subgroup by its own arithmetic, then the subgroups before
// added
void sum_brick_pixels(uint p_thread, uint p_count) {
	uint inclusive = subgroupInclusiveAdd(p_count);
	if (gl_SubgroupInvocationID == gl_SubgroupSize - 1u) {
		subgroup_pixels[gl_SubgroupID] = inclusive;
	}
	barrier();
	uint before = 0u;
	for (uint s = 0u; s < gl_SubgroupID; s++) {
		before += subgroup_pixels[s];
	}
	brick_pixels_end[p_thread] = inclusive + before;
	barrier();
}

// the brick whose pixels hold pixel p_pixel of the cluster
uint brick_of_pixel(uint p_pixel, uint p_bricks) {
	uint lo = 0u, hi = p_bricks - 1u;
	while (lo < hi) {
		uint mid = (lo + hi) / 2u;
		if (brick_pixels_end[mid] > p_pixel) {
			hi = mid;
		} else {
			lo = mid + 1u;
		}
	}
	return lo;
}

void trace_pixel(uint p_slot, uint p_instance, Cluster p_c, uint p_brick, ivec2 p_pixel, mat4x3 p_to_model, mat4 p_inv_proj) {
	if (already_hidden(p_instance, p_pixel, brick_nearest[p_brick])) {
		return;
	}
	Brick brick = bricks[p_c.bricks.x + p_brick];
	float size = p_c.errors.x;
	vec3 view_origin, view_direction;
	pixel_ray(p_inv_proj, vec2(p_pixel) + 0.5, view_origin, view_direction);
	// in the brick's voxels, where it was before it moved: an affine map keeps the ray's parameter
	vec3 origin = (p_to_model * vec4(view_origin - brick_offsets[p_brick], 1.0)) / size - vec3(brick.start.xyz);
	float t = trace_brick(brick, origin, mat3(p_to_model) * view_direction / size);
	if (t < 0.0) {
		return;
	}
	vec4 clip = view_proj(p_instance) * vec4(view_origin + view_direction * t, 1.0);
	raster_pixel(p_instance, p_pixel, clip.z / clip.w, (p_slot << TRIANGLE_BITS) | p_brick);
}

// every pixel of every brick of a voxel cluster, spread evenly over the threads
void draw_voxel_cluster(uint p_slot, uint p_instance, Cluster p_c, uint p_thread) {
	ivec3 rect = ivec3(0);
	float nearest = 0.0;
	vec3 offset = vec3(0.0);
	uint count = 0u;
	if (p_thread < p_c.bricks.y) {
		offset = brick_offset(p_instance, p_c, bricks[p_c.bricks.x + p_thread]);
		count = brick_pixels(p_instance, p_c, p_thread, entry_rect(p_slot), offset, rect, nearest);
	}
	brick_offsets[p_thread] = offset;
	brick_rects[p_thread] = rect;
	brick_nearest[p_thread] = nearest;
	sum_brick_pixels(p_thread, count);
	uint total = brick_pixels_end[p_c.bricks.y - 1u];
	mat4x3 to_model = view_to_model(p_instance);
	mat4 inv_proj = view_inv_proj(p_instance);
	for (uint pixel = p_thread; pixel < total; pixel += gl_WorkGroupSize.x) {
		uint b = brick_of_pixel(pixel, p_c.bricks.y);
		uint local = pixel - (b > 0u ? brick_pixels_end[b - 1u] : 0u);
		ivec3 r = brick_rects[b];
		trace_pixel(p_slot, p_instance, p_c, b, r.xy + ivec2(local % uint(r.z), local / uint(r.z)), to_model, inv_proj);
	}
	barrier();
}

// a vertex on the instance's target (x and y pixels, depth: NEAR_CROSSED
// before the camera's near plane), or in a voxel pass the voxel
vec3 target_vertex(uint p_instance, vec3 p_view) {
	if (voxel_pass()) {
		return p_view;
	}
	vec4 clip = view_proj(p_instance) * vec4(p_view, 1.0);
	if (!shadow_pass() && clip.w < params.lod.z) {
		return vec3(0.0, 0.0, NEAR_CROSSED);
	}
	return vec3((clip.xy / clip.w * 0.5 + 0.5) * view_size(), clip.z / clip.w);
}

// One cluster per workgroup: its vertices transformed once into shared
// memory, then a triangle a thread.
void draw_triangle_cluster(uint p_slot, uvec2 p_entry, Cluster p_c, Material p_material, uint p_thread) {
	uint material_index = floatBitsToUint(p_c.errors.z);
	for (uint v = p_thread; v < p_c.range.y; v += gl_WorkGroupSize.x) {
		uint vertex = cluster_vertex(p_c, v);
		cluster_target[v] = target_vertex(p_entry.x, moved_vertex(p_entry.x, material_index, vertex));
		cluster_uv[v] = masked(p_material) ? vertex_inputs(vertex).uv : vec2(0.0);
	}
	barrier();
	if (p_thread >= p_c.range.w) {
		return;
	}
	uvec3 t = cluster_triangle(p_c, p_thread);
	Triangle triangle = Triangle(vec3[3](cluster_target[t.x], cluster_target[t.y], cluster_target[t.z]),
			vec2[3](cluster_uv[t.x], cluster_uv[t.y], cluster_uv[t.z]));
	if (voxel_pass()) {
		voxelize_triangle(p_entry.x, triangle, p_material, entry_rect(p_slot));
		return;
	}
	// a front face is counter-clockwise seen from the camera or sun (its area
	// positive); the projection mirrors it on the target where it flips one axis
	mat4 proj = view_proj(p_entry.x);
	float front_sign = sign(proj[0][0] * proj[1][1]);
	draw_triangle(p_entry.x, triangle, (p_slot << TRIANGLE_BITS) | p_thread, p_material, entry_rect(p_slot), front_sign);
}

void main() {
	// one visible entry per workgroup, from a 2D dispatch (regolith_talus_raster_args.glsl)
	uint i = visible_first + gl_WorkGroupID.y * gl_NumWorkGroups.x + gl_WorkGroupID.x;
	if (i >= min(visible_count, params.counts.y)) {
		return;
	}
	uint thread = gl_LocalInvocationID.x;
	uvec2 entry = visible[i];
	Cluster c = clusters[entry.y];
	// another bin's raster draws it: the other kind, or the other of moving and still
	bool moves = materials[floatBitsToUint(c.errors.z)].flags.y != 0u && instance_wind(entry.x);
	if (moves != PROGRAMMABLE_RASTER || is_voxel(c) != RASTER_VOXELS) {
		return;
	}
	Material material = cluster_material(c);
	if (RASTER_VOXELS && voxel_pass()) {
		voxelize_bricks(entry.x, c, thread, voxel_albedo_bits(material.albedo.rgb));
		return;
	}
	// both paths pass a barrier before their first pixel
	if (shadow_pass()) {
		cache_window(entry.x, i, thread);
	}
	if (RASTER_VOXELS) {
		draw_voxel_cluster(i, entry.x, c, thread);
		return;
	}
	draw_triangle_cluster(i, entry, c, material, thread);
}
