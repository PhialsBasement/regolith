#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// Which clusters to draw, walking each instance's hierarchy one level per
// dispatch: a node goes on only where some cluster below may need finer
// detail than its parent and it is in view and not behind Godot's depth;
// at a leaf, each cluster whose own error looks under the threshold while
// its parent's doesn't (one cut through the hierarchy) is drawn. In a
// shadow pass each instance is in one clipmap level: errors are in its
// texels, and a node goes on only over pages some pixel asked for.

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(set = 0, binding = 9) uniform sampler2D pyramid;

// a sphere at or behind the near plane looks infinitely coarse
const float NEAR_ERROR_PX = 1e30;

// p_error (m, in the mesh) over the sphere's nearest point, in pixels (or
// texels of the instance's clipmap level)
float error_pixels(uint p_instance, vec4 p_sphere, float p_error) {
	float scale = instances[p_instance].scale.x;
	if (shadow_pass()) {
		return p_error * scale * shadow_views[instance_level(p_instance)].info.y;
	}
	if (voxel_pass()) {
		return p_error * scale; // the instances are in voxels
	}
	vec3 c = to_view(p_instance, p_sphere.xyz);
	float distance = length(c) - p_sphere.w * scale;
	if (distance <= params.lod.z) {
		return NEAR_ERROR_PX;
	}
	return p_error * scale / distance * params.lod.x;
}

vec4 proj_row(mat4 p_proj, int p_i) {
	return vec4(p_proj[0][p_i], p_proj[1][p_i], p_proj[2][p_i], p_proj[3][p_i]);
}

// Outside the four side planes of the view (from the clip-space rows), or
// behind the camera's near plane. The sun's levels clamp depth instead (casters
// behind the sun still cast).
bool outside_view(uint p_instance, vec3 p_c, float p_r) {
	mat4 proj = view_proj(p_instance);
	vec4 w = proj_row(proj, 3);
	for (int i = 0; i < 2; i++) {
		vec4 row = proj_row(proj, i);
		for (float s = -1.0; s <= 1.0; s += 2.0) {
			vec4 plane = w + s * row;
			if (dot(plane.xyz, p_c) + plane.w < -p_r * length(plane.xyz)) {
				return true;
			}
		}
	}
	return !shadow_pass() && p_c.z - p_r > -params.lod.z; // wholly behind the near plane
}

// Over no mapped page of the instance's clipmap level: the sphere's
// rectangle tested in the page pyramid where it spans at most two texels.
bool over_no_page(uint p_instance, vec3 p_c, float p_r) {
	uint level = instance_level(p_instance);
	mat4 proj = shadow_views[level].proj;
	// orthographic: the rectangle is the centre's, out by the radius
	vec2 centre = (proj * vec4(p_c, 1.0)).xy;
	vec2 reach = p_r * vec2(length(proj_row(proj, 0).xyz), length(proj_row(proj, 1).xyz));
	vec2 t_lo = max(((centre - reach) * 0.5 + 0.5) * float(VSM_PAGES_XY), vec2(0.0));
	vec2 t_hi = min(((centre + reach) * 0.5 + 0.5) * float(VSM_PAGES_XY), vec2(float(VSM_PAGES_XY) - 1.0));
	if (any(greaterThan(t_lo, t_hi))) {
		return true;
	}
	float span = max(t_hi.x - t_lo.x, t_hi.y - t_lo.y);
	int mip = int(ceil(log2(max(span, 1.0))));
	uvec2 a = uvec2(t_lo) >> mip;
	uvec2 b = uvec2(t_hi) >> mip;
	uint m = uint(mip);
	uint mapped = page_mip(level, m, a) | page_mip(level, m, uvec2(b.x, a.y)) | page_mip(level, m, uvec2(a.x, b.y)) | page_mip(level, m, b);
	// over kept pages only, what doesn't move draws nothing; what moves draws
	// into every page a screen pixel asked for (only there is its shadow seen)
	if (instance_wind(p_instance)) {
		return (mapped & PAGE_DETAIL) == 0u;
	}
	return (mapped & drawn_page_flags(p_instance)) == 0u || (mapped & PAGE_UNCACHED) == 0u;
}

// What moves is drawn only where its shadow can be seen, every frame: not
// entirely farther from the sun than the level's receivers reach (they lie
// within the level's culling distance of the camera), and over a block
// where a screen pixel looks up a shadow (its receiver mask).
bool moving_unseen(uint p_instance, vec3 p_c, float p_r) {
	uint level = instance_level(p_instance);
	// receivers of a level are within its radius, less the resolution bias, of the camera
	float reach = shadow_views[level].info.x * exp2(-shadow.clipmap.z);
	if (p_c.z + p_r < -reach) {
		return true;
	}
	mat4 proj = shadow_views[level].proj;
	vec2 centre = (proj * vec4(p_c, 1.0)).xy;
	vec2 extent = p_r * vec2(length(proj_row(proj, 0).xyz), length(proj_row(proj, 1).xyz));
	vec2 lo = ((centre - extent) * 0.5 + 0.5) * VSM_TEXELS_XY;
	vec2 hi = ((centre + extent) * 0.5 + 0.5) * VSM_TEXELS_XY;
	if (any(lessThan(hi, vec2(0.0))) || any(greaterThanEqual(lo, vec2(VSM_TEXELS_XY)))) {
		return true;
	}
	uvec4 texels = uvec4(clamp(vec4(lo, hi), vec4(0.0), vec4(VSM_TEXELS_XY - 1.0)));
	return !has_receiver(level, texels);
}

// the farthest depth last frame's shadow had over texels [p_lo, p_hi] of
// physical page p_page (its local texels), from the HZB mip where they span at most two
float page_farthest(uint p_page, uvec2 p_lo, uvec2 p_hi) {
	uvec2 corner = uvec2(p_page % shadow.pool.y, p_page / shadow.pool.y) * VSM_PAGE_SIZE;
	uint span = max(p_hi.x - p_lo.x, p_hi.y - p_lo.y) + 1u;
	// HZB mip m holds 2^(m+1) texels a side
	int mip = clamp(int(ceil(log2(float(span)))) - 1, 0, int(VSM_HZB_MIPS) - 1);
	ivec2 a = ivec2(corner + p_lo) >> (mip + 1);
	ivec2 b = ivec2(corner + p_hi) >> (mip + 1);
	return min(min(texelFetch(shadow_hzb, a, mip).r, texelFetch(shadow_hzb, ivec2(b.x, a.y), mip).r),
			min(texelFetch(shadow_hzb, ivec2(a.x, b.y), mip).r, texelFetch(shadow_hzb, b, mip).r));
}

// Hidden behind last frame's shadow casters (one-pass HZB test): the
// sphere, in last frame's light space and level, is farther from the sun
// than everything drawn over it in every page it covers. Pages last frame
// didn't map count as visible; so does a sphere over more than 2 x 2 pages.
bool behind_shadow_hzb(uint p_instance, vec3 p_c, float p_r) {
	if (shadow.previous.w == 0.0) {
		return false;
	}
	uint level = instance_level(p_instance);
	mat4 proj = previous_shadow_views[level].proj;
	vec3 c = p_c + shadow.previous.xyz;
	vec2 centre = (proj * vec4(c, 1.0)).xy;
	vec2 reach = p_r * vec2(length(proj_row(proj, 0).xyz), length(proj_row(proj, 1).xyz));
	vec2 lo = ((centre - reach) * 0.5 + 0.5) * VSM_TEXELS_XY;
	vec2 hi = ((centre + reach) * 0.5 + 0.5) * VSM_TEXELS_XY;
	if (any(lessThan(lo, vec2(0.0))) || any(greaterThanEqual(hi, vec2(VSM_TEXELS_XY)))) {
		return false;
	}
	uvec2 texel_lo = uvec2(lo), texel_hi = uvec2(hi);
	uvec2 page_lo = texel_lo / VSM_PAGE_SIZE, page_hi = texel_hi / VSM_PAGE_SIZE;
	if (any(greaterThan(page_hi - page_lo, uvec2(1u)))) {
		return false;
	}
	// nearest the sun: toward +z, larger depth
	float nearest = (proj * vec4(c + vec3(0.0, 0.0, p_r), 1.0)).z;
	for (uint y = page_lo.y; y <= page_hi.y; y++) {
		for (uint x = page_lo.x; x <= page_hi.x; x++) {
			uint page = previous_page_table[page_index(level, uvec2(x, y))];
			if (page == NO_PAGE) {
				return false;
			}
			uvec2 first = uvec2(x, y) * VSM_PAGE_SIZE;
			uvec2 from = max(texel_lo, first) - first, to = min(texel_hi, first + VSM_PAGE_SIZE - 1u) - first;
			if (nearest >= page_farthest(page, from, to)) {
				return false;
			}
		}
	}
	return true;
}

// Hidden behind the depth the pyramid holds: the sphere's nearest depth
// (its box's nearest corner) is farther than the farthest depth anywhere
// in its rectangle, both through p_to_clip (this view's, or last frame's
// for last frame's pyramid).
bool behind_depth(vec3 p_c, float p_r, mat4 p_to_clip) {
	vec2 lo = vec2(1e30), hi = vec2(-1e30);
	float nearest_depth = 0.0;
	for (int k = 0; k < 8; k++) {
		vec3 corner = p_c + p_r * vec3((k & 1) != 0 ? 1.0 : -1.0, (k & 2) != 0 ? 1.0 : -1.0, (k & 4) != 0 ? 1.0 : -1.0);
		vec4 clip = p_to_clip * vec4(corner, 1.0);
		if (clip.w < params.lod.z) {
			return false; // reaches the near plane: no rectangle to test
		}
		vec2 ndc = clip.xy / clip.w;
		lo = min(lo, ndc);
		hi = max(hi, ndc);
		nearest_depth = max(nearest_depth, clip.z / clip.w); // reverse-z: nearer is larger
	}
	// the rectangle in pyramid texels, then the level where it spans at most two
	vec2 t_lo = max((lo * 0.5 + 0.5) * params.viewport.xy * params.pyramid.z, vec2(0.0));
	vec2 t_hi = min((hi * 0.5 + 0.5) * params.viewport.xy * params.pyramid.z, params.pyramid.xy - 1.0);
	if (any(greaterThan(t_lo, t_hi))) {
		return false;
	}
	float span = max(t_hi.x - t_lo.x, t_hi.y - t_lo.y);
	int level = int(ceil(log2(max(span, 1.0))));
	if (level >= int(params.counts.z)) {
		return false;
	}
	ivec2 a = ivec2(t_lo) >> level;
	ivec2 b = ivec2(t_hi) >> level;
	float farthest = min(min(texelFetch(pyramid, a, level).r, texelFetch(pyramid, ivec2(b.x, a.y), level).r),
			min(texelFetch(pyramid, ivec2(a.x, b.y), level).r, texelFetch(pyramid, b, level).r));
	return nearest_depth < farthest;
}

layout(push_constant, std430) uniform Push {
	uint seed; // the first level: each instance (then its roots), not a queue
	uint pass; // PASS_ONE, or the camera's PASS_MAIN then PASS_POST
	uint previous; // PASS_MAIN: last frame's depth pyramid is there to test (1) or not (0)
	uint pad;
} p;

// a shadow or voxel pass, tested once (the shadow against last frame's HZB)
const uint PASS_ONE = 0u;
// the camera's main pass: against last frame's depth (the pyramid bound),
// what that hides queued for the post pass
const uint PASS_MAIN = 1u;
// the camera's post pass: the main pass's queue, against this frame's depth
const uint PASS_POST = 2u;

// the sphere misses the voxel region
bool outside_region(vec3 p_c, float p_r) {
	vec3 lo = vec3(params.voxel_from.xyz), hi = lo + vec3(params.voxel_size.xyz);
	vec3 nearest = clamp(p_c, lo, hi);
	return dot(nearest - p_c, nearest - p_c) > p_r * p_r;
}

// Outside the view (the voxel region), or in a shadow pass over nothing it
// draws into or behind last frame's shadow.
bool culled(uint p_instance, vec3 p_c, float p_r) {
	if (voxel_pass()) {
		return outside_region(p_c, p_r);
	}
	if (outside_view(p_instance, p_c, p_r)) {
		return true;
	}
	if (!shadow_pass()) {
		return false;
	}
	if (instance_wind(p_instance) && moving_unseen(p_instance, p_c, p_r)) {
		return true;
	}
	return over_no_page(p_instance, p_c, p_r) || behind_shadow_hzb(p_instance, p_c, p_r);
}

// the whole instance culled, tested once before its roots
bool instance_culled(uint p_instance) {
	vec3 origin = to_view(p_instance, vec3(0.0));
	return culled(p_instance, origin, culled_radius(p_instance, vec4(0.0, 0.0, 0.0, instance_radius(p_instance))));
}

// Culled or hidden; in the camera's main pass, what last frame's depth
// hides is queued as p_item (instance, kind and index) and counts hidden.
bool hidden(uint p_instance, vec4 p_bounds, uint p_item) {
	vec3 centre = to_view(p_instance, p_bounds.xyz);
	float radius = culled_radius(p_instance, p_bounds);
	if (culled(p_instance, centre, radius)) {
		return true;
	}
	if (voxel_pass() || shadow_pass()) {
		return false;
	}
	if (p.pass == PASS_POST) {
		return behind_depth(centre, radius, params.proj);
	}
	if (p.previous == 0u || !behind_depth(centre, radius, params.to_previous_clip)) {
		return false;
	}
	uint slot = atomicAdd(occluded_count, 1u);
	if (slot < params.walk.x) {
		occluded[slot] = uvec2(p_instance, p_item);
	} else {
		atomicAdd(dropped_count, 1u);
	}
	return true;
}

uint item(uint p_kind, uint p_index) {
	return (p_kind << ITEM_KIND_SHIFT) | p_index;
}

// one visible entry, drawn into window p_window (see visible_pages) in a shadow pass
void add_visible(uint p_instance, uint p_cluster, uint p_window) {
	uint slot = atomicAdd(visible_count, 1u);
	if (slot >= params.counts.y) {
		atomicAdd(dropped_count, 1u);
		return;
	}
	visible[slot] = uvec2(p_instance, p_cluster);
	if (shadow_pass()) {
		visible_pages[slot] = p_window;
	}
}

// The cluster's pages in its clipmap level (lo, hi) inclusive, from its
// bounds; empty (lo > hi) where it is outside the level.
uvec4 cluster_pages(uint p_instance, vec4 p_bounds) {
	uint level = instance_level(p_instance);
	mat4 proj = shadow_views[level].proj;
	vec3 centre = to_view(p_instance, p_bounds.xyz);
	float radius = culled_radius(p_instance, p_bounds);
	vec2 at = (proj * vec4(centre, 1.0)).xy;
	vec2 reach = radius * vec2(length(proj_row(proj, 0).xyz), length(proj_row(proj, 1).xyz));
	vec2 lo = ((at - reach) * 0.5 + 0.5) * float(VSM_PAGES_XY);
	vec2 hi = ((at + reach) * 0.5 + 0.5) * float(VSM_PAGES_XY);
	if (any(lessThan(hi, vec2(0.0))) || any(greaterThanEqual(lo, vec2(VSM_PAGES_XY)))) {
		return uvec4(1u, 1u, 0u, 0u);
	}
	return uvec4(uvec2(max(lo, vec2(0.0))), uvec2(min(hi, vec2(VSM_PAGES_XY - 1u))));
}

// raster windows lie on multiples of RASTER_WINDOW_PAGES, so the page
// pyramid's mip at that size says whether a window has any page mapped
const uint WINDOW_MIP = 3u;

// the cluster draws into a page whose flags are p_asked: what moves into
// one a screen pixel asked for (its shadow is seen only there; its layer
// of what moves is drawn anew each frame), what doesn't into one taken this frame
bool draws_into(uint p_instance, uint p_asked) {
	if (instance_wind(p_instance)) {
		return (p_asked & PAGE_DETAIL) != 0u;
	}
	return (p_asked & drawn_page_flags(p_instance)) != 0u && (p_asked & PAGE_UNCACHED) != 0u;
}

// One visible entry for window p_window's pages within p_pages, clipped to
// those it draws into; none if none is.
void draw_window(uint p_instance, uint p_cluster, uvec2 p_window, uvec4 p_pages) {
	uint level = instance_level(p_instance);
	uvec2 lo = max(p_window * RASTER_WINDOW_PAGES, p_pages.xy);
	uvec2 hi = min(p_window * RASTER_WINDOW_PAGES + RASTER_WINDOW_PAGES - 1u, p_pages.zw);
	uvec2 first = hi, last = lo;
	bool any_mapped = false;
	for (uint y = lo.y; y <= hi.y; y++) {
		for (uint x = lo.x; x <= hi.x; x++) {
			uint page = page_table[page_index(level, uvec2(x, y))];
			if (page == NO_PAGE || !draws_into(p_instance, page_mip(level, 0u, uvec2(x, y)))) {
				continue;
			}
			first = min(first, uvec2(x, y));
			last = max(last, uvec2(x, y));
			any_mapped = true;
		}
	}
	if (any_mapped) {
		add_visible(p_instance, p_cluster, first.x | (first.y << 7) | (last.x << 14) | (last.y << 21));
	}
}

// A cluster to draw: in the camera's view or a voxel pass, once; in a
// shadow pass, once per raster window of its pages with any mapped.
void draw(uint p_instance, uint p_cluster) {
	if (!shadow_pass()) {
		add_visible(p_instance, p_cluster, 0u);
		return;
	}
	uvec4 pages = cluster_pages(p_instance, clusters[p_cluster].bounds);
	uint level = instance_level(p_instance);
	uvec4 windows = pages / RASTER_WINDOW_PAGES;
	// what moves: into pages a screen pixel asked for; what doesn't: into its pages taken this frame
	bool moving = instance_wind(p_instance);
	uint flags = moving ? PAGE_DETAIL : drawn_page_flags(p_instance);
	uint needed = moving ? PAGE_DETAIL : PAGE_UNCACHED;
	for (uint y = windows.y; y <= windows.w; y++) {
		for (uint x = windows.x; x <= windows.z; x++) {
			uint window = page_mip(level, WINDOW_MIP, uvec2(x, y));
			if ((window & flags) == 0u || (window & needed) == 0u) {
				continue;
			}
			draw_window(p_instance, p_cluster, uvec2(x, y), pages);
		}
	}
}

// The part placed by p_placement, in p_instance's frame, as a new instance
// whose root node the next level walks; a full list counts it dropped.
void place(uint p_instance, uint p_placement) {
	uint slot = atomicAdd(placed_count, 1u);
	if (slot >= params.walk.z) {
		atomicAdd(dropped_count, 1u);
		return;
	}
	Instance parent = instances[p_instance];
	Placement where = placements[p_placement];
	Instance child;
	for (int r = 0; r < 3; r++) {
		vec3 row = parent.rows[r].xyz;
		child.rows[r] = vec4(dot(row, vec3(where.rows[0].x, where.rows[1].x, where.rows[2].x)),
				dot(row, vec3(where.rows[0].y, where.rows[1].y, where.rows[2].y)),
				dot(row, vec3(where.rows[0].z, where.rows[1].z, where.rows[2].z)),
				dot(row, vec3(where.rows[0].w, where.rows[1].w, where.rows[2].w)) + parent.rows[r].w);
	}
	// a part keeps its parent's level and root
	child.scale = vec4(parent.scale.x * uintBitsToFloat(where.info.y), parent.scale.yzw);
	uint instance = params.counts.x + slot;
	instances[instance] = child;
	uint queued = atomicAdd(out_count, 1u);
	if (queued >= params.walk.x) {
		atomicAdd(dropped_count, 1u);
		return;
	}
	out_items[queued] = uvec2(instance, where.info.x);
}

// A cluster of a group being drawn (its group's LOD already passed).
void visit_cluster(uint p_instance, uint p_cluster) {
	Cluster cluster = clusters[p_cluster];
	uint placement = floatBitsToUint(cluster.errors.w);
	if (placement != NO_PLACEMENT) {
		// it draws nothing itself: the part is walked at the placement
		if (!hidden(p_instance, cluster.bounds, item(ITEM_CLUSTER, p_cluster))) {
			place(p_instance, placement);
		}
		return;
	}
	if (error_pixels(p_instance, cluster.lod_bounds, cluster.errors.x) > params.lod.y) {
		return; // too coarse: finer clusters stand for it
	}
	if (!hidden(p_instance, cluster.bounds, item(ITEM_CLUSTER, p_cluster))) {
		draw(p_instance, p_cluster);
	}
}

void visit_group(uint p_instance, uint p_group) {
	Group group = groups[p_group];
	if (error_pixels(p_instance, group.lod_bounds, uintBitsToFloat(group.info.z)) <= params.lod.y) {
		return; // its coarser parent is fine enough
	}
	if (hidden(p_instance, group.bounds, item(ITEM_GROUP, p_group))) {
		return;
	}
	for (uint c = group.info.x; c < group.info.x + group.info.y; c++) {
		visit_cluster(p_instance, c);
	}
}

// a node: its groups visited at a leaf, else its children queued for the next level
void visit_node(uint p_instance, uint p_node) {
	Node node = nodes[p_node];
	if (error_pixels(p_instance, node.lod_bounds, uintBitsToFloat(node.info.w)) <= params.lod.y) {
		return; // every parent below is fine enough: nothing below is drawn
	}
	if (hidden(p_instance, node.bounds, item(ITEM_NODE, p_node))) {
		return;
	}
	if (node.info.z != 0u) {
		for (uint g = node.info.x; g < node.info.x + node.info.y; g++) {
			visit_group(p_instance, g);
		}
		return;
	}
	for (uint k = 0u; k < node.info.y; k++) {
		uint slot = atomicAdd(out_count, 1u);
		if (slot < params.walk.x) {
			out_items[slot] = uvec2(p_instance, node.info.x + k);
		} else {
			atomicAdd(dropped_count, 1u);
		}
	}
}

// the first level: each instance culled once, then its roots visited
void seed(uint p_instance) {
	if (p_instance >= params.counts.x || instance_culled(p_instance)) {
		return;
	}
	uvec4 mesh = instance_mesh(p_instance);
	for (uint r = mesh.x; r < mesh.x + mesh.y; r++) {
		visit_node(p_instance, roots[r]);
	}
}

void main() {
	uint i = gl_GlobalInvocationID.x;
	if (p.seed != 0u) {
		seed(i);
		return;
	}
	if (i >= min(in_count, params.walk.x)) {
		return;
	}
	uvec2 entry = in_items[i];
	// the post pass's first level reads the main pass's queue: groups and clusters too
	uint kind = entry.y >> ITEM_KIND_SHIFT;
	uint index = entry.y & ITEM_INDEX_MASK;
	if (kind == ITEM_GROUP) {
		visit_group(entry.x, index);
		return;
	}
	if (kind == ITEM_CLUSTER) {
		visit_cluster(entry.x, index);
		return;
	}
	visit_node(entry.x, index);
}
