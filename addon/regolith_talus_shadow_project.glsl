#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The sun's shadow on screen from its virtual shadow map, for a
// directional light: a screen-space ray first, to get clear of the
// receiver, then rays traced through the shadow map: toward random points
// of the sun's disc, each stepping through the shadow map from its far end
// back to the receiver, an occluder found where the ray passes behind the
// stored depth. The share of rays that get through is the shadow. Foliage
// (double-sided and voxel surfaces) is traced without a normal offset or
// back-face test, with a fixed ray offset.

#extension GL_KHR_shader_subgroup_vote : require

layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

#include "regolith_talus_shadow.glsli"

layout(push_constant, std430) uniform Push {
	uvec4 others; // x: other Talus nodes' surfaces may be on screen (1) or not
} push;

// directional shadow defaults
const uint SHADOW_RAYS = 7u; // the most rays a pixel traces toward the sun
const int SAMPLES_PER_RAY = 8; // shadow map samples along each ray
const uint EARLY_STOP_RAY = 1u; // from this ray on, pixels traced together stop once all are fully lit
const float RAY_LENGTH_SCALE = 1.5; // a ray's length, of the distance to the camera
const float TEXEL_DITHER_SCALE = 2.0; // how far ray starts are spread, hiding the map's texels
const float EXTRAPOLATE_MAX_SLOPE_M = 0.05; // the steepest an occluder is carried on behind itself
const float SCREEN_RAY_LENGTH = 0.015; // the screen-space ray's length, of the scene depth
const int SCREEN_RAY_SAMPLES = 4;
const float NORMAL_BIAS = 0.0005; // how far a ray starts off its surface, of the distance to the camera
const float MIN_NORMAL_BIAS_M = 0.0002; // 0.02 cm
const float BACKFACE_MIN_SIN = 0.1; // about 5 degrees of slack for normals
const float DEPTH_SLOPE_CLAMP = 0.05; // of the slope bias, in depth per uv
const float DEPTH_COMPARE_SLACK = 1.05; // the relative slack of a depth compare
const float DEPTH_HISTORY_NOT_SET = -10000.0;

// ---- noise (a hash in place of blue noise) ----

uint hash(uint p_x) {
	p_x ^= p_x >> 16;
	p_x *= 0x7feb352du;
	p_x ^= p_x >> 15;
	p_x *= 0x846ca68bu;
	return p_x ^ (p_x >> 16);
}

vec2 hash2(ivec2 p_pixel) {
	uint h = hash(uint(p_pixel.x) ^ hash(uint(p_pixel.y)));
	return vec2(h & 0xffffu, h >> 16) / 65536.0;
}

// interleaved gradient noise [Jimenez 2014]
float pixel_noise(ivec2 p_pixel) {
	return fract(52.9829189 * fract(dot(vec2(p_pixel), vec2(0.06711056, 0.00583715))));
}

// per ray, random numbers for its point on the sun's disc (xy) and its texel dither (zw)
vec4 ray_random(ivec2 p_pixel, uint p_ray) {
	const vec2 R2 = vec2(0.754877669, 0.569840296);
	ivec2 a = ivec2(fract(float(p_ray) * R2) * 1024.0);
	ivec2 b = ivec2(fract(float(p_ray + SHADOW_RAYS) * R2) * 1024.0);
	return vec4(hash2(p_pixel + a), hash2(p_pixel + b));
}

// the unit square onto the unit disc, evenly: squares become rings [Shirley and Chiu 1997]
vec2 disc_point(vec2 p_e) {
	vec2 p = 2.0 * p_e - 0.99999994;
	vec2 a = abs(p);
	float lo = min(a.x, a.y), hi = max(a.x, a.y);
	float phi = (3.14159265 / 4.0) * (lo / (hi + 5.42101086243e-20) + 2.0 * float(a.y >= a.x));
	return vec2(cos(phi), sin(phi)) * sign(p) * hi;
}

// ---- sampling the clipmap ----

// Where level p_from's uv falls in level p_to.
vec2 level_uv_from(uint p_from, uint p_to, vec2 p_uv) {
	vec4 a = shadow_views[p_from].info, b = shadow_views[p_to].info;
	vec2 light = (p_uv - 0.5) * 4.0 * a.x + a.zw;
	return (light - b.zw) / (4.0 * b.x) + 0.5;
}

// The stored depth at level p_level's uv, in that level's depth: from the
// level itself, or the next coarser with a page mapped there; false where
// none has one.
bool sample_depth(uint p_level, vec2 p_uv, out float r_depth) {
	for (uint level = p_level; level < level_count(); level++) {
		vec2 uv = level_uv_from(p_level, level, p_uv);
		if (!inside_level(uv)) {
			return false;
		}
		ivec2 texel = pool_texel(level, ivec2(uv * VSM_TEXELS_XY));
		if (texel.x < 0) {
			continue;
		}
		float depth = pool_depth(texel);
		// through light space z: each level's depth has its own centre and scale
		float z = (depth - shadow_views[level].proj[3][2]) / shadow_views[level].proj[2][2];
		r_depth = z * shadow_views[p_level].proj[2][2] + shadow_views[p_level].proj[3][2];
		return true;
	}
	return false;
}

// The finest level with a page mapped at p_light, from p_level up.
uint mapped_level(uint p_level, vec3 p_light) {
	for (uint level = p_level; level < level_count(); level++) {
		vec2 uv = level_uvz(level, p_light).xy;
		if (!inside_level(uv)) {
			break;
		}
		if (page_table[page_at(level, uv)] != NO_PAGE) {
			return level;
		}
	}
	return level_count();
}

// ---- the rays ----

// Steps the ray from its far end back to the start: true when it is found
// to pass behind an occluder.
bool is_ray_blocked(uint p_level, vec3 p_start_uvz, vec3 p_step_uvz, float p_extrapolate_slope, float p_step_offset) {
	float history = DEPTH_HISTORY_NOT_SET;
	float history_time = -1.0;
	float slope = 0.0;
	float previous_reference = -1.0;
	const float time_scale = -1.0 / float(SAMPLES_PER_RAY);
	float time_bias = 1.0 + (1.0 - p_step_offset) * time_scale;
	for (int i = 0; i <= SAMPLES_PER_RAY; i++) {
		float u = time_scale * float(i) + time_bias;
		float time = i == SAMPLES_PER_RAY ? 0.0 : u * u;
		vec3 uvz = p_start_uvz + p_step_uvz * time;
		float reference = uvz.z;
		float depth;
		if (!sample_depth(p_level, uvz.xy, depth)) {
			continue;
		}
		if (history == DEPTH_HISTORY_NOT_SET) {
			// the first sample: a plain depth compare
			history = depth;
			history_time = time;
			if (depth > reference) {
				return true;
			}
			previous_reference = reference;
			continue;
		}
		float tolerance = abs(reference - previous_reference) * DEPTH_COMPARE_SLACK;
		bool behind = depth - reference > tolerance;
		float compared = depth;
		float since = time - history_time;
		if (behind) {
			compared = slope * since + history; // extrapolate the occluder behind which the ray went
		} else if (depth != history) {
			slope = clamp((depth - history) / since, -p_extrapolate_slope, p_extrapolate_slope);
			history = depth;
			history_time = time;
		}
		float half_tolerance = 0.5 * tolerance;
		if (abs(reference - compared + half_tolerance) < half_tolerance) {
			return true;
		}
		previous_reference = reference;
	}
	return false;
}

// How far toward the sun the ray can start, clear of the receiver on screen.
float screen_ray_cast(vec3 p_view, vec3 p_direction, float p_length, float p_dither) {
	vec4 start_clip = params.proj * vec4(p_view, 1.0);
	vec4 end_clip = params.proj * vec4(p_view + p_direction * p_length, 1.0);
	vec3 start = start_clip.xyz / start_clip.w;
	vec3 step = end_clip.xyz / end_clip.w - start;
	const float STEP = 1.0 / float(SCREEN_RAY_SAMPLES);
	float time = (p_dither - 0.5) * STEP + STEP;
	ivec2 start_pixel = ivec2((start.xy * 0.5 + 0.5) * params.viewport.xy);
	float start_depth = screen_depth(start_pixel);
	for (int i = 0; i < SCREEN_RAY_SAMPLES; i++) {
		vec3 at = start + step * time;
		ivec2 pixel = clamp(ivec2((at.xy * 0.5 + 0.5) * params.viewport.xy), ivec2(0), ivec2(params.viewport.xy) - 1);
		float depth = screen_depth(pixel);
		// past the start pixel, behind what is drawn there: back up a little
		if (depth != start_depth && at.z < depth) {
			return p_length * max(0.0, time - 1.5 * STEP);
		}
		time += STEP;
	}
	return p_length;
}

// The receiver's normal in uv and depth of a level: the slope a texel's
// dither moves the depth by.
vec2 depth_slope_uv(uint p_level, vec3 p_light_normal) {
	mat4 proj = shadow_views[p_level].proj;
	vec3 n = p_light_normal / vec3(0.5 * proj[0][0], 0.5 * proj[1][1], proj[2][2]);
	if (abs(n.z) < 1e-20) {
		return vec2(0.0);
	}
	return clamp(-n.xy / n.z, -DEPTH_SLOPE_CLAMP, DEPTH_SLOPE_CLAMP);
}

// The share of the sun reaching p_view.
float trace_directional(ivec2 p_pixel, vec3 p_view, vec3 p_normal, bool p_foliage) {
	vec3 sun = params.sun.xyz;
	float source_radius = shadow.clipmap.w;
	float distance = length(p_view);
	if (!p_foliage && dot(p_normal, sun) < -max(source_radius, BACKFACE_MIN_SIN)) {
		return 0.0; // facing away: its own back shadows it
	}
	vec3 view = p_view;
	float noise = pixel_noise(p_pixel);
	float ray_offset = SCREEN_RAY_LENGTH * -p_view.z;
	if (!p_foliage) {
		view += p_normal * max(MIN_NORMAL_BIAS_M, NORMAL_BIAS * distance / params.proj[0][0]);
		ray_offset = screen_ray_cast(view, sun, ray_offset, noise);
	}
	vec3 light = to_light(view);
	uint level = mapped_level(clipmap_level(view), light);
	if (level >= level_count()) {
		return 1.0; // beyond the clipmap: lit
	}
	mat4 proj = shadow_views[level].proj;
	vec3 to_uvz = vec3(0.5 * proj[0][0], 0.5 * proj[1][1], proj[2][2]);
	float absolute_level = shadow.clipmap.x + float(level);
	float dither = (0.5 / VSM_TEXELS_XY) * TEXEL_DITHER_SCALE * distance * CLIPMAP_UNITS_PER_METRE /
			exp2(absolute_level - shadow.clipmap.z);
	vec2 slope = depth_slope_uv(level, to_light(p_normal));
	float ray_length = RAY_LENGTH_SCALE * distance;
	float extrapolate_slope = abs(EXTRAPOLATE_MAX_SLOPE_M * to_uvz.z);
	uint misses = 0u;
	uint ray = 0u;
	for (; ray < SHADOW_RAYS; ray++) {
		vec4 random = ray_random(p_pixel, ray);
		// toward a point of the sun's disc; the sun is +z in light space
		vec3 direction = normalize(vec3(disc_point(random.xy) * source_radius, 1.0));
		vec2 texel_offset = (random.zw - 0.5) * dither;
		vec3 start = level_uvz(level, light + direction * ray_offset);
		float bias = max(0.0, 2.0 * max(0.0, dot(slope, texel_offset)) - abs(ray_offset * to_uvz.z));
		start += vec3(texel_offset, bias);
		bool hit = is_ray_blocked(level, start, direction * ray_length * to_uvz, extrapolate_slope, noise);
		misses += hit ? 0u : 1u;
		// adaptive: every lane missed the first ray, or every lane hit them all so far
		if (ray == 0u && subgroupAll(!hit)) {
			break;
		}
		if (ray >= EARLY_STOP_RAY && subgroupAll(misses == 0u)) {
			break;
		}
	}
	return float(misses) / float(min(ray + 1u, SHADOW_RAYS));
}

// ---- the receiver ----

// Godot's surfaces: the normal from the depth around, the nearer side each way
vec3 depth_normal(ivec2 p_pixel, vec3 p_view) {
	vec3 sides[4];
	ivec2 offsets[4] = ivec2[](ivec2(1, 0), ivec2(-1, 0), ivec2(0, 1), ivec2(0, -1));
	for (int k = 0; k < 4; k++) {
		ivec2 at = clamp(p_pixel + offsets[k], ivec2(0), ivec2(params.viewport.xy) - 1);
		sides[k] = view_position(vec2(at) + 0.5, screen_depth(at)) - p_view;
	}
	vec3 dx = abs(sides[0].z) < abs(sides[1].z) ? sides[0] : -sides[1];
	vec3 dy = abs(sides[2].z) < abs(sides[3].z) ? sides[2] : -sides[3];
	vec3 n = normalize(cross(dx, dy));
	return dot(n, p_view) > 0.0 ? -n : n;
}

void main() {
	ivec2 pix = ivec2(gl_GlobalInvocationID.xy);
	if (pix.x >= int(params.viewport.x) || pix.y >= int(params.viewport.y)) {
		return;
	}
	float depth = screen_depth(pix);
	float lit = imageLoad(shadow_mask, pix).r; // by the Talus nodes before this one
	if (depth <= 0.0 || lit <= 0.0) {
		return; // the sky, or in shadow already
	}
	vec3 view = view_position(vec2(pix) + 0.5, depth);
	VisibleSurface surface;
	vec3 normal;
	bool foliage = false;
	if (visible_surface(pix, surface) && surface.depth >= texelFetch(scene_depth, pix, 0).r) {
		Cluster c = clusters[surface.entry.y];
		normal = surface.normal;
		foliage = is_voxel(c) || cluster_material(c).flags.x != 0u;
	} else {
		normal = depth_normal(pix, view);
		// perhaps another node's leaf, which its own back doesn't shadow
		foliage = push.others.x != 0u && dot(normal, params.sun.xyz) < 0.0;
	}
	imageStore(shadow_mask, pix, vec4(lit * trace_directional(pix, view, normal, foliage)));
}
