shader_type spatial;
// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.
render_mode cull_disabled, diffuse_burley, specular_schlick_ggx, motion_vectors_rigid, ambient_light_disabled;

// Regolith's terrain: clipmap rings of a cube-sphere (RegolithBody::
// draw_clipmap), lit by the sun and the air per point. What the
// ground looks like is the surface, inlined at the marker below.

#include "res://addons/regolith/regolith_ground_common.gdshaderinc"

// Per ring, set by RegolithBody::draw_clipmap.
instance uniform vec4 u_center; // ring centre (push frame), r_center
instance uniform vec4 u_qc; // warped cube point of the centre, |q|
instance uniform vec4 u_cc; // centre cube point (lattice), m
instance uniform vec4 u_ccos; // cos(pi/4 * centre / m), stride
instance uniform vec4 u_ring; // grid min corner (face0 lattice), level, face0
instance uniform vec4 u_debug; // ring, quads, rho_c, skirt depth
instance uniform vec4 u_hole; // finer ring's footprint, grid steps
// 0 to 1 as a newly shown ring blends from the coarser one's shape
instance uniform float u_fade = 1.0;

uniform sampler2DArray heights : filter_nearest, repeat_disable;
// (layer or -1, tx, ty) per face, level and tile mod page_window
uniform sampler2D page_table : filter_nearest, repeat_disable;
uniform int page_window = 8;
uniform int clip_quads = 256;
// Per ring r (layer r): heights at its grid points, horizon and
// geology at a quarter of that, toroidal (absolute step mod size)
// ring_geo[r]: grid min corner (face0 lattice), stride, level;
// stride 0: no such ring
uniform vec4 ring_geo[24];
uniform sampler2DArray ring_heights : filter_linear, repeat_enable;
uniform sampler2DArray ring_horizon_a : filter_linear, repeat_enable;
uniform sampler2DArray ring_horizon_b : filter_linear, repeat_enable;
uniform sampler2DArray ring_geology : filter_linear, repeat_enable;
uniform int ring_size = 260;
uniform int ring_qsize = 68;
uniform sampler2DArray geology : filter_linear, repeat_disable;
// Terrain shadows: horizon angles in 8 grid directions
uniform sampler2DArray horizon_a : filter_linear, repeat_disable;
uniform sampler2DArray horizon_b : filter_linear, repeat_disable;
uniform int horizon_side = 55;
uniform int intervals = 208;
uniform int border = 2;
uniform int geology_side = 55;
uniform float face_edge_m = 5324000.0;
// 1 rings, 2 morph, 3 normals, 4 terrain shadow, 5 dug ground's mask
uniform int debug_mode = 0;
uniform vec3 u_eye; // main camera, push-frame metres

// Dug ground (RegolithVolume): edited chunks of the body-fixed lattice
// round the camera, 1 where the generated ground gives way to their meshes
uniform highp sampler3D volume_mask : filter_nearest, repeat_disable;
uniform int volume_chunks = 0; // per side of volume_mask; 0: nothing dug
uniform vec3 volume_offset; // the push anchor from volume_mask's first chunk, body-fixed m
const float VOLUME_CHUNK_M = 16.0; // regolith/volume_edits.hpp CHUNK_M
const float VOLUME_VOXEL_M = 1.0; // and VOXEL_M
varying vec3 v_model; // the vertex, node space

varying vec2 v_g; // data units from the ring's min corner
varying vec2 v_local; // face metres from the ring centre
varying vec2 v_past; // face0 grid steps past face0's edges per axis: > 0 outside
varying float v_rho;
varying vec3 v_ts; // position per data unit along grid x
varying vec3 v_tt; // and along grid y
varying vec3 v_up;
varying float v_morph;

const float QP = 0.7853981633974483;
// ground facing the eye less than this (cos) is turned away from it
const float BACK_FACE_COS = 0.0;
// regolith/cube.cpp's face axes: f normal, u x v == f
const ivec3 FA_F[6] = { ivec3(1, 0, 0), ivec3(-1, 0, 0), ivec3(0, 1, 0), ivec3(0, -1, 0), ivec3(0, 0, 1), ivec3(0, 0, -1) };
const ivec3 FA_U[6] = { ivec3(0, 1, 0), ivec3(0, -1, 0), ivec3(-1, 0, 0), ivec3(1, 0, 0), ivec3(0, 1, 0), ivec3(0, 1, 0) };
const ivec3 FA_V[6] = { ivec3(0, 0, 1), ivec3(0, 0, 1), ivec3(0, 0, 1), ivec3(0, 0, 1), ivec3(-1, 0, 0), ivec3(1, 0, 0) };

int idot(ivec3 a, ivec3 b) {
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

float texel(int layer, ivec2 ij) {
	return texelFetch(heights, ivec3(ij + ivec2(border), layer), 0).r;
}

float bilinear(int layer, vec2 ij) {
	vec2 f = floor(ij);
	vec2 t = ij - f;
	ivec2 i0 = ivec2(f);
	float a = texel(layer, i0);
	float b = texel(layer, i0 + ivec2(1, 0));
	float c = texel(layer, i0 + ivec2(0, 1));
	float d = texel(layer, i0 + ivec2(1, 1));
	return mix(mix(a, b, t.x), mix(c, d, t.x), t.y);
}

// One unfolded axis x (cube units, int + small float) walked over
// the cube: along-axis a and normal f, and their rates per x.
// RegolithBody's walk() in C++ does the same.
void walk(int xi, float xf, int m, out int ai, out float af, out int fi, out float ff, out vec2 rate) {
	xi = clamp(xi, -5 * m, 5 * m);
	float over = float(xi - m) + xf;
	float under = float(-m - xi) - xf;
	if (over > 0.0) {
		if (over <= float(2 * m)) {
			ai = m; af = 0.0; fi = 2 * m - xi; ff = -xf; rate = vec2(0.0, -1.0);
		} else {
			ai = 4 * m - xi; af = -xf; fi = -m; ff = 0.0; rate = vec2(-1.0, 0.0);
		}
	} else if (under > 0.0) {
		if (under <= float(2 * m)) {
			ai = -m; af = 0.0; fi = 2 * m + xi; ff = xf; rate = vec2(0.0, 1.0);
		} else {
			ai = -4 * m - xi; af = -xf; fi = -m; ff = 0.0; rate = vec2(-1.0, 0.0);
		}
	} else {
		ai = xi; af = xf; fi = m; ff = 0.0; rate = vec2(1.0, 0.0);
	}
}

// Cube point (int part pi, float part pf) of face0 grid point g,
// folded past the face edges; ex, ey: cube units per grid unit.
void fold_grid(ivec2 gi, vec2 gf, int m, int face, out ivec3 pi, out vec3 pf, out vec3 ex, out vec3 ey) {
	int ui; int fi; int vi;
	float uf; float ff; float vf;
	vec2 ru; vec2 rv;
	walk(2 * gi.x - m, 2.0 * gf.x, m, ui, uf, fi, ff, ru);
	int yi = 2 * gi.y - m;
	float yf = 2.0 * gf.y;
	if (ru.x == 1.0) {
		walk(yi, yf, m, vi, vf, fi, ff, rv);
	} else {
		// past a corner: the rest folds into the normal axis
		float over = float(yi - m) + yf;
		float under = float(-m - yi) - yf;
		vi = yi; vf = yf; rv = vec2(1.0, 0.0);
		if (over > 0.0) {
			vi = m; vf = 0.0; fi -= yi - m; ff -= yf; rv = vec2(0.0, -1.0);
		} else if (under > 0.0) {
			vi = -m; vf = 0.0; fi -= -m - yi; ff += yf; rv = vec2(0.0, -1.0);
		}
	}
	ivec3 F = FA_F[face];
	ivec3 U = FA_U[face];
	ivec3 V = FA_V[face];
	pi = F * fi + U * ui + V * vi;
	pf = vec3(F) * ff + vec3(U) * uf + vec3(V) * vf;
	ex = 2.0 * (vec3(U) * ru.x + vec3(F) * ru.y);
	ey = 2.0 * (vec3(V) * rv.x + vec3(F) * rv.y);
}

// The lowest-index face holding the cube point (canonical_sample)
int canon_face(ivec3 pi, vec3 pf, int m, int fallback) {
	for (int k = 0; k < 6; k++) {
		if (idot(FA_F[k], pi) == m && dot(vec3(FA_F[k]), pf) == 0.0) {
			return k;
		}
	}
	return fallback;
}

int page_of(int level, int face, ivec2 t) {
	vec4 e = texelFetch(page_table, ivec2(face * page_window + t.x % page_window, level * page_window + t.y % page_window), 0);
	return (e.r >= 0.0 && int(e.g) == t.x && int(e.b) == t.y) ? int(e.r) : -1;
}

// The finest resident page at or above level holding face point
// g (int gi + float gf): its layer, the point in it, levels up.
int find_page(int level, int face, ivec2 gi, vec2 gf, out vec2 ij, out int up) {
	ij = vec2(0.0);
	up = level;
	int found = 0;
	bool done = false;
	for (int d = 0; d <= level; d++) {
		if (!done) {
			int l = level - d;
			int n = 1 << l;
			ivec2 t = clamp(gi / intervals, ivec2(0), ivec2(n - 1));
			int layer = page_of(l, face, t);
			if (layer >= 0) {
				ij = vec2(gi - t * intervals) + gf;
				up = d;
				found = layer;
				done = true;
			} else {
				ivec2 h = gi / 2;
				gf = (vec2(gi - h * 2) + gf) * 0.5;
				gi = h;
			}
		}
	}
	return found;
}

float height(int level, int face, ivec2 gi, vec2 gf) {
	vec2 ij;
	int up;
	int layer = find_page(level, face, gi, gf, ij, up);
	return bilinear(layer, clamp(ij, vec2(-float(border)), vec2(float(intervals + border - 1))));
}

int floor_div(int a, int d) {
	return a >= 0 ? a / d : -((-a + d - 1) / d);
}

// ring r's texture coordinate at absolute grid step ki + kf,
// in units of `per` steps per texel and a toroid of n texels
vec3 ring_uv(int r, ivec2 ki, vec2 kf, int per, int n) {
	ivec2 qi = ivec2(floor_div(ki.x, per), floor_div(ki.y, per));
	vec2 qf = (vec2(ki - qi * per) + kf) / float(per);
	ivec2 w = ((qi % n) + n) % n;
	return vec3((vec2(w) + qf + 0.5) / float(n), float(r));
}

float ring_h(int r, ivec2 ki, vec2 kf) {
	return textureLod(ring_heights, ring_uv(r, ki, kf, 1, ring_size), 0.0).r;
}

// face0 grid point -> canonical face, its lattice point (int +
// float), and the folded cube point's step axes
int canonical(ivec2 gi_u, vec2 gf_u, int m, int face0, out ivec2 cg, out vec2 cgf,
		out ivec3 pi, out vec3 pf, out vec3 ex, out vec3 ey) {
	fold_grid(gi_u, gf_u, m, face0, pi, pf, ex, ey);
	int cf = canon_face(pi, pf, m, face0);
	cg = ivec2((idot(FA_U[cf], pi) + m) / 2, (idot(FA_V[cf], pi) + m) / 2);
	cgf = vec2(dot(vec3(FA_U[cf]), pf), dot(vec3(FA_V[cf]), pf)) * 0.5;
	return cf;
}

void vertex() {
	int nq = clip_quads;
	// a quad that may lie in the finer ring's hole carries its
	// own corners, UV = the quad: collapsed whole when it does
	bool in_hole = UV.x >= 0.0 && UV.x >= u_hole.x && UV.x + 1.0 <= u_hole.z && UV.y >= u_hole.y && UV.y + 1.0 <= u_hole.w;
	if (in_hole) {
		VERTEX = vec3(0.0);
		v_model = vec3(0.0);
		NORMAL = vec3(0.0, 1.0, 0.0);
		v_g = vec2(0.0);
		v_past = vec2(-1.0);
	} else {
		ivec2 k = ivec2(VERTEX.xz);
		bool skirt = VERTEX.y < -0.5;
		int level = int(u_ring.z);
		int face0 = int(u_ring.w);
		int s = int(u_ccos.w);
		int m = int(u_cc.w);
		// odd grid points slide onto even ones over the outer band,
		// reaching them on the edge the coarser ring meets
		float half_n = float(nq) * 0.5;
		float d = max(abs(float(k.x) - half_n), abs(float(k.y) - half_n));
		float morph = clamp((d - 0.7 * half_n) / (0.25 * half_n), 0.0, 1.0);
		// profiler sections: 0 fold, 1 heights, 2 position
		uint t_fold = profile_clock(0);
		vec2 km = vec2(k) - mod(vec2(k), 2.0) * morph;
		vec2 g_rel = km * float(s);
		ivec2 gi_u = ivec2(u_ring.xy) + ivec2(floor(g_rel));
		vec2 gf_u = fract(g_rel);
		ivec3 pi;
		vec3 pf;
		vec3 ex;
		vec3 ey;
		fold_grid(gi_u, gf_u, m, face0, pi, pf, ex, ey);
		// in ints first: exact near the edges, where it is tested
		v_past = max(-(vec2(gi_u) + gf_u), vec2(gi_u - ivec2(m)) + gf_u);
		profile_add(0, t_fold);
		uint t_h = profile_clock(1);
		// this ring's height, morphing toward the next ring's
		int r = int(u_debug.x);
		ivec2 k0 = ivec2(u_ring.xy) / s;
		float h = ring_h(r, k0 + ivec2(floor(km)), fract(km));
		vec4 rp = ring_geo[min(r + 1, 23)];
		// a ring just shown starts as the coarser one: no pop
		morph = max(morph, 1.0 - u_fade);
		if (morph > 0.0 && rp.z > 0.0) {
			// the point in the coarser ring's grid steps
			int d = (1 << (level - int(rp.w))) * int(rp.z);
			ivec2 g = ivec2(u_ring.xy) + ivec2(floor(g_rel));
			ivec2 ci = ivec2(floor_div(g.x, d), floor_div(g.y, d));
			vec2 cfr = (vec2(g - ci * d) + gf_u) / float(d);
			h = mix(h, ring_h(r + 1, ci, cfr), morph);
		}
		profile_add(1, t_h);
		uint t_pos = profile_clock(2);
		// Offset from the ring centre in difference form, per axis
		// tan(a) - tan(b) = sin(a - b) / (cos a cos b): nothing
		// planet-sized is subtracted (see regolith/patch.hpp).
		float mf = float(m);
		vec3 dp = vec3(pi - ivec3(u_cc.xyz)) + pf;
		vec3 a = (vec3(pi) + pf) / mf;
		vec3 ca = cos(QP * a);
		mat3 to_push = transpose(u_to_body);
		vec3 dq = to_push * (sin(QP * dp / mf) / (ca * u_ccos.xyz));
		vec3 q = u_qc.xyz + dq;
		float n0 = u_qc.w;
		float n2 = length(q);
		float kq = (2.0 * dot(u_qc.xyz, dq) + dot(dq, dq)) / (n0 * n2 * (n0 + n2));
		vec3 dd = dq / n2 - u_qc.xyz * kq;
		vec3 dir = q / n2;
		vec3 p = u_center.xyz + dd * u_center.w + dir * (h - u_debug.z);
		// tangents per grid unit: d(tan)/dP = QP/m / cos^2
		vec3 dt = (QP / mf) / (ca * ca);
		vec3 dqx = to_push * (ex * dt);
		vec3 dqy = to_push * (ey * dt);
		float rad = (u_center.w + h - u_debug.z) / n2;
		v_ts = (dqx - dir * dot(dir, dqx)) * rad;
		v_tt = (dqy - dir * dot(dir, dqy)) * rad;
		if (skirt) {
			p -= dir * u_debug.w;
		}
		v_up = dir;
		v_g = g_rel;
		v_rho = h;
		v_local = (g_rel - vec2(half_n * float(s))) * (face_edge_m / mf);
		v_morph = morph;
		VERTEX = p;
		v_model = p;
		NORMAL = dir;
		profile_add(2, t_pos);
	}
}

float horizon_dir(vec3 hp, int k) {
	vec4 v = k < 4 ? textureLod(ring_horizon_a, hp, 0.0) : textureLod(ring_horizon_b, hp, 0.0);
	int c = k % 4;
	float b = c == 0 ? v.r : (c == 1 ? v.g : (c == 2 ? v.b : v.a));
	return -0.25 + b * 1.25; // HORIZON_MIN, HORIZON_SPAN
}

// Terrain shadow: the sun against the horizon in its own grid
// direction, soft over the solar disc.
float sun_visibility(vec3 up, vec3 ts, vec3 tt, vec3 hp, vec3 world) {
	vec3 s = normalize(transpose(u_to_body) * sun_body);
	float s_e = dot(s, up);
	vec3 sh = s - up * s_e;
	vec3 ti = normalize(ts), tj = normalize(tt);
	float aa = dot(ti, ti), ab = dot(ti, tj), bb = dot(tj, tj);
	float si = dot(sh, ti), sj = dot(sh, tj);
	float det = aa * bb - ab * ab;
	float a = (si * bb - sj * ab) / det;
	float b = (sj * aa - si * ab) / det;
	float f = mod(atan(b, a) / 0.78539816 + 8.0, 8.0);
	int k0 = int(floor(f)) % 8;
	int k1 = (k0 + 1) % 8;
	float hz = mix(horizon_dir(hp, k0), horizon_dir(hp, k1), fract(f));
	return smoothstep(-0.006, 0.006, asin(clamp(s_e, -1.0, 1.0)) - hz);
}

// @surface

bool volume_edited(vec3 p_body) {
	ivec3 c = ivec3(floor(p_body / VOLUME_CHUNK_M));
	if (any(lessThan(c, ivec3(0))) || any(greaterThanEqual(c, ivec3(volume_chunks)))) {
		return false;
	}
	return texelFetch(volume_mask, c, 0).r > 0.5;
}

// VolumeEdits::masked: inside the edited chunks and a voxel in from their
// outside, where their meshes stand in for this ground
bool volume_masked(vec3 p_model) {
	if (volume_chunks == 0) {
		return false;
	}
	vec3 b = u_to_body * p_model + volume_offset;
	float v = VOLUME_VOXEL_M;
	return volume_edited(b) && volume_edited(b + vec3(v, 0.0, 0.0)) && volume_edited(b - vec3(v, 0.0, 0.0))
			&& volume_edited(b + vec3(0.0, v, 0.0)) && volume_edited(b - vec3(0.0, v, 0.0))
			&& volume_edited(b + vec3(0.0, 0.0, v)) && volume_edited(b - vec3(0.0, 0.0, v));
}

void fragment() {
	// debug 5: the mask shown, green, instead of cut away
	bool dug_away = volume_masked(v_model);
	if (dug_away && debug_mode != 5) {
		discard;
	}
	// Past a cube corner (both axes off face0) there is no face:
	// fold_grid squashes it onto the cube edge, a false wall. The
	// strips past one edge each already cover the faces there.
	if (v_past.x > 0.0 && v_past.y > 0.0) {
		discard;
	}
	// profiler sections: 0 page lookup, 1 heights normal, 2 sun,
	// 3 the surface
	uint t_page = profile_clock(0);
	// this pixel in its ring's textures: absolute grid step
	int r = int(u_debug.x);
	int s = int(u_ccos.w);
	vec2 kv = v_g / float(s);
	ivec2 ki = ivec2(u_ring.xy) / s + ivec2(floor(kv));
	vec2 kf = fract(kv);
	vec3 quv = ring_uv(r, ki, kf, 4, ring_qsize);
	profile_add(0, t_page);
	uint t_hn = profile_clock(1);
	float hx = 0.0;
	float hy = 0.0;
	if ((prof_skip & 1) == 0) {
		// one grid step is s data units; v_ts is per data unit
		float per = 1.0 / float(s);
		hx = (ring_h(r, ki, kf + vec2(1.0, 0.0)) - ring_h(r, ki, kf - vec2(1.0, 0.0))) * per;
		hy = (ring_h(r, ki, kf + vec2(0.0, 1.0)) - ring_h(r, ki, kf - vec2(0.0, 1.0))) * per;
		// where the shape morphs to the coarser ring, so does the shading
		vec4 rp = ring_geo[min(r + 1, 23)];
		if (v_morph > 0.0 && rp.z > 0.0) {
			int d = (1 << (int(u_ring.z) - int(rp.w))) * int(rp.z);
			ivec2 g = ivec2(u_ring.xy) + ivec2(floor(v_g));
			ivec2 ci = ivec2(floor_div(g.x, d), floor_div(g.y, d));
			vec2 cf = (vec2(g - ci * d) + fract(v_g)) / float(d);
			float pc = 1.0 / float(d);
			float cx = (ring_h(r + 1, ci, cf + vec2(1.0, 0.0)) - ring_h(r + 1, ci, cf - vec2(1.0, 0.0))) * pc;
			float cy = (ring_h(r + 1, ci, cf + vec2(0.0, 1.0)) - ring_h(r + 1, ci, cf - vec2(0.0, 1.0))) * pc;
			hx = mix(hx, cx, v_morph);
			hy = mix(hy, cy, v_morph);
		}
	}
	profile_add(1, t_hn);
	vec3 up = normalize(v_up);
	vec3 n = normalize(cross(v_ts + up * (0.5 * hx), v_tt + up * (0.5 * hy)));
	mat3 to_world = mat3(MODEL_MATRIX);
	vec3 n_view = normalize((VIEW_MATRIX * vec4(to_world * n, 0.0)).xyz);
	// cull_disabled draws the ground's underside too: through a gap
	// between rings it would show the far hemisphere from inside, lit
	// as day. Ground turned away from the eye is never seen otherwise.
	if (dot(n_view, VIEW) < BACK_FACE_COS) {
		discard;
	}
	// depth, normal-roughness and shadow passes: the ground's shape
	// is all SSAO and shadows read, so no surface work there
	if (IN_DEPTH_PREPASS && (prof_skip & 2048) == 0) {
		NORMAL = n_view;
		ROUGHNESS = 0.9;
	} else {
	uint t_sun = profile_clock(2);
	v_sun_vis = (prof_skip & 2) == 0 ? sun_visibility(up, v_ts, v_tt, quv, mat3(INV_VIEW_MATRIX) * VERTEX) : 1.0;
	profile_add(2, t_sun);
	v_up_view = normalize(mat3(VIEW_MATRIX) * (mat3(MODEL_MATRIX) * up));
	// height of the eye over this ground: -VERTEX is the view
	// space vector to the camera, small at any world position
	float eye_h = dot(-VERTEX, v_up_view);
	vec3 axis_x = normalize(v_ts);
	vec3 axis_y = normalize(v_tt);

	TerrainPoint tp;
	tp.normal = n;
	tp.up = up;
	tp.slope = clamp(1.0 - dot(n, up), 0.0, 1.0);
	tp.height = v_rho;
	tp.body_dir = normalize(u_to_body * up);
	tp.local = v_local;
	tp.noise_m = u_nmod.xy + v_local;
	tp.dd = vec4(dFdxCoarse(v_local), dFdyCoarse(v_local));
	tp.geology = textureLod(ring_geology, quv, 0.0);
	tp.axis_x = axis_x;
	tp.axis_y = axis_y;
	tp.eye_height = eye_h;
	tp.ring = u_debug.x;
	TerrainSurface sf;
	sf.albedo = vec3(0.5);
	sf.roughness = 0.9;
	sf.specular = 0.5;
	sf.normal = n;
	sf.normal_map = vec3(0.5, 0.5, 1.0);
	sf.normal_map_depth = 0.0;
	sf.ao = 1.0;
	sf.ao_light_affect = 0.0;
	sf.emission = vec3(0.0);
	uint t_surf = profile_clock(3);
	surface(tp, sf);
	apply_wetness(ground_wetness(tp.body_dir), sf);
	profile_add(3, t_surf);

	if (debug_mode == 1) {
		sf.albedo = 0.5 + 0.5 * cos(6.2831853 * (u_debug.x / 7.0 + vec3(0.0, 0.33, 0.67)));
	} else if (debug_mode == 2) {
		sf.albedo = vec3(v_morph, 1.0 - v_morph, 0.15);
	} else if (debug_mode == 3) {
		sf.albedo = n * 0.5 + 0.5;
	} else if (debug_mode == 5) {
		sf.albedo = dug_away ? vec3(0.1, 1.0, 0.1) : sf.albedo * 0.5;
	} else if (debug_mode == 4) {
		// sun visibility, tinted by ring
		sf.albedo = vec3(v_sun_vis) * (0.75 + 0.25 * cos(6.2831853 * (u_debug.x / 7.0 + vec3(0.0, 0.33, 0.67))));
	}
	ALBEDO = sf.albedo;
	ROUGHNESS = sf.roughness;
	SPECULAR = sf.specular;
	v_spec = sf.specular;
	NORMAL = normalize((VIEW_MATRIX * vec4(to_world * normalize(sf.normal), 0.0)).xyz);
	// the normal map's u runs along grid x
	vec3 t_model = normalize(axis_x - sf.normal * dot(sf.normal, axis_x));
	vec3 b_model = normalize(cross(sf.normal, t_model));
	TANGENT = normalize((VIEW_MATRIX * vec4(to_world * t_model, 0.0)).xyz);
	BINORMAL = normalize((VIEW_MATRIX * vec4(to_world * b_model, 0.0)).xyz);
	NORMAL_MAP = sf.normal_map;
	NORMAL_MAP_DEPTH = sf.normal_map_depth;
	AO = sf.ao;
	AO_LIGHT_AFFECT = sf.ao_light_affect;
	EMISSION = sf.emission;
	if (air_on) {
		// this point's own sun and sky, wherever the camera is
		vec3 sun_t;
		EMISSION += air_emission(tp.body_dir, v_rho, ALBEDO, NORMAL, v_up_view, sun_t);
		v_sun_t = sun_t;
	}
	} // the depth-pass branch above
}
