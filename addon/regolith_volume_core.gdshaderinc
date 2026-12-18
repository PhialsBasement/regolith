shader_type spatial;
// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.
render_mode cull_back, diffuse_burley, specular_schlick_ggx, ambient_light_disabled;

// Dug ground: one mesh per edited chunk (RegolithVolume), its vertices
// in body-fixed axes from the chunk's origin. Shaded by the body's own
// surface, inlined at the marker below, as the clipmap terrain is.

#include "res://addons/regolith/regolith_ground_common.gdshaderinc"

// Per chunk, set by RegolithVolume.
instance uniform vec4 u_center; // w: the chunk centre's distance from the body's centre
instance uniform vec4 u_debug; // x: a tint per chunk (0..1), z: the chunk centre's height over r_ref (m)
// RegolithBody's debug_mode: 1 tints each chunk, 5 hides them
uniform int debug_mode = 0;
instance uniform vec4 u_up; // the local vertical at the chunk, body-fixed
instance uniform vec4 u_axis_x; // its face grid's x and y along the ground
instance uniform vec4 u_axis_y;

// UV: face metres from the chunk centre; UV2: x the open sky over the
// vertex (1 open, toward 0 under rock), y its height over the chunk
// centre's; COLOR: the body's geology there
varying vec2 v_local;
varying float v_sky;
varying float v_height;
varying vec4 v_geology;

// @surface

void vertex() {
	v_local = UV;
	v_sky = UV2.x;
	v_height = u_debug.z + UV2.y;
	v_geology = COLOR;
}

void fragment() {
	if (debug_mode == 5) {
		discard;
	}
	vec3 up = u_up.xyz;
	mat3 to_world = mat3(MODEL_MATRIX);
	// the geometric normal in model space, from the view-space one Godot interpolated
	vec3 n = normalize(transpose(to_world) * (mat3(INV_VIEW_MATRIX) * NORMAL));
	v_sun_vis = 1.0; // the shadow maps shade it: it casts and takes them
	v_up_view = normalize(mat3(VIEW_MATRIX) * (to_world * up));
	vec3 axis_x = u_axis_x.xyz;
	vec3 axis_y = u_axis_y.xyz;

	TerrainPoint tp;
	tp.normal = n;
	tp.up = up;
	tp.slope = clamp(1.0 - dot(n, up), 0.0, 1.0);
	tp.height = v_height;
	tp.body_dir = up;
	tp.local = v_local;
	tp.noise_m = u_nmod.xy + v_local;
	tp.dd = vec4(dFdxCoarse(v_local), dFdyCoarse(v_local));
	tp.geology = v_geology;
	tp.axis_x = axis_x;
	tp.axis_y = axis_y;
	tp.eye_height = dot(-VERTEX, v_up_view);
	tp.ring = 0.0;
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
	surface(tp, sf);
	// rain wets only what is open to the sky
	apply_wetness(ground_wetness(tp.body_dir) * v_sky, sf);
	if (debug_mode == 1) {
		sf.albedo = 0.5 + 0.5 * cos(6.2831853 * (u_debug.x + vec3(0.0, 0.33, 0.67)));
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
		// the sky's light, as much of it as reaches in here
		vec3 sun_t;
		EMISSION += air_emission(tp.body_dir, v_height, ALBEDO, NORMAL, v_up_view, sun_t) * v_sky;
		v_sun_t = sun_t;
	}
}
