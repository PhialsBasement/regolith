// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// What every Regolith ground shader shares: what a surface is given
// and returns, the texture domains, and the sun and sky through the
// air. The clipmap terrain and the dug ground (regolith_volume_core)
// include it, so a surface looks the same on both.

// Per drawn piece of ground, set from RegolithBody's push_domains.
instance uniform vec4 u_dom0; // texture domains: fract uv, hex lattice
instance uniform vec4 u_dom1;
instance uniform vec4 u_dom2;
instance uniform vec4 u_dom3;
instance uniform vec4 u_dom4;
instance uniform vec4 u_cliff_u;
instance uniform vec4 u_cliff_v;
instance uniform vec4 u_nmod; // face metres mod 20 km

// profiling: each set bit skips one section, neutral output;
// 1 heights normal, 2 sun, 2048 full work in depth passes
uniform int prof_skip = 0;
// Dust optical depth, for the sun without RegolithAtmosphere:
// 0 by default, so a body with no atmosphere node is airless
uniform float dust_tau = 0.0;
uniform mat3 u_to_body = mat3(1.0); // node space -> body-fixed
uniform vec3 sun_body = vec3(0.0, 0.0, 1.0);
// RegolithAtmosphere's air, per point: the sun through it (its
// transmittance table) and the sky's light (irradiance table)
uniform bool air_on = false;
uniform sampler2D air_t : filter_linear, repeat_disable;
uniform sampler2D air_e : filter_linear, repeat_disable;
uniform vec4 air_shape = vec4(0.0); // table base, top, datum, r_ref
uniform float sun_top = 0.0; // the sun's energy above the air
uniform float beam_share = 1.0; // of the direct sun the cloud over the eye lets through
uniform float cloud_sky = 0.0; // of the sun, the daylight the cloudy sky sheds on level ground
// A body the camera is not at (RegolithSystem): lit by the sun at its own
// distance, not by the light, whose energy follows the camera's body
uniform bool far_sun = false;
uniform float far_sun_energy = 0.0;
// the ground's wetness (RegolithWeather), equirect: column 0 at lon -180, row 0 north
uniform sampler2D wetness_map : filter_linear, repeat_enable;
uniform bool wetness_on = false;
// the airglow's light on level ground, at the eye's adaptation
uniform vec3 night_glow = vec3(0.0);
varying vec3 v_sun_t; // the sun's colour through the air here
varying float v_sun_vis; // terrain shadow, for the sun only
varying vec3 v_up_view; // local vertical, view space
varying float v_spec; // the material's SPECULAR, for light()

// What a surface is given, per pixel.
struct TerrainPoint {
	vec3 normal; // geometric normal, model space
	vec3 up; // local vertical, model space
	float slope; // 1 - dot(normal, up): 0 level
	float height; // metres over the body's reference radius
	vec3 body_dir; // unit, body-fixed: lat asin(z), lon atan(y, x)
	vec2 local; // face metres from the ring centre: precise near
	vec2 noise_m; // metres, wrapping every 20 km: noise coordinates
	vec4 dd; // d(local)/dx, d(local)/dy: texture gradients
	vec4 geology; // RegolithBody's geology map here
	vec3 axis_x; // model-space tangent along the face grid's x
	vec3 axis_y; // and its y
	float eye_height; // the camera over this point, metres
	float ring; // clipmap ring, 0 nearest
};

// What a surface returns; it starts at the defaults below.
struct TerrainSurface {
	vec3 albedo;
	float roughness;
	float specular;
	vec3 normal; // model space; starts as the geometric normal
	vec3 normal_map; // tangent space along axis_x / axis_y
	float normal_map_depth; // 0: no normal map
	float ao;
	float ao_light_affect;
	vec3 emission;
};

float air_sub(float u, float res) {
	return (u + 0.5 / res) * (res / (res + 1.0));
}

// regolith_air_common.glsli's transmittance_uv, 256 x 64
vec2 air_t_uv(float r, float mu) {
	float bot = air_shape.x, top = air_shape.y;
	float h2 = (top - bot) * (top + bot);
	float big_h = sqrt(max(h2, 0.0));
	float rho = sqrt(max((r - bot) * (r + bot), 0.0));
	float disc = (top - r) * (top + r) + r * r * mu * mu;
	float d = max(0.0, -r * mu + sqrt(max(disc, 0.0)));
	float d_min = top - r;
	float d_max = rho + big_h;
	float x_mu = clamp((d - d_min) / max(d_max - d_min, 1e-3), 0.0, 1.0);
	return vec2(air_sub(x_mu, 256.0), air_sub(clamp(rho / big_h, 0.0, 1.0), 64.0));
}

// regolith_air_irradiance.glsl's table, 64 x 16
vec2 air_e_uv(float r, float mu) {
	vec2 uv = vec2(mu * 0.5 + 0.5, (r - air_shape.x) / (air_shape.y - air_shape.x));
	return clamp(vec2(air_sub(uv.x, 64.0), air_sub(uv.y, 16.0)), 0.0, 1.0);
}

// The air's light on ground at body-fixed direction p_body_dir and
// p_rho over r_ref, as emission: the sky above and the lit ground
// around, by the facing. r_sun_t: the sun's colour through the air.
vec3 air_emission(vec3 p_body_dir, float p_rho, vec3 p_albedo, vec3 p_normal_view, vec3 p_up_view, out vec3 r_sun_t) {
	float rr = air_shape.w + p_rho;
	float mu = dot(p_body_dir, normalize(sun_body));
	// behind the planet's own limb: night
	float dip = sqrt(max((rr - air_shape.z) * (rr + air_shape.z), 0.0)) / rr;
	float day_side = smoothstep(-0.004, 0.004, mu + dip);
	vec3 tr = textureLod(air_t, air_t_uv(rr, mu), 0.0).rgb * day_side;
	r_sun_t = tr;
	vec3 sky = textureLod(air_e, air_e_uv(rr, mu), 0.0).rgb;
	float dome = 0.5 + 0.5 * dot(p_normal_view, p_up_view);
	vec3 bounce = p_albedo * (tr * max(mu, 0.0) + sky);
	// the cloudy sky's daylight: the sun through the air here, shed by the clouds above
	vec3 overcast = tr * max(mu, 0.0) * cloud_sky;
	return p_albedo * ((sky * dome + bounce * (1.0 - dome) + overcast * dome) * sun_top + night_glow * dome);
}

// How wet the ground is at body-fixed direction p_dir, 0..1.
float ground_wetness(vec3 p_dir) {
	if (!wetness_on) {
		return 0.0;
	}
	float lat = asin(clamp(p_dir.z, -1.0, 1.0));
	float lon = atan(p_dir.y, p_dir.x);
	return textureLod(wetness_map, vec2(lon / 6.2831853 + 0.5, 0.5 - lat / 3.1415927), 0.0).r;
}

// Wet ground: darker, glossier, the normal map flattened by the film.
void apply_wetness(float p_wet, inout TerrainSurface s) {
	s.albedo *= mix(1.0, 0.5, p_wet);
	s.roughness = mix(s.roughness, 0.25, p_wet);
	s.specular = mix(s.specular, 0.5, p_wet);
	s.normal_map_depth *= mix(1.0, 0.6, p_wet);
}

// Precise texture domains for surfaces: per ring, a texture's
// large coordinate part (fract uv, hex lattice) for scales
// domain_scale(id), so tiling stays exact at any distance.
vec4 domain(int id) {
	return id == 1 ? u_dom1 : (id == 2 ? u_dom2 : (id == 3 ? u_dom3 : (id == 4 ? u_dom4 : u_dom0)));
}

float domain_scale(int id) {
	return id == 1 ? 0.0225 : (id == 2 ? 0.25 : (id == 3 ? 0.3335 : (id == 4 ? 0.04 : 0.5)));
}

// Godot's Burley diffuse and GGX specular. Without the physical
// air the sun splits by the dust: the direct beam, which shadows
// block, and skylight scattered down, which no shadow removes.
void light() {
	float ndl = clamp(dot(NORMAL, LIGHT), 0.0, 1.0);
	float direct = 1.0;
	// the physical air: the sun through it here, the sky as above
	bool own_sun = air_on && LIGHT_IS_DIRECTIONAL;
	bool far_light = far_sun && LIGHT_IS_DIRECTIONAL && !own_sun;
	if (LIGHT_IS_DIRECTIONAL && !own_sun && !far_light && dust_tau > 0.0) {
		float s_e = dot(LIGHT, v_up_view);
		direct = exp(-dust_tau / max(s_e + 0.05, 0.05));
		// most dust scatter is forward: about 3/4 reaches the ground
		float sky = (1.0 - direct) * 0.75 * clamp(s_e, 0.0, 1.0);
		float dome = 0.5 + 0.5 * dot(NORMAL, v_up_view);
		DIFFUSE_LIGHT += LIGHT_COLOR * sky * dome / PI;
	}
	if (ndl > 0.0) {
		// Godot's own BRDF (scene_forward_lights_inc.glsl)
		float vis = LIGHT_IS_DIRECTIONAL ? v_sun_vis * direct : 1.0;
		vec3 hv = normalize(LIGHT + VIEW);
		float ndv = max(dot(NORMAL, VIEW), 1e-4);
		float ldh = clamp(dot(LIGHT, hv), 0.0, 1.0);
		float ndh = clamp(dot(NORMAL, hv), 0.0, 1.0);
		float r = ROUGHNESS;
		float fd90m1 = 2.0 * ldh * ldh * r - 0.5;
		float fl = 1.0 + fd90m1 * pow(1.0 - ndl, 5.0);
		float fv = 1.0 + fd90m1 * pow(1.0 - ndv, 5.0);
		vec3 lit = LIGHT_COLOR * ATTENUATION * vis;
		if (own_sun) {
			lit = sun_top * PI * v_sun_t * ATTENUATION * v_sun_vis * beam_share;
		} else if (far_light) {
			// the light's shadow maps cover only the camera's surroundings
			lit = vec3(far_sun_energy * PI * v_sun_vis);
		}
		DIFFUSE_LIGHT += lit * fl * fv * ndl / PI;
		// dielectric f0 from the material's specular (fragment);
		// SPECULAR_AMOUNT here is the light's own multiplier
		float a = r * r;
		float a2 = a * a;
		float dd = 1.0 + (a2 - 1.0) * ndh * ndh;
		float d = a2 / (PI * dd * dd);
		float g = 0.5 / (ndl * sqrt(ndv * ndv * (1.0 - a2) + a2) + ndv * sqrt(ndl * ndl * (1.0 - a2) + a2));
		float f0 = 0.16 * v_spec * v_spec;
		float f90 = clamp(f0 * 50.0, 0.0, 1.0);
		float f = f0 + (f90 - f0) * pow(1.0 - ldh, 5.0);
		SPECULAR_LIGHT += lit * ndl * d * f * g * SPECULAR_AMOUNT;
	}
}
