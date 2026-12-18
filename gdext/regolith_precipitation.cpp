// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith_precipitation.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/cylinder_mesh.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/environment.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/quad_mesh.hpp>
#include <godot_cpp/classes/shader.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/projection.hpp>

#include "regolith_system.hpp"
#include "regolith_weather.hpp"

using namespace godot;

namespace {

// the falling box round the eye (m): its side, how far over the eye it starts
constexpr double FALL_BOX_M = 40.0;
constexpr double FALL_TOP_M = 15.0;
constexpr int RAIN_DROPS = 24000;
constexpr int SNOW_FLAKES = 8000;
constexpr double RAIN_FALL_MS = 9.0;
constexpr double SNOW_FALL_MS = 1.2;
const Vector2 RAIN_STREAK_M(0.012f, 0.6f);
const Vector2 SNOW_FLAKE_M(0.06f, 0.06f);
constexpr int STREAK_SIDES = 4;
constexpr double RAIN_ALPHA = 0.45;
constexpr double SNOW_ALPHA = 0.9;
// the scene's ambient light to a drop's colour: drops catch the sky's
// light from every side, flakes scatter it, so both outshine the sky;
// streaks closer than NEAR_FADE_M to the eye fade out, so none fills the view
constexpr double RAIN_LIGHT = 2.5;
constexpr double SNOW_LIGHT = 4.0;
constexpr double NEAR_FADE_M = 1.5;
// a landed drop shortens into what it hit; gone under this much left (m)
constexpr double LANDED_GONE_M = 0.01;
// the eye moving more than this in a frame jumped (a teleport): the drops
// are not carried back across it
constexpr double EYE_JUMP_M = 20.0;
// the shelter map: SHELTER_CELLS a side, SHELTER_SIDE_M across at eye
// level (the falling box and its stray), a ray per cell along the drops'
// fall from SHELTER_BEHIND_M behind their start down to SHELTER_BELOW_M
// under where they die, against every collider: what it hits first stops
// the drops of that line, from the sky or on landing; anchored again once
// the eye strays SHELTER_STRAY_M, cast a few rows a frame
constexpr int SHELTER_CELLS = 64;
constexpr double SHELTER_SIDE_M = 64.0;
constexpr double SHELTER_BEHIND_M = 50.0;
constexpr double SHELTER_BELOW_M = 5.0;
constexpr double SHELTER_MIN_FALL = 0.05; // the fall's least downward share: slant capped
constexpr double SHELTER_STRAY_M = 8.0;
constexpr int SHELTER_ROWS_PER_FRAME = 1; // a small, steady cost: a batch of rays a frame hitches
constexpr double SHELTER_REFRESH_S = 1.0; // cast again this often: what was built since stops the rain
constexpr float OPEN_SKY = -1.0e4f; // no hit: nothing stops the fall
// lightning: flashes counted over this reach of the eye (m), the bolt
// from this high, the flash this long and bright
constexpr double FLASH_REACH_M = 8000.0;
constexpr double CLOUD_BASE_M = 1500.0;
// a flash is STROKE_MIN..STROKE_MAX return strokes STROKE_GAP_S apart,
// each lit STROKE_S; its light FLASH_ENERGY (a sun's worth) close by,
// falling off with distance over FLASH_FADE_M; the bolt's ribbon at
// least BOLT_MIN_WIDTH_M wide, wider with distance so it shows from afar
constexpr int STROKE_MIN = 2;
constexpr int STROKE_MAX = 4;
constexpr double STROKE_GAP_S = 0.09;
constexpr double STROKE_S = 0.05;
constexpr double FLASH_ENERGY = 3.0;
constexpr double FLASH_FADE_M = 4000.0;
constexpr int BOLT_KINKS = 24;
constexpr double BOLT_JAG_M = 45.0;
constexpr int BOLT_BRANCHES = 4;
constexpr int BOLT_BRANCH_KINKS = 6;
constexpr double STRIKE_AHEAD_SPREAD = 0.5; // rad either side of where the camera looks

// A bolt as the Klystron draws its lightning (beam_bolts.gdshader in the
// game): each segment a strip facing the camera, in view space so it is
// precise far from the origin, never thinner than THICK_RAD (about 2 px),
// a hot core fading to its edges, added onto the scene.
const char *const BOLT_SHADER = R"(
shader_type spatial;
render_mode blend_add, unshaded, cull_disabled, depth_draw_never, shadows_disabled, skip_vertex_transform, fog_disabled;
uniform float bright = 0.0;
const float THICK_M = 0.6;
const float THICK_RAD = 0.0011;
const float GLOW_SPREAD = 2.0;
const vec3 BOLT = vec3(0.65, 0.78, 1.0);
varying float across;
void vertex() {
	vec3 vp = (MODELVIEW_MATRIX * vec4(VERTEX, 1.0)).xyz;
	vec3 vo = (MODELVIEW_MATRIX * vec4(UV2.x, UV2.y, UV.y, 1.0)).xyz;
	vec3 off = normalize(cross(normalize(vo - vp + vec3(1e-6)), normalize(-vp)));
	across = UV.x;
	VERTEX = vp + off * UV.x * max(THICK_M, length(vp) * THICK_RAD) * GLOW_SPREAD;
	NORMAL = vec3(0.0, 0.0, 1.0);
}
void fragment() {
	float d = across * GLOW_SPREAD;
	ALBEDO = BOLT * exp(-d * d) * bright * 4.0;
}
)";

// A drop or flake: the scene's light, faded near the eye and (streaks)
// at its ends, gone below what shelters it.
const char *const FALL_SHADER = R"(
shader_type spatial;
render_mode unshaded, blend_mix, cull_disabled, depth_draw_never, shadows_disabled;
uniform vec4 tint = vec4(1.0);
uniform float streak = 1.0;
uniform float near_fade = 1.5;
uniform bool shelter_on = false;
uniform sampler2D shelter : filter_nearest, repeat_disable;
uniform mat4 view_to_shelter;
uniform float shelter_side = 64.0;
uniform vec3 fall_dir = vec3(0.0, -1.0, 0.0); // the map's: its rays' direction
uniform float drop_top = 0.3; // the drop's top over its centre (m)
uniform float landed_gone = 0.01;
// the drops stay put in the world while their box follows the eye: each
// is moved back by drift (how far the eye went across, in the box's axes)
// along its line of fall, wrapped to stay within box_side of the eye
uniform mat4 box_from_view;
uniform vec2 drift = vec2(0.0);
uniform float box_side = 40.0;
uniform vec2 fall_slope = vec2(0.0); // across per metre of height, along the fall
uniform float eye_y = -15.0; // the eye's height in the box
vec3 world_held(vec3 p_view) {
	vec3 p = (box_from_view * vec4(p_view, 1.0)).xyz;
	vec2 to_eye_level = fall_slope * (eye_y - p.y);
	vec2 column = p.xz + to_eye_level - drift;
	column = mod(column + 0.5 * box_side, box_side) - 0.5 * box_side;
	vec3 shift = vec3(column - to_eye_level - p.xz, 0.0).xzy;
	return transpose(mat3(box_from_view)) * shift;
}
// How far a view-space point is over what shelters it (m); huge off the map.
float over_shelter(vec3 p_view) {
	vec3 local = (view_to_shelter * vec4(p_view, 1.0)).xyz;
	// the point's line of fall, where it crosses the eye's level
	vec2 uv = (local.xz - fall_dir.xz * (local.y / fall_dir.y)) / shelter_side + 0.5;
	if (!shelter_on || any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) {
		return 1e9;
	}
	return local.y - textureLod(shelter, uv, 0.0).r;
}
// No skip_vertex_transform: a double-precision build applies a
// particle's own transform twice with it (scene_forward_clustered.glsl),
// so the shift goes into the drop's model space instead.
void vertex() {
	vec3 shift = world_held((MODELVIEW_MATRIX * vec4(0.0, 0.0, 0.0, 1.0)).xyz);
	VERTEX += inverse(mat3(MODELVIEW_MATRIX)) * shift;
	// landed and shortened past landed_gone: the whole drop is gone
	if (over_shelter((MODELVIEW_MATRIX * vec4(0.0, drop_top, 0.0, 1.0)).xyz + shift) < landed_gone) {
		VERTEX = vec3(0.0);
	}
}
void fragment() {
	// the part of a landing drop inside what it hit
	if (over_shelter(VERTEX) < 0.0) {
		discard;
	}
	float along = mix(1.0, sin(3.1415927 * UV.y), streak);
	ALBEDO = tint.rgb;
	ALPHA = tint.a * along * smoothstep(near_fade * 0.3, near_fade, -VERTEX.z);
}
)";

Basis upright_at(const Vector3 &p_up) {
	const Vector3 side = p_up.cross(std::abs(p_up.y) < 0.9 ? Vector3(0, 1, 0) : Vector3(1, 0, 0)).normalized();
	return Basis(side, p_up, side.cross(p_up));
}

} // namespace

void RegolithPrecipitation::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_system_path", "path"), &RegolithPrecipitation::set_system_path);
	ClassDB::bind_method(D_METHOD("get_system_path"), &RegolithPrecipitation::get_system_path);
	ClassDB::bind_method(D_METHOD("set_weather_path", "path"), &RegolithPrecipitation::set_weather_path);
	ClassDB::bind_method(D_METHOD("get_weather_path"), &RegolithPrecipitation::get_weather_path);
	ClassDB::bind_method(D_METHOD("set_full_rain_mm_h", "mm_h"), &RegolithPrecipitation::set_full_rain_mm_h);
	ClassDB::bind_method(D_METHOD("get_full_rain_mm_h"), &RegolithPrecipitation::get_full_rain_mm_h);
	ClassDB::bind_method(D_METHOD("strike_at", "distance_m"), &RegolithPrecipitation::strike_at);
	ClassDB::bind_method(D_METHOD("strike_at_point", "ground"), &RegolithPrecipitation::strike_at_point);
	ClassDB::bind_method(D_METHOD("get_stats"), &RegolithPrecipitation::get_stats);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "system_path"), "set_system_path", "get_system_path");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "weather_path"), "set_weather_path", "get_weather_path");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "full_rain_mm_h"), "set_full_rain_mm_h", "get_full_rain_mm_h");
	ADD_SIGNAL(MethodInfo("lightning_flash", PropertyInfo(Variant::VECTOR3, "position"), PropertyInfo(Variant::FLOAT, "distance_m")));
}

RegolithSystem *RegolithPrecipitation::system() const {
	return Object::cast_to<RegolithSystem>(get_node_or_null(system_path_));
}

RegolithWeather *RegolithPrecipitation::weather() const {
	return Object::cast_to<RegolithWeather>(get_node_or_null(weather_path_));
}

// A streak: a thin open tube p_size.x across, p_size.y long, UV.y along
// it; a flake: a quad.
static Ref<Mesh> fall_mesh(const Vector2 &p_size, bool p_streak, const Ref<ShaderMaterial> &p_look) {
	if (!p_streak) {
		Ref<QuadMesh> quad;
		quad.instantiate();
		quad->set_size(p_size);
		quad->set_material(p_look);
		return quad;
	}
	Ref<CylinderMesh> tube;
	tube.instantiate();
	tube->set_top_radius(p_size.x * 0.5);
	tube->set_bottom_radius(p_size.x * 0.5);
	tube->set_height(p_size.y);
	tube->set_radial_segments(STREAK_SIDES);
	tube->set_rings(0);
	tube->set_cap_top(false);
	tube->set_cap_bottom(false);
	tube->set_material(p_look);
	return tube;
}

RegolithPrecipitation::Fall RegolithPrecipitation::make_fall(int p_amount, const Vector2 &p_size, double p_speed_ms,
		double p_alpha, double p_streak, double p_light) {
	Fall f;
	f.speed_ms = p_speed_ms;
	f.light = p_light;
	f.process.instantiate();
	f.process->set_emission_shape(ParticleProcessMaterial::EMISSION_SHAPE_BOX);
	f.process->set_emission_box_extents(Vector3(FALL_BOX_M * 0.5, 0.5, FALL_BOX_M * 0.5));
	f.process->set_gravity(Vector3());
	f.process->set_spread(2.0);
	Ref<Shader> shader;
	shader.instantiate();
	shader->set_code(FALL_SHADER);
	f.look.instantiate();
	f.look->set_shader(shader);
	f.look->set_shader_parameter("tint", Color(1, 1, 1, real_t(p_alpha)));
	f.look->set_shader_parameter("streak", p_streak);
	f.look->set_shader_parameter("near_fade", NEAR_FADE_M);
	f.look->set_shader_parameter("shelter", shelter_tex_);
	f.look->set_shader_parameter("shelter_side", SHELTER_SIDE_M);
	f.look->set_shader_parameter("drop_top", p_size.y * 0.5);
	f.look->set_shader_parameter("landed_gone", LANDED_GONE_M);
	f.look->set_shader_parameter("box_side", FALL_BOX_M);
	f.look->set_shader_parameter("eye_y", -FALL_TOP_M);
	f.particles = memnew(GPUParticles3D);
	f.particles->set_draw_pass_mesh(0, fall_mesh(p_size, p_streak > 0.0, f.look));
	// streaks: tubes along their fall, seen from any side; flakes face the eye
	f.particles->set_transform_align(p_streak > 0.0 ? GPUParticles3D::TRANSFORM_ALIGN_Y_TO_VELOCITY : GPUParticles3D::TRANSFORM_ALIGN_Z_BILLBOARD);
	f.particles->set_amount(p_amount);
	f.particles->set_lifetime((FALL_TOP_M * 2.0) / p_speed_ms);
	f.particles->set_process_material(f.process);
	// local: world positions far from the render origin are lost in the
	// GPU's float32; the box follows the eye, the rain with it
	f.particles->set_use_local_coordinates(true);
	f.particles->set_visibility_aabb(AABB(Vector3(-FALL_BOX_M, -FALL_TOP_M * 3.0, -FALL_BOX_M), Vector3(2.0 * FALL_BOX_M, FALL_TOP_M * 4.0, 2.0 * FALL_BOX_M)));
	f.particles->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
	f.particles->set_emitting(false);
	add_child(f.particles);
	return f;
}

void RegolithPrecipitation::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	set_as_top_level(true);
	rng_.instantiate();
	rng_->randomize();
	shelter_tex_ = ImageTexture::create_from_image(Image::create_empty(SHELTER_CELLS, SHELTER_CELLS, false, Image::FORMAT_RF));
	rain_ = make_fall(RAIN_DROPS, RAIN_STREAK_M, RAIN_FALL_MS, RAIN_ALPHA, 1.0, RAIN_LIGHT);
	snow_ = make_fall(SNOW_FLAKES, SNOW_FLAKE_M, SNOW_FALL_MS, SNOW_ALPHA, 0.0, SNOW_LIGHT);
	flash_ = memnew(DirectionalLight3D);
	flash_->set_param(Light3D::PARAM_ENERGY, 0.0);
	flash_->set_shadow(false);
	flash_->set_color(Color(0.85f, 0.9f, 1.0f));
	flash_->set_visible(false);
	flash_->set_as_top_level(true);
	add_child(flash_);
	Ref<Shader> bolt_shader;
	bolt_shader.instantiate();
	bolt_shader->set_code(BOLT_SHADER);
	bolt_look_.instantiate();
	bolt_look_->set_shader(bolt_shader);
	bolt_ = memnew(MeshInstance3D);
	bolt_->set_as_top_level(true);
	bolt_->set_extra_cull_margin(FLASH_REACH_M); // its strips are stood up in the shader
	bolt_->set_visible(false);
	bolt_->set_cast_shadows_setting(GeometryInstance3D::SHADOW_CASTING_SETTING_OFF);
	add_child(bolt_);
}

// The box over the eye, upright to the local vertical; the eye's travel
// across it added to the drift that holds the drops in the world.
void RegolithPrecipitation::place(const Vector3 &p_eye, const Vector3 &p_up, const Transform3D &p_camera) {
	const Basis upright = upright_at(p_up);
	const Vector3 moved = p_eye - last_eye_;
	if (eye_known_ && moved.length() < EYE_JUMP_M) {
		drift_ += Vector2(moved.dot(upright.get_column(0)), moved.dot(upright.get_column(2)));
		drift_ = Vector2(std::fmod(drift_.x, FALL_BOX_M), std::fmod(drift_.y, FALL_BOX_M));
	}
	last_eye_ = p_eye;
	eye_known_ = true;
	set_global_transform(Transform3D(upright, p_eye + p_up * FALL_TOP_M));
	rain_.particles->set_global_transform(get_global_transform());
	snow_.particles->set_global_transform(get_global_transform());
	// worked out in double: the numbers the GPU sees are small
	const Projection box_from_view(get_global_transform().affine_inverse() * p_camera);
	for (Fall *f : { &rain_, &snow_ }) {
		f->look->set_shader_parameter("box_from_view", box_from_view);
		f->look->set_shader_parameter("drift", drift_);
	}
}

// p_rows more rows of rays along the fall, one per line of drops: the
// height over the anchor of the first thing on it, from behind the drops'
// start down past where they die.
void RegolithPrecipitation::cast_rows(ShelterMap &r_map, int p_rows) {
	PhysicsDirectSpaceState3D *space = get_world_3d()->get_direct_space_state();
	const Basis &b = r_map.anchor.basis;
	const double cell_m = SHELTER_SIDE_M / SHELTER_CELLS;
	const double half = SHELTER_SIDE_M * 0.5;
	// along the fall, in the render frame; per metre of it, this much down
	const Vector3 d = r_map.anchor.basis.xform(r_map.fall_dir);
	const double down = -r_map.fall_dir.y;
	const Vector3 from_level = -d * real_t(FALL_TOP_M / down + SHELTER_BEHIND_M);
	const Vector3 to_level = d * real_t((FALL_TOP_M + SHELTER_BELOW_M) / down);
	const int end = std::min(r_map.rows_done + p_rows, SHELTER_CELLS);
	for (int j = r_map.rows_done; j < end; ++j) {
		for (int i = 0; i < SHELTER_CELLS; ++i) {
			const Vector3 at = r_map.anchor.origin + b.get_column(0) * real_t((i + 0.5) * cell_m - half) +
					b.get_column(2) * real_t((j + 0.5) * cell_m - half);
			r_map.height[size_t(j) * SHELTER_CELLS + i] = first_hit_height(space, r_map.anchor, at + from_level, at + to_level);
		}
	}
	r_map.rows_done = end;
}

// The height over p_anchor where the segment first meets anything: a
// collider (physics: buildings, vehicles, rocks), or the ground itself,
// which has physics only round what moves on it; OPEN_SKY if nothing.
float RegolithPrecipitation::first_hit_height(PhysicsDirectSpaceState3D *p_space, const Transform3D &p_anchor,
		const Vector3 &p_from, const Vector3 &p_to) const {
	double share = 2.0;
	const Dictionary hit = p_space->intersect_ray(PhysicsRayQueryParameters3D::create(p_from, p_to));
	if (!hit.is_empty()) {
		share = double((Vector3(hit["position"]) - p_from).length() / (p_to - p_from).length());
	}
	RegolithSystem *sys = system();
	const double ground = sys ? sys->get_ground_hit(p_from, p_to) : std::nan("");
	if (ground < share) {
		share = ground;
	}
	if (share > 1.0) {
		return OPEN_SKY;
	}
	const Vector3 at = p_from + (p_to - p_from) * real_t(share);
	return float((at - p_anchor.origin).dot(p_anchor.basis.get_column(1)));
}

// The map in use, or a new one round the eye once it strays: cast at once
// the first time, a few rows a frame after, the old map kept meanwhile.
void RegolithPrecipitation::update_shelter(const Vector3 &p_eye, const Vector3 &p_up, const Vector3 &p_fall) {
	const bool none = shelter_.height.empty();
	const bool strayed = !none && shelter_.anchor.origin.distance_to(p_eye) > SHELTER_STRAY_M;
	if ((none || strayed || since_cast_s_ > SHELTER_REFRESH_S) && !pending_live_) {
		pending_.anchor = Transform3D(upright_at(p_up), p_eye);
		Vector3 dir = pending_.anchor.basis.inverse().xform(p_fall).normalized();
		dir.y = std::min(dir.y, real_t(-SHELTER_MIN_FALL));
		pending_.fall_dir = dir.normalized();
		pending_.height.assign(size_t(SHELTER_CELLS) * SHELTER_CELLS, OPEN_SKY);
		pending_.rows_done = 0;
		pending_live_ = true;
	}
	if (!pending_live_) {
		return;
	}
	cast_rows(pending_, none ? SHELTER_CELLS : SHELTER_ROWS_PER_FRAME);
	if (pending_.rows_done < SHELTER_CELLS) {
		return;
	}
	shelter_ = pending_;
	pending_live_ = false;
	since_cast_s_ = 0.0;
	PackedByteArray bytes;
	bytes.resize(int64_t(shelter_.height.size() * sizeof(float)));
	std::memcpy(bytes.ptrw(), shelter_.height.data(), shelter_.height.size() * sizeof(float));
	shelter_tex_->update(Image::create_from_data(SHELTER_CELLS, SHELTER_CELLS, false, Image::FORMAT_RF, bytes));
}

// From the camera's view space to the map's: worked out in double, so the
// numbers the GPU sees are small.
void RegolithPrecipitation::push_shelter(const Transform3D &p_camera) {
	const bool on = !shelter_.height.empty();
	const Projection view_to_shelter(shelter_.anchor.affine_inverse() * p_camera);
	for (Fall *f : { &rain_, &snow_ }) {
		f->look->set_shader_parameter("shelter_on", on);
		f->look->set_shader_parameter("view_to_shelter", view_to_shelter);
		f->look->set_shader_parameter("fall_dir", shelter_.fall_dir);
	}
}

// A drop takes the light round it: the scene's ambient, scaled.
void RegolithPrecipitation::tint(const Fall &p_fall) {
	Ref<Environment> env = get_world_3d()->get_environment();
	if (env.is_null()) {
		return;
	}
	const Color sky = env->get_ambient_light_color() * float(env->get_ambient_light_energy() * p_fall.light);
	const Color old = p_fall.look->get_shader_parameter("tint");
	p_fall.look->set_shader_parameter("tint", Color(std::min(sky.r, 1.0f), std::min(sky.g, 1.0f), std::min(sky.b, 1.0f), old.a));
}

// Falling down the local vertical and with the wind, p_ratio of its drops;
// started upwind by the wind's drift down to the eye, so they fall round it.
void RegolithPrecipitation::aim(Fall &r_fall, const Vector3 &p_up, const Vector3 &p_wind, double p_ratio) {
	const Basis to_local = r_fall.particles->get_global_transform().basis.inverse();
	const Vector3 v = to_local.xform(-p_up * r_fall.speed_ms + p_wind);
	const double speed = v.length();
	const double to_eye_s = FALL_TOP_M / r_fall.speed_ms;
	r_fall.process->set_emission_shape_offset(Vector3(-v.x, 0.0, -v.z) * to_eye_s);
	r_fall.process->set_direction(speed > 0.0 ? v / speed : Vector3(0, -1, 0));
	r_fall.look->set_shader_parameter("fall_slope", v.y < 0.0 ? Vector2(v.x / v.y, v.z / v.y) : Vector2());
	r_fall.process->set_param_min(ParticleProcessMaterial::PARAM_INITIAL_LINEAR_VELOCITY, speed);
	r_fall.process->set_param_max(ParticleProcessMaterial::PARAM_INITIAL_LINEAR_VELOCITY, speed);
	r_fall.particles->set_amount_ratio(float(std::clamp(p_ratio, 0.0, 1.0)));
	r_fall.particles->set_emitting(p_ratio > 0.0);
}

void RegolithPrecipitation::_process(double p_delta) {
	RegolithSystem *sys = system();
	RegolithWeather *w = weather();
	Camera3D *cam = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	if (!sys || !w || !cam || !rain_.particles) {
		return;
	}
	fade_flash(p_delta);
	// only on the weather's own body
	const Node *body = w->get_node_or_null(w->get_body_path());
	const bool here = body && w->is_ready() && sys->get_dominant_name() == body->get_name();
	const Vector3 eye = cam->get_global_position();
	const Vector3 up = sys->get_up(eye);
	// rain falls in and below its cloud: none round an eye above its top
	const double over_ground = sys->get_ground_clearance(eye);
	const bool under_rain = here && !(over_ground > w->get_cloud_top(eye));
	const Vector2 fall = here && under_rain ? w->get_precipitation(eye) : Vector2();
	const Vector3 wind = here ? w->get_wind(eye) : Vector3();
	place(eye, up, cam->get_global_transform());
	const double ratio = fall.x / full_rain_mm_h_;
	aim(rain_, up, wind, ratio * (1.0 - fall.y));
	aim(snow_, up, wind, ratio * fall.y);
	if (ratio > 0.0) {
		since_cast_s_ += p_delta;
		// the map along the fall that dominates
		const Fall &main = fall.y > 0.5 ? snow_ : rain_;
		update_shelter(eye, up, -up * main.speed_ms + wind);
		push_shelter(cam->get_global_transform());
		tint(rain_);
		tint(snow_);
	}
	if (here) {
		strike_maybe(p_delta, eye, up, w->get_lightning(eye));
	}
}

// Flashes at p_rate per km2 per hour over the reach round the eye.
void RegolithPrecipitation::strike_maybe(double p_delta, const Vector3 &p_eye, const Vector3 &p_up, double p_rate) {
	const double area_km2 = std::numbers::pi * (FLASH_REACH_M / 1000.0) * (FLASH_REACH_M / 1000.0);
	const double expected = p_rate * area_km2 * p_delta / 3600.0;
	if (expected <= 0.0 || rng_->randf() >= expected) {
		return;
	}
	strike(p_eye, p_up, FLASH_REACH_M * std::sqrt(rng_->randf()), rng_->randf() * 2.0 * std::numbers::pi);
}

Dictionary RegolithPrecipitation::get_stats() const {
	Dictionary d;
	if (!rain_.particles) {
		return d;
	}
	d["rain_share"] = rain_.particles->is_emitting() ? rain_.particles->get_amount_ratio() : 0.0f;
	d["snow_share"] = snow_.particles->is_emitting() ? snow_.particles->get_amount_ratio() : 0.0f;
	d["tint"] = rain_.look->get_shader_parameter("tint");
	const int mid = SHELTER_CELLS / 2;
	d["shelter_under_eye_m"] = shelter_.height.empty() ? std::nan("") : double(shelter_.height[size_t(mid) * SHELTER_CELLS + mid]);
	float lo = 1e9f, hi = -1e9f;
	for (float h : shelter_.height) {
		lo = std::min(lo, h);
		hi = std::max(hi, h);
	}
	d["shelter_range_m"] = Vector2(lo, hi);
	d["flash_energy"] = flash_ ? flash_->get_param(Light3D::PARAM_ENERGY) : 0.0;
	return d;
}

void RegolithPrecipitation::strike_at(double p_distance_m) {
	RegolithSystem *sys = system();
	Camera3D *cam = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	if (!sys || !cam || !bolt_ || !(p_distance_m >= 0.0)) {
		return;
	}
	// ahead of the camera, a little to either side
	const Vector3 eye = cam->get_global_position(), up = sys->get_up(eye);
	const Basis upright = upright_at(up);
	Vector3 ahead = -cam->get_global_basis().get_column(2);
	ahead = ahead - up * ahead.dot(up);
	const double facing = std::atan2(double(ahead.dot(upright.get_column(2))), double(ahead.dot(upright.get_column(0))));
	strike(eye, up, p_distance_m, facing + rng_->randf_range(-STRIKE_AHEAD_SPREAD, STRIKE_AHEAD_SPREAD));
}

// A bolt's segments as strips: VERTEX one end (relative to the cloud
// base), UV.x its side (-1, +1) and UV.y the other end's z, UV2 the other
// end's x and y. The shader stands each strip up facing the camera.
void add_segment(const Vector3 &p_a, const Vector3 &p_b, PackedVector3Array &r_v, PackedVector2Array &r_uv,
		PackedVector2Array &r_uv2) {
	for (const auto &[end, side] : { std::pair{ 0, -1.0f }, std::pair{ 0, 1.0f }, std::pair{ 1, 1.0f }, std::pair{ 0, -1.0f },
				 std::pair{ 1, 1.0f }, std::pair{ 1, -1.0f } }) {
		const Vector3 &here = end == 0 ? p_a : p_b, &other = end == 0 ? p_b : p_a;
		r_v.push_back(here);
		r_uv.push_back(Vector2(side, other.z));
		r_uv2.push_back(Vector2(other.x, other.y));
	}
}

// A jagged bolt from the cloud base (the origin) to p_ground, with a few
// branches forking off it.
Ref<Mesh> RegolithPrecipitation::bolt_mesh(const Vector3 &p_ground, const Vector3 &p_up) const {
	const Basis upright = upright_at(p_up);
	const Vector3 side = upright.get_column(0), other = upright.get_column(2);
	auto jag = [&](double p_m) { return side * rng_->randf_range(-p_m, p_m) + other * rng_->randf_range(-p_m, p_m); };
	std::vector<Vector3> path;
	for (int k = 0; k <= BOLT_KINKS; ++k) {
		const Vector3 at = p_ground * real_t(double(k) / BOLT_KINKS);
		path.push_back(k == 0 || k == BOLT_KINKS ? at : at + jag(BOLT_JAG_M));
	}
	PackedVector3Array v;
	PackedVector2Array uv, uv2;
	for (size_t k = 0; k + 1 < path.size(); ++k) {
		add_segment(path[k], path[k + 1], v, uv, uv2);
	}
	for (int b = 0; b < BOLT_BRANCHES; ++b) {
		Vector3 at = path[size_t(rng_->randi_range(1, BOLT_KINKS / 2))];
		const Vector3 out = jag(BOLT_JAG_M * 2.5) - p_up * real_t(BOLT_JAG_M);
		for (int k = 0; k < BOLT_BRANCH_KINKS; ++k) {
			const Vector3 next = at + out * real_t(1.0 / BOLT_BRANCH_KINKS) + jag(BOLT_JAG_M * 0.4);
			add_segment(at, next, v, uv, uv2);
			at = next;
		}
	}
	Array arrays;
	arrays.resize(Mesh::ARRAY_MAX);
	arrays[Mesh::ARRAY_VERTEX] = v;
	arrays[Mesh::ARRAY_TEX_UV] = uv;
	arrays[Mesh::ARRAY_TEX_UV2] = uv2;
	Ref<ArrayMesh> mesh;
	mesh.instantiate();
	mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	mesh->surface_set_material(0, bolt_look_);
	return mesh;
}

void RegolithPrecipitation::strike_at_point(const Vector3 &p_ground) {
	RegolithSystem *sys = system();
	Camera3D *cam = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	if (!sys || !cam || !bolt_) {
		return;
	}
	strike_down_to(cam->get_global_position(), sys->get_up(p_ground), p_ground);
}

void RegolithPrecipitation::strike(const Vector3 &p_eye, const Vector3 &p_up, double p_distance_m, double p_bearing) {
	const Basis upright = upright_at(p_up);
	const double a = p_bearing;
	strike_down_to(p_eye, p_up, p_eye + (upright.get_column(0) * std::cos(a) + upright.get_column(2) * std::sin(a)) * p_distance_m);
}

void RegolithPrecipitation::strike_down_to(const Vector3 &p_eye, const Vector3 &p_up, const Vector3 &p_ground) {
	const Basis upright = upright_at(p_up);
	const Vector3 ground = p_ground;
	const Vector3 top = ground + p_up * CLOUD_BASE_M;
	bolt_->set_mesh(bolt_mesh(ground - top, p_up));
	bolt_->set_global_position(top);
	// lit from the bolt's side, down at the ground
	const Vector3 from = (top - p_eye).normalized();
	flash_->set_global_basis(Basis::looking_at(-from, p_up.cross(from).length() > 1e-3 ? p_up : upright.get_column(2)));
	flash_peak_ = FLASH_ENERGY / (1.0 + double((ground - p_eye).length()) / FLASH_FADE_M);
	strokes_ = int(rng_->randi_range(STROKE_MIN, STROKE_MAX));
	flash_age_s_ = 0.0;
	fade_flash(0.0); // the first stroke lights this frame
	emit_signal("lightning_flash", ground, (ground - p_eye).length());
}

// The strokes: each lights the scene and the bolt, dark between them.
void RegolithPrecipitation::fade_flash(double p_delta) {
	if (flash_age_s_ < 0.0) {
		return;
	}
	flash_age_s_ += p_delta;
	const int stroke = int(flash_age_s_ / STROKE_GAP_S);
	const double into = flash_age_s_ - stroke * STROKE_GAP_S;
	const bool lit = stroke < strokes_ && into < STROKE_S;
	// the first stroke brightest, the rest fading
	const double k = lit ? (1.0 - into / STROKE_S) / (1.0 + 0.5 * stroke) : 0.0;
	flash_->set_param(Light3D::PARAM_ENERGY, flash_peak_ * k);
	flash_->set_visible(lit);
	bolt_->set_visible(lit);
	bolt_look_->set_shader_parameter("bright", k);
	if (stroke >= strokes_) {
		flash_age_s_ = -1.0;
	}
}
