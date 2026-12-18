// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <vector>

#include <godot_cpp/classes/gpu_particles3d.hpp>
#include <godot_cpp/classes/image_texture.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/directional_light3d.hpp>
#include <godot_cpp/classes/particle_process_material.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/random_number_generator.hpp>
#include <godot_cpp/classes/shader_material.hpp>

namespace godot {

class RegolithSystem;
class RegolithWeather;

// A weather's rain, snow and lightning round the camera, on its body:
// particles slanted by the wind, stopped by what stands over them (roofs,
// rock, the ground) through a shelter map of rays cast down over the
// fall area, and flashes with a bolt to the ground. Each flash is also a
// signal, lightning_flash(position, distance_m), for thunder.
class RegolithPrecipitation : public Node3D {
	GDCLASS(RegolithPrecipitation, Node3D)

public:
	void _ready() override;
	void _process(double p_delta) override;

	void set_system_path(const NodePath &p_v) { system_path_ = p_v; }
	NodePath get_system_path() const { return system_path_; }
	void set_weather_path(const NodePath &p_v) { weather_path_ = p_v; }
	NodePath get_weather_path() const { return weather_path_; }
	// mm/h at which every raindrop the node has falls
	void set_full_rain_mm_h(double p_v) { full_rain_mm_h_ = p_v > 0.0 ? p_v : full_rain_mm_h_; }
	double get_full_rain_mm_h() const { return full_rain_mm_h_; }
	// A flash now, p_distance_m from the camera (a game's cue, tests).
	void strike_at(double p_distance_m);
	// A flash now, its bolt down to render-space point p_ground.
	void strike_at_point(const Vector3 &p_ground);
	// what it is doing: drops and flakes falling (shares), their tint, the
	// shelter height under the eye (m along up from it), the light's energy
	Dictionary get_stats() const;

protected:
	static void _bind_methods();

private:
	struct Fall {
		GPUParticles3D *particles = nullptr;
		Ref<ParticleProcessMaterial> process;
		Ref<ShaderMaterial> look;
		double speed_ms = 0.0;
		double light = 1.0; // the scene's ambient light to its colour
	};
	// Heights (m along the anchor's up) of the first thing under the sky at
	// each cell of a grid round the anchor; filled a few rows a frame.
	struct ShelterMap {
		Transform3D anchor;
		Vector3 fall_dir = Vector3(0, -1, 0); // the drops' fall, in the anchor's frame
		std::vector<float> height;
		int rows_done = 0;
	};
	Fall make_fall(int p_amount, const Vector2 &p_size, double p_speed_ms, double p_alpha, double p_streak, double p_light);
	void place(const Vector3 &p_eye, const Vector3 &p_up, const Transform3D &p_camera);
	void aim(Fall &r_fall, const Vector3 &p_up, const Vector3 &p_wind, double p_ratio);
	void update_shelter(const Vector3 &p_eye, const Vector3 &p_up, const Vector3 &p_fall);
	void cast_rows(ShelterMap &r_map, int p_rows);
	float first_hit_height(PhysicsDirectSpaceState3D *p_space, const Transform3D &p_anchor, const Vector3 &p_from,
			const Vector3 &p_to) const;
	void push_shelter(const Transform3D &p_camera);
	void tint(const Fall &p_fall);
	void strike_maybe(double p_delta, const Vector3 &p_eye, const Vector3 &p_up, double p_rate);
	void strike(const Vector3 &p_eye, const Vector3 &p_up, double p_distance_m, double p_bearing);
	void strike_down_to(const Vector3 &p_eye, const Vector3 &p_up, const Vector3 &p_ground);
	Ref<Mesh> bolt_mesh(const Vector3 &p_ground, const Vector3 &p_up) const;
	void fade_flash(double p_delta);
	RegolithSystem *system() const;
	RegolithWeather *weather() const;

	NodePath system_path_;
	NodePath weather_path_;
	double full_rain_mm_h_ = 20.0;
	Fall rain_;
	Fall snow_;
	ShelterMap shelter_; // in use
	ShelterMap pending_; // being cast for a new anchor
	bool pending_live_ = false;
	double since_cast_s_ = 0.0; // since the map in use was finished
	Ref<ImageTexture> shelter_tex_;
	Vector3 last_eye_;
	bool eye_known_ = false;
	Vector2 drift_; // the eye's travel across the box (m, its x and z), wrapped to its side
	DirectionalLight3D *flash_ = nullptr; // the strike lights the whole scene from its side
	MeshInstance3D *bolt_ = nullptr;
	Ref<ShaderMaterial> bolt_look_;
	double flash_age_s_ = -1.0; // since the strike; < 0: none showing
	double flash_peak_ = 0.0; // the light's energy at its strokes, by distance
	int strokes_ = 0; // return strokes in this flash
	Ref<RandomNumberGenerator> rng_;
};

} // namespace godot
