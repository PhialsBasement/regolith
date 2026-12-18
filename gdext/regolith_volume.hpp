// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <godot_cpp/classes/shader.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include "regolith/patch.hpp"
#include "regolith/synth.hpp"
#include "regolith/volume_edits.hpp"

namespace godot {

// A body's dug ground (regolith/volume_edits.hpp) in Godot: the edited
// chunks' meshes round the camera, the mask that cuts the terrain away
// under them, and their faces for collision. RegolithBody owns one.
class RegolithVolume {
public:
	// What the dug ground needs of its body.
	struct Ground {
		regolith::SurfaceRadius surface; // the generated ground, as drawn
		const regolith::Synth *synth = nullptr; // its geology; may be null
		double r_ref = 0.0;
	};

	RegolithVolume(double p_margin_m, Ground p_ground);
	~RegolithVolume();
	RegolithVolume(const RegolithVolume &) = delete;
	RegolithVolume &operator=(const RegolithVolume &) = delete;

	const regolith::VolumeEdits &edits() const { return edits_; }
	const Ground &ground() const { return ground_; }
	bool add(const regolith::VolumeEdit &p_edit, regolith::VolumeChange &r_change);
	void clear();

	// The chunk meshes' material, from the body's surface shader.
	void set_shader(const Ref<Shader> &p_shader);
	void set_param(const StringName &p_name, const Variant &p_value);
	// Per frame: meshes the edited chunks round p_cam_body, places them in
	// the push frame and hands p_terrain_material the mask for them.
	void draw(RID p_scenario, const regolith::RenderFrame &p_push, const Transform3D &p_push_xform,
			const regolith::DVec3 &p_cam_body, RID p_terrain_material);
	void free_render();
	// A chunk's triangles for collision, in RenderFrame::at(its origin).
	PackedVector3Array collision_faces(const regolith::ChunkCoord &p_chunk);
	int drawn_count() const { return int(drawn_.size()); }

private:
	struct Drawn {
		RID mesh;
		RID instance;
		regolith::ChunkCoord coord;
	};
	void forget(uint64_t p_key);
	void build(const regolith::ChunkCoord &p_chunk, RID p_scenario);
	void recentre_mask(const regolith::ChunkCoord &p_camera);
	void upload_mask();
	void place(Drawn &r_drawn, const regolith::RenderFrame &p_push, const Transform3D &p_push_xform) const;

	regolith::VolumeEdits edits_;
	Ground ground_;
	Ref<Shader> shader_;
	RID material_;
	std::unordered_map<uint64_t, Drawn> drawn_;
	// the terrain's mask: a cube of chunks from mask_origin_, 1 where drawn
	RID mask_;
	regolith::ChunkCoord mask_origin_;
	bool mask_set_ = false;
	bool mask_dirty_ = true;
	RID mask_material_;
};

} // namespace godot
