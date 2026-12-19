// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_material_passes.hpp"

#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>

namespace godot {

namespace {

// a box no camera sees past, for the instances' bounds (m)
constexpr double EVERYWHERE = 1.0e9;

// one triangle covering clip space: the material pass's vertex() puts its
// x and y there as they are
RID screen_triangle() {
	RenderingServer *rs = RenderingServer::get_singleton();
	PackedVector3Array corners;
	corners.push_back(Vector3(-1.0, -1.0, 0.0));
	corners.push_back(Vector3(3.0, -1.0, 0.0));
	corners.push_back(Vector3(-1.0, 3.0, 0.0));
	Array arrays;
	arrays.resize(RenderingServer::ARRAY_MAX);
	arrays[RenderingServer::ARRAY_VERTEX] = corners;
	const RID mesh = rs->mesh_create();
	rs->mesh_add_surface_from_arrays(mesh, RenderingServer::PRIMITIVE_TRIANGLES, arrays);
	return mesh;
}

} // namespace

void TalusMaterialPasses::build(const std::vector<Ref<ShaderMaterial>> &p_passes, RID p_scenario) {
	clear();
	RenderingServer *rs = RenderingServer::get_singleton();
	for (Ref<Texture2DRD> &t : textures_) {
		t.instantiate();
	}
	mesh_ = screen_triangle();
	passes_ = p_passes;
	for (const Ref<ShaderMaterial> &pass : passes_) {
		for (int k = 0; k < talus_materials::SURFACE_COUNT; ++k) {
			pass->set_shader_parameter(talus_materials::SURFACE_UNIFORMS[k], textures_[k]);
		}
		const RID instance = rs->instance_create2(mesh_, p_scenario);
		rs->instance_geometry_set_material_override(instance, pass->get_rid());
		// it is the screen: never culled, casting nothing
		rs->instance_set_ignore_culling(instance, true);
		rs->instance_set_custom_aabb(instance, AABB(Vector3(-EVERYWHERE, -EVERYWHERE, -EVERYWHERE), Vector3(2.0, 2.0, 2.0) * EVERYWHERE));
		rs->instance_geometry_set_cast_shadows_setting(instance, RenderingServer::SHADOW_CASTING_SETTING_OFF);
		rs->instance_set_visible(instance, false);
		instances_.push_back(instance);
	}
}

void TalusMaterialPasses::bind(const SurfaceTextures &p_surface) {
	if (instances_.empty() || p_surface == bound_) {
		return;
	}
	bool complete = true;
	for (int k = 0; k < talus_materials::SURFACE_COUNT; ++k) {
		textures_[k]->set_texture_rd_rid(p_surface[k]);
		complete = complete && p_surface[k].is_valid();
	}
	bound_ = p_surface;
	set_visible(complete);
}

void TalusMaterialPasses::set_visible(bool p_visible) {
	if (p_visible == visible_) {
		return;
	}
	for (const RID &instance : instances_) {
		RenderingServer::get_singleton()->instance_set_visible(instance, p_visible);
	}
	visible_ = p_visible;
}

void TalusMaterialPasses::clear() {
	RenderingServer *rs = RenderingServer::get_singleton();
	for (const RID &instance : instances_) {
		rs->free_rid(instance);
	}
	instances_.clear();
	if (mesh_.is_valid()) {
		rs->free_rid(mesh_);
		mesh_ = RID();
	}
	passes_.clear();
	for (Ref<Texture2DRD> &t : textures_) {
		t.unref();
	}
	bound_ = SurfaceTextures();
	visible_ = false;
}

} // namespace godot
