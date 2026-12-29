// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith_talus.hpp"

#include <algorithm>
#include <cmath>

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/directional_light3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "talus_baker.hpp"

using namespace godot;

namespace {

// a material pass finds its pixels by the material's index + 1 in a half
// float, exact up to 2048
constexpr size_t MAX_MATERIALS = 2047;
// the most a material's vertex() may be said to move a vertex (m)
constexpr double MAX_CULL_MARGIN = 1000.0;

} // namespace

RegolithTalusEffect::RegolithTalusEffect() {
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_PRE_OPAQUE);
}

void RegolithTalusEffect::_bind_methods() {
	ClassDB::bind_method(D_METHOD("release_mask", "self"), &RegolithTalusEffect::release_mask);
}

void RegolithTalusEffect::_render_callback(int32_t p_type, RenderData *p_data) {
	if (p_type == EFFECT_CALLBACK_TYPE_PRE_OPAQUE && renderer_) {
		renderer_->prepare(p_data);
	}
}

void RegolithTalusEffect::release_mask(const Ref<RegolithTalusEffect> &p_self) {
	if (renderer_) {
		renderer_->release_mask();
	}
}

// CompositorEffect.EFFECT_CALLBACK_TYPE_SDFGI_VOXELIZE, added by engine
// patch 0007 after the API godot-cpp was generated from
constexpr int32_t EFFECT_CALLBACK_TYPE_SDFGI_VOXELIZE = 5;

RegolithTalusVoxelEffect::RegolithTalusVoxelEffect() {
	set_effect_callback_type(EffectCallbackType(EFFECT_CALLBACK_TYPE_SDFGI_VOXELIZE));
}

void RegolithTalusVoxelEffect::_render_callback(int32_t p_type, RenderData *p_data) {
	if (p_type == EFFECT_CALLBACK_TYPE_SDFGI_VOXELIZE && renderer_) {
		renderer_->voxelize(p_data);
	}
}

RegolithTalusShadowEffect::RegolithTalusShadowEffect() {
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_PRE_OPAQUE);
}

void RegolithTalusShadowEffect::_render_callback(int32_t p_type, RenderData *p_data) {
	if (p_type == EFFECT_CALLBACK_TYPE_PRE_OPAQUE && renderer_) {
		renderer_->shade_sun(p_data);
	}
}

RegolithTalusFinishEffect::RegolithTalusFinishEffect() {
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_POST_OPAQUE);
}

void RegolithTalusFinishEffect::_render_callback(int32_t p_type, RenderData *p_data) {
	if (p_type == EFFECT_CALLBACK_TYPE_POST_OPAQUE && renderer_) {
		renderer_->finish(p_data);
	}
}

void RegolithTalus::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_mesh_path", "path"), &RegolithTalus::set_mesh_path);
	ClassDB::bind_method(D_METHOD("get_mesh_path"), &RegolithTalus::get_mesh_path);
	ClassDB::bind_method(D_METHOD("set_mesh_paths", "paths"), &RegolithTalus::set_mesh_paths);
	ClassDB::bind_method(D_METHOD("get_mesh_paths"), &RegolithTalus::get_mesh_paths);
	ClassDB::bind_method(D_METHOD("set_instances", "transforms", "kinds"), &RegolithTalus::set_instances, DEFVAL(PackedInt32Array()));
	ClassDB::bind_method(D_METHOD("get_instance_count"), &RegolithTalus::get_instance_count);
	ClassDB::bind_method(D_METHOD("set_sun_path", "path"), &RegolithTalus::set_sun_path);
	ClassDB::bind_method(D_METHOD("get_sun_path"), &RegolithTalus::get_sun_path);
	ClassDB::bind_method(D_METHOD("set_cull_margin", "metres"), &RegolithTalus::set_cull_margin);
	ClassDB::bind_method(D_METHOD("get_cull_margin"), &RegolithTalus::get_cull_margin);
	ClassDB::bind_method(D_METHOD("set_wind_distance", "metres"), &RegolithTalus::set_wind_distance);
	ClassDB::bind_method(D_METHOD("get_wind_distance"), &RegolithTalus::get_wind_distance);
	ClassDB::bind_method(D_METHOD("set_shadow_invalidation", "behaviour"), &RegolithTalus::set_shadow_invalidation);
	ClassDB::bind_method(D_METHOD("get_shadow_invalidation"), &RegolithTalus::get_shadow_invalidation);
	ClassDB::bind_method(D_METHOD("set_error_pixels", "pixels"), &RegolithTalus::set_error_pixels);
	ClassDB::bind_method(D_METHOD("get_error_pixels"), &RegolithTalus::get_error_pixels);
	ClassDB::bind_method(D_METHOD("set_debug_view", "view"), &RegolithTalus::set_debug_view);
	ClassDB::bind_method(D_METHOD("get_debug_view"), &RegolithTalus::get_debug_view);
	ClassDB::bind_method(D_METHOD("get_timings"), &RegolithTalus::get_timings);
	ClassDB::bind_method(D_METHOD("set_diagnostics", "on"), &RegolithTalus::set_diagnostics);
	ClassDB::bind_method(D_METHOD("get_diagnostics"), &RegolithTalus::get_diagnostics);
	ClassDB::bind_method(D_METHOD("get_mesh_stats"), &RegolithTalus::get_mesh_stats);
	ClassDB::bind_static_method("RegolithTalus", D_METHOD("bake", "meshes", "origin", "path", "voxelized"), &RegolithTalus::bake);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "mesh_path", PROPERTY_HINT_FILE, "*.rgt", PROPERTY_USAGE_EDITOR), "set_mesh_path", "get_mesh_path");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "mesh_paths"), "set_mesh_paths", "get_mesh_paths");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "sun_path", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "DirectionalLight3D"), "set_sun_path", "get_sun_path");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cull_margin", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:m"), "set_cull_margin", "get_cull_margin");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "wind_distance", PROPERTY_HINT_RANGE, "0,1000,0.1,or_greater,suffix:m"), "set_wind_distance", "get_wind_distance");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "shadow_invalidation", PROPERTY_HINT_ENUM, "Auto,Static"), "set_shadow_invalidation", "get_shadow_invalidation");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "error_pixels", PROPERTY_HINT_RANGE, "0.25,16,0.05"), "set_error_pixels", "get_error_pixels");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "debug_view", PROPERTY_HINT_ENUM, "None,Clusters,Triangles"), "set_debug_view", "get_debug_view");
}

void RegolithTalus::set_mesh_path(const String &p_path) {
	set_mesh_paths(p_path.is_empty() ? PackedStringArray() : PackedStringArray({ p_path }));
}

// p_path's mesh; empty, and the error said, where it can't be loaded.
static regolith::talus::Mesh load_mesh(const String &p_path) {
	const String global = ProjectSettings::get_singleton()->globalize_path(p_path);
	regolith::talus::Mesh mesh;
	std::string error;
	if (!regolith::talus::load(global.utf8().get_data(), mesh, error)) {
		UtilityFunctions::push_error("RegolithTalus: ", String(error.c_str()));
		return regolith::talus::Mesh();
	}
	return mesh;
}

void RegolithTalus::set_mesh_paths(const PackedStringArray &p_paths) {
	mesh_paths_ = p_paths;
	mesh_.reset();
	materials_.reset();
	pass_materials_.clear();
	passes_.clear();
	std::vector<regolith::talus::Mesh> meshes;
	bool any = false;
	for (const String &path : p_paths) {
		meshes.push_back(load_mesh(path)); // one that can't be loaded keeps its place, empty
		any = any || !meshes.back().roots.empty();
	}
	if (!any) {
		return;
	}
	auto joined = std::make_shared<regolith::talus::JoinedMesh>(regolith::talus::join(std::move(meshes)));
	if (joined->mesh.materials.size() > MAX_MATERIALS) {
		UtilityFunctions::push_error("RegolithTalus: ", String(", ").join(p_paths), " have more than ", int64_t(MAX_MATERIALS), " materials");
		return;
	}
	mesh_ = std::move(joined);
	load_materials();
	build_passes();
}

// The Godot materials the mesh names: what the raster needs of them, and
// their material passes (a plain one of the mesh's colour where a material
// has none, or none Talus can read).
void RegolithTalus::load_materials() {
	std::vector<Ref<Material>> materials(mesh_->mesh.materials.size());
	String warnings;
	for (size_t i = 0; i < mesh_->mesh.material_names.size(); ++i) {
		const String name = mesh_->mesh.material_names[i].c_str();
		materials[i] = ResourceLoader::get_singleton()->exists(name) ? ResourceLoader::get_singleton()->load(name) : Ref<Resource>();
		warnings += materials[i].is_null() && !name.is_empty() ? "can't load the material " + name + "\n" : "";
	}
	materials_ = std::make_shared<const talus_materials::RasterMaterials>(talus_materials::raster_materials(materials, warnings));
	for (size_t i = 0; i < materials.size(); ++i) {
		String error;
		Ref<ShaderMaterial> pass = materials[i].is_valid() ? talus_materials::material_pass(materials[i], int(i), error, warnings) : Ref<ShaderMaterial>();
		warnings += error.is_empty() ? "" : error + "\n";
		if (pass.is_null()) {
			const float *albedo = mesh_->mesh.materials[i].albedo;
			pass = talus_materials::material_pass(talus_materials::plain_material(Color(albedo[0], albedo[1], albedo[2])), int(i), error, warnings);
		}
		pass_materials_.push_back(pass);
	}
	if (!warnings.is_empty()) {
		UtilityFunctions::push_warning("RegolithTalus ", String(", ").join(mesh_paths_), ":\n", warnings);
	}
}

// the material passes into the node's world; drawn in the running game only
void RegolithTalus::build_passes() {
	if (!is_inside_tree() || Engine::get_singleton()->is_editor_hint() || pass_materials_.empty()) {
		return;
	}
	passes_.build(pass_materials_, get_world_3d()->get_scenario());
}

String RegolithTalus::bake(const Array &p_meshes, Node3D *p_origin, const String &p_path, const Array &p_voxelized) {
	return bake_talus(p_meshes, p_origin, p_path, p_voxelized);
}

void RegolithTalus::set_cull_margin(double p_v) {
	cull_margin_ = std::isfinite(p_v) ? std::clamp(p_v, 0.0, MAX_CULL_MARGIN) : 0.0;
}

void RegolithTalus::set_wind_distance(double p_v) {
	wind_distance_ = std::isfinite(p_v) ? std::max(p_v, 0.0) : 0.0;
}

void RegolithTalus::set_shadow_invalidation(int p_v) {
	shadow_invalidation_ = std::clamp(p_v, int(SHADOW_INVALIDATION_AUTO), int(SHADOW_INVALIDATION_STATIC));
}

void RegolithTalus::set_instances(const Array &p_transforms, const PackedInt32Array &p_kinds) {
	instances_.reset();
	if (!p_kinds.is_empty() && p_kinds.size() != p_transforms.size()) {
		UtilityFunctions::push_error("RegolithTalus.set_instances: ", p_kinds.size(), " kinds for ", p_transforms.size(), " transforms");
		return;
	}
	auto list = std::make_shared<TalusInstances>();
	const int64_t count = std::min<int64_t>(p_transforms.size(), TalusRenderer::MAX_INSTANCES);
	if (count < p_transforms.size()) {
		UtilityFunctions::push_error("RegolithTalus.set_instances: at most ", TalusRenderer::MAX_INSTANCES, " instances; the rest are dropped");
	}
	list->transforms.reserve(size_t(count));
	for (int64_t i = 0; i < count; ++i) {
		if (p_transforms[i].get_type() != Variant::TRANSFORM3D) {
			UtilityFunctions::push_error("RegolithTalus.set_instances: item ", i, " is not a Transform3D");
			return;
		}
		list->transforms.push_back(p_transforms[i]);
	}
	for (int64_t i = 0; i < std::min<int64_t>(count, p_kinds.size()); ++i) {
		list->kinds.push_back(uint32_t(p_kinds[i])); // a negative one is past the end too: not drawn
	}
	instances_ = std::move(list);
}

void RegolithTalus::set_error_pixels(double p_v) {
	error_pixels_ = std::isfinite(p_v) ? std::clamp(p_v, 0.25, 16.0) : 1.0;
}

void RegolithTalus::set_debug_view(int p_v) {
	debug_view_ = std::clamp(p_v, int(TalusFrame::DEBUG_NONE), int(TalusFrame::DEBUG_TRIANGLES));
}

Dictionary RegolithTalus::get_timings() const {
	return renderer_ ? renderer_->get_timings() : Dictionary();
}

Dictionary RegolithTalus::get_mesh_stats() const {
	Dictionary d;
	if (!mesh_) {
		return d;
	}
	d["clusters"] = int64_t(mesh_->mesh.clusters.size());
	d["triangles"] = int64_t(mesh_->mesh.triangles.size());
	d["placements"] = int64_t(mesh_->mesh.placements.size());
	d["bricks"] = int64_t(mesh_->mesh.bricks.size());
	d["voxels"] = int64_t(mesh_->mesh.voxels.size());
	d["walk_levels"] = int64_t(mesh_->mesh.walk_levels());
	return d;
}

void RegolithTalus::_enter_tree() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return; // drawn in the running game only
	}
	if (!renderer_) {
		renderer_ = std::make_shared<TalusRenderer>();
		prepass_.instantiate();
		prepass_->set_renderer(renderer_);
		shadow_.instantiate();
		shadow_->set_renderer(renderer_);
		finish_.instantiate();
		finish_->set_renderer(renderer_);
		voxelize_.instantiate();
		voxelize_->set_renderer(renderer_);
	}
	build_passes();
	set_process(true);
}

void RegolithTalus::_exit_tree() {
	if (!renderer_) {
		return;
	}
	prepass_camera_.detach(prepass_);
	shadow_camera_.detach(shadow_);
	finish_camera_.detach(finish_);
	voxelize_camera_.detach(voxelize_);
	passes_.clear();
	// Godot would go on shading its sun with the last mask: taken out
	// between frames, on the render thread
	RenderingServer::get_singleton()->call_on_render_thread(Callable(prepass_.ptr(), "release_mask").bind(prepass_));
}

void RegolithTalus::_process(double p_delta) {
	Camera3D *cam = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	if (!cam || !renderer_) {
		return;
	}
	// every node's prepass before any node's shadows: a shadow falls on
	// what all of them drew
	prepass_camera_.attach(cam, prepass_, RegolithTalusShadowEffect::get_class_static());
	shadow_camera_.attach(cam, shadow_);
	finish_camera_.attach(cam, finish_);
	voxelize_camera_.attach(cam, voxelize_);
	passes_.bind(renderer_->get_surface());
	TalusFrame f;
	f.mesh = mesh_;
	f.materials = materials_;
	f.cull_margin = cull_margin_;
	f.wind_distance = wind_distance_;
	f.static_shadow = shadow_invalidation_ == SHADOW_INVALIDATION_STATIC;
	const Transform3D global = get_global_transform();
	f.instances = instances_;
	f.node = global;
	if (DirectionalLight3D *sun = Object::cast_to<DirectionalLight3D>(get_node_or_null(sun_path_))) {
		f.sun = sun->get_global_transform().basis.get_column(2).normalized();
		f.sun_energy = sun->get_param(Light3D::PARAM_ENERGY);
		// Light3D.get_light_rid comes with engine patch 0006, after the API godot-cpp was generated from
		if (sun->has_method("get_light_rid")) {
			f.sun_light = sun->call("get_light_rid");
		}
		const double angle = Math::deg_to_rad(double(sun->get_param(Light3D::PARAM_SIZE)));
		f.sun_source_radius = std::sin(0.5 * std::clamp(angle, 0.0, Math::PI));
	}
	f.error_pixels = error_pixels_;
	f.near = cam->get_near();
	f.debug_view = debug_view_;
	f.diagnostics = diagnostics_;
	renderer_->set_frame(std::move(f));
}
