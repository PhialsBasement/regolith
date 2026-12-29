// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <memory>
#include <vector>

#include <godot_cpp/classes/compositor_effect.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/render_data.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include "camera_effect.hpp"
#include "regolith/talus.hpp"
#include "talus_material_passes.hpp"
#include "talus_renderer.hpp"

namespace godot {

// Talus before Godot's opaque pass: clusters chosen, culled and drawn on
// the GPU, their depth written into Godot's, the surface under each pixel
// resolved for the material passes.
class RegolithTalusEffect : public CompositorEffect {
	GDCLASS(RegolithTalusEffect, CompositorEffect)

public:
	RegolithTalusEffect();
	void set_renderer(const std::shared_ptr<TalusRenderer> &p_renderer) { renderer_ = p_renderer; }
	void _render_callback(int32_t p_type, RenderData *p_data) override;
	// p_self (bound by the caller) keeps the effect alive until the render thread runs this
	void release_mask(const Ref<RegolithTalusEffect> &p_self);

protected:
	static void _bind_methods();

private:
	std::shared_ptr<TalusRenderer> renderer_;
};

// Then, still before the opaque pass and once every Talus node on the
// camera has drawn: the sun's virtual shadow map, and the shadow mask
// Godot's lit pass multiplies the sun by (engine patch 0006).
class RegolithTalusShadowEffect : public CompositorEffect {
	GDCLASS(RegolithTalusShadowEffect, CompositorEffect)

public:
	RegolithTalusShadowEffect();
	void set_renderer(const std::shared_ptr<TalusRenderer> &p_renderer) { renderer_ = p_renderer; }
	void _render_callback(int32_t p_type, RenderData *p_data) override;

protected:
	static void _bind_methods() {}

private:
	std::shared_ptr<TalusRenderer> renderer_;
};

// Talus after Godot's opaque pass: its motion vectors, and its debug views.
class RegolithTalusFinishEffect : public CompositorEffect {
	GDCLASS(RegolithTalusFinishEffect, CompositorEffect)

public:
	RegolithTalusFinishEffect();
	void set_renderer(const std::shared_ptr<TalusRenderer> &p_renderer) { renderer_ = p_renderer; }
	void _render_callback(int32_t p_type, RenderData *p_data) override;

protected:
	static void _bind_methods() {}

private:
	std::shared_ptr<TalusRenderer> renderer_;
};

// Talus into Godot's SDFGI: each region SDFGI voxelizes gets Talus's
// voxels too, so its global illumination sees the trees (patch 0007's
// SDFGI voxelize callback).
class RegolithTalusVoxelEffect : public CompositorEffect {
	GDCLASS(RegolithTalusVoxelEffect, CompositorEffect)

public:
	RegolithTalusVoxelEffect();
	void set_renderer(const std::shared_ptr<TalusRenderer> &p_renderer) { renderer_ = p_renderer; }
	void _render_callback(int32_t p_type, RenderData *p_data) override;

protected:
	static void _bind_methods() {}

private:
	std::shared_ptr<TalusRenderer> renderer_;
};

// The node: Talus meshes (.rgt) drawn at each of its instances in their own
// materials (the Godot materials it names: their vertex() moves its
// vertices in the raster, their masks cut it, their shaders shade it in
// Godot's opaque pass), shadowed from a DirectionalLight3D through its
// virtual shadow map.
class RegolithTalus : public Node3D {
	GDCLASS(RegolithTalus, Node3D)

public:
	void _process(double p_delta) override;
	void _enter_tree() override;
	void _exit_tree() override;

	void set_mesh_path(const String &p_path);
	String get_mesh_path() const { return mesh_paths_.is_empty() ? String() : mesh_paths_[0]; }
	// several meshes, drawn together with one set of lists and one shadow map
	void set_mesh_paths(const PackedStringArray &p_paths);
	PackedStringArray get_mesh_paths() const { return mesh_paths_; }
	// transforms relative to this node; p_kinds: which of mesh_paths each is (none given: all the first)
	void set_instances(const Array &p_transforms, const PackedInt32Array &p_kinds);
	int get_instance_count() const { return instances_ ? int(instances_->transforms.size()) : 0; }
	void set_sun_path(const NodePath &p_v) { sun_path_ = p_v; }
	NodePath get_sun_path() const { return sun_path_; }
	// how far (m, the mesh's frame) its materials' vertex() may move a
	// vertex: its bounds grow by it, as GeometryInstance3D's extra_cull_margin
	void set_cull_margin(double p_v);
	double get_cull_margin() const { return cull_margin_; }
	// past this distance from the camera (m) its materials' vertex() doesn't
	// run (shadows' coarser levels sooner); 0: everywhere
	void set_wind_distance(double p_v);
	double get_wind_distance() const { return wind_distance_; }
	// shadow invalidation: AUTO, its vertex() moves its shadow (redrawn every
	// frame where it runs); STATIC, its shadow stays at rest, cached
	enum ShadowInvalidation {
		SHADOW_INVALIDATION_AUTO,
		SHADOW_INVALIDATION_STATIC,
	};
	void set_shadow_invalidation(int p_v);
	int get_shadow_invalidation() const { return shadow_invalidation_; }
	// the screen error (px) a cluster may show before finer ones replace it
	void set_error_pixels(double p_v);
	double get_error_pixels() const { return error_pixels_; }
	void set_debug_view(int p_v);
	int get_debug_view() const { return debug_view_; }
	// get_timings also reads back last frame's counts: stalls the GPU, for diagnosis only
	void set_diagnostics(bool p_v) { diagnostics_ = p_v; }
	bool get_diagnostics() const { return diagnostics_; }
	// GPU time of each pass, from the frame the renderer last timed (ms)
	Dictionary get_timings() const;
	// clusters and triangles of the loaded mesh, and its levels
	Dictionary get_mesh_stats() const;
	// talus_baker's bake_talus: "" on success, else what went wrong
	static String bake(const Array &p_meshes, Node3D *p_origin, const String &p_path, const Array &p_voxelized);

protected:
	static void _bind_methods();

private:
	void load_materials();
	void build_passes();

	PackedStringArray mesh_paths_;
	std::shared_ptr<const regolith::talus::JoinedMesh> mesh_;
	std::shared_ptr<const talus_materials::RasterMaterials> materials_;
	std::vector<Ref<ShaderMaterial>> pass_materials_; // one per material of the mesh
	TalusMaterialPasses passes_;
	// shared with the renderer: a new list on each change, none per frame
	std::shared_ptr<const TalusInstances> instances_;
	NodePath sun_path_;
	double cull_margin_ = 0.0;
	double wind_distance_ = 0.0;
	int shadow_invalidation_ = SHADOW_INVALIDATION_AUTO;
	double error_pixels_ = 1.0;
	int debug_view_ = TalusFrame::DEBUG_NONE;
	bool diagnostics_ = false;
	std::shared_ptr<TalusRenderer> renderer_;
	Ref<RegolithTalusEffect> prepass_;
	Ref<RegolithTalusShadowEffect> shadow_;
	Ref<RegolithTalusFinishEffect> finish_;
	Ref<RegolithTalusVoxelEffect> voxelize_;
	CameraEffect prepass_camera_, shadow_camera_, finish_camera_, voxelize_camera_;
};

} // namespace godot
