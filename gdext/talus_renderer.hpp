// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <vector>

#include <godot_cpp/classes/rd_uniform.hpp>
#include <godot_cpp/classes/render_data.hpp>
#include <godot_cpp/classes/render_scene_buffers_rd.hpp>
#include <godot_cpp/classes/rendering_device.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector2i.hpp>

#include "regolith/talus.hpp"
#include "talus_materials.hpp"
#include "talus_shadows.hpp"

namespace godot {

// Where the node's meshes stand, and which of them each is.
struct TalusInstances {
	std::vector<Transform3D> transforms;
	std::vector<uint32_t> kinds; // into JoinedMesh::ranges, one per transform; empty: all the first
};

// What the node hands the render thread each frame.
struct TalusFrame {
	enum DebugView {
		DEBUG_NONE,
		DEBUG_CLUSTERS,
		DEBUG_TRIANGLES,
	};

	std::shared_ptr<const regolith::talus::JoinedMesh> mesh;
	// what the raster needs of the mesh's materials, made with it
	std::shared_ptr<const talus_materials::RasterMaterials> materials;
	// relative to the node; shared, so a frame copies no list
	std::shared_ptr<const TalusInstances> instances;
	Transform3D node; // global
	Vector3 sun; // global, toward the sun
	double sun_energy = 0.0;
	RID sun_light; // the DirectionalLight3D's light: its shadow mask is named for it; invalid for none
	double sun_source_radius = 0.0; // sin of half the sun's angular size
	double error_pixels = 1.0;
	double cull_margin = 0.0; // how far (m, the mesh's frame) its materials' vertex() may move a vertex
	// past this distance from the camera (m) its materials' vertex() doesn't run; 0: everywhere
	double wind_distance = 0.0;
	// its vertex() moves its shadow too (redrawn every frame), or the shadow
	// stays at rest, cached
	bool static_shadow = false;
	double near = 0.05; // m
	int debug_view = DEBUG_NONE;
	bool diagnostics = false;
};

// One pass of the walk and raster: the camera's view, the sun's clipmap
// levels, or a region of SDFGI voxels. Each has its own instances and
// lists (voxels use the sun's: SDFGI runs before the shadow pass).
struct TalusView {
	enum Kind : uint32_t {
		CAMERA, // as regolith_talus_common.glsli's PASS_*
		SHADOW,
		VOXELS,
	};
	RID params, instances, visible, hardware;
	uint32_t instance_count = 0;
	uint32_t instance_capacity = 0; // the instances it has room for, the placed ones counted
	uint32_t placed_capacity = 0; // those the walk may place, after its own
	uint32_t visible_capacity = 0; // clusters its visible list has room for
	RID hardware_framebuffer, hardware_pipe;
	Kind kind = CAMERA;
};

// A region of SDFGI voxels being made (RenderSceneData.get_sdfgi_region, patch 0007).
struct VoxelRegion {
	Vector3i from, size; // voxels, in the cascade's images
	AABB bounds; // in the world
	RID albedo, facing;
};

// Talus on the GPU, in three steps of Godot's frame: before its opaque pass
// (clusters chosen and drawn into the visibility image, its depth into
// Godot's, the surface under each pixel resolved for the material passes);
// once every Talus node has done that, with a sun, its virtual shadow map
// drawn and projected into the shadow mask Godot's lit pass reads, one mask
// for all the nodes; and after the opaque pass (its motion vectors). Its
// material passes, Godot instances, shade it in Godot's opaque pass.
// Called on the render thread only, but for set_frame, get_timings and
// get_surface.
class TalusRenderer {
public:
	using SurfaceTextures = std::array<RID, talus_materials::SURFACE_COUNT>;

	// the node's instances at most: the walk's first level queues every
	// child of every instance's root, in each clipmap level of a shadow pass
	static const int MAX_INSTANCES;

	~TalusRenderer();
	void set_frame(TalusFrame &&p_frame);
	// GPU ms per pass, from the last frame the renderer timed
	Dictionary get_timings();
	// the resolved surface's textures (the material passes read them), or none yet
	SurfaceTextures get_surface();

	void prepare(RenderData *p_data);
	// its shadows into the sun's mask, after every node's prepare
	void shade_sun(RenderData *p_data);
	// after Godot's opaque pass: Talus's motion vectors, and its debug views
	void finish(RenderData *p_data);
	// Talus into the SDFGI region being voxelized, as SDFGI's own meshes are
	void voxelize(RenderData *p_data);
	// The shadow mask taken out of the render buffers it was last in, so
	// Godot stops shading with it. Render thread, between frames.
	void release_mask();

private:
	bool ensure_pipelines();
	void compile_raster_bins();
	// every shader compiled for p_materials' raster code
	void compile_for(const std::shared_ptr<const talus_materials::RasterMaterials> &p_materials);
	// this frame's data from the node, the mesh and instances uploaded; false for nothing to draw
	bool take_frame();
	static bool region_of(RenderData *p_data, VoxelRegion &r_region);
	void upload_mesh(const std::shared_ptr<const regolith::talus::JoinedMesh> &p_mesh);
	void read_timings(bool p_diagnostics);
	void ensure_screen(const Vector2i &p_size, const Vector2i &p_window);
	void make_surface(const Vector2i &p_size);
	void free_retired(bool p_all);
	void resolve(const Ref<RenderSceneBuffersRD> &p_buffers, RID p_depth, const Vector2i &p_size);
	void use_scene(RenderSceneData *p_scene);
	void ensure_view(TalusView &r_view, uint32_t p_instance_count);
	void upload_instances();
	// the lists sized for what this many instances can ask of them
	void size_lists(uint64_t p_clusters, uint64_t p_items, uint64_t p_placed);
	void ensure_visible(TalusView &r_view, uint32_t p_capacity);
	// p_wind_levels: the copies (levels) in which instances within the wind distance run their vertex()
	void expand_instances(const TalusView &p_view, const Transform3D &p_node_to_view, uint32_t p_levels, uint32_t p_wind_levels);
	uint32_t wind_levels(const Clipmap &p_clipmap) const;
	RID make_hardware_pipeline(int64_t p_format, bool p_depth_clamp);
	RID ensure_depth_framebuffer(RID p_depth);
	void write_depth(RID p_depth);
	RID share_mask(const Ref<RenderSceneBuffersRD> &p_buffers, const Vector2i &p_size);
	std::vector<Ref<RDUniform>> uniforms(const TalusView &p_view, int p_in) const;
	// p_proj and p_size are the camera's, p_view_to_world the view's; p_to_previous_clip the camera view's to last frame's clip
	void upload_params(const TalusView &p_view, const Projection &p_proj, const Vector2i &p_size, const Transform3D &p_view_to_world,
			const Projection &p_to_previous_clip, bool p_shadow_on, const VoxelRegion *p_region = nullptr);
	// The view's walk (its first level from every root at every instance,
	// or, for the camera's post pass, from the main pass's occluded queue),
	// its compute raster, and its hardware draw.
	void walk_view(const TalusView &p_view, uint32_t p_pass, bool p_previous);
	void raster_view(const TalusView &p_view);
	void hardware_view(const TalusView &p_view);
	// walk, raster and hardware draw of a pass tested once (shadow, voxels)
	void draw_view(const TalusView &p_view);
	// the camera's two passes (two-pass occlusion), its depth in Godot's after each
	void draw_camera(RID p_depth, const Vector2i &p_size);
	void post_step(uint32_t p_step);
	// the depth pyramid p_index from Godot's depth (with Talus's in it)
	void build_pyramid(int p_index, RID p_depth, const Vector2i &p_size);
	// p_others: another Talus node has shadows to draw this frame too
	void draw_shadows(const Transform3D &p_camera, const Projection &p_proj, const Vector2i &p_size, RID p_depth, const Vector3 &p_sun, bool p_others);
	void free_screen();
	void free_depth_framebuffer();
	void replace_surface(const SurfaceTextures &p_surface, const Vector2i &p_size);
	void free_all();

	std::mutex mutex_;
	TalusFrame frame_;
	Dictionary timings_;

	RenderingDevice *rd_ = nullptr;
	TalusFrame now_; // the frame being drawn
	bool failed_ = false;
	// the materials the shaders were compiled for, and their raster code
	std::shared_ptr<const talus_materials::RasterMaterials> compiled_materials_;
	Dictionary generated_;
	RID clear_shader_, pyramid_shader_, walk_args_shader_, cull_shader_, hardware_shader_, instances_shader_;
	RID resolve_shader_, finish_shader_, post_shader_;
	RID clear_pipe_, pyramid_pipe_, walk_args_pipe_, cull_pipe_, instances_pipe_, resolve_pipe_, finish_pipe_, post_pipe_;
	// the raster's bins (combinations of material code and cluster kind):
	// with the materials' code or without (clusters whose vertex() runs or
	// not), for triangle clusters or voxel clusters; each draws only its own
	// clusters
	static constexpr int RASTER_BINS = 4;
	RID raster_shaders_[RASTER_BINS], raster_pipes_[RASTER_BINS];
	// the raster's dispatch from the visible list's count
	RID raster_args_shader_, raster_args_pipe_;
	// the node's instances, uploaded when they change
	std::shared_ptr<const TalusInstances> uploaded_instances_;
	RID node_instances_, node_kinds_;
	uint32_t node_instance_count_ = 0;
	RID nearest_;
	// the mesh, uploaded once
	std::shared_ptr<const regolith::talus::JoinedMesh> uploaded_;
	RID positions_, normals_, attributes_, cluster_vertices_, triangles_, clusters_, groups_, nodes_, roots_, placements_, materials_,
			masks_, bricks_, voxels_, meshes_;
	uint32_t walk_levels_ = 0;
	// the walk's two queues, each level reading one and writing the other,
	// and the next level's dispatch size
	RID queues_[2], walk_dispatch_;
	uint32_t walk_capacity_ = 0; // what each queue and the occluded list have room for
	// what the camera's main pass found occluded, for its post pass (a queue's layout)
	RID occluded_;
	// the queue the walk's first level reads, where it reads one (the post pass's)
	RID first_queue_;
	RID visible_pages_; // the page of each visible entry of a shadow pass
	TalusView camera_, sun_, voxel_view_;
	// Godot's SDFGI images while voxelizing, else 1x1x1 stand-ins
	RID voxel_albedo_, voxel_facing_, no_voxel_albedo_, no_voxel_facing_;
	TalusShadows shadows_;
	RID mask_; // this frame's shadow mask, or the stand-in
	RID no_mask_; // bound where there is no shadow mask
	bool shadow_on_ = false;
	bool shadow_due_ = false; // prepared this frame, its shadows not drawn yet
	Vector3 sun_world_; // this frame's, toward the sun
	Ref<RenderSceneBuffersRD> mask_buffers_; // where the mask was last added
	// Godot's scene data this frame (TIME, the TAA jitters), else a stand-in of its size
	RID scene_, no_scene_;
	// last frame's camera, for motion vectors; this frame's once prepared
	Transform3D previous_camera_;
	Projection previous_projection_;
	bool has_previous_ = false;
	// stand-ins for Godot's buffers where a pass has none to write
	RID no_normal_roughness_, no_velocity_, no_color_;
	// sized to the screen
	Vector2i screen_;
	RID vis_image_;
	// two depth pyramids: the one built this frame, and last frame's final
	// one (the main pass's); the cull reads cull_pyramid_
	RID pyramid_[2];
	std::vector<RID> pyramid_mips_[2];
	int pyramid_now_ = 0;
	bool has_previous_pyramid_ = false;
	RID cull_pyramid_;
	std::vector<Vector2i> pyramid_sizes_;
	SurfaceTextures surface_; // read under mutex_ by get_surface
	Vector2i surface_size_; // at least the screen's
	// surfaces of a former size, freed once no frame in flight still reads them
	struct Retired {
		SurfaceTextures textures;
		uint64_t frame = 0;
	};
	std::vector<Retired> retired_;
	uint64_t frame_count_ = 0;
	// Godot's depth alone, for Talus's depth before Godot's lit pass
	RID depth_shader_, depth_pipe_, depth_framebuffer_, depth_fb_depth_;
	int64_t depth_format_ = -1; // the framebuffer format depth_pipe_ was made for
};

} // namespace godot
