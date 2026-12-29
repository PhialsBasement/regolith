// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_renderer.hpp"

#include <algorithm>
#include <bit>
#include <cfloat>
#include <cmath>
#include <iterator>
#include <unordered_map>

#include <godot_cpp/classes/rd_pipeline_color_blend_state.hpp>
#include <godot_cpp/classes/rd_pipeline_color_blend_state_attachment.hpp>
#include <godot_cpp/classes/rd_pipeline_depth_stencil_state.hpp>
#include <godot_cpp/classes/rd_pipeline_multisample_state.hpp>
#include <godot_cpp/classes/rd_pipeline_rasterization_state.hpp>
#include <godot_cpp/classes/rd_texture_format.hpp>
#include <godot_cpp/classes/rd_texture_view.hpp>
#include <godot_cpp/classes/render_scene_data.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "rd_util.hpp"

using namespace godot::rdu;

namespace godot {

namespace {

using RD = RenderingDevice;

// RenderingDevice::SUPPORTS_IMAGE_ATOMIC_64_BIT, added by engine patch 0005
// after the API godot-cpp was generated from
constexpr int64_t SUPPORTS_IMAGE_ATOMIC_64_BIT = 14;
// clusters drawn per pass at most: 8 bytes each
constexpr uint32_t VISIBLE_CAPACITY = 1u << 23;
// the visibility image keeps 25 bits of visible slot
static_assert(VISIBLE_CAPACITY <= (1u << 25));
constexpr uint32_t VISIBLE_HEADER_BYTES = 16;
// triangles the hardware draws per pass at most, 4 bytes each
constexpr uint32_t HARDWARE_CAPACITY = 1u << 20;
constexpr uint32_t HARDWARE_HEADER_BYTES = 16; // the indirect draw's arguments
// a triangle longer than this on its target (px) goes to the hardware
constexpr double HARDWARE_EDGE_PX = 32.0;
// (instance, node) pairs one level of the walk holds at most, 8 bytes each
constexpr uint32_t WALK_CAPACITY = 1u << 23;
// instances the walk places per pass at most (a tree's leaves), 64 bytes each
constexpr uint32_t PLACED_CAPACITY = 1u << 21;
// the lists of a small scene have at least this much room, and a sun's
// visible list this many entries a cluster (one per raster window it is in)
constexpr uint64_t MIN_LIST = 1u << 16;
constexpr uint64_t WINDOWS_PER_CLUSTER = 2;
// a list shrinks once it is this many times too big
constexpr uint64_t LIST_SHRINK = 4;
constexpr uint32_t GPU_INSTANCE_BYTES = 64;
constexpr uint32_t QUEUE_HEADER_BYTES = 16;
constexpr uint32_t DISPATCH_BYTES = 16;
constexpr int CULL_LOCAL = 64;
constexpr int SCREEN_LOCAL = 8;
constexpr uint32_t PARAMS_BYTES = 432;
// SDFGI voxelizes each region along all three axes
constexpr uint32_t VOXEL_AXES = 3;
// the walk keeps clusters whose error is within this many voxels
constexpr double VOXEL_ERROR = 1.0;
// shadow LOD bias: shadows' error threshold is 2^this times the camera's
constexpr double SHADOW_LOD_BIAS = 1.0;
// a shadow pass's target: each clipmap level's virtual texels, drawn one
// raster window (8 x 8 pages of 128) at a time: the hardware's viewport
constexpr int SHADOW_TEXELS_XY = 16384;
constexpr int SHADOW_WINDOW_TEXELS = 8 * 128;
// the GPU's Cluster, Placement, Brick, Voxel and vertex attributes, as in regolith_talus_common.glsli
constexpr size_t GPU_CLUSTER_WORDS = 24;
constexpr size_t GPU_PLACEMENT_WORDS = 16;
constexpr size_t GPU_BRICK_WORDS = 8;
constexpr size_t GPU_VOXEL_WORDS = 12;
constexpr size_t GPU_ATTRIBUTE_WORDS = 12;
constexpr size_t GPU_INSTANCE_WORDS = 16;
// Godot's SceneDataBlock (this frame's and last frame's SceneData) in a
// double precision build: what the shaders' GodotScene reads
constexpr uint32_t GODOT_SCENE_BYTES = 2 * 2864;
// frames the GPU may still be drawing after the CPU moves on: a retired
// surface texture is freed after this many
constexpr uint64_t FRAMES_IN_FLIGHT = 3;
// Talus's resolved surface, as regolith_talus_resolve.glsl's images
constexpr RenderingDevice::DataFormat SURFACE_FORMATS[talus_materials::SURFACE_COUNT] = {
	RenderingDevice::DATA_FORMAT_R32G32B32A32_SFLOAT, RenderingDevice::DATA_FORMAT_R32G32B32A32_SFLOAT,
	RenderingDevice::DATA_FORMAT_R16G16B16A16_SFLOAT, RenderingDevice::DATA_FORMAT_R16G16B16A16_SFLOAT,
	RenderingDevice::DATA_FORMAT_R16G16B16A16_SFLOAT, RenderingDevice::DATA_FORMAT_R8G8B8A8_UNORM,
	RenderingDevice::DATA_FORMAT_R32G32B32A32_SFLOAT, RenderingDevice::DATA_FORMAT_R16G16B16A16_SFLOAT,
	RenderingDevice::DATA_FORMAT_R16G16B16A16_SFLOAT
};
// where Godot keeps the buffers Talus writes besides its colour and depth
const char *const FORWARD_CONTEXT = "forward_clustered";
const char *const NORMAL_ROUGHNESS = "normal_roughness";
const char *const BUFFERS_CONTEXT = "render_buffers";
const char *const VELOCITY = "velocity";
// the generated part of the shaders: each mesh's materials' vertex()
const char *const OFFSET_INCLUDE = "regolith_talus_offset.glsli";
// the raster's kind: triangle clusters or voxel clusters
const char *const RASTER_KIND_INCLUDE = "regolith_talus_raster_kind.glsli";
constexpr int BRICK_SIDE = 4;
constexpr double NS_PER_MS = 1e6;

// the shadow mask, where Godot's patch 0006 looks for it
const char *const MASK_CONTEXT = "screen_shadow";

// One sun's mask in one set of render buffers, shared by every Talus node
// drawn there (patch 0006 takes one sun's). Render thread only.
struct SharedMask {
	RID light;
	bool begun = false; // cleared to lit this frame: the next node's shadows multiply in
	int nodes = 0; // with shadows to draw this frame
};
std::unordered_map<uint64_t, SharedMask> shared_masks; // by the render buffers' instance id

// the cull's passes, as regolith_talus_cull.glsl's PASS_*
constexpr uint32_t PASS_ONE = 0;
constexpr uint32_t PASS_MAIN = 1;
constexpr uint32_t PASS_POST = 2;
// regolith_talus_post.glsl's steps
constexpr uint32_t POST_BEFORE = 0;
constexpr uint32_t POST_AFTER = 1;

// GPU time stamps, and each timing as the span between two of them
const char *const STAMP_START = "Talus start";
const char *const STAMP_CULL = "Talus cull";
const char *const STAMP_RASTER = "Talus raster";
const char *const STAMP_HARDWARE = "Talus hardware";
const char *const STAMP_POST = "Talus post";
const char *const STAMP_RESOLVE = "Talus resolve";
const char *const STAMP_SHADOW_START = "Talus shadow start";
const char *const STAMP_SHADOW_PAGES = "Talus shadow pages";
const char *const STAMP_SHADOW_CULL = "Talus shadow cull";
const char *const STAMP_SHADOW_RASTER = "Talus shadow raster";
const char *const STAMP_SHADOW_DRAW = "Talus shadow draw";
const char *const STAMP_SHADOW_PROJECT = "Talus shadow project";
const char *const STAMP_SHADOW_HZB = "Talus shadow HZB";
const char *const STAMP_FINISH_START = "Talus finish start";
const char *const STAMP_FINISH = "Talus finish";
struct TimingSpan {
	const char *from, *to, *key;
};
const TimingSpan SPANS[] = {
	{ STAMP_START, STAMP_CULL, "cull_ms" },
	{ STAMP_CULL, STAMP_RASTER, "raster_ms" },
	{ STAMP_RASTER, STAMP_HARDWARE, "hardware_ms" },
	{ STAMP_HARDWARE, STAMP_POST, "post_ms" },
	{ STAMP_POST, STAMP_RESOLVE, "resolve_ms" },
	{ STAMP_SHADOW_START, STAMP_SHADOW_PAGES, "shadow_pages_ms" },
	{ STAMP_SHADOW_PAGES, STAMP_SHADOW_DRAW, "shadow_draw_ms" },
	{ STAMP_SHADOW_PAGES, STAMP_SHADOW_CULL, "shadow_cull_ms" },
	{ STAMP_SHADOW_CULL, STAMP_SHADOW_RASTER, "shadow_raster_ms" },
	{ STAMP_SHADOW_RASTER, STAMP_SHADOW_DRAW, "shadow_hardware_ms" },
	{ STAMP_SHADOW_DRAW, STAMP_SHADOW_PROJECT, "shadow_project_ms" },
	{ STAMP_SHADOW_PROJECT, STAMP_SHADOW_HZB, "shadow_hzb_ms" },
	{ STAMP_FINISH_START, STAMP_FINISH, "finish_ms" },
};

void push_word(std::vector<uint32_t> &r_v, double p_x) {
	r_v.push_back(std::bit_cast<uint32_t>(float(p_x)));
}

void push_sphere(std::vector<uint32_t> &r_v, const regolith::talus::Sphere &p_s) {
	for (float x : { p_s.x, p_s.y, p_s.z, p_s.r }) {
		push_word(r_v, x);
	}
}

void push_projection(std::vector<uint32_t> &r_v, const Projection &p_m) {
	for (int c = 0; c < 4; ++c) {
		for (int r = 0; r < 4; ++r) {
			push_word(r_v, p_m.columns[c][r]);
		}
	}
}

template <typename T>
RID storage_of(RD *p_rd, const std::vector<T> &p_data) {
	return p_rd->storage_buffer_create(uint32_t(p_data.size() * sizeof(T)), bytes_of(p_data.data(), p_data.size() * sizeof(T)));
}

// a storage buffer can't be empty: p_data, or p_empty_count zeros
template <typename T>
RID nonempty_storage_of(RD *p_rd, const std::vector<T> &p_data, size_t p_empty_count) {
	return storage_of(p_rd, p_data.empty() ? std::vector<T>(p_empty_count, T()) : p_data);
}

void free_rid(RD *p_rd, RID &r_rid) {
	if (r_rid.is_valid()) {
		p_rd->free_rid(r_rid);
		r_rid = RID();
	}
}

// the rows of p_m's 3x4
void push_rows(std::vector<uint32_t> &r_v, const Transform3D &p_m) {
	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < 3; ++c) {
			push_word(r_v, p_m.basis.rows[r][c]);
		}
		push_word(r_v, p_m.origin[r]);
	}
}

double largest_scale(const Basis &p_b) {
	const Vector3 scale = p_b.get_scale_abs();
	return std::max({ scale.x, scale.y, scale.z });
}

// A brick as the GPU reads it: mask, first voxel, the occupied extent
// past its start (2 bits per axis, less 1), then its start.
void push_brick(std::vector<uint32_t> &r_v, const regolith::talus::Brick &p_b) {
	int extent[3] = { 0, 0, 0 };
	for (int i = 0; i < BRICK_SIDE * BRICK_SIDE * BRICK_SIDE; ++i) {
		if (!(p_b.mask >> i & 1ull)) {
			continue;
		}
		extent[0] = std::max(extent[0], i % BRICK_SIDE);
		extent[1] = std::max(extent[1], i / BRICK_SIDE % BRICK_SIDE);
		extent[2] = std::max(extent[2], i / (BRICK_SIDE * BRICK_SIDE));
	}
	const uint32_t packed = uint32_t(extent[0]) | uint32_t(extent[1]) << 2 | uint32_t(extent[2]) << 4;
	r_v.insert(r_v.end(), { uint32_t(p_b.mask), uint32_t(p_b.mask >> 32), p_b.first_voxel, packed });
	for (int32_t x : { p_b.position[0], p_b.position[1], p_b.position[2], 0 }) {
		r_v.push_back(std::bit_cast<uint32_t>(x));
	}
}

// a 1x1x1 3D storage image: what a voxel image binding holds outside a voxel pass
RID voxel_stand_in(RD *p_rd, RD::DataFormat p_format, uint64_t p_usage) {
	Ref<RDTextureFormat> f;
	f.instantiate();
	f->set_format(p_format);
	f->set_texture_type(RD::TEXTURE_TYPE_3D);
	f->set_usage_bits(p_usage);
	Ref<RDTextureView> v;
	v.instantiate();
	return p_rd->texture_create(f, v);
}

// The node's materials as the GPU reads them: albedo, flags (double sided,
// its vertex() moves vertices), its mask (first word, width, height).
std::vector<uint32_t> material_words(const regolith::talus::Mesh &p_mesh, const talus_materials::RasterMaterials &p_raster) {
	std::vector<uint32_t> words;
	for (size_t i = 0; i < p_mesh.materials.size(); ++i) {
		const regolith::talus::Material &m = p_mesh.materials[i];
		const talus_materials::RasterMaterials::Entry e = i < p_raster.entries.size() ? p_raster.entries[i] : talus_materials::RasterMaterials::Entry();
		for (float x : m.albedo) {
			push_word(words, x);
		}
		words.insert(words.end(), { m.double_sided, e.moves, 0u, 0u, e.mask_offset, e.mask_width, e.mask_height, 0u });
	}
	return words;
}

std::vector<uint32_t> attribute_words(const regolith::talus::Mesh &p_mesh) {
	std::vector<uint32_t> words;
	words.reserve(p_mesh.attributes.size() * GPU_ATTRIBUTE_WORDS);
	for (const regolith::talus::VertexAttributes &a : p_mesh.attributes) {
		for (float x : { a.tangent[0], a.tangent[1], a.tangent[2], a.tangent[3], a.uv[0], a.uv[1], a.uv2[0], a.uv2[1], a.color[0], a.color[1],
					 a.color[2], a.color[3] }) {
			push_word(words, x);
		}
	}
	return words;
}

RID small_storage(RD *p_rd, RD::DataFormat p_format, int p_w, int p_h, uint64_t p_usage) {
	Ref<RDTextureFormat> f;
	f.instantiate();
	f->set_format(p_format);
	f->set_width(uint32_t(p_w));
	f->set_height(uint32_t(p_h));
	f->set_usage_bits(p_usage);
	Ref<RDTextureView> v;
	v.instantiate();
	return p_rd->texture_create(f, v);
}

// wind level bias: a level animates what is within the wind distance this
// many levels finer
constexpr double WIND_LEVEL_BIAS = 3.0;
constexpr double CM_PER_M = 100.0;

} // namespace

// The clipmap levels (from the finest) whose instances within the wind
// distance run their vertex(): level l (2^l cm across, less its resolution
// bias) where 2^(l - WIND_LEVEL_BIAS) cm is within it.
uint32_t TalusRenderer::wind_levels(const Clipmap &p_clipmap) const {
	const uint32_t count = shadows_.level_count();
	if (now_.wind_distance <= 0.0) {
		return count; // no wind distance: wind everywhere
	}
	const double last = WIND_LEVEL_BIAS + p_clipmap.resolution_lod_bias + std::log2(now_.wind_distance * CM_PER_M);
	const double levels = std::floor(last) - TalusShadows::FIRST_LEVEL + 1.0;
	return uint32_t(std::clamp(levels, 0.0, double(count)));
}

const int TalusRenderer::MAX_INSTANCES = int(WALK_CAPACITY / (regolith::talus::NODE_CHILDREN * TalusShadows::LEVEL_COUNT));

TalusRenderer::~TalusRenderer() {
	if (!rd_) {
		return;
	}
	replace_surface(SurfaceTextures(), Vector2i());
	free_retired(true);
	free_all();
}

void TalusRenderer::set_frame(TalusFrame &&p_frame) {
	std::lock_guard<std::mutex> guard(mutex_);
	frame_ = std::move(p_frame);
}

Dictionary TalusRenderer::get_timings() {
	std::lock_guard<std::mutex> guard(mutex_);
	return timings_;
}

TalusRenderer::SurfaceTextures TalusRenderer::get_surface() {
	std::lock_guard<std::mutex> guard(mutex_);
	return surface_;
}

// the surface textures out of use, once no frame in flight still reads them (or all of them)
void TalusRenderer::free_retired(bool p_all) {
	auto kept = retired_.begin();
	for (Retired &r : retired_) {
		if (!p_all && frame_count_ - r.frame <= FRAMES_IN_FLIGHT) {
			*kept++ = r;
			continue;
		}
		for (RID &t : r.textures) {
			free_rid(rd_, t);
		}
	}
	retired_.erase(kept, retired_.end());
}

void TalusRenderer::free_screen() {
	for (std::vector<RID> &mips : pyramid_mips_) {
		for (RID &m : mips) {
			free_rid(rd_, m);
		}
		mips.clear();
	}
	pyramid_sizes_.clear();
	has_previous_pyramid_ = false;
	cull_pyramid_ = RID();
	free_depth_framebuffer();
	for (RID *r : { &camera_.hardware_framebuffer, &vis_image_, &pyramid_[0], &pyramid_[1] }) {
		free_rid(rd_, *r);
	}
	screen_ = Vector2i();
}

// Godot frees it itself with the depth texture it is on, when its buffers change.
void TalusRenderer::free_depth_framebuffer() {
	if (depth_framebuffer_.is_valid() && rd_->framebuffer_is_valid(depth_framebuffer_)) {
		rd_->free_rid(depth_framebuffer_);
	}
	depth_framebuffer_ = RID();
}

// p_surface in place of the surface textures, which the material passes may read a few frames yet.
void TalusRenderer::replace_surface(const SurfaceTextures &p_surface, const Vector2i &p_size) {
	std::lock_guard<std::mutex> guard(mutex_);
	retired_.push_back({ surface_, frame_count_ });
	surface_ = p_surface;
	surface_size_ = p_size;
}

void TalusRenderer::free_all() {
	if (!rd_) {
		return;
	}
	free_screen();
	replace_surface(SurfaceTextures(), Vector2i()); // retired: a material pass may still be bound to it
	shadows_.free_all();
	for (TalusView *v : { &camera_, &sun_ }) {
		for (RID *r : { &v->params, &v->instances, &v->visible, &v->hardware, &v->hardware_pipe, &v->hardware_framebuffer }) {
			free_rid(rd_, *r);
		}
	}
	for (int b = 0; b < RASTER_BINS; ++b) {
		free_rid(rd_, raster_pipes_[b]);
		free_rid(rd_, raster_shaders_[b]);
	}
	for (RID *r : { &clear_pipe_, &pyramid_pipe_, &walk_args_pipe_, &cull_pipe_, &instances_pipe_, &resolve_pipe_, &finish_pipe_,
				 &post_pipe_, &post_shader_, &occluded_, &raster_args_pipe_, &raster_args_shader_, &instances_shader_, &node_instances_,
				 &depth_pipe_, &depth_shader_, &clear_shader_, &pyramid_shader_, &walk_args_shader_, &cull_shader_, &hardware_shader_,
				 &resolve_shader_, &finish_shader_, &nearest_,
				 &positions_, &normals_, &attributes_, &cluster_vertices_, &triangles_, &clusters_, &groups_, &nodes_, &roots_,
				 &placements_, &materials_, &masks_, &bricks_, &voxels_, &meshes_, &node_kinds_, &queues_[0], &queues_[1], &walk_dispatch_, &no_mask_,
				 &visible_pages_, &no_voxel_albedo_, &no_voxel_facing_, &voxel_view_.params, &no_scene_, &no_normal_roughness_,
				 &no_velocity_, &no_color_ }) {
		free_rid(rd_, *r);
	}
	uploaded_.reset();
	uploaded_instances_.reset();
	node_instance_count_ = 0;
	depth_format_ = -1;
	rd_ = nullptr;
}

void TalusRenderer::compile_for(const std::shared_ptr<const talus_materials::RasterMaterials> &p_materials) {
	RD *rd = rd_;
	free_all(); // every shader was compiled for the last materials
	rd_ = rd;
	failed_ = false;
	compiled_materials_ = p_materials;
	generated_ = Dictionary();
	generated_[OFFSET_INCLUDE] = String(p_materials->offset_glsl.c_str());
}

// The raster's bins: still triangles, still voxels (no material code:
// regolith_talus_offset.glsli as it is), then the same moving (the
// materials' code); each its kind (regolith_talus_raster_kind.glsli).
void TalusRenderer::compile_raster_bins() {
	for (int b = 0; b < RASTER_BINS; ++b) {
		const bool moving = b >= RASTER_BINS / 2;
		Dictionary includes = moving ? generated_.duplicate() : Dictionary();
		includes[RASTER_KIND_INCLUDE] = (b % 2) != 0 ? "const bool RASTER_VOXELS = true;\n" : "const bool RASTER_VOXELS = false;\n";
		raster_shaders_[b] = compile(rd_, "regolith_talus_raster", includes);
	}
}

bool TalusRenderer::ensure_pipelines() {
	if (failed_) {
		return false;
	}
	if (raster_pipes_[0].is_valid()) {
		return true;
	}
	if (!rd_->has_feature(RD::Features(SUPPORTS_IMAGE_ATOMIC_64_BIT))) {
		UtilityFunctions::push_error("Regolith: Talus needs 64-bit image atomics (engine patch 0005 and a GPU with them)");
		failed_ = true;
		return false;
	}
	clear_shader_ = compile(rd_, "regolith_talus_clear", generated_);
	pyramid_shader_ = compile(rd_, "regolith_talus_pyramid", generated_);
	walk_args_shader_ = compile(rd_, "regolith_talus_walk_args", generated_);
	cull_shader_ = compile(rd_, "regolith_talus_cull", generated_);
	compile_raster_bins();
	hardware_shader_ = compile_raster(rd_, "regolith_talus_hardware", generated_);
	instances_shader_ = compile(rd_, "regolith_talus_instances", generated_);
	depth_shader_ = compile_raster(rd_, "regolith_talus_depth", generated_);
	resolve_shader_ = compile(rd_, "regolith_talus_resolve", generated_);
	finish_shader_ = compile(rd_, "regolith_talus_finish", generated_);
	post_shader_ = compile(rd_, "regolith_talus_post", generated_);
	raster_args_shader_ = compile(rd_, "regolith_talus_raster_args", generated_);
	for (RID s : { clear_shader_, pyramid_shader_, walk_args_shader_, cull_shader_, hardware_shader_, instances_shader_, depth_shader_,
				 resolve_shader_, finish_shader_, post_shader_, raster_args_shader_, raster_shaders_[0], raster_shaders_[1],
				 raster_shaders_[2], raster_shaders_[3] }) {
		if (!s.is_valid()) {
			failed_ = true;
			return false;
		}
	}
	if (!shadows_.ensure(rd_, generated_)) {
		failed_ = true;
		return false;
	}
	clear_pipe_ = rd_->compute_pipeline_create(clear_shader_);
	pyramid_pipe_ = rd_->compute_pipeline_create(pyramid_shader_);
	walk_args_pipe_ = rd_->compute_pipeline_create(walk_args_shader_);
	cull_pipe_ = rd_->compute_pipeline_create(cull_shader_);
	for (int b = 0; b < RASTER_BINS; ++b) {
		raster_pipes_[b] = rd_->compute_pipeline_create(raster_shaders_[b]);
	}
	instances_pipe_ = rd_->compute_pipeline_create(instances_shader_);
	resolve_pipe_ = rd_->compute_pipeline_create(resolve_shader_);
	finish_pipe_ = rd_->compute_pipeline_create(finish_shader_);
	post_pipe_ = rd_->compute_pipeline_create(post_shader_);
	raster_args_pipe_ = rd_->compute_pipeline_create(raster_args_shader_);
	nearest_ = make_sampler(rd_, false, RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE, RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE);
	for (TalusView *v : { &camera_, &sun_ }) {
		v->params = rd_->uniform_buffer_create(PARAMS_BYTES);
		v->hardware = rd_->storage_buffer_create(HARDWARE_HEADER_BYTES + HARDWARE_CAPACITY * sizeof(uint32_t), PackedByteArray(),
				RD::STORAGE_BUFFER_USAGE_DISPATCH_INDIRECT);
	}
	sun_.kind = TalusView::SHADOW;
	// the voxel pass shares the sun's lists (SDFGI runs first in a frame), with its own parameters
	voxel_view_.kind = TalusView::VOXELS;
	voxel_view_.params = rd_->uniform_buffer_create(PARAMS_BYTES);
	// as SDFGI's: albedo plainly stored, facing bits OR-ed atomically
	no_voxel_albedo_ = voxel_stand_in(rd_, RD::DATA_FORMAT_R16_UINT, RD::TEXTURE_USAGE_STORAGE_BIT);
	no_voxel_facing_ = voxel_stand_in(rd_, RD::DATA_FORMAT_R32_UINT, RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_STORAGE_ATOMIC_BIT);
	voxel_albedo_ = no_voxel_albedo_;
	voxel_facing_ = no_voxel_facing_;
	// one raster window: each entry's is moved to its corner; depth is clamped, not clipped
	sun_.hardware_framebuffer = rd_->framebuffer_create_empty(Vector2i(SHADOW_WINDOW_TEXELS, SHADOW_WINDOW_TEXELS));
	sun_.hardware_pipe = make_hardware_pipeline(rd_->framebuffer_get_format(sun_.hardware_framebuffer), true);
	walk_dispatch_ = rd_->storage_buffer_create(DISPATCH_BYTES, PackedByteArray(), RD::STORAGE_BUFFER_USAGE_DISPATCH_INDIRECT);
	no_mask_ = small_storage(rd_, RD::DATA_FORMAT_R8_UNORM, 1, 1, RD::TEXTURE_USAGE_STORAGE_BIT);
	no_normal_roughness_ = small_storage(rd_, RD::DATA_FORMAT_R8G8B8A8_UNORM, 1, 1, RD::TEXTURE_USAGE_STORAGE_BIT);
	no_velocity_ = small_storage(rd_, RD::DATA_FORMAT_R16G16_SFLOAT, 1, 1, RD::TEXTURE_USAGE_STORAGE_BIT);
	no_color_ = small_storage(rd_, RD::DATA_FORMAT_R16G16B16A16_SFLOAT, 1, 1, RD::TEXTURE_USAGE_STORAGE_BIT);
	no_scene_ = rd_->uniform_buffer_create(GODOT_SCENE_BYTES);
	scene_ = no_scene_;
	return true;
}

void TalusRenderer::upload_mesh(const std::shared_ptr<const regolith::talus::JoinedMesh> &p_mesh) {
	for (RID *r : { &positions_, &normals_, &attributes_, &cluster_vertices_, &triangles_, &clusters_, &groups_, &nodes_, &roots_,
				 &placements_, &materials_, &masks_, &bricks_, &voxels_, &meshes_ }) {
		free_rid(rd_, *r);
	}
	const regolith::talus::Mesh &m = p_mesh->mesh;
	// a mesh of voxels and placements only may have no vertices or triangles
	positions_ = nonempty_storage_of(rd_, m.positions, 3);
	normals_ = nonempty_storage_of(rd_, m.normals, 3);
	attributes_ = nonempty_storage_of(rd_, attribute_words(m), GPU_ATTRIBUTE_WORDS);
	cluster_vertices_ = nonempty_storage_of(rd_, m.cluster_vertices, 1);
	triangles_ = nonempty_storage_of(rd_, m.triangles, 1);
	std::vector<uint32_t> words;
	words.reserve(m.clusters.size() * GPU_CLUSTER_WORDS);
	for (const regolith::talus::Cluster &c : m.clusters) {
		words.insert(words.end(), { c.vertex_offset, c.vertex_count, c.triangle_offset, c.triangle_count });
		push_sphere(words, c.bounds);
		push_sphere(words, c.lod_bounds);
		push_sphere(words, c.parent_lod_bounds);
		push_word(words, c.lod_error);
		push_word(words, c.parent_error);
		words.insert(words.end(), { c.material, c.placement, c.brick_offset, c.brick_count, 0u, 0u });
	}
	clusters_ = storage_of(rd_, words);
	words.clear();
	for (const regolith::talus::Group &g : m.groups) {
		push_sphere(words, g.bounds);
		push_sphere(words, g.lod_bounds);
		words.insert(words.end(), { g.first_cluster, g.cluster_count, std::bit_cast<uint32_t>(g.parent_error), 0u });
	}
	groups_ = storage_of(rd_, words);
	words.clear();
	for (const regolith::talus::Node &n : m.nodes) {
		push_sphere(words, n.bounds);
		push_sphere(words, n.lod_bounds);
		words.insert(words.end(), { n.first, n.count, n.leaf, std::bit_cast<uint32_t>(n.max_parent_error) });
	}
	nodes_ = storage_of(rd_, words);
	words.clear();
	for (const regolith::talus::Placement &p : m.placements) {
		for (float x : p.rows) {
			push_word(words, x);
		}
		words.insert(words.end(), { m.parts[p.part], std::bit_cast<uint32_t>(p.scale), 0u, 0u });
	}
	placements_ = nonempty_storage_of(rd_, words, GPU_PLACEMENT_WORDS);
	materials_ = storage_of(rd_, material_words(m, *compiled_materials_));
	masks_ = nonempty_storage_of(rd_, compiled_materials_->mask_bits, 1);
	words.clear();
	for (const regolith::talus::Brick &b : m.bricks) {
		push_brick(words, b);
	}
	bricks_ = nonempty_storage_of(rd_, words, GPU_BRICK_WORDS);
	words.clear();
	for (const regolith::talus::VoxelAttributes &v : m.voxels) {
		for (float x : { v.normal[0], v.normal[1], v.normal[2], v.spread, v.uv[0], v.uv[1], v.uv2[0], v.uv2[1], v.color[0], v.color[1],
					 v.color[2], v.color[3] }) {
			push_word(words, x);
		}
	}
	voxels_ = nonempty_storage_of(rd_, words, GPU_VOXEL_WORDS);
	roots_ = storage_of(rd_, m.roots);
	words.clear();
	for (const regolith::talus::MeshRange &range : p_mesh->ranges) {
		const auto moves = [&](uint32_t p_material) {
			return p_material < compiled_materials_->entries.size() && compiled_materials_->entries[p_material].moves != 0;
		};
		const bool moving = std::any_of(range.materials.begin(), range.materials.end(), moves);
		words.insert(words.end(), { range.first_root, range.root_count, std::bit_cast<uint32_t>(range.radius), moving ? 1u : 0u });
	}
	meshes_ = storage_of(rd_, words);
	uploaded_instances_.reset(); // which of them are drawn, and the lists' sizes, follow the meshes
	walk_levels_ = m.walk_levels();
	uploaded_ = p_mesh;
}

// p_window: the window's size, the most a render scale up to 1 asks for
void TalusRenderer::ensure_screen(const Vector2i &p_size, const Vector2i &p_window) {
	if (p_size == screen_) {
		return;
	}
	free_screen();
	vis_image_ = small_storage(rd_, RD::DATA_FORMAT_R64_UINT, p_size.x, p_size.y, RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_STORAGE_ATOMIC_BIT);
	// the pyramid's first level is half the screen, rounded up; then the
	// GPU's own mip sizes (halved, rounded down) to 1x1
	Vector2i size((p_size.x + 1) / 2, (p_size.y + 1) / 2);
	pyramid_sizes_.push_back(size);
	while (size.x > 1 || size.y > 1) {
		size = Vector2i(std::max(1, size.x / 2), std::max(1, size.y / 2));
		pyramid_sizes_.push_back(size);
	}
	for (int i = 0; i < 2; ++i) {
		pyramid_[i] = make_storage(rd_, RD::DATA_FORMAT_R32_SFLOAT, pyramid_sizes_[0].x, pyramid_sizes_[0].y, 1, int(pyramid_sizes_.size()));
		pyramid_mips_[i] = mip_views(rd_, pyramid_[i], int(pyramid_sizes_.size()), RD::TEXTURE_SLICE_2D);
	}
	cull_pyramid_ = pyramid_[0];
	camera_.hardware_framebuffer = rd_->framebuffer_create_empty(p_size);
	if (!camera_.hardware_pipe.is_valid()) {
		camera_.hardware_pipe = make_hardware_pipeline(rd_->framebuffer_get_format(camera_.hardware_framebuffer), false);
	}
	// The material passes take new surface textures a frame late, and would shade
	// that frame from the old: so they are the window's size, and stay as the
	// render scale changes, drawn into and read in the corner it covers.
	if (p_size.x > surface_size_.x || p_size.y > surface_size_.y) {
		make_surface(p_size.max(p_window));
	}
	screen_ = p_size;
}

// the resolved surface's textures: written by the resolve pass, sampled by the material passes
void TalusRenderer::make_surface(const Vector2i &p_size) {
	SurfaceTextures surface;
	for (int i = 0; i < talus_materials::SURFACE_COUNT; ++i) {
		surface[i] = small_storage(rd_, SURFACE_FORMATS[i], p_size.x, p_size.y, RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT);
	}
	replace_surface(surface, p_size);
}

// the node's instances to the GPU, when the node gave new ones
void TalusRenderer::upload_instances() {
	if (uploaded_instances_ == now_.instances) {
		return;
	}
	const std::vector<regolith::talus::MeshRange> &ranges = now_.mesh->ranges;
	const TalusInstances &in = *now_.instances;
	std::vector<uint32_t> words, kinds;
	words.reserve(in.transforms.size() * 12);
	kinds.reserve(in.transforms.size());
	uint64_t clusters = 0, items = 0, placed = 0;
	for (size_t i = 0; i < in.transforms.size(); ++i) {
		const uint32_t kind = in.kinds.empty() ? 0 : in.kinds[i];
		if (kind >= ranges.size()) {
			WARN_PRINT_ONCE("RegolithTalus: an instance names a mesh past the end of mesh_paths; it isn't drawn.");
			continue;
		}
		push_rows(words, in.transforms[i]);
		kinds.push_back(kind);
		clusters += ranges[kind].clusters;
		items += ranges[kind].items;
		placed += ranges[kind].placed;
	}
	free_rid(rd_, node_instances_);
	free_rid(rd_, node_kinds_);
	node_instances_ = nonempty_storage_of(rd_, words, 12);
	node_kinds_ = nonempty_storage_of(rd_, kinds, 1);
	node_instance_count_ = uint32_t(kinds.size());
	uploaded_instances_ = now_.instances;
	size_lists(clusters, items, placed);
	shadows_.forget_pages(); // the casters moved: no page drawn before is right
}

namespace {

// Room for p_asked entries in a list that has p_have: as it is while that is
// enough and not far too much, else with some to spare, up to p_most.
uint32_t list_capacity(uint64_t p_asked, uint32_t p_have, uint32_t p_most) {
	const uint64_t need = std::min<uint64_t>(p_asked + MIN_LIST, p_most);
	if (p_have >= need && p_have <= need * LIST_SHRINK) {
		return p_have;
	}
	return uint32_t(std::min<uint64_t>(need + need / 2, p_most));
}

} // namespace

void TalusRenderer::ensure_visible(TalusView &r_view, uint32_t p_capacity) {
	if (p_capacity == r_view.visible_capacity && r_view.visible.is_valid()) {
		return;
	}
	free_rid(rd_, r_view.visible);
	r_view.visible = rd_->storage_buffer_create(VISIBLE_HEADER_BYTES + p_capacity * 2 * uint32_t(sizeof(uint32_t)));
	r_view.visible_capacity = p_capacity;
}

// A view asks at most for everything below its instances: the camera once,
// the sun once per clipmap level.
void TalusRenderer::size_lists(uint64_t p_clusters, uint64_t p_items, uint64_t p_placed) {
	const uint64_t levels = TalusShadows::LEVEL_COUNT;
	camera_.placed_capacity = list_capacity(p_placed, camera_.placed_capacity, PLACED_CAPACITY);
	sun_.placed_capacity = list_capacity(p_placed * levels, sun_.placed_capacity, PLACED_CAPACITY);
	ensure_visible(camera_, list_capacity(p_clusters, camera_.visible_capacity, VISIBLE_CAPACITY));
	const uint32_t sun_before = sun_.visible_capacity;
	ensure_visible(sun_, list_capacity(p_clusters * levels * WINDOWS_PER_CLUSTER, sun_.visible_capacity, VISIBLE_CAPACITY));
	if (sun_.visible_capacity != sun_before || !visible_pages_.is_valid()) {
		free_rid(rd_, visible_pages_);
		visible_pages_ = rd_->storage_buffer_create(sun_.visible_capacity * uint32_t(sizeof(uint32_t)));
	}
	const uint32_t walk = list_capacity(p_items * levels, walk_capacity_, WALK_CAPACITY);
	if (walk == walk_capacity_ && occluded_.is_valid()) {
		return;
	}
	walk_capacity_ = walk;
	for (RID *q : { &queues_[0], &queues_[1], &occluded_ }) {
		free_rid(rd_, *q);
		*q = rd_->storage_buffer_create(QUEUE_HEADER_BYTES + walk * 2 * uint32_t(sizeof(uint32_t)));
	}
}

// p_view's own instances: the node's, mapped by p_node_to_view (from
// double precision), once per level
void TalusRenderer::expand_instances(const TalusView &p_view, const Transform3D &p_node_to_view, uint32_t p_levels, uint32_t p_wind_levels) {
	std::vector<uint32_t> push;
	push_rows(push, p_node_to_view);
	push.insert(push.end(), { node_instance_count_, p_levels });
	push_word(push, largest_scale(p_node_to_view.basis));
	// the view's units are metres (camera and light space)
	push_word(push, now_.wind_distance > 0.0 ? now_.wind_distance : double(FLT_MAX));
	push.insert(push.end(), { p_wind_levels, 0u, 0u, 0u });
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, instances_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(instances_shader_, { uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 0, node_instances_),
																		   uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 1, p_view.instances),
																		   uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 2, node_kinds_),
																		   uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 3, meshes_) }),
			0);
	rd_->compute_list_set_push_constant(list, bytes_of(push.data(), push.size() * 4), uint32_t(push.size() * 4));
	rd_->compute_list_dispatch(list, groups(int(node_instance_count_ * p_levels), CULL_LOCAL), 1, 1);
	rd_->compute_list_end();
}

void TalusRenderer::ensure_view(TalusView &r_view, uint32_t p_instance_count) {
	r_view.instance_count = p_instance_count;
	// the view's own instances, then room for those the walk places
	const uint64_t need = uint64_t(p_instance_count) + r_view.placed_capacity;
	if (r_view.instances.is_valid() && need <= r_view.instance_capacity && r_view.instance_capacity <= need * LIST_SHRINK) {
		return;
	}
	free_rid(rd_, r_view.instances);
	r_view.instances = rd_->storage_buffer_create(uint32_t(need * GPU_INSTANCE_BYTES));
	r_view.instance_capacity = uint32_t(need);
}

// No attachments, no depth test, no culling (compute dropped back faces):
// the fragments only write images. A shadow pass clamps depth, as casters
// beyond a level's depth range still cast.
RID TalusRenderer::make_hardware_pipeline(int64_t p_format, bool p_depth_clamp) {
	Ref<RDPipelineRasterizationState> raster;
	raster.instantiate();
	raster->set_enable_depth_clamp(p_depth_clamp);
	Ref<RDPipelineMultisampleState> multisample;
	multisample.instantiate();
	Ref<RDPipelineDepthStencilState> depth;
	depth.instantiate();
	Ref<RDPipelineColorBlendState> blend;
	blend.instantiate();
	return rd_->render_pipeline_create(hardware_shader_, p_format, RD::INVALID_FORMAT_ID, RD::RENDER_PRIMITIVE_TRIANGLES, raster,
			multisample, depth, blend);
}

// The shadow mask in the render buffers, named for this frame's sun; Godot
// shades that light with it. The frame's first node takes out any other
// sun's and starts it lit; invalid for a node under another sun than that.
RID TalusRenderer::share_mask(const Ref<RenderSceneBuffersRD> &p_buffers, const Vector2i &p_size) {
	SharedMask &shared = shared_masks[p_buffers->get_instance_id()];
	if (shared.begun && shared.light != now_.sun_light) {
		WARN_PRINT_ONCE("RegolithTalus nodes on one camera are shadowed from one DirectionalLight3D: another node's sun_path is used.");
		return RID();
	}
	const StringName name = vformat("light_%d", now_.sun_light.get_id());
	if (!p_buffers->has_texture(MASK_CONTEXT, name) || shared.light != now_.sun_light) {
		p_buffers->clear_context(MASK_CONTEXT);
		p_buffers->create_texture(MASK_CONTEXT, name, RD::DATA_FORMAT_R8_UNORM,
				RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_SAMPLING_BIT | RD::TEXTURE_USAGE_CAN_COPY_TO_BIT, RD::TEXTURE_SAMPLES_1, p_size, 1, 1,
				true, false);
	}
	const RID mask = p_buffers->get_texture(MASK_CONTEXT, name);
	if (!shared.begun) {
		rd_->texture_clear(mask, Color(1.0, 1.0, 1.0, 1.0), 0, 1, 0, 1);
	}
	shared.light = now_.sun_light;
	shared.begun = true;
	mask_buffers_ = p_buffers;
	return mask;
}

void TalusRenderer::release_mask() {
	if (mask_buffers_.is_valid()) {
		mask_buffers_->clear_context(MASK_CONTEXT); // another node's shadows start a new one
		shared_masks.erase(mask_buffers_->get_instance_id());
		mask_buffers_.unref();
	}
}

// Godot's depth alone as a framebuffer, and the pipeline writing Talus's depth into it
RID TalusRenderer::ensure_depth_framebuffer(RID p_depth) {
	if (depth_framebuffer_.is_valid() && rd_->framebuffer_is_valid(depth_framebuffer_) && depth_fb_depth_ == p_depth) {
		return depth_framebuffer_;
	}
	free_depth_framebuffer();
	TypedArray<RID> attachments;
	attachments.push_back(p_depth);
	depth_framebuffer_ = rd_->framebuffer_create(attachments);
	depth_fb_depth_ = p_depth;
	const int64_t format = rd_->framebuffer_get_format(depth_framebuffer_);
	if (format == depth_format_ && depth_pipe_.is_valid()) {
		return depth_framebuffer_;
	}
	free_rid(rd_, depth_pipe_);
	Ref<RDPipelineRasterizationState> raster;
	raster.instantiate();
	Ref<RDPipelineMultisampleState> multisample;
	multisample.instantiate();
	// reverse-z: nearer is greater
	Ref<RDPipelineDepthStencilState> depth;
	depth.instantiate();
	depth->set_enable_depth_test(true);
	depth->set_enable_depth_write(true);
	depth->set_depth_compare_operator(RD::COMPARE_OP_GREATER);
	Ref<RDPipelineColorBlendState> blend;
	blend.instantiate();
	depth_pipe_ = rd_->render_pipeline_create(depth_shader_, format, RD::INVALID_FORMAT_ID, RD::RENDER_PRIMITIVE_TRIANGLES, raster,
			multisample, depth, blend);
	depth_format_ = format;
	return depth_framebuffer_;
}

// Talus's depth into Godot's, before anything reads it for the lit pass
void TalusRenderer::write_depth(RID p_depth) {
	const RID fb = ensure_depth_framebuffer(p_depth);
	const int64_t draw = rd_->draw_list_begin(fb, RD::DRAW_DEFAULT_ALL);
	rd_->draw_list_bind_render_pipeline(draw, depth_pipe_);
	rd_->draw_list_bind_uniform_set(draw, set_of(depth_shader_, uniforms(camera_, 1)), 0);
	rd_->draw_list_draw(draw, false, 1, 3);
	rd_->draw_list_end();
}

void TalusRenderer::read_timings(bool p_diagnostics) {
	Dictionary timings;
	if (p_diagnostics && camera_.visible.is_valid()) {
		const PackedByteArray head = rd_->buffer_get_data(camera_.visible, 0, VISIBLE_HEADER_BYTES);
		const PackedByteArray draw = rd_->buffer_get_data(camera_.hardware, 0, HARDWARE_HEADER_BYTES);
		timings["visible_clusters"] = head.decode_u32(0);
		timings["placed_instances"] = head.decode_u32(4);
		timings["dropped"] = head.decode_u32(8);
		timings["hardware_triangles"] = draw.decode_u32(0) / 3;
		const PackedByteArray sun_head = rd_->buffer_get_data(sun_.visible, 0, VISIBLE_HEADER_BYTES);
		const PackedByteArray sun_draw = rd_->buffer_get_data(sun_.hardware, 0, HARDWARE_HEADER_BYTES);
		timings["shadow_visible_clusters"] = sun_head.decode_u32(0);
		timings["shadow_placed_instances"] = sun_head.decode_u32(4);
		timings["shadow_dropped"] = sun_head.decode_u32(8);
		timings["shadow_hardware_triangles"] = sun_draw.decode_u32(0) / 3;
		uint32_t allocated = 0, overflowed = 0;
		shadows_.read_counts(allocated, overflowed);
		timings["shadow_pages"] = allocated;
		timings["shadow_pages_overflowed"] = overflowed;
	}
	Dictionary stamps;
	const uint32_t n = rd_->get_captured_timestamps_count();
	for (uint32_t i = 0; i < n; ++i) {
		stamps[rd_->get_captured_timestamp_name(i)] = int64_t(rd_->get_captured_timestamp_gpu_time(i));
	}
	for (const TimingSpan &s : SPANS) {
		if (stamps.has(s.from) && stamps.has(s.to)) {
			timings[s.key] = double(int64_t(stamps[s.to]) - int64_t(stamps[s.from])) / NS_PER_MS;
		}
	}
	std::lock_guard<std::mutex> guard(mutex_);
	timings_ = timings;
}

std::vector<Ref<RDUniform>> TalusRenderer::uniforms(const TalusView &p_view, int p_in) const {
	std::vector<Ref<RDUniform>> u = { uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, p_view.params),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 1, positions_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 2, normals_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 3, cluster_vertices_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 4, triangles_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 5, clusters_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 6, p_view.instances),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 7, p_view.visible), image(8, vis_image_), sampled(9, nearest_, cull_pyramid_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 10, p_view.hardware), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 11, nodes_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 12, groups_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 13, first_queue_.is_valid() ? first_queue_ : queues_[p_in]),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 14, queues_[1 - p_in]), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 15, walk_dispatch_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 16, placements_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 17, materials_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 18, roots_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 19, bricks_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 20, voxels_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 25, visible_pages_),
		image(26, mask_), image(29, voxel_albedo_), image(30, voxel_facing_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 31, attributes_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 32, masks_), uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 33, scene_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 37, occluded_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 41, meshes_) };
	shadows_.add_uniforms(u);
	return u;
}

// a shadow pass's target is its levels' texels, a voxel pass's p_region
// (whose error threshold is VOXEL_ERROR)
void TalusRenderer::upload_params(const TalusView &p_view, const Projection &p_proj, const Vector2i &p_size, const Transform3D &p_view_to_world,
		const Projection &p_to_previous_clip, bool p_shadow_on, const VoxelRegion *p_region) {
	const TalusFrame &f = now_;
	std::vector<uint32_t> u;
	u.reserve(PARAMS_BYTES / 4);
	const Projection proj = p_view.kind == TalusView::CAMERA ? p_proj : Projection();
	push_projection(u, proj);
	push_projection(u, proj.inverse());
	const Vector2 target = p_view.kind == TalusView::SHADOW ? Vector2(SHADOW_TEXELS_XY, SHADOW_TEXELS_XY) : Vector2(p_size);
	for (double x : { double(target.x), double(target.y), 1.0 / target.x, 1.0 / target.y }) {
		push_word(u, x);
	}
	// pixels per radian at the centre of the view (Godot's projection flips y);
	// shadows a texel coarser per level of shadow LOD bias
	double error = p_view.kind == TalusView::VOXELS ? VOXEL_ERROR : f.error_pixels;
	error *= p_view.kind == TalusView::SHADOW ? std::exp2(SHADOW_LOD_BIAS) : 1.0;
	for (double x : { std::fabs(double(p_proj.columns[1].y)) * p_size.y * 0.5, error, f.near, 0.0 }) {
		push_word(u, x);
	}
	u.insert(u.end(), { p_view.instance_count, p_view.visible_capacity, uint32_t(pyramid_sizes_.size()), uint32_t(f.debug_view) });
	for (double x : { double(f.sun.x), double(f.sun.y), double(f.sun.z), f.sun_energy }) {
		push_word(u, x);
	}
	push_projection(u, Projection(p_view_to_world));
	push_projection(u, p_to_previous_clip);
	// pyramid texels per screen pixel: its first level is half the screen
	// (none yet when SDFGI voxelizes before the first camera pass)
	const Vector2i pyramid = pyramid_sizes_.empty() ? Vector2i() : pyramid_sizes_[0];
	for (double x : { double(pyramid.x), double(pyramid.y), 0.5, 0.0 }) {
		push_word(u, x);
	}
	for (double x : { double(HARDWARE_CAPACITY), HARDWARE_EDGE_PX, 0.0, 0.0 }) {
		push_word(u, x);
	}
	u.insert(u.end(), { walk_capacity_, 0u, p_view.placed_capacity, uint32_t(p_view.kind) });
	u.insert(u.end(), { p_shadow_on ? 1u : 0u, uint32_t(frame_count_), 0u, 0u });
	const VoxelRegion none;
	const VoxelRegion &r = p_region ? *p_region : none;
	for (int32_t x : { r.from.x, r.from.y, r.from.z, 0, r.size.x, r.size.y, r.size.z, 0 }) {
		u.push_back(std::bit_cast<uint32_t>(x));
	}
	for (double x : { f.cull_margin, 0.0, 0.0, 0.0 }) {
		push_word(u, x);
	}
	rd_->buffer_update(p_view.params, 0, uint32_t(u.size() * 4), bytes_of(u.data(), u.size() * 4));
}

// The view's walk. Its counters and queue 0 must be cleared; the post
// pass's first level reads the occluded queue (its dispatch from its count).
void TalusRenderer::walk_view(const TalusView &p_view, uint32_t p_pass, bool p_previous) {
	const bool from_queue = p_pass == PASS_POST;
	const int64_t list = rd_->compute_list_begin();
	for (uint32_t level = 0; level < walk_levels_; ++level) {
		const int in = int(level + 1) % 2; // level 0 writes queue 0, level 1 reads it
		first_queue_ = from_queue && level == 0 ? occluded_ : RID();
		const std::vector<Ref<RDUniform>> w = uniforms(p_view, in);
		const bool indirect = level > 0 || from_queue;
		if (indirect) {
			rd_->compute_list_bind_compute_pipeline(list, walk_args_pipe_);
			rd_->compute_list_bind_uniform_set(list, set_of(walk_args_shader_, w), 0);
			rd_->compute_list_dispatch(list, 1, 1, 1);
		}
		const uint32_t push[4] = { level == 0 && !from_queue ? 1u : 0u, p_pass, p_previous ? 1u : 0u, 0u };
		rd_->compute_list_bind_compute_pipeline(list, cull_pipe_);
		rd_->compute_list_bind_uniform_set(list, set_of(cull_shader_, w), 0);
		rd_->compute_list_set_push_constant(list, bytes_of(push, sizeof(push)), sizeof(push));
		if (!indirect) {
			rd_->compute_list_dispatch(list, groups(int(p_view.instance_count), CULL_LOCAL), 1, 1);
			rd_->compute_list_add_barrier(list);
			continue;
		}
		// after the cull is bound: a barrier replays the last push constant
		// onto whatever pipeline is bound, which must be the one it fits
		rd_->compute_list_add_barrier(list);
		rd_->compute_list_dispatch_indirect(list, walk_dispatch_, 0);
		rd_->compute_list_add_barrier(list);
	}
	rd_->compute_list_end();
	first_queue_ = RID();
}

// both raster bins over the visible list, a workgroup per entry (its
// dispatch made on the GPU from the list's count): each draws its own clusters
void TalusRenderer::raster_view(const TalusView &p_view) {
	const std::vector<Ref<RDUniform>> u = uniforms(p_view, 1);
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, raster_args_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(raster_args_shader_, u), 0);
	rd_->compute_list_dispatch(list, 1, 1, 1);
	rd_->compute_list_add_barrier(list);
	for (int b = 0; b < RASTER_BINS; ++b) {
		rd_->compute_list_bind_compute_pipeline(list, raster_pipes_[b]);
		rd_->compute_list_bind_uniform_set(list, set_of(raster_shaders_[b], u), 0);
		rd_->compute_list_dispatch_indirect(list, walk_dispatch_, 0);
	}
	rd_->compute_list_end();
}

void TalusRenderer::hardware_view(const TalusView &p_view) {
	const int64_t hw = rd_->draw_list_begin(p_view.hardware_framebuffer, RD::DRAW_DEFAULT_ALL);
	rd_->draw_list_bind_render_pipeline(hw, p_view.hardware_pipe);
	rd_->draw_list_bind_uniform_set(hw, set_of(hardware_shader_, uniforms(p_view, 1)), 0);
	rd_->draw_list_draw_indirect(hw, false, p_view.hardware, 0, 1, 0);
	rd_->draw_list_end();
}

void TalusRenderer::draw_view(const TalusView &p_view) {
	walk_view(p_view, PASS_ONE, false);
	if (p_view.kind == TalusView::SHADOW) {
		rd_->capture_timestamp(STAMP_SHADOW_CULL);
	}
	raster_view(p_view);
	if (p_view.kind == TalusView::VOXELS) {
		return; // its triangles never go to the hardware
	}
	rd_->capture_timestamp(STAMP_SHADOW_RASTER);
	hardware_view(p_view);
}

// before (p_step 0) and after (1) the post pass's walk and raster: see regolith_talus_post.glsl
void TalusRenderer::post_step(uint32_t p_step) {
	const uint32_t push[4] = { p_step, 0u, 0u, 0u };
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, post_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(post_shader_, uniforms(camera_, 1)), 0);
	rd_->compute_list_set_push_constant(list, bytes_of(push, sizeof(push)), sizeof(push));
	rd_->compute_list_dispatch(list, 1, 1, 1);
	rd_->compute_list_end();
}

// Two-pass occlusion: the main pass culls against last frame's final
// depth (reprojected), queueing what that hides; its depth goes into
// Godot's and a pyramid is built from it; the post pass culls the queue
// against that, drawing only what it adds; the final depth's pyramid is
// next frame's.
void TalusRenderer::draw_camera(RID p_depth, const Vector2i &p_size) {
	const int previous = 1 - pyramid_now_;
	cull_pyramid_ = pyramid_[previous];
	walk_view(camera_, PASS_MAIN, has_previous_pyramid_);
	rd_->capture_timestamp(STAMP_CULL);
	raster_view(camera_);
	rd_->capture_timestamp(STAMP_RASTER);
	hardware_view(camera_);
	write_depth(p_depth);
	rd_->capture_timestamp(STAMP_HARDWARE);
	build_pyramid(pyramid_now_, p_depth, p_size);
	cull_pyramid_ = pyramid_[pyramid_now_];
	post_step(POST_BEFORE);
	walk_view(camera_, PASS_POST, false);
	raster_view(camera_);
	post_step(POST_AFTER);
	hardware_view(camera_);
	write_depth(p_depth);
	rd_->capture_timestamp(STAMP_POST);
	build_pyramid(pyramid_now_, p_depth, p_size);
	pyramid_now_ = previous;
	has_previous_pyramid_ = true;
}

void TalusRenderer::build_pyramid(int p_index, RID p_depth, const Vector2i &p_size) {
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, pyramid_pipe_);
	for (size_t m = 0; m < pyramid_sizes_.size(); ++m) {
		const RID source = m == 0 ? p_depth : pyramid_mips_[p_index][m - 1];
		const Vector2i source_size = m == 0 ? p_size : pyramid_sizes_[m - 1];
		const int32_t push[4] = { source_size.x, source_size.y, pyramid_sizes_[m].x, pyramid_sizes_[m].y };
		rd_->compute_list_bind_uniform_set(list, set_of(pyramid_shader_, { sampled(0, nearest_, source), image(1, pyramid_mips_[p_index][m]) }), 0);
		rd_->compute_list_set_push_constant(list, bytes_of(push, sizeof(push)), sizeof(push));
		rd_->compute_list_dispatch(list, groups(pyramid_sizes_[m].x, SCREEN_LOCAL), groups(pyramid_sizes_[m].y, SCREEN_LOCAL), 1);
		rd_->compute_list_add_barrier(list);
	}
	rd_->compute_list_end();
}

void TalusRenderer::shade_sun(RenderData *p_data) {
	Ref<RenderSceneBuffersRD> buffers = p_data ? Ref<RenderSceneBuffersRD>(p_data->get_render_scene_buffers()) : Ref<RenderSceneBuffersRD>();
	if (!shadow_due_ || buffers.is_null()) {
		return;
	}
	shadow_due_ = false;
	const RID mask = share_mask(buffers, screen_);
	if (!mask.is_valid()) {
		return;
	}
	mask_ = mask;
	rd_->capture_timestamp(STAMP_SHADOW_START);
	draw_shadows(previous_camera_, previous_projection_, screen_, buffers->get_depth_layer(0), sun_world_,
			shared_masks[buffers->get_instance_id()].nodes > 1);
}

// The sun's virtual shadow map for this frame, and its shadows into the mask.
void TalusRenderer::draw_shadows(const Transform3D &p_camera, const Projection &p_proj, const Vector2i &p_size, RID p_depth, const Vector3 &p_sun,
		bool p_others) {
	const Clipmap clipmap = Clipmap::around(p_camera, p_proj, p_size.x, shadows_.hold_sun(p_sun));
	shadows_.update(clipmap, p_camera.basis, now_.sun_source_radius);
	// the instances in light space (the camera at the origin), once per level
	const Transform3D to_light(clipmap.world_to_light, -clipmap.world_to_light.xform(p_camera.origin));
	ensure_view(sun_, node_instance_count_ * shadows_.level_count());
	expand_instances(sun_, to_light * now_.node, shadows_.level_count(), now_.static_shadow ? 0 : wind_levels(clipmap));
	upload_params(sun_, p_proj, p_size, to_light.affine_inverse(), Projection(), true);
	int64_t list = rd_->compute_list_begin();
	shadows_.make_pages(list, uniforms(camera_, 1), uniforms(sun_, 1), p_depth, nearest_, p_size);
	rd_->compute_list_end();
	rd_->capture_timestamp(STAMP_SHADOW_PAGES);
	draw_view(sun_);
	rd_->capture_timestamp(STAMP_SHADOW_DRAW);
	list = rd_->compute_list_begin();
	shadows_.project(list, uniforms(camera_, 1), p_depth, nearest_, p_size, p_others);
	rd_->compute_list_end();
	rd_->capture_timestamp(STAMP_SHADOW_PROJECT);
	shadows_.keep_for_next(uniforms(sun_, 1));
	rd_->capture_timestamp(STAMP_SHADOW_HZB);
}

// Godot's scene data for this frame's passes, where the shaders read TIME and the TAA jitters
void TalusRenderer::use_scene(RenderSceneData *p_scene) {
	const RID scene = p_scene ? p_scene->get_uniform_buffer() : RID();
	scene_ = scene.is_valid() ? scene : no_scene_;
}

// The surface under each pixel into the surface textures, and its normal
// into Godot's normal-roughness buffer where Talus is nearest.
void TalusRenderer::resolve(const Ref<RenderSceneBuffersRD> &p_buffers, RID p_depth, const Vector2i &p_size) {
	const bool has_normals = p_buffers->has_texture(FORWARD_CONTEXT, NORMAL_ROUGHNESS);
	const RID normal_roughness = has_normals ? p_buffers->get_texture(FORWARD_CONTEXT, NORMAL_ROUGHNESS) : no_normal_roughness_;
	std::vector<Ref<RDUniform>> images;
	for (int i = 0; i < talus_materials::SURFACE_COUNT; ++i) {
		images.push_back(image(i, surface_[i]));
	}
	images.push_back(image(talus_materials::SURFACE_COUNT, normal_roughness));
	images.push_back(sampled(talus_materials::SURFACE_COUNT + 1, nearest_, p_depth));
	const uint32_t push[4] = { has_normals ? 1u : 0u, 0u, 0u, 0u };
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, resolve_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(resolve_shader_, uniforms(camera_, 1)), 0);
	rd_->compute_list_bind_uniform_set(list, set_of(resolve_shader_, images, 1), 1);
	rd_->compute_list_set_push_constant(list, bytes_of(push, sizeof(push)), sizeof(push));
	rd_->compute_list_dispatch(list, groups(p_size.x, SCREEN_LOCAL), groups(p_size.y, SCREEN_LOCAL), 1);
	rd_->compute_list_end();
}

void TalusRenderer::prepare(RenderData *p_data) {
	RD *rd = RenderingServer::get_singleton()->get_rendering_device();
	Ref<RenderSceneBuffersRD> buffers = p_data ? Ref<RenderSceneBuffersRD>(p_data->get_render_scene_buffers()) : Ref<RenderSceneBuffersRD>();
	RenderSceneData *scene = p_data ? p_data->get_render_scene_data() : nullptr;
	if (!rd || buffers.is_null() || !scene) {
		return;
	}
	rd_ = rd;
	++frame_count_;
	shadow_due_ = false;
	if (const auto shared = shared_masks.find(buffers->get_instance_id()); shared != shared_masks.end() && shared->second.begun) {
		shared->second.begun = false; // a new frame: every node prepares before any draws shadows
		shared->second.nodes = 0;
	}
	const Vector2i size = buffers->get_internal_size();
	if (size.x <= 0 || size.y <= 0 || !take_frame()) {
		now_.mesh.reset(); // nothing to finish
		release_mask();
		return;
	}
	free_retired(false);
	read_timings(now_.diagnostics);
	ensure_screen(size, buffers->get_target_size());
	use_scene(scene);
	const Transform3D camera = scene->get_cam_transform();
	const Transform3D to_view = camera.affine_inverse();
	const Projection proj = scene->get_cam_projection();
	// this view to last frame's clip, in double precision: the cameras' difference is small
	const Projection to_previous_clip = has_previous_ ? previous_projection_ * Projection(previous_camera_.affine_inverse() * camera) : proj;
	previous_camera_ = camera;
	previous_projection_ = proj;
	has_previous_ = true;
	// the sun into view space for lighting; the clipmap is laid out in the world
	sun_world_ = now_.sun.normalized();
	now_.sun = to_view.basis.xform(now_.sun).normalized();
	shadow_on_ = now_.sun_light.is_valid() && now_.sun_energy > 0.0;
	if (!shadow_on_) {
		release_mask();
	}
	mask_ = no_mask_; // shared once every node has drawn (shade_sun)
	ensure_view(camera_, node_instance_count_);
	expand_instances(camera_, to_view * now_.node, 1, 1);
	upload_params(camera_, proj, size, camera, to_previous_clip, shadow_on_);
	const RID depth = buffers->get_depth_layer(0);

	rd_->capture_timestamp(STAMP_START);
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, clear_pipe_);
	// the first level reads no queue and writes queue 0: cleared here
	rd_->compute_list_bind_uniform_set(list, set_of(clear_shader_, uniforms(camera_, 1)), 0);
	rd_->compute_list_dispatch(list, groups(size.x, SCREEN_LOCAL), groups(size.y, SCREEN_LOCAL), 1);
	rd_->compute_list_end();
	draw_camera(depth, size);
	resolve(buffers, depth, size);
	rd_->capture_timestamp(STAMP_RESOLVE);
	shadow_due_ = shadow_on_;
	if (shadow_due_) {
		++shared_masks[buffers->get_instance_id()].nodes;
	}
}

bool TalusRenderer::take_frame() {
	{
		std::lock_guard<std::mutex> guard(mutex_);
		now_ = frame_;
	}
	if (!now_.mesh || !now_.materials || !now_.instances || now_.instances->transforms.empty()) {
		return false;
	}
	if (compiled_materials_ != now_.materials) {
		compile_for(now_.materials);
	}
	if (!ensure_pipelines()) {
		return false;
	}
	if (uploaded_ != now_.mesh) {
		upload_mesh(now_.mesh);
	}
	upload_instances();
	return node_instance_count_ > 0;
}

// The region SDFGI is voxelizing, from patch 0007's RenderSceneData.get_sdfgi_region;
// false if there is none or it isn't what that patch hands over.
bool TalusRenderer::region_of(RenderData *p_data, VoxelRegion &r_region) {
	RenderSceneData *scene = p_data ? p_data->get_render_scene_data() : nullptr;
	if (!scene || !scene->has_method("get_sdfgi_region")) {
		return false;
	}
	const Dictionary d = scene->call("get_sdfgi_region");
	if (d.get("from", Variant()).get_type() != Variant::VECTOR3I || d.get("size", Variant()).get_type() != Variant::VECTOR3I ||
			d.get("bounds", Variant()).get_type() != Variant::AABB || d.get("albedo", Variant()).get_type() != Variant::RID ||
			d.get("geom_facing", Variant()).get_type() != Variant::RID) {
		return false;
	}
	r_region.from = d["from"];
	r_region.size = d["size"];
	r_region.bounds = d["bounds"];
	r_region.albedo = d["albedo"];
	r_region.facing = d["geom_facing"];
	const bool sized = r_region.size.x > 0 && r_region.size.y > 0 && r_region.size.z > 0;
	const Vector3 extent = r_region.bounds.size;
	const bool bounded = extent.x > 0.0 && extent.y > 0.0 && extent.z > 0.0 && extent.is_finite();
	return sized && bounded && r_region.albedo.is_valid() && r_region.facing.is_valid();
}

void TalusRenderer::voxelize(RenderData *p_data) {
	RD *rd = RenderingServer::get_singleton()->get_rendering_device();
	VoxelRegion region;
	if (!rd || !region_of(p_data, region)) {
		return;
	}
	rd_ = rd;
	if (!take_frame()) {
		return;
	}
	use_scene(p_data->get_render_scene_data());
	// the node's instances in the cascade's voxels, once per axis: as
	// SDFGI maps its own, from + (world - bounds.position) * size / bounds.size
	// per axis (its cells may be squashed in y)
	const Vector3 voxels_per_metre = Vector3(region.size) / region.bounds.size;
	const Transform3D world_to_voxels(Basis().scaled(voxels_per_metre), Vector3(region.from) - region.bounds.position * voxels_per_metre);
	ensure_view(sun_, node_instance_count_ * VOXEL_AXES);
	voxel_view_.instances = sun_.instances;
	voxel_view_.visible = sun_.visible;
	voxel_view_.hardware = sun_.hardware;
	voxel_view_.visible_capacity = sun_.visible_capacity;
	voxel_view_.placed_capacity = sun_.placed_capacity;
	voxel_view_.instance_count = node_instance_count_ * VOXEL_AXES;
	// SDFGI's voxels are coarser than any wind: it doesn't run there
	expand_instances(voxel_view_, world_to_voxels * now_.node, VOXEL_AXES, 0);
	upload_params(voxel_view_, Projection(), Vector2i(region.size.x, region.size.y), world_to_voxels.affine_inverse(), Projection(), false, &region);
	voxel_albedo_ = region.albedo;
	voxel_facing_ = region.facing;
	// the lists' counters reset (the sun's clear, which also resets its page table)
	const int64_t list = rd_->compute_list_begin();
	shadows_.clear_lists(list, uniforms(voxel_view_, 1));
	rd_->compute_list_end();
	draw_view(voxel_view_);
	voxel_albedo_ = no_voxel_albedo_;
	voxel_facing_ = no_voxel_facing_;
}

void TalusRenderer::finish(RenderData *p_data) {
	Ref<RenderSceneBuffersRD> buffers = p_data ? Ref<RenderSceneBuffersRD>(p_data->get_render_scene_buffers()) : Ref<RenderSceneBuffersRD>();
	if (!rd_ || !now_.mesh || buffers.is_null() || buffers->get_internal_size() != screen_) {
		return;
	}
	const bool has_velocity = buffers->has_texture(BUFFERS_CONTEXT, VELOCITY);
	const bool debug = now_.debug_view != TalusFrame::DEBUG_NONE;
	if (!has_velocity && !debug) {
		return;
	}
	use_scene(p_data->get_render_scene_data());
	rd_->capture_timestamp(STAMP_FINISH_START);
	const RID color = buffers->get_color_layer(0);
	// the debug colours go to Godot's colour where it is storable in their format
	const bool color_storable = debug && rd_->texture_get_format(color)->get_format() == RD::DATA_FORMAT_R16G16B16A16_SFLOAT;
	const std::vector<Ref<RDUniform>> images = { image(0, has_velocity ? buffers->get_texture(BUFFERS_CONTEXT, VELOCITY) : no_velocity_),
		sampled(1, nearest_, buffers->get_depth_layer(0)), image(2, color_storable ? color : no_color_) };
	const uint32_t push[4] = { has_velocity ? 1u : 0u, 0u, 0u, 0u };
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, finish_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(finish_shader_, uniforms(camera_, 1)), 0);
	rd_->compute_list_bind_uniform_set(list, set_of(finish_shader_, images, 1), 1);
	rd_->compute_list_set_push_constant(list, bytes_of(push, sizeof(push)), sizeof(push));
	rd_->compute_list_dispatch(list, groups(screen_.x, SCREEN_LOCAL), groups(screen_.y, SCREEN_LOCAL), 1);
	rd_->compute_list_end();
	rd_->capture_timestamp(STAMP_FINISH);
}

} // namespace godot
