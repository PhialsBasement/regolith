// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith_talus.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/directional_light3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/rd_pipeline_color_blend_state.hpp>
#include <godot_cpp/classes/rd_pipeline_color_blend_state_attachment.hpp>
#include <godot_cpp/classes/rd_pipeline_depth_stencil_state.hpp>
#include <godot_cpp/classes/rd_pipeline_multisample_state.hpp>
#include <godot_cpp/classes/rd_pipeline_rasterization_state.hpp>
#include <godot_cpp/classes/rd_texture_format.hpp>
#include <godot_cpp/classes/rd_texture_view.hpp>
#include <godot_cpp/classes/render_scene_buffers_rd.hpp>
#include <godot_cpp/classes/render_scene_data.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "rd_util.hpp"

using namespace godot;
using namespace godot::rdu;

namespace {

// RenderingDevice::SUPPORTS_IMAGE_ATOMIC_64_BIT, added by engine patch 0005
// after the API godot-cpp was generated from
constexpr int64_t SUPPORTS_IMAGE_ATOMIC_64_BIT = 14;
// clusters drawn per frame at most: 8 bytes each
constexpr uint32_t VISIBLE_CAPACITY = 1u << 22;
// the visibility image keeps 25 bits of visible slot
static_assert(VISIBLE_CAPACITY <= (1u << 25));
constexpr uint32_t VISIBLE_HEADER_BYTES = 16;
// workgroups the rasteriser keeps busy, each walking the visible list
constexpr uint32_t RASTER_GROUPS = 2048;
constexpr int CULL_LOCAL = 64;
constexpr int SCREEN_LOCAL = 8;
// the cull pass's y dispatch: one row of workgroups per instance
constexpr int MAX_INSTANCES = 65535;
constexpr uint32_t PARAMS_BYTES = 256;
// the GPU's Cluster and Instance, as in regolith_talus_common.glsli
constexpr size_t GPU_CLUSTER_WORDS = 20;
constexpr size_t GPU_INSTANCE_WORDS = 16;
const char *const STAMPS[] = { "Talus start", "Talus cull", "Talus raster", "Talus shade" };
const char *const TIMING_KEYS[] = { "cull_ms", "raster_ms", "shade_ms" };
constexpr double NS_PER_MS = 1e6;

void push_word(std::vector<uint32_t> &r_v, double p_x) {
	r_v.push_back(std::bit_cast<uint32_t>(float(p_x)));
}

void push_sphere(std::vector<uint32_t> &r_v, const regolith::talus::Sphere &p_s) {
	for (float x : { p_s.x, p_s.y, p_s.z, p_s.r }) {
		push_word(r_v, x);
	}
}

void push_colour(std::vector<uint32_t> &r_v, const Color &p_c, double p_w) {
	for (double x : { double(p_c.r), double(p_c.g), double(p_c.b), p_w }) {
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

void free_rid(RD *p_rd, RID &r_rid) {
	if (r_rid.is_valid()) {
		p_rd->free_rid(r_rid);
		r_rid = RID();
	}
}

// The model to view transform of each instance, from double precision.
std::vector<uint32_t> instance_words(const std::vector<Transform3D> &p_instances, const Transform3D &p_to_view) {
	std::vector<uint32_t> words;
	words.reserve(p_instances.size() * GPU_INSTANCE_WORDS);
	for (const Transform3D &instance : p_instances) {
		const Transform3D m = p_to_view * instance;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				push_word(words, m.basis.rows[r][c]);
			}
			push_word(words, m.origin[r]);
		}
		const Vector3 scale = m.basis.get_scale_abs();
		for (double x : { std::max({ scale.x, scale.y, scale.z }), 0.0, 0.0, 0.0 }) {
			push_word(words, x);
		}
	}
	return words;
}

} // namespace

RegolithTalusEffect::RegolithTalusEffect() {
	set_effect_callback_type(EFFECT_CALLBACK_TYPE_POST_OPAQUE);
}

RegolithTalusEffect::~RegolithTalusEffect() {
	free_all();
}

void RegolithTalusEffect::set_frame(Frame &&p_frame) {
	std::lock_guard<std::mutex> guard(mutex_);
	frame_ = std::move(p_frame);
}

Dictionary RegolithTalusEffect::get_timings() {
	std::lock_guard<std::mutex> guard(mutex_);
	return timings_;
}

void RegolithTalusEffect::free_screen() {
	for (RID &m : pyramid_mips_) {
		free_rid(rd_, m);
	}
	pyramid_mips_.clear();
	pyramid_sizes_.clear();
	for (RID *r : { &framebuffer_, &vis_image_, &pyramid_ }) {
		free_rid(rd_, *r);
	}
	screen_ = Vector2i();
}

void RegolithTalusEffect::free_all() {
	if (!rd_) {
		return;
	}
	free_screen();
	for (RID *r : { &clear_pipe_, &pyramid_pipe_, &cull_pipe_, &raster_pipe_, &shade_pipe_, &clear_shader_, &pyramid_shader_,
				 &cull_shader_, &raster_shader_, &shade_shader_, &nearest_, &params_, &positions_, &normals_,
				 &cluster_vertices_, &triangles_, &clusters_, &instances_, &visible_ }) {
		free_rid(rd_, *r);
	}
	rd_ = nullptr;
}

bool RegolithTalusEffect::ensure_pipelines() {
	if (failed_) {
		return false;
	}
	if (raster_pipe_.is_valid()) {
		return true;
	}
	if (!rd_->has_feature(RD::Features(SUPPORTS_IMAGE_ATOMIC_64_BIT))) {
		UtilityFunctions::push_error("Regolith: Talus needs 64-bit image atomics (engine patch 0005 and a GPU with them)");
		failed_ = true;
		return false;
	}
	clear_shader_ = compile(rd_, "regolith_talus_clear");
	pyramid_shader_ = compile(rd_, "regolith_talus_pyramid");
	cull_shader_ = compile(rd_, "regolith_talus_cull");
	raster_shader_ = compile(rd_, "regolith_talus_raster");
	shade_shader_ = compile_raster(rd_, "regolith_talus_shade");
	for (RID s : { clear_shader_, pyramid_shader_, cull_shader_, raster_shader_, shade_shader_ }) {
		if (!s.is_valid()) {
			failed_ = true;
			return false;
		}
	}
	clear_pipe_ = rd_->compute_pipeline_create(clear_shader_);
	pyramid_pipe_ = rd_->compute_pipeline_create(pyramid_shader_);
	cull_pipe_ = rd_->compute_pipeline_create(cull_shader_);
	raster_pipe_ = rd_->compute_pipeline_create(raster_shader_);
	nearest_ = make_sampler(rd_, false, RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE, RD::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE);
	params_ = rd_->uniform_buffer_create(PARAMS_BYTES);
	visible_ = rd_->storage_buffer_create(VISIBLE_HEADER_BYTES + VISIBLE_CAPACITY * 2 * sizeof(uint32_t));
	return true;
}

void RegolithTalusEffect::upload_mesh(const std::shared_ptr<const regolith::talus::Mesh> &p_mesh) {
	for (RID *r : { &positions_, &normals_, &cluster_vertices_, &triangles_, &clusters_ }) {
		free_rid(rd_, *r);
	}
	const regolith::talus::Mesh &m = *p_mesh;
	positions_ = storage_of(rd_, m.positions);
	normals_ = storage_of(rd_, m.normals);
	cluster_vertices_ = storage_of(rd_, m.cluster_vertices);
	triangles_ = storage_of(rd_, m.triangles);
	std::vector<uint32_t> words;
	words.reserve(m.clusters.size() * GPU_CLUSTER_WORDS);
	for (const regolith::talus::Cluster &c : m.clusters) {
		words.insert(words.end(), { c.vertex_offset, c.vertex_count, c.triangle_offset, c.triangle_count });
		push_sphere(words, c.bounds);
		push_sphere(words, c.lod_bounds);
		push_sphere(words, c.parent_lod_bounds);
		for (double x : { double(c.lod_error), double(c.parent_error), double(c.level), 0.0 }) {
			push_word(words, x);
		}
	}
	clusters_ = storage_of(rd_, words);
	cluster_count_ = uint32_t(m.clusters.size());
	uploaded_ = p_mesh;
}

void RegolithTalusEffect::ensure_screen(const Vector2i &p_size) {
	if (p_size == screen_) {
		return;
	}
	free_screen();
	Ref<RDTextureFormat> f;
	f.instantiate();
	f->set_format(RD::DATA_FORMAT_R64_UINT);
	f->set_width(uint32_t(p_size.x));
	f->set_height(uint32_t(p_size.y));
	f->set_usage_bits(RD::TEXTURE_USAGE_STORAGE_BIT | RD::TEXTURE_USAGE_STORAGE_ATOMIC_BIT);
	Ref<RDTextureView> v;
	v.instantiate();
	vis_image_ = rd_->texture_create(f, v);
	// the pyramid's first level is half the screen, rounded up; then the
	// GPU's own mip sizes (halved, rounded down) to 1x1
	Vector2i size((p_size.x + 1) / 2, (p_size.y + 1) / 2);
	pyramid_sizes_.push_back(size);
	while (size.x > 1 || size.y > 1) {
		size = Vector2i(std::max(1, size.x / 2), std::max(1, size.y / 2));
		pyramid_sizes_.push_back(size);
	}
	pyramid_ = make_storage(rd_, RD::DATA_FORMAT_R32_SFLOAT, pyramid_sizes_[0].x, pyramid_sizes_[0].y, 1, int(pyramid_sizes_.size()));
	pyramid_mips_ = mip_views(rd_, pyramid_, int(pyramid_sizes_.size()), RD::TEXTURE_SLICE_2D);
	screen_ = p_size;
}

RID RegolithTalusEffect::ensure_framebuffer(RID p_color, RID p_depth) {
	if (framebuffer_.is_valid() && rd_->framebuffer_is_valid(framebuffer_) && fb_color_ == p_color && fb_depth_ == p_depth) {
		return framebuffer_;
	}
	free_rid(rd_, framebuffer_);
	TypedArray<RID> attachments;
	attachments.push_back(p_color);
	attachments.push_back(p_depth);
	framebuffer_ = rd_->framebuffer_create(attachments);
	fb_color_ = p_color;
	fb_depth_ = p_depth;
	const int64_t format = rd_->framebuffer_get_format(framebuffer_);
	if (format == shade_format_ && shade_pipe_.is_valid()) {
		return framebuffer_;
	}
	free_rid(rd_, shade_pipe_);
	Ref<RDPipelineRasterizationState> raster;
	raster.instantiate();
	Ref<RDPipelineMultisampleState> multisample;
	multisample.instantiate();
	// reverse-z: nearer is greater; only where Talus is in front of Godot's depth
	Ref<RDPipelineDepthStencilState> depth;
	depth.instantiate();
	depth->set_enable_depth_test(true);
	depth->set_enable_depth_write(true);
	depth->set_depth_compare_operator(RD::COMPARE_OP_GREATER);
	Ref<RDPipelineColorBlendState> blend;
	blend.instantiate();
	Ref<RDPipelineColorBlendStateAttachment> attachment;
	attachment.instantiate();
	TypedArray<RDPipelineColorBlendStateAttachment> blend_attachments;
	blend_attachments.push_back(attachment);
	blend->set_attachments(blend_attachments);
	shade_pipe_ = rd_->render_pipeline_create(shade_shader_, format, RD::INVALID_FORMAT_ID, RD::RENDER_PRIMITIVE_TRIANGLES,
			raster, multisample, depth, blend);
	shade_format_ = format;
	return framebuffer_;
}

void RegolithTalusEffect::read_timings() {
	Dictionary timings;
	const uint32_t n = rd_->get_captured_timestamps_count();
	int64_t previous = -1;
	for (uint32_t i = 0; i < n; ++i) {
		const String name = rd_->get_captured_timestamp_name(i);
		for (size_t k = 0; k < std::size(STAMPS); ++k) {
			if (name != STAMPS[k]) {
				continue;
			}
			const int64_t t = int64_t(rd_->get_captured_timestamp_gpu_time(i));
			if (k > 0 && previous >= 0) {
				timings[TIMING_KEYS[k - 1]] = double(t - previous) / NS_PER_MS;
			}
			previous = t;
		}
	}
	std::lock_guard<std::mutex> guard(mutex_);
	timings_ = timings;
}

void RegolithTalusEffect::_render_callback(int32_t p_type, RenderData *p_data) {
	if (p_type != EFFECT_CALLBACK_TYPE_POST_OPAQUE || !p_data) {
		return;
	}
	RD *rd = RenderingServer::get_singleton()->get_rendering_device();
	Ref<RenderSceneBuffersRD> buffers = p_data->get_render_scene_buffers();
	RenderSceneData *scene = p_data->get_render_scene_data();
	if (!rd || buffers.is_null() || !scene) {
		return;
	}
	rd_ = rd;
	Frame f;
	{
		std::lock_guard<std::mutex> guard(mutex_);
		f = frame_;
	}
	const Vector2i size = buffers->get_internal_size();
	if (!f.mesh || f.instances.empty() || size.x <= 0 || size.y <= 0 || !ensure_pipelines()) {
		return;
	}
	read_timings();
	if (uploaded_ != f.mesh) {
		upload_mesh(f.mesh);
	}
	ensure_screen(size);
	const Transform3D to_view = scene->get_cam_transform().affine_inverse();
	const std::vector<uint32_t> inst = instance_words(f.instances, to_view);
	if (f.instances.size() > instance_capacity_) {
		free_rid(rd_, instances_);
		instances_ = storage_of(rd_, inst);
		instance_capacity_ = uint32_t(f.instances.size());
	} else {
		rd_->buffer_update(instances_, 0, uint32_t(inst.size() * 4), bytes_of(inst.data(), inst.size() * 4));
	}
	const Projection proj = scene->get_cam_projection();
	std::vector<uint32_t> u;
	u.reserve(PARAMS_BYTES / 4);
	push_projection(u, proj);
	push_projection(u, proj.inverse());
	for (double x : { double(size.x), double(size.y), 1.0 / size.x, 1.0 / size.y }) {
		push_word(u, x);
	}
	// pixels per radian at the centre of the view (Godot's projection flips y)
	for (double x : { std::fabs(double(proj.columns[1].y)) * size.y * 0.5, f.error_pixels, f.near, double(cluster_count_) }) {
		push_word(u, x);
	}
	u.insert(u.end(), { uint32_t(f.instances.size()), VISIBLE_CAPACITY, uint32_t(pyramid_sizes_.size()), uint32_t(f.debug_view) });
	const Vector3 sun = to_view.basis.xform(f.sun).normalized();
	for (double x : { double(sun.x), double(sun.y), double(sun.z), f.sun_energy }) {
		push_word(u, x);
	}
	push_colour(u, f.sun_color, 0.0);
	push_colour(u, f.ambient, 0.0);
	push_colour(u, f.albedo, 0.0);
	// pyramid texels per screen pixel: its first level is half the screen
	for (double x : { double(pyramid_sizes_[0].x), double(pyramid_sizes_[0].y), 0.5, 0.0 }) {
		push_word(u, x);
	}
	rd_->buffer_update(params_, 0, uint32_t(u.size() * 4), bytes_of(u.data(), u.size() * 4));

	const std::vector<Ref<RDUniform>> common = { uniform(RD::UNIFORM_TYPE_UNIFORM_BUFFER, 0, params_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 1, positions_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 2, normals_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 3, cluster_vertices_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 4, triangles_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 5, clusters_), uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 6, instances_),
		uniform(RD::UNIFORM_TYPE_STORAGE_BUFFER, 7, visible_), image(8, vis_image_) };
	std::vector<Ref<RDUniform>> cull = common;
	cull.push_back(sampled(9, nearest_, pyramid_));
	const RID depth = buffers->get_depth_layer(0);

	rd_->capture_timestamp(STAMPS[0]);
	int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, clear_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(clear_shader_, common), 0);
	rd_->compute_list_dispatch(list, groups(size.x, SCREEN_LOCAL), groups(size.y, SCREEN_LOCAL), 1);
	rd_->compute_list_add_barrier(list);
	rd_->compute_list_bind_compute_pipeline(list, pyramid_pipe_);
	for (size_t m = 0; m < pyramid_sizes_.size(); ++m) {
		const RID source = m == 0 ? depth : pyramid_mips_[m - 1];
		const Vector2i source_size = m == 0 ? size : pyramid_sizes_[m - 1];
		const int32_t push[4] = { source_size.x, source_size.y, pyramid_sizes_[m].x, pyramid_sizes_[m].y };
		rd_->compute_list_bind_uniform_set(list, set_of(pyramid_shader_, { sampled(0, nearest_, source), image(1, pyramid_mips_[m]) }), 0);
		rd_->compute_list_set_push_constant(list, bytes_of(push, sizeof(push)), sizeof(push));
		rd_->compute_list_dispatch(list, groups(pyramid_sizes_[m].x, SCREEN_LOCAL), groups(pyramid_sizes_[m].y, SCREEN_LOCAL), 1);
		rd_->compute_list_add_barrier(list);
	}
	rd_->compute_list_bind_compute_pipeline(list, cull_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(cull_shader_, cull), 0);
	rd_->compute_list_dispatch(list, groups(int(cluster_count_), CULL_LOCAL), uint32_t(f.instances.size()), 1);
	rd_->compute_list_end();
	rd_->capture_timestamp(STAMPS[1]);

	list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, raster_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(raster_shader_, common), 0);
	rd_->compute_list_dispatch(list, RASTER_GROUPS, 1, 1);
	rd_->compute_list_end();
	rd_->capture_timestamp(STAMPS[2]);

	const RID fb = ensure_framebuffer(buffers->get_color_layer(0), depth);
	const int64_t draw = rd_->draw_list_begin(fb, RD::DRAW_DEFAULT_ALL);
	rd_->draw_list_bind_render_pipeline(draw, shade_pipe_);
	rd_->draw_list_bind_uniform_set(draw, set_of(shade_shader_, common), 0);
	rd_->draw_list_draw(draw, false, 1, 3);
	rd_->draw_list_end();
	rd_->capture_timestamp(STAMPS[3]);
}

void RegolithTalus::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_mesh_path", "path"), &RegolithTalus::set_mesh_path);
	ClassDB::bind_method(D_METHOD("get_mesh_path"), &RegolithTalus::get_mesh_path);
	ClassDB::bind_method(D_METHOD("set_instances", "transforms"), &RegolithTalus::set_instances);
	ClassDB::bind_method(D_METHOD("get_instance_count"), &RegolithTalus::get_instance_count);
	ClassDB::bind_method(D_METHOD("set_sun_path", "path"), &RegolithTalus::set_sun_path);
	ClassDB::bind_method(D_METHOD("get_sun_path"), &RegolithTalus::get_sun_path);
	ClassDB::bind_method(D_METHOD("set_albedo", "colour"), &RegolithTalus::set_albedo);
	ClassDB::bind_method(D_METHOD("get_albedo"), &RegolithTalus::get_albedo);
	ClassDB::bind_method(D_METHOD("set_ambient", "colour"), &RegolithTalus::set_ambient);
	ClassDB::bind_method(D_METHOD("get_ambient"), &RegolithTalus::get_ambient);
	ClassDB::bind_method(D_METHOD("set_error_pixels", "pixels"), &RegolithTalus::set_error_pixels);
	ClassDB::bind_method(D_METHOD("get_error_pixels"), &RegolithTalus::get_error_pixels);
	ClassDB::bind_method(D_METHOD("set_debug_view", "view"), &RegolithTalus::set_debug_view);
	ClassDB::bind_method(D_METHOD("get_debug_view"), &RegolithTalus::get_debug_view);
	ClassDB::bind_method(D_METHOD("get_timings"), &RegolithTalus::get_timings);
	ClassDB::bind_method(D_METHOD("get_mesh_stats"), &RegolithTalus::get_mesh_stats);
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "mesh_path", PROPERTY_HINT_FILE, "*.rgt"), "set_mesh_path", "get_mesh_path");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "sun_path", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "DirectionalLight3D"), "set_sun_path", "get_sun_path");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "albedo"), "set_albedo", "get_albedo");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "ambient"), "set_ambient", "get_ambient");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "error_pixels", PROPERTY_HINT_RANGE, "0.25,16,0.05"), "set_error_pixels", "get_error_pixels");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "debug_view", PROPERTY_HINT_ENUM, "None,Clusters,Triangles"), "set_debug_view", "get_debug_view");
}

void RegolithTalus::set_mesh_path(const String &p_path) {
	mesh_path_ = p_path;
	mesh_.reset();
	if (p_path.is_empty()) {
		return;
	}
	const String global = ProjectSettings::get_singleton()->globalize_path(p_path);
	auto mesh = std::make_shared<regolith::talus::Mesh>();
	std::string error;
	if (!regolith::talus::load(global.utf8().get_data(), *mesh, error)) {
		UtilityFunctions::push_error("RegolithTalus: ", String(error.c_str()));
		return;
	}
	mesh_ = std::move(mesh);
}

void RegolithTalus::set_instances(const Array &p_transforms) {
	instances_.clear();
	for (int64_t i = 0; i < p_transforms.size(); ++i) {
		if (p_transforms[i].get_type() != Variant::TRANSFORM3D) {
			UtilityFunctions::push_error("RegolithTalus.set_instances: item ", i, " is not a Transform3D");
			instances_.clear();
			return;
		}
		instances_.push_back(p_transforms[i]);
	}
	if (instances_.size() > size_t(MAX_INSTANCES)) {
		UtilityFunctions::push_error("RegolithTalus.set_instances: at most ", MAX_INSTANCES, " instances; the rest are dropped");
		instances_.resize(MAX_INSTANCES);
	}
}

void RegolithTalus::set_error_pixels(double p_v) {
	error_pixels_ = std::isfinite(p_v) ? std::clamp(p_v, 0.25, 16.0) : 1.0;
}

void RegolithTalus::set_debug_view(int p_v) {
	debug_view_ = std::clamp(p_v, int(RegolithTalusEffect::DEBUG_NONE), int(RegolithTalusEffect::DEBUG_TRIANGLES));
}

Dictionary RegolithTalus::get_timings() const {
	return effect_.is_valid() ? effect_->get_timings() : Dictionary();
}

Dictionary RegolithTalus::get_mesh_stats() const {
	Dictionary d;
	if (!mesh_) {
		return d;
	}
	uint32_t levels = 0;
	for (const regolith::talus::Cluster &c : mesh_->clusters) {
		levels = std::max(levels, c.level + 1);
	}
	d["clusters"] = int64_t(mesh_->clusters.size());
	d["triangles"] = int64_t(mesh_->triangles.size());
	d["levels"] = int64_t(levels);
	return d;
}

void RegolithTalus::_enter_tree() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return; // drawn in the running game only
	}
	if (effect_.is_null()) {
		effect_.instantiate();
	}
	set_process(true);
}

void RegolithTalus::_exit_tree() {
	camera_.detach(effect_);
}

void RegolithTalus::_process(double p_delta) {
	Camera3D *cam = get_viewport() ? get_viewport()->get_camera_3d() : nullptr;
	if (!cam || effect_.is_null()) {
		return;
	}
	camera_.attach(cam, effect_);
	RegolithTalusEffect::Frame f;
	f.mesh = mesh_;
	const Transform3D global = get_global_transform();
	f.instances.reserve(instances_.size());
	for (const Transform3D &t : instances_) {
		f.instances.push_back(global * t);
	}
	if (DirectionalLight3D *sun = Object::cast_to<DirectionalLight3D>(get_node_or_null(sun_path_))) {
		f.sun = sun->get_global_transform().basis.get_column(2).normalized();
		f.sun_energy = sun->get_param(Light3D::PARAM_ENERGY);
		f.sun_color = sun->get_color();
	}
	f.ambient = ambient_;
	f.albedo = albedo_;
	f.error_pixels = error_pixels_;
	f.near = cam->get_near();
	f.debug_view = debug_view_;
	effect_->set_frame(std::move(f));
}
