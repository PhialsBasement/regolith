// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_shadows.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

#include <godot_cpp/classes/rd_texture_format.hpp>
#include <godot_cpp/classes/rd_texture_view.hpp>

#include "rd_util.hpp"

using namespace godot::rdu;

namespace godot {

namespace {

// a level's radius is 2^(level + 1) cm
constexpr int FIRST_LEVEL = TalusShadows::FIRST_LEVEL;
constexpr int LAST_LEVEL = TalusShadows::LAST_LEVEL;
constexpr int LEVEL_COUNT = TalusShadows::LEVEL_COUNT;
// levels whose pages at the camera are always drawn (r.Shadow.Virtual.Clipmap.First/LastCoarseLevel)
constexpr int FIRST_COARSE_LEVEL = 15;
constexpr int LAST_COARSE_LEVEL = 18;
constexpr double CLIPMAP_UNITS_PER_METRE = 100.0;
// a level is this many radii across (it is snapped by one)
constexpr double RADII_PER_LEVEL = 4.0;
// a level's depth reaches this many radii either side of the camera (ZRangeScale)
constexpr double Z_RANGE_RADII = 1000.0;
// each level: 128 x 128 pages of 128 x 128 texels
constexpr uint32_t PAGE_SIZE = 128;
constexpr uint32_t PAGES_XY = 128;
constexpr uint32_t PAGES_PER_LEVEL = PAGES_XY * PAGES_XY;
constexpr double TEXELS_XY = double(PAGE_SIZE * PAGES_XY);
// the pages' pyramid per level: 128^2 + 64^2 + ... + 1 entries, mips 0 to 7
constexpr uint32_t PAGE_MIP_ENTRIES = 21845;
constexpr uint32_t PAGE_MIPS = 8;
// the physical pool (r.Shadow.Virtual.MaxPhysicalPages), in rows of pages
constexpr uint32_t POOL_PAGES = 2048;
constexpr uint32_t POOL_PAGES_PER_ROW = 64;
constexpr uint32_t PAGE_TABLE_HEADER_BYTES = 16;
// the Shadow block: up to its previous field, then the cache's frame and each level's scroll
constexpr uint32_t GLOBALS_BYTES = 144 + uint32_t(TalusShadows::LEVEL_COUNT) * 16;
// the PhysicalPages block: its counts, then frame, fresh and free list, a pool's worth each
constexpr uint32_t PHYSICAL_ARRAYS = 3;
// the receiver mask, as regolith_talus_common.glsli's: words a level side at mip 0, mips, words a level
constexpr uint32_t RECEIVER_SIDE = 256;
constexpr uint32_t RECEIVER_MIPS = 9;
constexpr uint32_t RECEIVER_LEVEL_WORDS = 87381;
// regolith_talus_shadow_allocate.glsl's steps: keep, free (per physical
// page), take, clear (a workgroup per physical page)
constexpr uint32_t ALLOCATE_STEPS = 4;
constexpr uint32_t ALLOCATE_FREE = 1;
constexpr uint32_t ALLOCATE_CLEAR = 3;
constexpr uint32_t SHADOW_VIEW_BYTES = 36 * sizeof(uint32_t); // a ShadowView, as regolith_talus_common.glsli's
// the shadow HZB: 2 x 2 pool texels per texel at mip 0, to one per page at its last mip
constexpr int HZB_MIPS = 7;
// the shadow's sun follows the real one in turns of more than this (radians)
constexpr double SAME_SUN_RADIANS = 1e-6;
constexpr int LINEAR_LOCAL = 64;
constexpr int SCREEN_LOCAL = 8;

void push_word(std::vector<uint32_t> &r_v, double p_x) {
	r_v.push_back(std::bit_cast<uint32_t>(float(p_x)));
}

void push_projection(std::vector<uint32_t> &r_v, const Projection &p_m) {
	for (int c = 0; c < 4; ++c) {
		for (int r = 0; r < 4; ++r) {
			push_word(r_v, p_m.columns[c][r]);
		}
	}
}

void free_rid(RenderingDevice *p_rd, RID &r_rid) {
	if (r_rid.is_valid()) {
		p_rd->free_rid(r_rid);
		r_rid = RID();
	}
}

// light space (camera at the origin) to clip: x, y and z about the level's
// centre p_centre (camera relative, snapped in absolute light space, so a
// cached page's texels and depths stay put), nearer the sun larger (reverse-z)
Projection level_projection(double p_radius_m, const Vector3 &p_centre) {
	const double half_width = 0.5 * RADII_PER_LEVEL * p_radius_m;
	const double depth_scale = 0.5 / (Z_RANGE_RADII * p_radius_m);
	Projection p;
	p.columns[0] = Vector4(1.0 / half_width, 0.0, 0.0, 0.0);
	p.columns[1] = Vector4(0.0, 1.0 / half_width, 0.0, 0.0);
	p.columns[2] = Vector4(0.0, 0.0, depth_scale, 0.0);
	p.columns[3] = Vector4(-p_centre.x / half_width, -p_centre.y / half_width, 0.5 - p_centre.z * depth_scale, 1.0);
	return p;
}

RID atomic_storage(RenderingDevice *p_rd, RenderingDevice::DataFormat p_format, uint32_t p_w, uint32_t p_h) {
	Ref<RDTextureFormat> f;
	f.instantiate();
	f->set_format(p_format);
	f->set_width(p_w);
	f->set_height(p_h);
	f->set_usage_bits(RenderingDevice::TEXTURE_USAGE_STORAGE_BIT | RenderingDevice::TEXTURE_USAGE_STORAGE_ATOMIC_BIT);
	Ref<RDTextureView> v;
	v.instantiate();
	return p_rd->texture_create(f, v);
}

} // namespace

Clipmap Clipmap::around(const Transform3D &p_camera, const Projection &p_camera_proj, int p_viewport_width, const Vector3 &p_toward_sun) {
	Clipmap c;
	const Vector3 z = p_toward_sun.normalized();
	const Vector3 up = std::fabs(z.y) < 0.99 ? Vector3(0, 1, 0) : Vector3(1, 0, 0);
	const Vector3 x = up.cross(z).normalized();
	const Vector3 y = z.cross(x);
	c.world_to_light = Basis(x, y, z).transposed();
	// texels per screen pixel: the clipmap levels' base resolution bias
	const double lod_scale = 0.5 / std::fabs(double(p_camera_proj.columns[0][0])) * TEXELS_XY / double(std::max(p_viewport_width, 1));
	c.resolution_lod_bias = std::max(0.0, std::log2(lod_scale));
	const Vector3 camera = c.world_to_light.xform(p_camera.origin);
	c.camera_light = camera;
	for (int level = FIRST_LEVEL; level <= LAST_LEVEL; ++level) {
		ShadowLevel l;
		l.radius_m = std::exp2(double(level + 1)) / CLIPMAP_UNITS_PER_METRE;
		// snapped in absolute light space (double), then made camera relative;
		// depth too, by a radius (its range is Z_RANGE_RADII either side)
		l.snapped = Vector3(std::round(camera.x / l.radius_m), std::round(camera.y / l.radius_m), std::round(camera.z / l.radius_m)) * l.radius_m;
		l.centre = Vector2(l.snapped.x - camera.x, l.snapped.y - camera.y);
		l.proj = level_projection(l.radius_m, l.snapped - camera);
		c.levels.push_back(l);
	}
	return c;
}

TalusShadows::~TalusShadows() {
	free_all();
}

void TalusShadows::free_all() {
	if (!rd_) {
		return;
	}
	for (std::vector<RID> &mips : hzb_mips_) {
		for (RID &m : mips) {
			free_rid(rd_, m);
		}
		mips.clear();
	}
	for (RID *r : { &clear_pipe_, &mark_pipe_, &allocate_pipe_, &mips_pipe_, &project_pipe_, &hzb_pipe_, &clear_shader_,
				 &mark_shader_, &allocate_shader_, &mips_shader_, &project_shader_, &hzb_shader_, &page_table_,
				 &page_mips_, &pool_, &views_, &globals_, &previous_page_table_, &previous_views_, &nearest_, &hzb_[0], &hzb_[1],
				 &physical_, &dynamic_, &receivers_, &receivers_pipe_, &receivers_shader_ }) {
		free_rid(rd_, *r);
	}
	has_previous_ = false;
	keep_pages_ = false;
	frame_ = 0;
	rd_ = nullptr;
}

bool TalusShadows::ensure(RenderingDevice *p_rd, const Dictionary &p_generated) {
	if (failed_) {
		return false;
	}
	if (rd_) {
		return true;
	}
	rd_ = p_rd;
	clear_shader_ = compile(rd_, "regolith_talus_shadow_clear", p_generated);
	mark_shader_ = compile(rd_, "regolith_talus_shadow_mark", p_generated);
	allocate_shader_ = compile(rd_, "regolith_talus_shadow_allocate", p_generated);
	mips_shader_ = compile(rd_, "regolith_talus_shadow_page_mips", p_generated);
	project_shader_ = compile(rd_, "regolith_talus_shadow_project", p_generated);
	hzb_shader_ = compile(rd_, "regolith_talus_shadow_hzb", p_generated);
	receivers_shader_ = compile(rd_, "regolith_talus_shadow_receivers", p_generated);
	for (RID s : { clear_shader_, mark_shader_, allocate_shader_, mips_shader_, project_shader_, hzb_shader_, receivers_shader_ }) {
		if (!s.is_valid()) {
			failed_ = true;
			free_all();
			return false;
		}
	}
	clear_pipe_ = rd_->compute_pipeline_create(clear_shader_);
	mark_pipe_ = rd_->compute_pipeline_create(mark_shader_);
	allocate_pipe_ = rd_->compute_pipeline_create(allocate_shader_);
	mips_pipe_ = rd_->compute_pipeline_create(mips_shader_);
	project_pipe_ = rd_->compute_pipeline_create(project_shader_);
	hzb_pipe_ = rd_->compute_pipeline_create(hzb_shader_);
	receivers_pipe_ = rd_->compute_pipeline_create(receivers_shader_);
	levels_ = LEVEL_COUNT;
	const uint32_t page_table_bytes = PAGE_TABLE_HEADER_BYTES + uint32_t(levels_) * PAGES_PER_LEVEL * sizeof(uint32_t);
	page_table_ = rd_->storage_buffer_create(page_table_bytes);
	previous_page_table_ = rd_->storage_buffer_create(page_table_bytes);
	page_mips_ = rd_->storage_buffer_create(uint32_t(levels_) * PAGE_MIP_ENTRIES * sizeof(uint32_t));
	const uint32_t pool_w = POOL_PAGES_PER_ROW * PAGE_SIZE, pool_h = POOL_PAGES / POOL_PAGES_PER_ROW * PAGE_SIZE;
	pool_ = atomic_storage(rd_, RenderingDevice::DATA_FORMAT_R32_UINT, pool_w, pool_h);
	dynamic_ = atomic_storage(rd_, RenderingDevice::DATA_FORMAT_R32_UINT, pool_w, pool_h);
	views_ = rd_->storage_buffer_create(uint32_t(levels_) * SHADOW_VIEW_BYTES);
	previous_views_ = rd_->storage_buffer_create(uint32_t(levels_) * SHADOW_VIEW_BYTES);
	globals_ = rd_->uniform_buffer_create(GLOBALS_BYTES);
	// zeros: no page kept by any frame (frames count from 1)
	PackedByteArray zeros;
	zeros.resize(PAGE_TABLE_HEADER_BYTES + PHYSICAL_ARRAYS * POOL_PAGES * sizeof(uint32_t));
	zeros.fill(0);
	physical_ = rd_->storage_buffer_create(uint32_t(zeros.size()), zeros);
	receivers_ = rd_->storage_buffer_create(uint32_t(levels_) * RECEIVER_LEVEL_WORDS * sizeof(uint32_t));
	for (int i = 0; i < 2; ++i) {
		hzb_[i] = make_storage(rd_, RenderingDevice::DATA_FORMAT_R32_SFLOAT, int(pool_w / 2), int(pool_h / 2), 1, HZB_MIPS);
		hzb_mips_[i] = mip_views(rd_, hzb_[i], HZB_MIPS, RenderingDevice::TEXTURE_SLICE_2D);
	}
	nearest_ = make_sampler(rd_, false, RenderingDevice::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE, RenderingDevice::SAMPLER_REPEAT_MODE_CLAMP_TO_EDGE);
	return true;
}

Vector3 TalusShadows::hold_sun(const Vector3 &p_toward_sun) {
	// between unit vectors this close, the distance is the angle
	if (held_sun_.distance_to(p_toward_sun) > SAME_SUN_RADIANS) {
		held_sun_ = p_toward_sun;
	}
	return held_sun_;
}

void TalusShadows::update(const Clipmap &p_clipmap, const Basis &p_camera_basis, double p_source_radius) {
	std::vector<uint32_t> words;
	for (const ShadowLevel &l : p_clipmap.levels) {
		push_projection(words, l.proj);
		push_projection(words, l.proj.inverse());
		for (double x : { l.radius_m, TEXELS_XY / (RADII_PER_LEVEL * l.radius_m), double(l.centre.x), double(l.centre.y) }) {
			push_word(words, x);
		}
	}
	rd_->buffer_update(views_, 0, uint32_t(words.size() * 4), bytes_of(words.data(), words.size() * 4));
	words.clear();
	// camera view to light space: a rotation, as a mat4's columns
	const Basis view_to_light = p_clipmap.world_to_light * p_camera_basis;
	for (int c = 0; c < 4; ++c) {
		for (int r = 0; r < 4; ++r) {
			push_word(words, c < 3 && r < 3 ? view_to_light.rows[r][c] : (c == r ? 1.0 : 0.0));
		}
	}
	for (double x : { double(FIRST_LEVEL), double(levels_), p_clipmap.resolution_lod_bias, p_source_radius }) {
		push_word(words, x);
	}
	words.insert(words.end(), { POOL_PAGES, POOL_PAGES_PER_ROW, 0u, 0u });
	words.insert(words.end(), { uint32_t(FIRST_COARSE_LEVEL - FIRST_LEVEL), uint32_t(LAST_COARSE_LEVEL - FIRST_LEVEL), 0u, 0u });
	// light space is camera relative: a point here is shifted by the cameras' difference in last frame's
	world_to_light_ = p_clipmap.world_to_light;
	camera_light_ = p_clipmap.camera_light;
	const Vector3 shift = camera_light_ - previous_camera_light_;
	const bool same_light = has_previous_ && previous_world_to_light_ == world_to_light_;
	for (double x : { double(shift.x), double(shift.y), double(shift.z), same_light ? 1.0 : 0.0 }) {
		push_word(words, x);
	}
	push_cache(words, p_clipmap, same_light && keep_pages_);
	rd_->buffer_update(globals_, 0, uint32_t(words.size() * 4), bytes_of(words.data(), words.size() * 4));
}

// The page cache's part of the Shadow block: this frame's number, whether
// last frame's pages may be kept, and per level how they lie from this
// frame's (its centre moves by whole pages, snapped to its radius; its
// depth's centre must not have moved).
void TalusShadows::push_cache(std::vector<uint32_t> &r_words, const Clipmap &p_clipmap, bool p_keep) {
	++frame_;
	r_words.insert(r_words.end(), { frame_, p_keep ? 1u : 0u, 0u, 0u });
	snapped_.clear();
	for (size_t l = 0; l < p_clipmap.levels.size(); ++l) {
		const ShadowLevel &level = p_clipmap.levels[l];
		snapped_.push_back(level.snapped);
		const bool known = l < previous_snapped_.size();
		const Vector3 moved = known ? level.snapped - previous_snapped_[l] : Vector3();
		const double page_m = RADII_PER_LEVEL * level.radius_m / double(PAGES_XY);
		const bool same_depth = known && std::fabs(moved.z) < 0.5 * level.radius_m;
		const int32_t scroll[4] = { int32_t(std::lround(moved.x / page_m)), int32_t(std::lround(moved.y / page_m)), same_depth ? 1 : 0, 0 };
		for (int32_t x : scroll) {
			r_words.push_back(std::bit_cast<uint32_t>(x));
		}
	}
}

void TalusShadows::keep_for_next(const std::vector<Ref<RDUniform>> &p_shadow) {
	// a workgroup per physical page, every mip of the pages in use (regolith_talus_shadow_hzb.glsl)
	Ref<RDUniform> mips;
	mips.instantiate();
	mips->set_uniform_type(RenderingDevice::UNIFORM_TYPE_IMAGE);
	mips->set_binding(0);
	for (const RID &mip : hzb_mips_[hzb_written_]) {
		mips->add_id(mip);
	}
	const int64_t list = rd_->compute_list_begin();
	rd_->compute_list_bind_compute_pipeline(list, hzb_pipe_);
	rd_->compute_list_bind_uniform_set(list, set_of(hzb_shader_, p_shadow), 0);
	rd_->compute_list_bind_uniform_set(list, set_of(hzb_shader_, { mips }, 1), 1);
	rd_->compute_list_dispatch(list, POOL_PAGES, 1, 1);
	rd_->compute_list_end();
	const uint32_t page_table_bytes = PAGE_TABLE_HEADER_BYTES + uint32_t(levels_) * PAGES_PER_LEVEL * sizeof(uint32_t);
	rd_->buffer_copy(page_table_, previous_page_table_, 0, 0, page_table_bytes);
	rd_->buffer_copy(views_, previous_views_, 0, 0, uint32_t(levels_) * SHADOW_VIEW_BYTES);
	hzb_written_ = 1 - hzb_written_;
	previous_world_to_light_ = world_to_light_;
	previous_camera_light_ = camera_light_;
	previous_snapped_ = snapped_;
	has_previous_ = true;
	keep_pages_ = true;
}

void TalusShadows::add_uniforms(std::vector<Ref<RDUniform>> &r_uniforms) const {
	r_uniforms.insert(r_uniforms.end(), { uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 21, page_table_), image(22, pool_),
												 uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 23, page_mips_),
												 uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 24, views_),
												 uniform(RenderingDevice::UNIFORM_TYPE_UNIFORM_BUFFER, 28, globals_),
												 uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 34, previous_page_table_),
												 sampled(35, nearest_, hzb_[1 - hzb_written_]),
												 uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 36, previous_views_),
												 uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 38, physical_), image(39, dynamic_),
												 uniform(RenderingDevice::UNIFORM_TYPE_STORAGE_BUFFER, 40, receivers_) });
}

void TalusShadows::clear_lists(int64_t p_list, const std::vector<Ref<RDUniform>> &p_shadow) {
	rd_->compute_list_bind_compute_pipeline(p_list, clear_pipe_);
	rd_->compute_list_bind_uniform_set(p_list, set_of(clear_shader_, p_shadow), 0);
	rd_->compute_list_dispatch(p_list, groups(levels_ * int(PAGES_PER_LEVEL), LINEAR_LOCAL), 1, 1);
	rd_->compute_list_add_barrier(p_list);
}

void TalusShadows::make_pages(int64_t p_list, const std::vector<Ref<RDUniform>> &p_camera, const std::vector<Ref<RDUniform>> &p_shadow,
		RID p_depth, RID p_sampler, const Vector2i &p_size) {
	const int entries = levels_ * int(PAGES_PER_LEVEL);
	clear_lists(p_list, p_shadow);
	rd_->compute_list_bind_compute_pipeline(p_list, mark_pipe_);
	rd_->compute_list_bind_uniform_set(p_list, set_of(mark_shader_, p_camera), 0);
	rd_->compute_list_bind_uniform_set(p_list, set_of(mark_shader_, { sampled(0, p_sampler, p_depth) }, 1), 1);
	rd_->compute_list_dispatch(p_list, groups(p_size.x, SCREEN_LOCAL), groups(p_size.y, SCREEN_LOCAL), 1);
	rd_->compute_list_add_barrier(p_list);
	// the receiver mask's mips from what the screen marked
	rd_->compute_list_bind_compute_pipeline(p_list, receivers_pipe_);
	rd_->compute_list_bind_uniform_set(p_list, set_of(receivers_shader_, p_camera), 0);
	for (uint32_t mip = 1; mip < RECEIVER_MIPS; ++mip) {
		const uint32_t push[4] = { mip, 0u, 0u, 0u };
		const uint32_t side = RECEIVER_SIDE >> mip;
		rd_->compute_list_set_push_constant(p_list, bytes_of(push, sizeof(push)), sizeof(push));
		rd_->compute_list_dispatch(p_list, groups(levels_ * int(side * side), LINEAR_LOCAL), 1, 1);
		rd_->compute_list_add_barrier(p_list);
	}
	// regolith_talus_shadow_allocate.glsl's steps: keep, free, take
	rd_->compute_list_bind_compute_pipeline(p_list, allocate_pipe_);
	rd_->compute_list_bind_uniform_set(p_list, set_of(allocate_shader_, p_camera), 0);
	for (uint32_t step = 0; step < ALLOCATE_STEPS; ++step) {
		const uint32_t push[4] = { step, 0u, 0u, 0u };
		rd_->compute_list_set_push_constant(p_list, bytes_of(push, sizeof(push)), sizeof(push));
		if (step == ALLOCATE_CLEAR) {
			rd_->compute_list_dispatch(p_list, POOL_PAGES, 1, 1); // a workgroup per physical page
		} else {
			rd_->compute_list_dispatch(p_list, groups(step == ALLOCATE_FREE ? int(POOL_PAGES) : entries, LINEAR_LOCAL), 1, 1);
		}
		rd_->compute_list_add_barrier(p_list);
	}
	// last in the list: a barrier replays the last push constant onto the bound pipeline
	rd_->compute_list_bind_compute_pipeline(p_list, mips_pipe_);
	rd_->compute_list_bind_uniform_set(p_list, set_of(mips_shader_, p_camera), 0);
	for (uint32_t mip = 1; mip < PAGE_MIPS; ++mip) {
		const uint32_t side = PAGES_XY >> mip;
		rd_->compute_list_set_push_constant(p_list, bytes_of(&mip, sizeof(mip)), sizeof(mip));
		rd_->compute_list_dispatch(p_list, groups(levels_ * int(side * side), LINEAR_LOCAL), 1, 1);
		rd_->compute_list_add_barrier(p_list);
	}
}

void TalusShadows::project(int64_t p_list, const std::vector<Ref<RDUniform>> &p_camera, RID p_depth, RID p_sampler, const Vector2i &p_size, bool p_others) {
	rd_->compute_list_bind_compute_pipeline(p_list, project_pipe_);
	rd_->compute_list_bind_uniform_set(p_list, set_of(project_shader_, p_camera), 0);
	rd_->compute_list_bind_uniform_set(p_list, set_of(project_shader_, { sampled(0, p_sampler, p_depth) }, 1), 1);
	const uint32_t push[4] = { p_others ? 1u : 0u, 0u, 0u, 0u };
	rd_->compute_list_set_push_constant(p_list, bytes_of(push, sizeof(push)), sizeof(push));
	rd_->compute_list_dispatch(p_list, groups(p_size.x, SCREEN_LOCAL), groups(p_size.y, SCREEN_LOCAL), 1);
}

void TalusShadows::read_counts(uint32_t &r_allocated, uint32_t &r_overflowed) const {
	const PackedByteArray head = rd_->buffer_get_data(page_table_, 0, 8);
	r_allocated = head.decode_u32(0);
	r_overflowed = head.decode_u32(4);
}

} // namespace godot
