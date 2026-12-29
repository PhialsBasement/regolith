// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <vector>

#include <godot_cpp/classes/rd_uniform.hpp>
#include <godot_cpp/classes/rendering_device.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/projection.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector2i.hpp>

namespace godot {

// One clipmap level of the sun's virtual shadow map.
struct ShadowLevel {
	Projection proj; // light space (camera at the origin) to clip, orthographic, reverse-z
	double radius_m = 0.0;
	Vector2 centre; // light space, snapped to the level's radius
	Vector3 snapped; // the level's centre in absolute light space (m): its pages and depths are fixed to it
};

// The sun's clipmap around the camera for one frame (a directional
// light's, uncached): level n covers four radii of 2^(n+1) cm across in
// 16384 texels, centred on the camera snapped to its radius; the level a
// pixel uses follows its distance.
struct Clipmap {
	Basis world_to_light; // rows: light x, y, and z toward the sun
	Vector3 camera_light; // the camera in absolute light space (m)
	std::vector<ShadowLevel> levels;
	double resolution_lod_bias = 0.0;

	static Clipmap around(const Transform3D &p_camera, const Projection &p_camera_proj, int p_viewport_width, const Vector3 &p_toward_sun);
};

// The sun's virtual shadow map on the GPU: page table, page pyramid,
// physical page pool and the passes that fill and read them. The shadow
// pass's own walk and raster are the renderer's, over shadow instances.
class TalusShadows {
public:
	// Directional clipmap levels (absolute, counted in cm)
	static constexpr int FIRST_LEVEL = 6;
	static constexpr int LAST_LEVEL = 22;
	static constexpr int LEVEL_COUNT = LAST_LEVEL - FIRST_LEVEL + 1;

	~TalusShadows();
	// p_generated: code for the shaders' generated includes (rdu::compile)
	bool ensure(RenderingDevice *p_rd, const Dictionary &p_generated);
	void free_all();

	// The sun this frame's shadow is drawn from: held while the real one has
	// barely turned, so kept pages never drift from where they are read.
	Vector3 hold_sun(const Vector3 &p_toward_sun);
	// This frame's clipmap and sun; their GPU data uploaded.
	void update(const Clipmap &p_clipmap, const Basis &p_camera_basis, double p_source_radius);
	// Bindings 21 to 24, 28 and 34 to 36 of the shared set.
	void add_uniforms(std::vector<Ref<RDUniform>> &r_uniforms) const;
	// After the shadow raster: this frame's HZB built and its page table and
	// levels kept, for next frame's cull (with p_shadow, the shadow pass's set).
	void keep_for_next(const std::vector<Ref<RDUniform>> &p_shadow);
	uint32_t level_count() const { return uint32_t(levels_); }

	// The shadow walk's lists' counters and the page table reset (with p_shadow, its set).
	void clear_lists(int64_t p_list, const std::vector<Ref<RDUniform>> &p_shadow);
	// Pages asked for by the screen, given out from the pool, the page
	// pyramid built and the given pages cleared. The clear runs with the
	// shadow pass's set (it resets its counters), the rest the camera's.
	void make_pages(int64_t p_list, const std::vector<Ref<RDUniform>> &p_camera, const std::vector<Ref<RDUniform>> &p_shadow,
			RID p_depth, RID p_sampler, const Vector2i &p_size);
	// The shadow mask from the pages drawn.
	// p_others: other Talus nodes' surfaces may be on screen too
	void project(int64_t p_list, const std::vector<Ref<RDUniform>> &p_camera, RID p_depth, RID p_sampler, const Vector2i &p_size, bool p_others);
	// pages given out and turned away last frame (a GPU read: diagnostics only)
	void read_counts(uint32_t &r_allocated, uint32_t &r_overflowed) const;
	// what last frame drew is no longer right (the casters changed): nothing is kept next frame
	void forget_pages() { keep_pages_ = false; }

private:
	void push_cache(std::vector<uint32_t> &r_words, const Clipmap &p_clipmap, bool p_keep);

	RenderingDevice *rd_ = nullptr;
	bool failed_ = false;
	int levels_ = 0;
	RID clear_shader_, mark_shader_, allocate_shader_, mips_shader_, project_shader_, hzb_shader_, receivers_shader_;
	RID clear_pipe_, mark_pipe_, allocate_pipe_, mips_pipe_, project_pipe_, hzb_pipe_, receivers_pipe_;
	// the receiver mask pyramid (regolith_talus_common.glsli's Receivers)
	RID receivers_;
	RID page_table_, page_mips_, views_, globals_;
	// the physical pages' two layers: what doesn't move (kept), and what moves (drawn every frame)
	RID pool_, dynamic_;
	// last frame's: page table, levels, and HZB (two, the one written this
	// frame and the one the cull reads), with a view per mip of each
	RID previous_page_table_, previous_views_, nearest_;
	RID hzb_[2];
	std::vector<RID> hzb_mips_[2];
	int hzb_written_ = 0; // the HZB this frame writes; the other is last frame's
	// this frame's and last frame's sun and camera (absolute light space):
	// last frame's depth culls this frame's under the same sun
	Basis world_to_light_, previous_world_to_light_;
	Vector3 camera_light_, previous_camera_light_;
	Vector3 held_sun_; // toward the sun, unit; zero before the first frame
	bool has_previous_ = false;
	// the page cache: per physical page its state (regolith_talus_common.glsli's
	// PhysicalPages); each level's absolute centre this frame and last; the frame's number
	RID physical_;
	std::vector<Vector3> snapped_, previous_snapped_;
	uint32_t frame_ = 0;
	bool keep_pages_ = false; // last frame's pages may be kept
};

} // namespace godot
