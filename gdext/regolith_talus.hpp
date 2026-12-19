// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <memory>
#include <mutex>
#include <vector>

#include <godot_cpp/classes/compositor_effect.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/render_data.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector2i.hpp>

#include "camera_effect.hpp"
#include "regolith/talus.hpp"

namespace godot {

class RenderingDevice;

// Talus drawn after Godot's opaque pass: clusters chosen and culled on the
// GPU, rasterised in compute into a 64-bit visibility image (engine patch
// 0005), then lit once per pixel into Godot's colour and depth.
class RegolithTalusEffect : public CompositorEffect {
	GDCLASS(RegolithTalusEffect, CompositorEffect)

public:
	enum DebugView {
		DEBUG_NONE,
		DEBUG_CLUSTERS,
		DEBUG_TRIANGLES,
	};

	struct Frame {
		std::shared_ptr<const regolith::talus::Mesh> mesh;
		std::vector<Transform3D> instances; // global
		Vector3 sun; // global, toward the sun
		double sun_energy = 0.0;
		Color sun_color, ambient, albedo;
		double error_pixels = 1.0;
		double near = 0.05; // m
		int debug_view = DEBUG_NONE;
	};

	RegolithTalusEffect();
	~RegolithTalusEffect() override;
	void _render_callback(int32_t p_type, RenderData *p_data) override;

	void set_frame(Frame &&p_frame);
	// GPU ms per pass, from the last frame the renderer timed
	Dictionary get_timings();

protected:
	static void _bind_methods() {}

private:
	bool ensure_pipelines();
	void upload_mesh(const std::shared_ptr<const regolith::talus::Mesh> &p_mesh);
	void read_timings();
	void ensure_screen(const Vector2i &p_size);
	RID ensure_framebuffer(RID p_color, RID p_depth);
	void free_screen();
	void free_all();

	std::mutex mutex_;
	Frame frame_;
	Dictionary timings_;

	RenderingDevice *rd_ = nullptr;
	bool failed_ = false;
	RID clear_shader_, pyramid_shader_, cull_shader_, raster_shader_, shade_shader_;
	RID clear_pipe_, pyramid_pipe_, cull_pipe_, raster_pipe_, shade_pipe_;
	int64_t shade_format_ = -1; // the framebuffer format shade_pipe_ was made for
	RID nearest_, params_;
	// the mesh, uploaded once
	std::shared_ptr<const regolith::talus::Mesh> uploaded_;
	RID positions_, normals_, cluster_vertices_, triangles_, clusters_;
	uint32_t cluster_count_ = 0;
	RID instances_, visible_;
	uint32_t instance_capacity_ = 0;
	// sized to the screen
	Vector2i screen_;
	RID vis_image_, pyramid_;
	std::vector<RID> pyramid_mips_;
	std::vector<Vector2i> pyramid_sizes_;
	RID framebuffer_, fb_color_, fb_depth_;
};

// The node: a Talus mesh (.rgt) drawn at each of its instances, lit by a
// DirectionalLight3D and a flat ambient.
class RegolithTalus : public Node3D {
	GDCLASS(RegolithTalus, Node3D)

public:
	void _process(double p_delta) override;
	void _enter_tree() override;
	void _exit_tree() override;

	void set_mesh_path(const String &p_path);
	String get_mesh_path() const { return mesh_path_; }
	// transforms relative to this node
	void set_instances(const Array &p_transforms);
	int get_instance_count() const { return int(instances_.size()); }
	void set_sun_path(const NodePath &p_v) { sun_path_ = p_v; }
	NodePath get_sun_path() const { return sun_path_; }
	void set_albedo(const Color &p_v) { albedo_ = p_v; }
	Color get_albedo() const { return albedo_; }
	void set_ambient(const Color &p_v) { ambient_ = p_v; }
	Color get_ambient() const { return ambient_; }
	// the screen error (px) a cluster may show before finer ones replace it
	void set_error_pixels(double p_v);
	double get_error_pixels() const { return error_pixels_; }
	void set_debug_view(int p_v);
	int get_debug_view() const { return debug_view_; }
	// GPU time of each pass, from the frame the renderer last timed (ms)
	Dictionary get_timings() const;
	// clusters and triangles of the loaded mesh, and its levels
	Dictionary get_mesh_stats() const;

protected:
	static void _bind_methods();

private:
	String mesh_path_;
	std::shared_ptr<const regolith::talus::Mesh> mesh_;
	std::vector<Transform3D> instances_;
	NodePath sun_path_;
	Color albedo_ = Color(0.3, 0.25, 0.2);
	Color ambient_ = Color(0.1, 0.1, 0.12);
	double error_pixels_ = 1.0;
	int debug_view_ = RegolithTalusEffect::DEBUG_NONE;
	Ref<RegolithTalusEffect> effect_;
	CameraEffect camera_;
};

} // namespace godot
