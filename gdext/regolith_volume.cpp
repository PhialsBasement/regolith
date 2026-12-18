// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith_volume.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include "convert.hpp"
#include "regolith/cube.hpp"
#include "surface_domains.hpp"

using namespace godot;
using regolith::ChunkCoord;
using regolith::DVec3;

namespace {

// The terrain's mask is a cube of this many chunks a side round the
// camera (16 m each: 512 m either way), moved when the camera is this
// many chunks from its middle.
constexpr int64_t MASK_CHUNKS = 64;
constexpr int64_t MASK_RECENTRE_CHUNKS = 16;
// a drawn chunk in the mask (R8: reads back as 1.0)
constexpr uint8_t MASK_EDITED = 255;
// chunks meshed per frame, nearest first
constexpr int BUILDS_PER_FRAME = 4;
// the step that finds a face's grid direction (linear face units)
constexpr double FACE_STEP = 1e-6;

int64_t chebyshev(const ChunkCoord &p_a, const ChunkCoord &p_b) {
	return std::max({ std::llabs(p_a.x - p_b.x), std::llabs(p_a.y - p_b.y), std::llabs(p_a.z - p_b.z) });
}

DVec3 to_dvec(const regolith::IVec3 &p_v) {
	return DVec3(double(p_v.x), double(p_v.y), double(p_v.z));
}

// A direction's linear face parameters on p_face, which may lie past
// that face's edge: the chunk's texture coordinates run on unbroken.
void face_params(int p_face, const DVec3 &p_dir, double &r_s, double &r_t) {
	const regolith::FaceAxes &a = regolith::face_axes(p_face);
	const double w = regolith::dot(to_dvec(a.f), p_dir);
	r_s = regolith::unwarp(regolith::dot(to_dvec(a.u), p_dir) / w);
	r_t = regolith::unwarp(regolith::dot(to_dvec(a.v), p_dir) / w);
}

// Along the ground at p_up, the direction its face grid's s (p_axis 0)
// or t (1) grows.
DVec3 grid_axis(const regolith::FaceCoord &p_fc, const DVec3 &p_up, int p_axis) {
	regolith::FaceCoord a = p_fc, b = p_fc;
	(p_axis == 0 ? a.s : a.t) -= FACE_STEP;
	(p_axis == 0 ? b.s : b.t) += FACE_STEP;
	const DVec3 d = regolith::face_dir(b) - regolith::face_dir(a);
	return regolith::normalize(d - p_up * regolith::dot(d, p_up));
}

Vector4 v4(const DVec3 &p_v) {
	return Vector4(real_t(p_v.x), real_t(p_v.y), real_t(p_v.z), 0.0f);
}

} // namespace

RegolithVolume::RegolithVolume(double p_margin_m, Ground p_ground) :
		edits_(p_margin_m), ground_(std::move(p_ground)) {}

RegolithVolume::~RegolithVolume() {
	free_render();
}

bool RegolithVolume::add(const regolith::VolumeEdit &p_edit, regolith::VolumeChange &r_change) {
	if (!edits_.add(p_edit, r_change)) {
		return false;
	}
	for (const ChunkCoord &c : r_change.remeshed) {
		forget(c.key());
	}
	return true;
}

void RegolithVolume::clear() {
	edits_.clear();
	while (!drawn_.empty()) {
		forget(drawn_.begin()->first);
	}
}

void RegolithVolume::set_shader(const Ref<Shader> &p_shader) {
	RenderingServer *rs = RenderingServer::get_singleton();
	shader_ = p_shader;
	if (!material_.is_valid()) {
		material_ = rs->material_create();
	}
	rs->material_set_shader(material_, shader_.is_valid() ? shader_->get_rid() : RID());
}

void RegolithVolume::set_param(const StringName &p_name, const Variant &p_value) {
	if (material_.is_valid()) {
		RenderingServer::get_singleton()->material_set_param(material_, p_name, p_value);
	}
}

void RegolithVolume::forget(uint64_t p_key) {
	const auto it = drawn_.find(p_key);
	if (it == drawn_.end()) {
		return;
	}
	RenderingServer *rs = RenderingServer::get_singleton();
	if (it->second.instance.is_valid()) {
		rs->free_rid(it->second.instance);
	}
	if (it->second.mesh.is_valid()) {
		rs->free_rid(it->second.mesh);
	}
	drawn_.erase(it);
	mask_dirty_ = true;
}

void RegolithVolume::free_render() {
	while (!drawn_.empty()) {
		forget(drawn_.begin()->first);
	}
	RenderingServer *rs = RenderingServer::get_singleton();
	if (!rs) {
		return;
	}
	if (mask_material_.is_valid()) {
		rs->material_set_param(mask_material_, "volume_chunks", 0);
		mask_material_ = RID();
	}
	if (mask_.is_valid()) {
		rs->free_rid(mask_);
		mask_ = RID();
	}
	if (material_.is_valid()) {
		rs->free_rid(material_);
		material_ = RID();
	}
	mask_set_ = false;
	mask_dirty_ = true;
}

// A chunk's mesh, with what the body's surface reads per vertex: face
// metres from the chunk's centre (UV), the open sky and the height over
// the centre's (UV2), the geology (COLOR).
void RegolithVolume::build(const ChunkCoord &p_chunk, RID p_scenario) {
	Drawn d;
	d.coord = p_chunk;
	const regolith::ChunkMesh m = edits_.mesh(p_chunk, ground_.surface);
	if (m.indices.empty() || !material_.is_valid()) {
		drawn_[p_chunk.key()] = d;
		mask_dirty_ = true;
		return;
	}
	const DVec3 centre = m.origin + DVec3(1, 1, 1) * (regolith::CHUNK_M * 0.5);
	const double r_centre = regolith::length(centre);
	const DVec3 up = centre / r_centre;
	const regolith::FaceCoord fc = regolith::dir_to_face(up);
	const double edge = std::numbers::pi / 2.0 * ground_.r_ref;
	const size_t n = m.vertices.size();
	PackedVector3Array vertices, normals;
	PackedVector2Array uv, uv2;
	PackedColorArray colours;
	vertices.resize(int64_t(n));
	normals.resize(int64_t(n));
	uv.resize(int64_t(n));
	uv2.resize(int64_t(n));
	colours.resize(int64_t(n));
	for (size_t i = 0; i < n; ++i) {
		const regolith::FVec3 &v = m.vertices[i];
		const DVec3 p = m.origin + DVec3(v.x, v.y, v.z);
		const double r = regolith::length(p);
		double s, t;
		face_params(fc.face, p / r, s, t);
		uint8_t g[4] = { 0, 0, 0, 0 };
		if (ground_.synth) {
			ground_.synth->geology_at(p / r, g);
		}
		vertices.set(int64_t(i), Vector3(v.x, v.y, v.z));
		normals.set(int64_t(i), Vector3(m.normals[i].x, m.normals[i].y, m.normals[i].z));
		uv.set(int64_t(i), Vector2(real_t((s - fc.s) * 0.5 * edge), real_t((t - fc.t) * 0.5 * edge)));
		uv2.set(int64_t(i), Vector2(m.sky[i], real_t(r - r_centre)));
		colours.set(int64_t(i), Color(g[0] / 255.0f, g[1] / 255.0f, g[2] / 255.0f, g[3] / 255.0f));
	}
	// Godot's front faces wind clockwise
	PackedInt32Array indices;
	indices.resize(int64_t(m.indices.size()));
	for (size_t k = 0; k + 2 < m.indices.size(); k += 3) {
		indices.set(int64_t(k), int32_t(m.indices[k]));
		indices.set(int64_t(k + 1), int32_t(m.indices[k + 2]));
		indices.set(int64_t(k + 2), int32_t(m.indices[k + 1]));
	}
	Array arrays;
	arrays.resize(RenderingServer::ARRAY_MAX);
	arrays[RenderingServer::ARRAY_VERTEX] = vertices;
	arrays[RenderingServer::ARRAY_NORMAL] = normals;
	arrays[RenderingServer::ARRAY_TEX_UV] = uv;
	arrays[RenderingServer::ARRAY_TEX_UV2] = uv2;
	arrays[RenderingServer::ARRAY_COLOR] = colours;
	arrays[RenderingServer::ARRAY_INDEX] = indices;
	RenderingServer *rs = RenderingServer::get_singleton();
	d.mesh = rs->mesh_create();
	rs->mesh_add_surface_from_arrays(d.mesh, RenderingServer::PRIMITIVE_TRIANGLES, arrays);
	rs->mesh_surface_set_material(d.mesh, 0, material_);
	d.instance = rs->instance_create2(d.mesh, p_scenario);
	// a ceiling faces down into the room: from the sun it is a back face,
	// and must still cast the room's shadow
	rs->instance_geometry_set_cast_shadows_setting(d.instance, RenderingServer::SHADOW_CASTING_SETTING_DOUBLE_SIDED);
	rs->instance_geometry_set_shader_parameter(d.instance, "u_center", Vector4(0.0f, 0.0f, 0.0f, real_t(r_centre)));
	// golden-ratio steps: neighbouring chunks far apart in hue
	const double tint = std::fmod(double(p_chunk.x * 7 + p_chunk.y * 13 + p_chunk.z * 29) * 0.618033988749895, 1.0);
	rs->instance_geometry_set_shader_parameter(d.instance, "u_debug",
			Vector4(real_t(tint < 0.0 ? tint + 1.0 : tint), 0.0f, real_t(r_centre - ground_.r_ref), 0.0f));
	rs->instance_geometry_set_shader_parameter(d.instance, "u_up", v4(up));
	rs->instance_geometry_set_shader_parameter(d.instance, "u_axis_x", v4(grid_axis(fc, up, 0)));
	rs->instance_geometry_set_shader_parameter(d.instance, "u_axis_y", v4(grid_axis(fc, up, 1)));
	push_surface_domains(d.instance, ground_.r_ref, fc.s, fc.t, r_centre - ground_.r_ref);
	drawn_[p_chunk.key()] = d;
	mask_dirty_ = true;
}

void RegolithVolume::place(Drawn &r_drawn, const regolith::RenderFrame &p_push, const Transform3D &p_push_xform) const {
	if (!r_drawn.instance.is_valid()) {
		return;
	}
	Transform3D chunk;
	chunk.basis.set_column(0, regolith::to_v(p_push.to_local_vec(DVec3(1, 0, 0))));
	chunk.basis.set_column(1, regolith::to_v(p_push.to_local_vec(DVec3(0, 1, 0))));
	chunk.basis.set_column(2, regolith::to_v(p_push.to_local_vec(DVec3(0, 0, 1))));
	chunk.origin = regolith::to_v(p_push.to_local_point(r_drawn.coord.origin()));
	RenderingServer::get_singleton()->instance_set_transform(r_drawn.instance, p_push_xform * chunk);
}

void RegolithVolume::recentre_mask(const ChunkCoord &p_camera) {
	const ChunkCoord middle{ mask_origin_.x + MASK_CHUNKS / 2, mask_origin_.y + MASK_CHUNKS / 2, mask_origin_.z + MASK_CHUNKS / 2 };
	if (mask_set_ && chebyshev(middle, p_camera) <= MASK_RECENTRE_CHUNKS) {
		return;
	}
	mask_origin_ = { p_camera.x - MASK_CHUNKS / 2, p_camera.y - MASK_CHUNKS / 2, p_camera.z - MASK_CHUNKS / 2 };
	mask_set_ = true;
	mask_dirty_ = true;
}

void RegolithVolume::upload_mask() {
	const int side = int(MASK_CHUNKS);
	std::vector<PackedByteArray> slices(static_cast<size_t>(side));
	for (PackedByteArray &s : slices) {
		s.resize(int64_t(side) * side);
		s.fill(0);
	}
	for (const auto &entry : drawn_) {
		const ChunkCoord &c = entry.second.coord;
		const int64_t x = c.x - mask_origin_.x, y = c.y - mask_origin_.y, z = c.z - mask_origin_.z;
		if (x < 0 || y < 0 || z < 0 || x >= side || y >= side || z >= side) {
			continue;
		}
		slices[size_t(z)].set(y * side + x, MASK_EDITED);
	}
	TypedArray<Image> images;
	for (const PackedByteArray &s : slices) {
		images.push_back(Image::create_from_data(side, side, false, Image::FORMAT_R8, s));
	}
	RenderingServer *rs = RenderingServer::get_singleton();
	if (!mask_.is_valid()) {
		mask_ = rs->texture_3d_create(Image::FORMAT_R8, side, side, side, false, images);
	} else {
		rs->texture_3d_update(mask_, images);
	}
	mask_dirty_ = false;
}

void RegolithVolume::draw(RID p_scenario, const regolith::RenderFrame &p_push, const Transform3D &p_push_xform,
		const DVec3 &p_cam_body, RID p_terrain_material) {
	RenderingServer *rs = RenderingServer::get_singleton();
	mask_material_ = p_terrain_material;
	if (edits_.edited_chunks().empty() && drawn_.empty()) {
		rs->material_set_param(p_terrain_material, "volume_chunks", 0);
		return;
	}
	const ChunkCoord camera = ChunkCoord::of(p_cam_body);
	recentre_mask(camera);
	const ChunkCoord middle{ mask_origin_.x + MASK_CHUNKS / 2, mask_origin_.y + MASK_CHUNKS / 2, mask_origin_.z + MASK_CHUNKS / 2 };
	auto in_mask = [&](const ChunkCoord &p_c) { return chebyshev(p_c, middle) < MASK_CHUNKS / 2; };
	std::vector<uint64_t> gone;
	for (const auto &entry : drawn_) {
		if (!in_mask(entry.second.coord) || !edits_.edited(entry.second.coord)) {
			gone.push_back(entry.first);
		}
	}
	for (uint64_t key : gone) {
		forget(key);
	}
	std::vector<std::pair<int64_t, ChunkCoord>> missing;
	for (uint64_t key : edits_.edited_chunks()) {
		const ChunkCoord c = ChunkCoord::from_key(key);
		if (in_mask(c) && !drawn_.count(key)) {
			missing.push_back({ chebyshev(c, camera), c });
		}
	}
	const size_t builds = std::min(missing.size(), size_t(BUILDS_PER_FRAME));
	std::partial_sort(missing.begin(), missing.begin() + int64_t(builds), missing.end(),
			[](const auto &p_a, const auto &p_b) { return p_a.first < p_b.first; });
	for (size_t i = 0; i < builds; ++i) {
		build(missing[i].second, p_scenario);
	}
	for (auto &entry : drawn_) {
		place(entry.second, p_push, p_push_xform);
	}
	if (mask_dirty_) {
		upload_mask();
	}
	rs->material_set_param(p_terrain_material, "volume_mask", mask_);
	rs->material_set_param(p_terrain_material, "volume_chunks", int(MASK_CHUNKS));
	rs->material_set_param(p_terrain_material, "volume_offset", regolith::to_v(p_push.anchor - mask_origin_.origin()));
}

PackedVector3Array RegolithVolume::collision_faces(const ChunkCoord &p_chunk) {
	const regolith::ChunkMesh m = edits_.mesh(p_chunk, ground_.surface);
	const regolith::RenderFrame frame = regolith::RenderFrame::at(m.origin);
	PackedVector3Array faces;
	faces.resize(int64_t(m.indices.size()));
	for (size_t k = 0; k < m.indices.size(); ++k) {
		const regolith::FVec3 &v = m.vertices[m.indices[k]];
		faces.set(int64_t(k), regolith::to_v(frame.to_local_point(m.origin + DVec3(v.x, v.y, v.z))));
	}
	return faces;
}
