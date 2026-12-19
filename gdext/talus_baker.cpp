// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_baker.hpp"

#include <memory>
#include <vector>

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/mesh_instance3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include "regolith/talus.hpp"
#include "talus_materials.hpp"

namespace godot {

namespace {

using regolith::talus::Geometry;

// what is baked: each material met, and its triangles
struct Bake {
	std::vector<Ref<Material>> materials;
	std::vector<Geometry> geometries; // one per material
};

uint32_t material_index(Bake &r_bake, const Ref<Material> &p_material) {
	for (size_t i = 0; i < r_bake.materials.size(); ++i) {
		if (r_bake.materials[i] == p_material) {
			return uint32_t(i);
		}
	}
	r_bake.materials.push_back(p_material);
	r_bake.geometries.emplace_back();
	return uint32_t(r_bake.materials.size() - 1);
}

regolith::talus::VertexAttributes vertex_attributes(const Array &p_arrays, int64_t p_vertex, const Basis &p_basis) {
	const PackedFloat32Array tangents = p_arrays[RenderingServer::ARRAY_TANGENT];
	const PackedColorArray colors = p_arrays[RenderingServer::ARRAY_COLOR];
	const PackedVector2Array uvs = p_arrays[RenderingServer::ARRAY_TEX_UV];
	const PackedVector2Array uv2s = p_arrays[RenderingServer::ARRAY_TEX_UV2];
	regolith::talus::VertexAttributes a;
	if (!tangents.is_empty()) {
		const Vector3 t = p_basis.xform(Vector3(tangents[4 * p_vertex], tangents[4 * p_vertex + 1], tangents[4 * p_vertex + 2])).normalized();
		a.tangent[0] = float(t.x);
		a.tangent[1] = float(t.y);
		a.tangent[2] = float(t.z);
		a.tangent[3] = tangents[4 * p_vertex + 3] < 0.0f ? -1.0f : 1.0f;
	}
	if (!uvs.is_empty()) {
		a.uv[0] = float(uvs[p_vertex].x);
		a.uv[1] = float(uvs[p_vertex].y);
	}
	if (!uv2s.is_empty()) {
		a.uv2[0] = float(uv2s[p_vertex].x);
		a.uv2[1] = float(uv2s[p_vertex].y);
	}
	if (!colors.is_empty()) {
		const Color c = colors[p_vertex];
		a.color[0] = c.r;
		a.color[1] = c.g;
		a.color[2] = c.b;
		a.color[3] = c.a;
	}
	return a;
}

// "" if every array of the surface has one item per vertex (four tangent floats), or none
String check_surface(const Array &p_arrays) {
	const int64_t n = PackedVector3Array(p_arrays[RenderingServer::ARRAY_VERTEX]).size();
	if (n == 0 || PackedVector3Array(p_arrays[RenderingServer::ARRAY_NORMAL]).size() != n) {
		return "a surface without positions and normals";
	}
	const int64_t tangents = PackedFloat32Array(p_arrays[RenderingServer::ARRAY_TANGENT]).size();
	const int64_t colors = PackedColorArray(p_arrays[RenderingServer::ARRAY_COLOR]).size();
	const int64_t uvs = PackedVector2Array(p_arrays[RenderingServer::ARRAY_TEX_UV]).size();
	const int64_t uv2s = PackedVector2Array(p_arrays[RenderingServer::ARRAY_TEX_UV2]).size();
	const bool fits = (tangents == 0 || tangents == 4 * n) && (colors == 0 || colors == n) && (uvs == 0 || uvs == n) && (uv2s == 0 || uv2s == n);
	if (!fits) {
		return "a surface whose arrays differ in length";
	}
	const PackedInt32Array indices = p_arrays[RenderingServer::ARRAY_INDEX];
	if (indices.size() % 3 != 0) {
		return "a surface whose indices aren't triangles";
	}
	for (int64_t i = 0; i < indices.size(); ++i) {
		if (indices[i] < 0 || indices[i] >= n) {
			return "a surface with an index past its vertices";
		}
	}
	return "";
}

// A surface's triangles appended to r_geometry, placed by p_to_origin.
void append_surface(const Array &p_arrays, const Transform3D &p_to_origin, Geometry &r_geometry) {
	const PackedVector3Array positions = p_arrays[RenderingServer::ARRAY_VERTEX];
	const PackedVector3Array normals = p_arrays[RenderingServer::ARRAY_NORMAL];
	const Basis normal_basis = p_to_origin.basis.inverse().transposed();
	const uint32_t base = uint32_t(r_geometry.positions.size() / 3);
	for (int64_t v = 0; v < positions.size(); ++v) {
		const Vector3 p = p_to_origin.xform(positions[v]);
		const Vector3 n = normal_basis.xform(normals[v]).normalized();
		r_geometry.positions.insert(r_geometry.positions.end(), { float(p.x), float(p.y), float(p.z) });
		r_geometry.normals.insert(r_geometry.normals.end(), { float(n.x), float(n.y), float(n.z) });
		r_geometry.attributes.push_back(vertex_attributes(p_arrays, v, p_to_origin.basis));
	}
	PackedInt32Array indices = p_arrays[RenderingServer::ARRAY_INDEX];
	for (int64_t v = 0; indices.is_empty() && v < positions.size(); ++v) {
		indices.push_back(int32_t(v)); // unindexed: each three vertices a triangle
	}
	// Godot's front faces wind clockwise, Talus's (as glTF's) counter-clockwise
	for (int64_t t = 0; t + 2 < indices.size(); t += 3) {
		r_geometry.indices.insert(r_geometry.indices.end(), { base + uint32_t(indices[t]), base + uint32_t(indices[t + 2]), base + uint32_t(indices[t + 1]) });
	}
}

String add_mesh_instance(const MeshInstance3D *p_instance, const Transform3D &p_from_world, Bake &r_bake) {
	Ref<Mesh> mesh = p_instance->get_mesh();
	if (mesh.is_null()) {
		return "";
	}
	const Ref<ArrayMesh> array_mesh = mesh;
	const Transform3D to_origin = p_from_world * p_instance->get_global_transform();
	for (int32_t s = 0; s < mesh->get_surface_count(); ++s) {
		// a PrimitiveMesh is triangles
		if (array_mesh.is_valid() && array_mesh->surface_get_primitive_type(s) != Mesh::PRIMITIVE_TRIANGLES) {
			continue;
		}
		const Ref<Material> material = p_instance->get_active_material(s);
		const String where = String(p_instance->get_name()) + " surface " + itos(s);
		if (material.is_null() || material->get_path().is_empty() || material->get_path().contains("::")) {
			return where + String(" needs a material saved as its own resource");
		}
		const Array arrays = mesh->surface_get_arrays(s);
		const String problem = check_surface(arrays);
		if (!problem.is_empty()) {
			return where + String(": ") + problem;
		}
		append_surface(arrays, to_origin, r_bake.geometries[material_index(r_bake, material)]);
	}
	return "";
}

// Material p_index of the bake as Talus keeps it, and its geometry made ready to build.
regolith::talus::Material prepare_material(Bake &r_bake, uint32_t p_index, const Array &p_voxelized) {
	const Ref<Material> &material = r_bake.materials[p_index];
	Geometry &g = r_bake.geometries[p_index];
	g.material = p_index;
	g.voxelize = p_voxelized.has(material);
	regolith::talus::AlphaMask mask;
	String warning;
	if (talus_materials::alpha_mask(material, mask, warning)) {
		g.mask = std::make_shared<const regolith::talus::AlphaMask>(std::move(mask));
	}
	if (!warning.is_empty()) {
		UtilityFunctions::push_warning("RegolithTalus.bake: ", warning);
	}
	regolith::talus::Material m;
	const Color albedo = talus_materials::average_albedo(material);
	m.albedo[0] = albedo.r;
	m.albedo[1] = albedo.g;
	m.albedo[2] = albedo.b;
	m.double_sided = talus_materials::double_sided(material) ? 1 : 0;
	m.voxelize = g.voxelize ? 1 : 0;
	m.mask_threshold = g.mask ? g.mask->threshold : 0.0f;
	return m;
}

String build_and_save(Bake &r_bake, const Array &p_voxelized, const String &p_path) {
	std::vector<regolith::talus::Mesh> meshes;
	std::vector<regolith::talus::Material> materials;
	std::vector<std::string> names;
	for (uint32_t i = 0; i < r_bake.materials.size(); ++i) {
		materials.push_back(prepare_material(r_bake, i, p_voxelized));
		names.push_back(r_bake.materials[i]->get_path().utf8().get_data());
		std::string error;
		meshes.push_back(regolith::talus::build(r_bake.geometries[i], error));
		if (!error.empty()) {
			return "material " + r_bake.materials[i]->get_path() + ": " + String(error.c_str());
		}
	}
	regolith::talus::Mesh mesh = regolith::talus::combine(std::move(meshes));
	mesh.materials = std::move(materials);
	mesh.material_names = std::move(names);
	std::string error;
	const String global = ProjectSettings::get_singleton()->globalize_path(p_path);
	return regolith::talus::save(mesh, global.utf8().get_data(), error) ? String() : String(error.c_str());
}

} // namespace

String bake_talus(const Array &p_meshes, Node3D *p_origin, const String &p_path, const Array &p_voxelized) {
	if (!p_origin || !p_origin->is_inside_tree()) {
		return "the origin must be a Node3D in the tree";
	}
	const Transform3D from_world = p_origin->get_global_transform().affine_inverse();
	Bake bake;
	for (int64_t i = 0; i < p_meshes.size(); ++i) {
		const MeshInstance3D *instance = Object::cast_to<MeshInstance3D>(p_meshes[i]);
		if (!instance || !instance->is_inside_tree()) {
			return "item " + itos(i) + " is not a MeshInstance3D in the tree";
		}
		const String problem = add_mesh_instance(instance, from_world, bake);
		if (!problem.is_empty()) {
			return problem;
		}
	}
	if (bake.materials.empty()) {
		return "nothing to bake: no triangles";
	}
	return build_and_save(bake, p_voxelized, p_path);
}

} // namespace godot
