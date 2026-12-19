// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/string.hpp>

namespace godot {

// A Talus mesh (.rgt) from a game's own MeshInstance3Ds: p_meshes (in the
// tree) relative to p_origin, one hierarchy per material, each vertex with
// what its material reads (normal, tangent, uv, uv2, colour). The materials
// in p_voxelized may turn to voxels at coarse levels (foliage); a masked
// material's cut-out parts are no surface. Every material must be a saved
// resource: the mesh names it, and Talus draws with it. "" on success,
// else what went wrong.
String bake_talus(const Array &p_meshes, Node3D *p_origin, const String &p_path, const Array &p_voxelized);

} // namespace godot
