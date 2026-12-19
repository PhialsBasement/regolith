// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <vector>

#include "regolith/talus.hpp"

namespace regolith::talus {

// Sets r_mesh's groups and nodes from p_members (each group's cluster
// indices), reordering the clusters so each group's are contiguous.
void build_hierarchy(Mesh &r_mesh, const std::vector<std::vector<uint32_t>> &p_members);

Sphere enclosing(const std::vector<Sphere> &p_spheres);

} // namespace regolith::talus
