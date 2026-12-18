// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <godot_cpp/variant/rid.hpp>

namespace godot {

// A ground surface's precise texture domains (regolith_ground_common's
// u_dom*, u_cliff_*, u_nmod) for a piece drawn round the linear face
// parameters (p_s, p_t), p_rho_c over the reference radius p_r_ref.
void push_surface_domains(RID p_inst, double p_r_ref, double p_s, double p_t, double p_rho_c);

} // namespace godot
