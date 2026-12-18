// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include "regolith/vec.hpp"

namespace regolith {

// A body's pull at p_d from its centre (m, any frame), m/s^2. Outside its
// radius p_radius a point mass, GM/r^2. Inside it only the mass deeper
// than the point pulls; taking the body as uniform that is GM r / R^3,
// falling to nothing at the centre instead of growing without bound, and
// the same as the outside value at the radius.
inline DVec3 body_pull(const DVec3 &p_d, double p_gm, double p_radius) {
	const double r = length(p_d);
	if (r < p_radius) {
		return p_d * (-p_gm / (p_radius * p_radius * p_radius));
	}
	return p_d * (-p_gm / (r * r * r));
}

} // namespace regolith
