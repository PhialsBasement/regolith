// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <cmath>
#include <cstdio>

#include "regolith/gravity.hpp"
#include "test.hpp"

using namespace regolith;

namespace {

// A Mars-sized body: its GM (m^3/s^2) and radius (m).
constexpr double GM = 4.282837e13;
constexpr double RADIUS_M = 3389500.0;
const double SURFACE_G = GM / (RADIUS_M * RADIUS_M);

double pull_at(double p_r) {
	return length(body_pull(DVec3(p_r, 0.0, 0.0), GM, RADIUS_M));
}

} // namespace

// Digging down: the pull falls off smoothly, nothing at the centre.
TEST_CASE(gravity_below_the_surface_falls_to_nothing_at_the_centre) {
	const double at_centre = pull_at(0.0);
	const double halfway = pull_at(RADIUS_M * 0.5);
	const double just_inside = pull_at(RADIUS_M * (1.0 - 1e-9));
	const double just_outside = pull_at(RADIUS_M * (1.0 + 1e-9));
	std::printf("  surface %.4f m/s2: centre %.4f, halfway down %.4f, either side of the surface %.6f / %.6f\n",
			SURFACE_G, at_centre, halfway, just_inside, just_outside);
	CHECK(at_centre == 0.0);
	CHECK(std::fabs(halfway - SURFACE_G * 0.5) < 1e-12 * SURFACE_G * 1e3);
	CHECK(std::fabs(just_inside - just_outside) < 1e-6 * SURFACE_G);
}

// Above the surface it is the point mass it always was.
TEST_CASE(gravity_above_the_surface_is_a_point_mass) {
	const double r = RADIUS_M * 3.0;
	CHECK(std::fabs(pull_at(r) - GM / (r * r)) < 1e-15 * GM / (r * r) * 1e3);
	const DVec3 towards = body_pull(DVec3(0.0, r, 0.0), GM, RADIUS_M);
	CHECK(towards.y < 0.0 && towards.x == 0.0 && towards.z == 0.0);
}
