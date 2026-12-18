// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <string>

#include "regolith/climate.hpp"

namespace regolith {

// A climate in one go, as a body preset fills a body. The body's own
// numbers (radius, day, tilt, orbit) come from fit_climate_to_body.
//   "Mars": thin CO2 air, dust and its storms, CO2 caps, ice clouds (the defaults)
//   "Wet": warm Earth-like air full of water; cyclones, afternoon
//          towers, decks over low ground, rain, snow where freezing,
//          lightning; no dust, no caps
// False for an unknown name, r_config untouched.
bool climate_preset(const std::string &p_name, ClimateConfig &r_config);

// The body's own numbers into r_config, from its orbit and rotation
// (already in r_config), its radius p_radius_m and p_gm: radius, gravity,
// the solar day, axial tilt, eccentricity, the Ls of perihelion and the
// sunlight at its mean distance.
void fit_climate_to_body(ClimateConfig &r_config, double p_radius_m, double p_gm);

} // namespace regolith
