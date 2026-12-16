// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include "regolith/tile_layout.hpp"

namespace regolith::test {

// A pack of smooth swells, 3 km high, levels 0 to p_max_level on every
// face, for the tile loader's tests.
void write_swell_pack(const char *p_path, const TileLayout &p_layout, double p_r_ref, int p_max_level, double p_step_m);

} // namespace regolith::test
