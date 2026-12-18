// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <vector>

namespace regolith {

// How wet the ground is, 0 dry to 1 soaked, per climate cell: rain soaks
// it, it dries over time. Unlike the climate it remembers, so it is for
// looks only: two machines that ran different times may differ.
class GroundWetness {
public:
	static constexpr double SOAKED_MM = 2.0; // this much rain soaks the ground
	static constexpr double DRY_S = 7200.0; // e-folding time of drying

	// p_rain_mm_h: rain per cell (snow excluded); p_dt_s: time since the
	// last step. A step back in time or past many drying times starts over
	// from the rain now.
	void step(const std::vector<float> &p_rain_mm_h, double p_dt_s);
	const std::vector<float> &wet() const { return wet_; }

private:
	std::vector<float> wet_;
};

} // namespace regolith
