// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/ground_wetness.hpp"

#include <algorithm>
#include <cmath>

namespace regolith {

namespace {
constexpr double RESTART_DRY_TIMES = 4.0; // a jump past this many drying times starts over
}

void GroundWetness::step(const std::vector<float> &p_rain_mm_h, double p_dt_s) {
	const bool restart = wet_.size() != p_rain_mm_h.size() || !(p_dt_s >= 0.0) || p_dt_s > RESTART_DRY_TIMES * DRY_S;
	if (restart) {
		wet_.assign(p_rain_mm_h.size(), 0.0f);
		for (size_t k = 0; k < wet_.size(); ++k) {
			wet_[k] = p_rain_mm_h[k] > 0.0f ? 1.0f : 0.0f;
		}
		return;
	}
	const double keep = std::exp(-p_dt_s / DRY_S);
	for (size_t k = 0; k < wet_.size(); ++k) {
		const double soak = double(p_rain_mm_h[k]) * p_dt_s / 3600.0 / SOAKED_MM;
		wet_[k] = float(std::clamp(double(wet_[k]) * keep + soak, 0.0, 1.0));
	}
}

} // namespace regolith
