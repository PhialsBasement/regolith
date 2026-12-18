// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "regolith/climate_presets.hpp"
#include "test.hpp"

using namespace regolith;

namespace {

// Mars's radius (m) and GM (m^3/s^2)
constexpr double MARS_RADIUS_M = 3389500.0;
constexpr double MARS_GM = 4.282837e13;
// 2025-01-01, seconds since J2000
const double START_S = j2000_seconds_from_unix(1735689600.0);

// The wet preset on an Earth-sized body on Earth's orbit, terrain with
// low ground (seas) and high, sampled every few hours for some sols.
struct WetRun {
	double raining_share = 0.0; // of all cells and samples
	double most_rain_mm_h = 0.0;
	int rain_under_thin_cloud = 0; // raining cells whose low cloud is under the rain threshold
	int snow_in_warm_air = 0;
	int lightning_without_rain = 0;
	double tropics_air_k = 0.0, polar_air_k = 0.0;
};

WetRun run_wet() {
	ClimateConfig c;
	climate_preset("Wet", c);
	c.orbit = EARTH_ORBIT;
	fit_climate_to_body(c, 6371000.0, 3.986e14);
	Climate climate(c);
	const int gw = climate.GW, gh = climate.GH;
	std::vector<float> topo(size_t(gw) * gh);
	for (int j = 0; j < gh; ++j) {
		for (int i = 0; i < gw; ++i) {
			topo[size_t(j) * gw + i] = float(3000.0 * std::sin(i * 0.09) * std::cos(j * 0.11) - 800.0);
		}
	}
	climate.create(topo.data(), nullptr, {});
	WetRun r;
	int samples = 0, raining = 0;
	double tropics = 0.0, polar = 0.0;
	int n_tropics = 0, n_polar = 0;
	for (double hours = 0.0; hours < 24.0 * 20.0; hours += 7.0) {
		climate.update(START_S + hours * 3600.0);
		for (int j = 0; j < gh; ++j) {
			const double lat = 90.0 - (j + 0.5) * 180.0 / gh;
			for (int i = 0; i < gw; ++i) {
				const size_t k = size_t(j) * gw + i;
				++samples;
				const double rain = climate.precip[k];
				if (rain > 0.0) {
					++raining;
					r.most_rain_mm_h = std::max(r.most_rain_mm_h, rain);
					r.rain_under_thin_cloud += climate.tau_low[k] < c.model.rain_tau * 0.5 ? 1 : 0;
					r.snow_in_warm_air += climate.snow[k] > 0.0 && climate.tair[k] > c.model.snow_below_k + 1.0 ? 1 : 0;
				}
				r.lightning_without_rain += climate.lightning[k] > 0.0 && rain <= 0.0 ? 1 : 0;
				if (std::fabs(lat) < 15.0) {
					tropics += climate.tair[k];
					++n_tropics;
				} else if (std::fabs(lat) > 75.0) {
					polar += climate.tair[k];
					++n_polar;
				}
			}
		}
	}
	r.raining_share = double(raining) / samples;
	r.tropics_air_k = tropics / n_tropics;
	r.polar_air_k = polar / n_polar;
	return r;
}

} // namespace

// Fitted to Mars's own orbit, spin and size, the body's numbers are the
// ones the Mars climate always had.
TEST_CASE(a_body_fitted_climate_finds_mars_numbers_for_mars) {
	ClimateConfig fitted;
	fit_climate_to_body(fitted, MARS_RADIUS_M, MARS_GM);
	const ClimateConfig mars;
	std::printf("  sol %.1f s (%.1f), tilt %.3f deg (%.3f), e %.4f (%.4f), perihelion Ls %.2f (%.2f), sun %.1f W/m2 (%.1f), g %.3f (%.3f)\n",
			fitted.sol_s, mars.sol_s, fitted.obliquity_deg, mars.obliquity_deg, fitted.eccentricity, mars.eccentricity,
			fitted.perihelion_ls, mars.perihelion_ls, fitted.solar_flux, mars.solar_flux, fitted.gravity, mars.gravity);
	CHECK(std::fabs(fitted.sol_s - mars.sol_s) < 10.0);
	CHECK(std::fabs(fitted.obliquity_deg - mars.obliquity_deg) < 0.2);
	CHECK(std::fabs(fitted.eccentricity - mars.eccentricity) < 0.001);
	CHECK(std::fabs(fitted.perihelion_ls - mars.perihelion_ls) < 2.0);
	CHECK(std::fabs(fitted.solar_flux - mars.solar_flux) < 0.02 * mars.solar_flux);
	// GM / r^2: the old 3.711 had the spin's pull taken off
	CHECK(std::fabs(fitted.gravity - mars.gravity) < 0.01 * mars.gravity);
}

TEST_CASE(the_mars_preset_is_the_mars_default) {
	ClimateConfig c;
	c.datum_pressure = 1.0;
	CHECK(climate_preset("Mars", c));
	CHECK(c.datum_pressure == ClimateConfig().datum_pressure);
	CHECK(!climate_preset("Nowhere", c));
}

// The wet world rains in events: somewhere at any time, never everywhere,
// only under thick cloud; snow only in freezing air, lightning only in rain;
// warm tropics, cold poles.
TEST_CASE(the_wet_world_rains_in_events_under_thick_cloud) {
	constexpr double SOME_RAIN = 0.01, NOT_EVERYWHERE = 0.7; // shares of cells and samples
	const WetRun r = run_wet();
	std::printf("  raining in %.1f%% of cells and hours, hardest %.1f mm/h; air %.1f K in the tropics, %.1f K by the poles\n",
			r.raining_share * 100.0, r.most_rain_mm_h, r.tropics_air_k, r.polar_air_k);
	std::printf("  rain under thin cloud %d, snow in warm air %d, lightning without rain %d\n", r.rain_under_thin_cloud,
			r.snow_in_warm_air, r.lightning_without_rain);
	CHECK(r.raining_share > SOME_RAIN && r.raining_share < NOT_EVERYWHERE);
	CHECK(r.rain_under_thin_cloud == 0);
	CHECK(r.snow_in_warm_air == 0);
	CHECK(r.lightning_without_rain == 0);
	CHECK(r.tropics_air_k > 285.0 && r.polar_air_k < r.tropics_air_k - 15.0);
}
