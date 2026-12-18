// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/climate_presets.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace regolith {

namespace {

constexpr double DEG = std::numbers::pi / 180.0;
constexpr double SOLAR_CONSTANT_W_M2 = 1361.0; // at 1 AU
constexpr double SIDEREAL_YEAR_S = 365.25636 * 86400.0; // of an orbit of 1 AU
constexpr int ORBIT_SAMPLES = 1440; // perihelion looked for at this many points of a year

// Warm, wet, Earth-like air on the rebound from a frozen age: vapour
// everywhere but the cold, rain in events (fronts, afternoon towers).
ClimateConfig wet_world() {
	ClimateConfig c;
	c.datum_pressure = 80000.0;
	c.r_gas = 287.05;
	c.gamma = 1.4;
	c.scale_height = 8200.0;
	c.mean_air_k = 290.0;
	c.lapse = { 0.0065, 0.0065, 11000.0, 200.0 };
	ClimateModel &m = c.model;
	// no dust, no CO2 caps, a little frost by the poles
	m.storm_sites.clear();
	m.dust_tau_default = 0.0;
	m.dust_tau_floor = 0.0;
	m.plume_tau = 0.0;
	m.dust_warming_k = 0.0;
	m.cap_north.clear();
	m.cap_south.clear();
	m.perennial_frost_lat_deg = 75.0;
	m.frost_fringe_kg_m2 = 0.0;
	m.pressure_annual = 0.01;
	m.pressure_semiannual = 0.0;
	// winds: trades, westerlies at 45 deg
	m.trade_ms = 7.0;
	m.trade_width_deg = 20.0;
	m.jet_ms = 12.0;
	m.jet_winter_ms = 8.0;
	m.jet_lat_deg = 45.0;
	m.jet_width_deg = 12.0;
	m.hadley_ms = 2.0;
	m.tide_east_ms = 1.0;
	m.tide_north_ms = 0.5;
	m.slope_night_ms = 4.0;
	m.slope_day_ms = 3.0;
	m.gust_ms = 5.0;
	// temperatures: a thick, humid greenhouse that damps the day
	m.albedo_min = 0.08;
	m.albedo_range = 0.25;
	m.absorbed = 0.9;
	m.emissivity = 0.95;
	m.greenhouse_k = 35.0;
	m.mean_ground_min_k = 200.0;
	m.mean_ground_max_k = 320.0;
	m.ground_min_k = 190.0;
	m.ground_max_k = 340.0;
	m.air_min_k = 190.0;
	m.air_max_k = 330.0;
	m.diurnal_k = 12.0;
	m.air_below_ground_k = 2.0;
	// vapour (pr-um, so 1000 per kg/m2): wet tropics, drier toward the poles
	m.vapour_column_pr_um = { { { 6000, 22000, 45000, 55000, 45000, 22000, 6000 },
		{ 3000, 15000, 40000, 55000, 50000, 28000, 9000 }, { 6000, 22000, 45000, 55000, 45000, 22000, 6000 },
		{ 9000, 28000, 50000, 55000, 40000, 15000, 3000 } } };
	m.wet_column_kg_m2 = 35.0;
	// clouds: no Mars kinds; broken cumulus, cirrus, morning fog, the wet kinds
	m.belt_tau = 0.0;
	m.peaks.clear();
	m.hood_tau = 0.0;
	m.basins.clear();
	m.cloud_patch_m = 600e3;
	m.cloud_drift_ms = 12.0;
	m.patch_tau = 1.2;
	m.patch_levels = { 0, 0.6, 0.4, 0, 0, 0, 0, 0 };
	m.high_tau = 0.4;
	m.high_levels = { 0, 0, 0, 0, 0.5, 0.5, 0, 0 };
	m.fog_tau = 2.0;
	m.fog_top_m = 0.0;
	m.fog_full_m = -1500.0;
	m.ice_per_tau = 0.02;
	// cloud bases off the ground: the lowest level (0-2 km) reaches down to
	// it, so only the morning fog lives there
	m.cyclone_levels = { 0, 0.3, 0.3, 0.25, 0.15, 0, 0, 0 };
	m.convection_levels = { 0, 0.25, 0.3, 0.25, 0.2, 0, 0, 0 };
	m.deck_levels = { 0, 1.0, 0, 0, 0, 0, 0, 0 };
	m.cyclones_per_sol = 5;
	m.cyclone_tau = 30.0;
	m.cyclone_radius_m = 1000e3;
	m.cyclone_life_sols = 5.0;
	m.cyclone_drift_ms = 12.0;
	m.cyclone_swirl_ms = 18.0;
	m.convection_tau = 40.0;
	m.convection_min_air_k = 288.0;
	m.convection_cell_m = 50e3;
	m.deck_tau = 6.0;
	m.deck_top_m = -500.0;
	m.deck_full_m = -2500.0;
	m.rain_tau = 4.0;
	m.rain_mm_h_per_tau = 0.7;
	m.lightning_tau = 20.0;
	m.lightning_per_tau = 0.05;
	return c;
}

} // namespace

bool climate_preset(const std::string &p_name, ClimateConfig &r_config) {
	if (p_name == "Mars") {
		r_config = ClimateConfig();
		return true;
	}
	if (p_name == "Wet") {
		r_config = wet_world();
		return true;
	}
	return false;
}

void fit_climate_to_body(ClimateConfig &r_config, double p_radius_m, double p_gm) {
	const OrbitElements &o = r_config.orbit;
	const Rotation &rot = r_config.rotation;
	r_config.radius = p_radius_m;
	r_config.gravity = p_gm / (p_radius_m * p_radius_m);
	// the mean solar day: the spin less the year's turn round the sun
	const double year_s = SIDEREAL_YEAR_S * std::pow(o.a[0], 1.5);
	const double spin_per_s = rot.w[1] / 360.0 / 86400.0; // turns per second
	if (spin_per_s > 1.0 / year_s) {
		r_config.sol_s = 1.0 / (spin_per_s - 1.0 / year_s);
	}
	// the tilt: the pole against the orbit's normal
	const DVec3 normal = normalize(cross(heliocentric(o, 0.0), heliocentric(o, year_s / ORBIT_SAMPLES)));
	const DVec3 pole = body_to_inertial(rot, 0.0, DVec3(0.0, 0.0, 1.0));
	r_config.obliquity_deg = std::acos(std::clamp(dot(pole, normal), -1.0, 1.0)) / DEG;
	r_config.eccentricity = o.e[0];
	// perihelion: the nearest point of a year
	double nearest = 1e300, at = 0.0;
	for (int i = 0; i < ORBIT_SAMPLES; ++i) {
		const double t = year_s * i / ORBIT_SAMPLES;
		const double r = length(heliocentric(o, t));
		if (r < nearest) {
			nearest = r;
			at = t;
		}
	}
	r_config.perihelion_ls = solar_longitude(o, rot, at);
	r_config.solar_flux = SOLAR_CONSTANT_W_M2 / (o.a[0] * o.a[0]);
}

} // namespace regolith
