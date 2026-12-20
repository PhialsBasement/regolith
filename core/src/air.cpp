// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "regolith/air.hpp"

#include <algorithm>
#include <cmath>

namespace regolith {

namespace {

// distance along (r, mu) to a sphere of radius p_radius, -1 if
// the ray misses it (outward crossing for the outer shell)
double to_sphere(double p_r, double p_mu, double p_radius, bool p_far) {
	const double disc = p_r * p_r * (p_mu * p_mu - 1.0) + p_radius * p_radius;
	if (disc < 0.0) {
		return -1.0;
	}
	const double s = std::sqrt(disc);
	const double t = p_far ? -p_r * p_mu + s : -p_r * p_mu - s;
	return t;
}

} // namespace

AirModel earth_air(double p_bottom) {
	AirModel a;
	a.bottom = p_bottom;
	a.top = p_bottom + 100000.0;
	a.rayleigh = { 5.802e-6, 13.558e-6, 33.1e-6 };
	a.rayleigh_height = 8000.0;
	a.mie_scattering = { 3.996e-6, 3.996e-6, 3.996e-6 };
	a.mie_absorption = { 4.40e-6, 4.40e-6, 4.40e-6 };
	a.mie_height = 1200.0;
	a.mie_g = { 0.8, 0.8, 0.8 };
	a.ozone = { 0.650e-6, 1.881e-6, 0.085e-6 };
	a.ozone_center = 25000.0;
	a.ozone_width = 15000.0;
	a.ground_albedo = { 0.3, 0.3, 0.3 };
	return a;
}

AirModel mars_air(double p_bottom, double p_dust_tau) {
	AirModel a;
	a.bottom = p_bottom;
	a.top = p_bottom + 100000.0;
	// Earth's air scaled to Mars: 0.83% the number density (610
	// Pa, 210 K), CO2 scattering about 2.4 times as strongly
	a.rayleigh = { 0.115e-6, 0.269e-6, 0.656e-6 };
	a.rayleigh_height = 11100.0;
	// the dust: well mixed, its vertical optical depth the tau
	const double height = 11100.0;
	const double ext = std::max(p_dust_tau, 0.0) / height;
	const RGB albedo = { 0.975, 0.93, 0.80 };
	for (int c = 0; c < 3; ++c) {
		a.mie_scattering[size_t(c)] = ext * albedo[size_t(c)];
		a.mie_absorption[size_t(c)] = ext * (1.0 - albedo[size_t(c)]);
	}
	a.mie_height = height;
	// blue diffracts more narrowly forward: the blue aureole
	a.mie_g = { 0.64, 0.70, 0.78 };
	a.ozone = { 0.0, 0.0, 0.0 };
	a.ground_albedo = { 0.30, 0.20, 0.13 };
	return a;
}

RGB air_transmittance(const AirModel &p_air, double p_r, double p_mu) {
	if (p_r > p_air.top) {
		// from outside the air: the ray reaches it, or misses it and the
		// body entirely; from where it enters, as from inside
		const double enter = to_sphere(p_r, p_mu, p_air.top, false);
		if (enter < 0.0) {
			return { 1.0, 1.0, 1.0 };
		}
		return air_transmittance(p_air, p_air.top, (p_r * p_mu + enter) / p_air.top);
	}
	const double r = std::max(p_r, p_air.bottom);
	const double ground = to_sphere(r, p_mu, p_air.bottom, false);
	if (ground > 0.0) {
		return { 0.0, 0.0, 0.0 };
	}
	const double len = std::max(to_sphere(r, p_mu, p_air.top, true), 0.0);
	// fine enough for a 1.2 km haze layer to integrate to 0.5%
	constexpr int STEPS = 256;
	RGB depth{ 0.0, 0.0, 0.0 };
	const double dt = len / STEPS;
	const double ref = p_air.datum > 0.0 ? p_air.datum : p_air.bottom;
	for (int i = 0; i < STEPS; ++i) {
		const double t = (i + 0.5) * dt;
		const double h = std::sqrt(r * r + t * t + 2.0 * r * p_mu * t) - ref;
		const double dr = std::exp(-h / p_air.rayleigh_height);
		const double dm = std::exp(-h / p_air.mie_height);
		const double dozone = std::max(0.0, 1.0 - std::abs(h - p_air.ozone_center) / p_air.ozone_width);
		for (int c = 0; c < 3; ++c) {
			const size_t k = size_t(c);
			depth[k] += (p_air.rayleigh[k] * dr + (p_air.mie_scattering[k] + p_air.mie_absorption[k]) * dm +
								p_air.ozone[k] * dozone) *
					dt;
		}
	}
	return { std::exp(-depth[0]), std::exp(-depth[1]), std::exp(-depth[2]) };
}

double air_temperature_at_height(const LapseProfile &p_lapse, double p_ground_k, double p_height_m) {
	const double h = std::max(p_height_m, 0.0);
	const double low = std::min(h, p_lapse.turn_m);
	const double high = h - low;
	return std::max(p_ground_k - p_lapse.low_k_per_m * low - p_lapse.high_k_per_m * high, p_lapse.floor_k);
}

namespace {

// Pressure ratio across a layer cooling at p_lapse (K/m) from p_t0 to
// p_t1 (K); isothermal when p_lapse is 0, its thickness p_dh (m).
double layer_ratio(double p_t0, double p_t1, double p_lapse, double p_dh, double p_r_gas, double p_gravity) {
	if (p_lapse == 0.0 || p_t0 == p_t1) {
		return std::exp(-p_gravity * p_dh / (p_r_gas * p_t0));
	}
	return std::pow(p_t1 / p_t0, p_gravity / (p_r_gas * p_lapse));
}

} // namespace

double pressure_at_height(const LapseProfile &p_lapse, double p_ground_pa, double p_height_m, double p_ground_k,
		double p_r_gas, double p_gravity) {
	const double h = std::max(p_height_m, 0.0);
	const double ground_k = std::max(p_ground_k, p_lapse.floor_k);
	// the profile's layers: low lapse, high lapse, then the floor
	const double edges[] = { 0.0, p_lapse.turn_m, INFINITY };
	const double lapses[] = { p_lapse.low_k_per_m, p_lapse.high_k_per_m };
	double p = p_ground_pa;
	for (int k = 0; k < 2 && h > edges[k]; ++k) {
		const double top = std::min(h, edges[k + 1]);
		const double t0 = air_temperature_at_height(p_lapse, ground_k, edges[k]);
		const double t1 = air_temperature_at_height(p_lapse, ground_k, top);
		// where this layer reaches the floor, the rest of it is isothermal
		const double to_floor = lapses[k] > 0.0 ? (t0 - p_lapse.floor_k) / lapses[k] : INFINITY;
		const double cooling = std::min(top - edges[k], to_floor);
		p *= layer_ratio(t0, t0 - lapses[k] * cooling, lapses[k], cooling, p_r_gas, p_gravity);
		p *= layer_ratio(t1, t1, 0.0, top - edges[k] - cooling, p_r_gas, p_gravity);
	}
	return p;
}

double speed_of_sound(double p_temperature_k, double p_r_gas, double p_gamma) {
	return std::sqrt(p_gamma * p_r_gas * p_temperature_k);
}

CloudLight cloud_light(double p_tau) {
	// water cloud droplets' asymmetry parameter: mostly forward scattering
	constexpr double CLOUD_ASYMMETRY = 0.85;
	// a sunlit cloud's albedo, Lambertian
	constexpr double CLOUD_ALBEDO = 0.75;
	const double tau = std::isfinite(p_tau) ? std::max(p_tau, 0.0) : 0.0;
	CloudLight out;
	out.direct = std::exp(-tau);
	const double cover = 1.0 - out.direct;
	const double through = 1.0 / (1.0 + 0.75 * (1.0 - CLOUD_ASYMMETRY) * tau);
	out.sky = cover * std::min(CLOUD_ALBEDO, through);
	return out;
}

} // namespace regolith
