// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "surface_domains.hpp"

#include <cmath>
#include <numbers>

#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/string_name.hpp>
#include <godot_cpp/variant/vector4.hpp>

namespace godot {

void push_surface_domains(RID p_inst, double p_r_ref, double p_s, double p_t, double p_rho_c) {
	// the surfaces' layer uv scales times 0.5, as their shaders use them
	static constexpr double SCALES[5] = { 0.5, 0.0225, 0.25, 0.3335, 0.04 };
	static constexpr double NOISE_PERIOD = 20000.0;
	RenderingServer *rs = RenderingServer::get_singleton();
	const double edge = std::numbers::pi / 2.0 * p_r_ref;
	const double fx = (p_s + 1.0) * 0.5 * edge, fy = (p_t + 1.0) * 0.5 * edge;
	auto domain = [](double p_bx, double p_by, double p_scale) {
		const double dx = p_bx * p_scale + 0.5, dy = p_by * p_scale + 0.5;
		const double ax = 0.7 * dx, ay = 0.7 * dy;
		const double px = ax - 0.57735027 * ay, py = 1.15470054 * ay;
		auto wrap = [](double p_v, double p_n) { return p_v - p_n * std::floor(p_v / p_n); };
		return Vector4(float(wrap(dx, 1.0)), float(wrap(dy, 1.0)), float(wrap(px, 256.0)), float(wrap(py, 256.0)));
	};
	static const StringName names[5] = { "u_dom0", "u_dom1", "u_dom2", "u_dom3", "u_dom4" };
	for (int k = 0; k < 5; ++k) {
		rs->instance_geometry_set_shader_parameter(p_inst, names[k], domain(fx, fy, SCALES[k]));
	}
	// cliff, projected on vertical faces: (face metre, -height)
	rs->instance_geometry_set_shader_parameter(p_inst, "u_cliff_u", domain(fx, -p_rho_c, SCALES[1]));
	rs->instance_geometry_set_shader_parameter(p_inst, "u_cliff_v", domain(fy, -p_rho_c, SCALES[1]));
	rs->instance_geometry_set_shader_parameter(p_inst, "u_nmod",
			Vector4(float(std::fmod(fx, NOISE_PERIOD)), float(std::fmod(fy, NOISE_PERIOD)), 0.0f, 0.0f));
}

} // namespace godot
