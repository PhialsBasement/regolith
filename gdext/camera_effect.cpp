// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "camera_effect.hpp"

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/compositor.hpp>
#include <godot_cpp/core/object.hpp>

namespace godot {

void CameraEffect::attach(Camera3D *p_cam, const Ref<CompositorEffect> &p_effect, const StringName &p_before) {
	if (p_cam->get_instance_id() == camera_id_) {
		return;
	}
	detach(p_effect);
	Ref<Compositor> c = p_cam->get_compositor();
	if (c.is_null()) {
		c.instantiate();
		p_cam->set_compositor(c);
	}
	TypedArray<Ref<CompositorEffect>> fx = c->get_compositor_effects();
	int64_t at = 0;
	while (at < fx.size() && (p_before.is_empty() || !Object::cast_to<Object>(fx[at]) || !Object::cast_to<Object>(fx[at])->is_class(p_before))) {
		++at;
	}
	fx.insert(at, p_effect);
	c->set_compositor_effects(fx);
	camera_id_ = p_cam->get_instance_id();
}

void CameraEffect::detach(const Ref<CompositorEffect> &p_effect) {
	Camera3D *cam = Object::cast_to<Camera3D>(ObjectDB::get_instance(camera_id_));
	camera_id_ = 0;
	if (!cam || p_effect.is_null()) {
		return;
	}
	Ref<Compositor> c = cam->get_compositor();
	if (c.is_valid()) {
		TypedArray<Ref<CompositorEffect>> fx = c->get_compositor_effects();
		fx.erase(p_effect);
		c->set_compositor_effects(fx);
	}
}

} // namespace godot
