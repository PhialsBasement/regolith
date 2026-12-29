// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>

#include <godot_cpp/classes/compositor_effect.hpp>

namespace godot {

class Camera3D;

// A compositor effect kept on one camera's compositor. The camera is held
// by instance id: it can be freed while the effect is on it.
class CameraEffect {
public:
	// onto p_cam, off any camera it was on: last, or before the first effect
	// of class p_before there
	void attach(Camera3D *p_cam, const Ref<CompositorEffect> &p_effect, const StringName &p_before = StringName());
	void detach(const Ref<CompositorEffect> &p_effect);

private:
	uint64_t camera_id_ = 0;
};

} // namespace godot
