// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <cstdio>

#include "regolith/ground_wetness.hpp"
#include "test.hpp"

using namespace regolith;

namespace {
constexpr double STEP_S = 60.0;
constexpr float HEAVY_RAIN_MM_H = 10.0f;
}

// Heavy rain soaks the ground within the quarter hour; dry hours later it
// is mostly dry again; ground it never rained on stays dry.
TEST_CASE(rain_soaks_the_ground_and_it_dries_after) {
	GroundWetness w;
	const std::vector<float> raining = { HEAVY_RAIN_MM_H, 0.0f }, dry = { 0.0f, 0.0f };
	w.step(dry, STEP_S);
	for (int i = 0; i < 15; ++i) {
		w.step(raining, STEP_S);
	}
	const float soaked = w.wet()[0];
	for (int i = 0; i < 4 * 60; ++i) {
		w.step(dry, STEP_S);
	}
	const float later = w.wet()[0];
	std::printf("  after 15 min of %.0f mm/h: %.2f; 4 h dry later: %.2f; never rained on: %.2f\n", HEAVY_RAIN_MM_H, soaked,
			later, w.wet()[1]);
	CHECK(soaked == 1.0f);
	CHECK(later < 0.2f);
	CHECK(w.wet()[1] == 0.0f);
}

// A jump far in time starts over: wet where it rains now, dry elsewhere.
TEST_CASE(a_jump_in_time_starts_the_wetness_over) {
	GroundWetness w;
	w.step({ 0.0f, 0.0f }, STEP_S);
	w.step({ HEAVY_RAIN_MM_H, 0.0f }, 1e9);
	CHECK(w.wet()[0] == 1.0f && w.wet()[1] == 0.0f);
	w.step({ 0.0f, 0.0f }, -STEP_S);
	CHECK(w.wet()[0] == 0.0f);
}
