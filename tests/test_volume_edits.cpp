// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <numbers>
#include <string>

#include "regolith/volume_edits.hpp"
#include "test.hpp"

using namespace regolith;

namespace {

// A Mars-sized body whose ground rolls a few metres: radius (m).
constexpr double BODY_RADIUS_M = 3389500.0;
constexpr double ROLL_M = 3.0;
// chunks count as edited this far round an edit (m), as a game would set
constexpr double MARGIN_M = 4.0;
// a 5 m brush, the largest the game hands out
constexpr double BRUSH_RADIUS_M = 2.5;
const double BRUSH_VOLUME_M3 = 4.0 / 3.0 * std::numbers::pi * BRUSH_RADIUS_M * BRUSH_RADIUS_M * BRUSH_RADIUS_M;

double rolling_ground(const DVec3 &p_dir) {
	return BODY_RADIUS_M + ROLL_M * std::sin(p_dir.x * 20000.0) + ROLL_M * std::cos(p_dir.y * 15000.0);
}

const SurfaceRadius SURFACE = rolling_ground;

// A spot on the ground: the generated surface over a fixed direction.
DVec3 ground_point() {
	const DVec3 dir = normalize(DVec3(0.3, 0.5, 0.8));
	return dir * rolling_ground(dir);
}

DVec3 up_at(const DVec3 &p_point) {
	return normalize(p_point);
}

VolumeEdit dig(const DVec3 &p_centre, double p_radius) {
	VolumeEdit e;
	e.kind = VolumeEditKind::DIG;
	e.centre = p_centre;
	e.radius = p_radius;
	return e;
}

VolumeEdit fill(const DVec3 &p_centre, double p_radius) {
	VolumeEdit e = dig(p_centre, p_radius);
	e.kind = VolumeEditKind::FILL;
	return e;
}

DVec3 body_point(const ChunkMesh &p_mesh, size_t p_vertex) {
	const FVec3 &v = p_mesh.vertices[p_vertex];
	return p_mesh.origin + DVec3(v.x, v.y, v.z);
}

bool same_mesh(const ChunkMesh &p_a, const ChunkMesh &p_b) {
	return p_a.vertices.size() == p_b.vertices.size() && p_a.indices == p_b.indices &&
			std::memcmp(p_a.vertices.data(), p_b.vertices.data(), p_a.vertices.size() * sizeof(FVec3)) == 0;
}

} // namespace

// A brush-sized hole dug well under the ground gives its sphere's volume.
TEST_CASE(digging_a_sphere_removes_its_volume) {
	VolumeEdits v(MARGIN_M);
	const VolumeEdit hole = dig(ground_point() - up_at(ground_point()) * 20.0, BRUSH_RADIUS_M);
	const double removed_m3 = -v.change(hole, SURFACE);
	std::printf("  dug %.2f m3 for a sphere of %.2f m3\n", removed_m3, BRUSH_VOLUME_M3);
	CHECK(std::fabs(removed_m3 - BRUSH_VOLUME_M3) < 0.02 * BRUSH_VOLUME_M3);
}

// Filling up open air above the ground adds the same volume.
TEST_CASE(filling_a_sphere_in_the_air_adds_its_volume) {
	VolumeEdits v(MARGIN_M);
	const VolumeEdit lump = fill(ground_point() + up_at(ground_point()) * 20.0, BRUSH_RADIUS_M);
	const double added_m3 = v.change(lump, SURFACE);
	CHECK(std::fabs(added_m3 - BRUSH_VOLUME_M3) < 0.02 * BRUSH_VOLUME_M3);
}

// Two chunks side by side put their shared border's vertices in the
// same place, so the ground has no crack between them.
TEST_CASE(neighbouring_chunks_meet_without_a_crack) {
	constexpr double SAME_POINT_M = 1e-5; // float vertices a chunk from their origin
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	v.add(dig(ground_point(), BRUSH_RADIUS_M), changed);
	const ChunkCoord a = ChunkCoord::of(ground_point());
	const ChunkCoord b{ a.x + 1, a.y, a.z };
	const ChunkMesh ma = v.mesh(a, SURFACE), mb = v.mesh(b, SURFACE);
	// b's vertices in the cells it shares with a: before b's own box
	int shared = 0, matched = 0;
	for (size_t i = 0; i < mb.vertices.size(); ++i) {
		if (mb.vertices[i].x >= 0.0f) {
			continue;
		}
		++shared;
		for (size_t k = 0; k < ma.vertices.size(); ++k) {
			if (length(body_point(ma, k) - body_point(mb, i)) < SAME_POINT_M) {
				++matched;
				break;
			}
		}
	}
	std::printf("  %d of %d vertices on the border found in the neighbour\n", matched, shared);
	CHECK(shared > 0);
	CHECK(matched == shared);
}

// Triangles face out of the ground: their winding agrees with the normals.
TEST_CASE(triangles_face_out_of_the_ground) {
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	v.add(dig(ground_point(), BRUSH_RADIUS_M), changed);
	const ChunkMesh m = v.mesh(ChunkCoord::of(ground_point()), SURFACE);
	int facing_in = 0;
	for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
		const FVec3 &a = m.vertices[m.indices[t]], &b = m.vertices[m.indices[t + 1]], &c = m.vertices[m.indices[t + 2]];
		const FVec3 face = cross(b - a, c - a);
		const FVec3 n = m.normals[m.indices[t]] + m.normals[m.indices[t + 1]] + m.normals[m.indices[t + 2]];
		facing_in += dot(face, n) < 0.0f ? 1 : 0;
	}
	std::printf("  %zu triangles, %d facing into the ground\n", m.indices.size() / 3, facing_in);
	CHECK(!m.indices.empty());
	CHECK(facing_in == 0);
}

// A hole dug deep in the rock and filled again leaves the ground's
// surface as it was.
TEST_CASE(a_refilled_hole_leaves_the_ground_as_it_was) {
	const DVec3 deep = ground_point() - up_at(ground_point()) * 8.0;
	const ChunkCoord chunk = ChunkCoord::of(ground_point());
	VolumeEdits untouched(MARGIN_M), refilled(MARGIN_M);
	VolumeChange changed;
	refilled.add(dig(deep, BRUSH_RADIUS_M), changed);
	refilled.add(fill(deep, BRUSH_RADIUS_M), changed);
	const ChunkMesh before = untouched.mesh(chunk, SURFACE), after = refilled.mesh(chunk, SURFACE);
	CHECK(!before.vertices.empty());
	CHECK(same_mesh(before, after));
}

// The same edits mesh to the same bytes every time.
TEST_CASE(the_same_edits_mesh_the_same_every_time) {
	VolumeEdits first(MARGIN_M), second(MARGIN_M);
	VolumeChange changed;
	for (VolumeEdits *v : { &first, &second }) {
		v->add(dig(ground_point(), BRUSH_RADIUS_M), changed);
		v->add(fill(ground_point() + DVec3(2.0, 0.0, 0.0), 1.5), changed);
	}
	const ChunkCoord chunk = ChunkCoord::of(ground_point());
	CHECK(same_mesh(first.mesh(chunk, SURFACE), second.mesh(chunk, SURFACE)));
}

// The generated ground gives way only inside the edited chunks, a voxel in.
TEST_CASE(the_ground_is_masked_only_round_edits) {
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	v.add(dig(ground_point(), BRUSH_RADIUS_M), changed);
	const DVec3 far_away = ground_point() + DVec3(500.0, 0.0, 0.0);
	CHECK(v.masked(ground_point()));
	CHECK(!v.masked(far_away));
	CHECK(!changed.added.empty());
}

// Standing in a dug room, the floor is below by the room's radius.
TEST_CASE(clearance_finds_the_floor_of_a_dug_room) {
	constexpr double ROOM_RADIUS_M = 3.0;
	constexpr double FLOOR_TOLERANCE_M = 0.1;
	const DVec3 up = up_at(ground_point());
	const DVec3 room = ground_point() - up * 10.0;
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	v.add(dig(room, ROOM_RADIUS_M), changed);
	const double down_m = v.clearance(room, up, SURFACE);
	const double in_rock_m = v.clearance(room - up * 5.0, up, SURFACE);
	std::printf("  room centre %.3f m over its floor; 5 m down, %.3f m\n", down_m, in_rock_m);
	CHECK(std::fabs(down_m - ROOM_RADIUS_M) < FLOOR_TOLERANCE_M);
	CHECK(in_rock_m < 0.0);
	CHECK(std::isnan(v.clearance(ground_point() + DVec3(500.0, 0.0, 0.0), up, SURFACE)));
}

TEST_CASE(bad_edits_are_refused) {
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	CHECK(!v.add(dig(ground_point(), 0.0), changed));
	CHECK(!v.add(dig(ground_point(), MAX_EDIT_RADIUS_M * 2.0), changed));
	CHECK(!v.add(dig(DVec3(std::nan(""), 0.0, 0.0), 1.0), changed));
	CHECK(!v.add(dig(DVec3(1e12, 0.0, 0.0), 1.0), changed));
	VolumeEdit plane = dig(ground_point(), 1.0);
	plane.kind = VolumeEditKind::PLANE;
	plane.normal = DVec3(0.0, 0.0, 2.0);
	CHECK(!v.add(plane, changed));
	CHECK(v.edits().empty());
}

// A room dug deep in the rock across chunk borders is one closed surface:
// every edge of its triangles is shared by exactly two of them, once each
// way, whichever chunks they came from.
TEST_CASE(a_room_across_chunks_is_closed) {
	constexpr double ROOM_RADIUS_M = 7.0;
	constexpr double ROOM_DEPTH_M = 60.0; // its chunks hold no generated surface
	constexpr double KEY_M = 1e-3; // vertices this close are the same point
	const DVec3 room = ground_point() - up_at(ground_point()) * ROOM_DEPTH_M;
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	v.add(dig(room, ROOM_RADIUS_M), changed);
	auto key = [&](const DVec3 &p_p) {
		return std::to_string(std::llround(p_p.x / KEY_M)) + "," + std::to_string(std::llround(p_p.y / KEY_M)) + "," +
				std::to_string(std::llround(p_p.z / KEY_M));
	};
	std::map<std::pair<std::string, std::string>, int> edges; // directed edge -> count
	size_t triangles = 0;
	for (const ChunkCoord &c : changed.added) {
		const ChunkMesh m = v.mesh(c, SURFACE);
		for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
			++triangles;
			for (int e = 0; e < 3; ++e) {
				const std::string a = key(body_point(m, m.indices[t + e])), b = key(body_point(m, m.indices[t + (e + 1) % 3]));
				edges[{ a, b }]++;
			}
		}
	}
	int open_edges = 0;
	for (const auto &[edge, count] : edges) {
		const auto back = edges.find({ edge.second, edge.first });
		const bool closed = count == 1 && back != edges.end() && back->second == 1;
		open_edges += closed ? 0 : 1;
	}
	std::printf("  %zu triangles over %zu chunks, %d edges not closed\n", triangles, changed.added.size(), open_edges);
	CHECK(triangles > 0);
	CHECK(open_edges == 0);
}

// The sun reaches the floor of an open pit, not a room under the rock,
// nor ground next to neither.
TEST_CASE(rock_between_a_point_and_the_sun_shades_it) {
	constexpr double ROOM_DEPTH_M = 20.0;
	constexpr double PIT_DEPTH_M = 10.0;
	constexpr double ROOM_RADIUS_M = 4.0;
	const DVec3 up = up_at(ground_point());
	const DVec3 side = normalize(cross(up, DVec3(0.0, 0.0, 1.0)));
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	const DVec3 room = ground_point() - up * ROOM_DEPTH_M;
	v.add(dig(room, ROOM_RADIUS_M), changed);
	// a pit beside it, open to the sky: spheres from the ground down
	const DVec3 pit = ground_point() + side * 40.0;
	for (double d = 0.0; d <= PIT_DEPTH_M; d += 2.0) {
		v.add(dig(pit - up * d, ROOM_RADIUS_M), changed);
	}
	const DVec3 room_floor = room - up * (ROOM_RADIUS_M - 0.5);
	const DVec3 pit_floor = pit - up * (PIT_DEPTH_M + ROOM_RADIUS_M - 0.5);
	const DVec3 open_ground = ground_point() + side * 200.0 + up * 0.2;
	CHECK(v.sun_blocked(room_floor, up, SURFACE));
	CHECK(!v.sun_blocked(pit_floor, up, SURFACE));
	CHECK(!v.sun_blocked(open_ground, up, SURFACE));
	// sideways from the pit's floor the sun is behind its wall
	CHECK(v.sun_blocked(pit_floor, side, SURFACE));
}

// A segment falling from the sky stops on the rock over a room dug under
// it, at the ground's surface; one falling into an open pit reaches its floor.
TEST_CASE(a_falling_segment_stops_where_it_first_meets_rock) {
	constexpr double ROOM_DEPTH_M = 20.0;
	constexpr double PIT_DEPTH_M = 10.0;
	constexpr double ROOM_RADIUS_M = 4.0;
	constexpr double SKY_M = 50.0; // where the segments start, over the ground
	constexpr double TOLERANCE_M = 0.6; // the march's step, interpolated
	const DVec3 up = up_at(ground_point());
	const DVec3 side = normalize(cross(up, DVec3(0.0, 0.0, 1.0)));
	VolumeEdits v(MARGIN_M);
	VolumeChange changed;
	const DVec3 room = ground_point() - up * ROOM_DEPTH_M;
	v.add(dig(room, ROOM_RADIUS_M), changed);
	const DVec3 pit = ground_point() + side * 40.0;
	for (double d = 0.0; d <= PIT_DEPTH_M; d += 2.0) {
		v.add(dig(pit - up * d, ROOM_RADIUS_M), changed);
	}
	// over the room: from the sky down to the room's centre
	const DVec3 over_room = room + up * (ROOM_DEPTH_M + SKY_M);
	const double room_share = v.first_solid(over_room, room, SURFACE);
	const double room_hit_m = room_share * (ROOM_DEPTH_M + SKY_M);
	// over the pit: from the sky down to its floor's centre, 1 m short
	const double pit_fall_m = SKY_M + PIT_DEPTH_M + ROOM_RADIUS_M - 1.0;
	const double pit_share = v.first_solid(pit + up * SKY_M, pit + up * SKY_M - up * pit_fall_m, SURFACE);
	std::printf("  over the room: rock met %.2f m down (the ground is %.0f m down); into the pit: %s\n", room_hit_m, SKY_M,
			std::isnan(pit_share) ? "open to its floor" : "blocked");
	CHECK(std::fabs(room_hit_m - SKY_M) < TOLERANCE_M);
	CHECK(std::isnan(pit_share));
}
