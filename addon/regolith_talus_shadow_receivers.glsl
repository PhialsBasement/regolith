#[compute]
#version 450

// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

// One mip of the receiver mask from the one below: each block set where
// any of the 2 x 2 blocks under it is.
// One thread per word of every level.

layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

#include "regolith_talus_common.glsli"

layout(push_constant, std430) uniform Push {
	uvec4 mip; // x: the mip made (from 1)
} p;

// A word's 4 x 4 blocks OR-ed in 2 x 2s: the 2 x 2 bits (row by row) of the
// quarter of its parent it covers.
uint halved(uint p_word) {
	// pairs across: bit x OR bit x + 1, at even x
	uint across = (p_word | (p_word >> 1u)) & 0x5555u;
	// pairs down: row y OR row y + 1, at even y
	uint down = (across | (across >> RECEIVER_WORD_BLOCKS)) & 0x0505u;
	// bits 0, 2, 8, 10 to 0, 1, 2, 3
	return (down & 1u) | ((down >> 1u) & 2u) | ((down >> 6u) & 4u) | ((down >> 7u) & 8u);
}

void main() {
	uint side = RECEIVER_SIDE >> p.mip.x;
	uint i = gl_GlobalInvocationID.x;
	if (i >= uint(shadow.clipmap.y) * side * side) {
		return;
	}
	uint level = i / (side * side);
	uvec2 word = uvec2(i % side, (i % (side * side)) / side);
	// its four children's words, each halved into its quarter (2 blocks a side)
	uint bits = 0u;
	for (uint q = 0u; q < 4u; q++) {
		uvec2 child = 2u * word + uvec2(q & 1u, q >> 1u);
		uint h = halved(receiver_words[receiver_index(level, p.mip.x - 1u, child)]);
		uint shift = (q >> 1u) * 2u * RECEIVER_WORD_BLOCKS + (q & 1u) * 2u;
		bits |= ((h & 3u) | ((h >> 2u) << RECEIVER_WORD_BLOCKS)) << shift;
	}
	receiver_words[receiver_index(level, p.mip.x, word)] = bits;
}
