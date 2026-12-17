// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

namespace regolith {

// p_row(j) for every row j in [p_first, p_last], spread over every core;
// returns when all are done. A tile's levels are made one after another
// (each from its parent), so one tile's rows are where the cores help.
// Rows must write only their own samples: the result is then the same
// bits however the rows were shared out.
template <typename Row>
void parallel_rows(int p_first, int p_last, const Row &p_row) {
	const int rows = p_last - p_first + 1;
	if (rows <= 0) {
		return;
	}
	const int threads = std::clamp(int(std::thread::hardware_concurrency()), 1, rows);
	std::atomic<int> next{ p_first };
	auto run = [&] {
		for (int j = next.fetch_add(1); j <= p_last; j = next.fetch_add(1)) {
			p_row(j);
		}
	};
	std::vector<std::thread> helpers;
	for (int t = 1; t < threads; ++t) {
		helpers.emplace_back(run);
	}
	run();
	for (std::thread &t : helpers) {
		t.join();
	}
}

} // namespace regolith
