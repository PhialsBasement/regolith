// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <cstdint>
#include <future>
#include <mutex>
#include <unordered_map>

namespace regolith {

// Makes a key's value once however many threads ask for it at the same
// time: the first one makes it, the others wait for its result. Workers
// streaming one spot all need the same parents; without this each makes
// them again. Keeps nothing once made: callers cache the result.
template <typename Value>
class MakeOnce {
public:
	// p_make() on this thread, or the value another thread is making now.
	// p_make must not ask for p_key again (waiting on itself).
	template <typename Make>
	Value get(uint64_t p_key, Make &&p_make) {
		std::promise<Value> promise;
		std::shared_future<Value> made_elsewhere;
		{
			std::lock_guard<std::mutex> guard(mutex_);
			auto it = making_.find(p_key);
			if (it != making_.end()) {
				made_elsewhere = it->second;
			} else {
				making_.emplace(p_key, promise.get_future().share());
			}
		}
		if (made_elsewhere.valid()) {
			return made_elsewhere.get();
		}
		Value value = p_make();
		promise.set_value(value);
		std::lock_guard<std::mutex> guard(mutex_);
		making_.erase(p_key);
		return value;
	}

private:
	std::mutex mutex_;
	std::unordered_map<uint64_t, std::shared_future<Value>> making_;
};

} // namespace regolith
