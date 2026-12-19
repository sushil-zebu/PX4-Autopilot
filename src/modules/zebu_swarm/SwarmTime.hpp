#pragma once

#include <cstdint>

namespace zebu
{
constexpr uint64_t PeerTimeout = 1000000; // Local receive age in microseconds.

inline bool fresh(uint64_t stamp, uint64_t now, uint64_t limit)
{
	return stamp != 0 && stamp <= now && now - stamp <= limit;
}
}
