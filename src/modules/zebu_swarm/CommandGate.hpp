#pragma once
#include <cstdint>

// Duplicate/out-of-order suppression, shared across every incoming MAVLink link.
// Half-range comparison supports 65535 -> 0. Not cryptographic replay protection.
class CommandGate
{
public:
	bool accept(uint16_t sequence)
	{
		const uint16_t distance = static_cast<uint16_t>(sequence - _last);
		if (_seen && (distance == 0 || distance >= 32768)) { return false; }
		_seen = true;
		_last = sequence;
		return true;
	}
	static bool fresh(uint64_t stamp, uint64_t now, uint64_t limit)
	{
		return stamp != 0 && stamp <= now && now - stamp <= limit;
	}
private:
	bool _seen{false};
	uint16_t _last{0};
};
