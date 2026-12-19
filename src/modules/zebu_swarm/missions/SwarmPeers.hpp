#pragma once

#include "../SwarmTime.hpp"
#include <lib/geo/geo.h>
#include <matrix/matrix/math.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/zebu_swarm_peer_state.h>

namespace zebu
{
using Peer = zebu_swarm_peer_state_s;
constexpr int MaxFleet = 4;
constexpr float MinSeparation = 5.f;
constexpr float MaxPositionError = 1.f;

struct Roster {
	int first_system;
	int count;
	int self;

	bool valid() const
	{
		return count >= 1 && count <= MaxFleet && first_system >= 1 && first_system + count <= 255
		       && self >= 0 && self < count;
	}
};

class SwarmPeers
{
public:
	void update(const Roster &roster, bool active);
	void print_status() const;
	const Peer &operator[](int slot) const { return _peers[slot]; }
	const Roster &roster() const { return _roster; }

	bool ready(uint64_t now, uint32_t mission_id, uint8_t minimum_phase, bool before_launch) const;
	bool separated(uint64_t now, const MapProjection &projection, const matrix::Vector2f &position,
		       const vehicle_global_position_s &global, const vehicle_local_position_s &local) const;
	static bool participating(const Peer &peer, uint64_t now);

private:
	uORB::Subscription _states{ORB_ID(zebu_swarm_peer_state_rx)};
	Roster _roster{};
	Peer _peers[MaxFleet] {};
	uint8_t _lost_mask{0};
};
}
