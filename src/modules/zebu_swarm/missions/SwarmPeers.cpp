#include "SwarmPeers.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>

using matrix::Vector2f;

namespace zebu
{
void SwarmPeers::update(const Roster &roster, bool active)
{
	// Freeze membership from acceptance through recovery, even if parameters change.
	if (!active && (roster.first_system != _roster.first_system || roster.count != _roster.count
			|| roster.self != _roster.self)) {
		_roster = roster;

		for (Peer &peer : _peers) {
			peer = {};
		}

		_lost_mask = 0;
	}

	if (!_roster.valid()) {
		return;
	}

	Peer sample{};

	for (unsigned i = 0; i < Peer::ORB_QUEUE_LENGTH && _states.update(&sample); ++i) {
		const int slot = sample.source_system - _roster.first_system;

		if (slot < 0 || slot >= _roster.count || slot == _roster.self || sample.source_timestamp == 0) {
			continue;
		}

		Peer &previous = _peers[slot];

		// Do not refresh stale state with retransmissions or out-of-order samples.
		const bool reboot = !active && sample.source_timestamp < previous.source_timestamp
				    && sample.timestamp > previous.timestamp + PeerTimeout;

		if (sample.source_timestamp > previous.source_timestamp || reboot) {
			previous = sample;
		}
	}

	const uint64_t now = hrt_absolute_time();

	for (int slot = 0; slot < _roster.count; ++slot) {
		if (slot == _roster.self) {
			continue;
		}

		const bool lost = !fresh(_peers[slot].timestamp, now, PeerTimeout);
		const uint8_t bit = 1u << slot;

		if (lost != ((_lost_mask & bit) != 0)) {
			_lost_mask ^= bit;

			if (active) {
				PX4_WARN("peer SYS %d state %s", _roster.first_system + slot, lost ? "lost" : "restored");
			}
		}
	}
}

bool SwarmPeers::participating(const Peer &peer, uint64_t now)
{
	return fresh(peer.timestamp, now, PeerTimeout) && peer.mission_state != Peer::MISSION_RELEASED
	       && peer.mission_state != Peer::MISSION_ABORTED && peer.mission_state != Peer::MISSION_COMPLETE;
}

bool SwarmPeers::ready(uint64_t now, uint32_t mission_id, uint8_t minimum_phase, bool before_launch) const
{
	for (int slot = 0; slot < _roster.count; ++slot) {
		if (slot == _roster.self) {
			continue;
		}

		const Peer &peer = _peers[slot];

		if (!before_launch && !participating(peer, now)) {
			continue;
		}

		if (!fresh(peer.timestamp, now, PeerTimeout) || peer.mission_id != mission_id
		    || peer.mission_state < minimum_phase || peer.mission_state > Peer::MISSION_LANDING
		    || (before_launch && peer.mission_state > Peer::MISSION_STAGED) || peer.eph > MaxPositionError) {
			return false;
		}
	}

	return true;
}

bool SwarmPeers::separated(uint64_t now, const MapProjection &projection, const Vector2f &position,
			   const vehicle_global_position_s &global, const vehicle_local_position_s &local) const
{
	constexpr float extrapolation = 2.f;
	constexpr float growth = 0.5f;
	constexpr float max_growth = 2.f;

	for (int slot = 0; slot < _roster.count; ++slot) {
		if (slot == _roster.self) {
			continue;
		}

		const Peer &peer = _peers[slot];

		if (peer.timestamp == 0 || peer.timestamp > now || peer.eph > MaxPositionError) {
			return false;
		}

		Vector2f point;
		projection.project(peer.lat * 1e-7, peer.lon * 1e-7, point(0), point(1));
		const float age = (now - peer.timestamp) * 1e-6f;
		const bool lost = !fresh(peer.timestamp, now, PeerTimeout);
		const Vector2f velocity(peer.vel_ned[0], peer.vel_ned[1]);
		const Vector2f displacement = point - position + velocity * fminf(age, extrapolation);
		const Vector2f relative_velocity = (age > extrapolation ? Vector2f() : velocity) - Vector2f(local.vx, local.vy);
		const float closest_time = math::constrain(-displacement.dot(relative_velocity)
					   / fmaxf(0.01f, relative_velocity.norm_squared()), 0.f, 1.f);

		// Even released or silent aircraft still contribute to separation monitoring.
		const float keep_out = MinSeparation + global.eph + peer.eph + (lost ? fminf(growth * age, max_growth) : 0.f);

		if (!((displacement + relative_velocity * closest_time).norm() >= keep_out)) {
			return false;
		}
	}

	return true;
}

void SwarmPeers::print_status() const
{
	if (!_roster.valid()) {
		PX4_WARN("Invalid fleet roster");
		return;
	}

	const uint64_t now = hrt_absolute_time();

	for (int slot = 0; slot < _roster.count; ++slot) {
		if (slot == _roster.self) {
			continue;
		}

		const Peer &peer = _peers[slot];

		if (peer.timestamp == 0) {
			PX4_INFO("peer SYS %d: no state received", _roster.first_system + slot);

		} else {
			PX4_INFO("peer SYS %d: mission %lu phase %u, age %.1f s%s", _roster.first_system + slot,
				 (unsigned long)peer.mission_id, (unsigned)peer.mission_state,
				 (double)(now - peer.timestamp) * 1e-6, fresh(peer.timestamp, now, PeerTimeout) ? "" : " (LOST)");
		}
	}
}
}
