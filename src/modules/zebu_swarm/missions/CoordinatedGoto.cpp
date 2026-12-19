#include "CoordinatedGoto.hpp"

using matrix::Vector2f;

namespace zebu
{
bool CoordinatedGoto::plan(IndividualGoto &route, const SwarmPeers &peers, const MapProjection &projection,
			   const Vector2f &launch, const Vector2f &center, float eph, float range)
{
	// V1 reports live positions, not launch coordinates. Freeze one ground snapshot
	// before arming and translate it as a unit; never recenter on moving peers.
	const Roster &roster = peers.roster();
	Vector2f centroid{};

	for (int slot = 0; slot < roster.count; ++slot) {
		Vector2f &point = _launches[slot];

		if (slot == roster.self) {
			point = launch;

		} else {
			const Peer &peer = peers[slot];
			projection.project(peer.lat * 1e-7, peer.lon * 1e-7, point(0), point(1));
		}

		const float error = slot == roster.self ? eph : peers[slot].eph;

		for (int other = 0; other < slot; ++other) {
			const float other_error = other == roster.self ? eph : peers[other].eph;

			if (!((point - _launches[other]).norm() >= MinSeparation + error + other_error)) {
				return false;
			}
		}

		centroid += point;
	}

	centroid /= static_cast<float>(roster.count);
	const Vector2f translation = center - centroid;
	_distance = translation.norm();
	_direction = translation / fmaxf(_distance, 0.01f);
	return route.plan(launch, launch + translation, range);
}

Vector2f CoordinatedGoto::next(const SwarmPeers &peers, const MapProjection &projection,
			       const Vector2f &current, bool returning, uint64_t now) const
{
	const Roster &roster = peers.roster();
	constexpr float progress_allowance = 0.6f;
	float slowest = _distance;

	for (int slot = 0; slot < roster.count; ++slot) {
		Vector2f point = current;

		if (slot != roster.self) {
			const Peer &peer = peers[slot];

			if (!SwarmPeers::participating(peer, now)) {
				continue;
			}

			projection.project(peer.lat * 1e-7, peer.lon * 1e-7, point(0), point(1));
		}

		const float along = (point - _launches[slot]).dot(_direction);
		const float progress = returning ? _distance - along : along;
		slowest = fminf(slowest, math::constrain(progress, 0.f, _distance));
	}

	const float progress = fminf(_distance, slowest + progress_allowance);
	const Vector2f target = _launches[roster.self] + _direction * (returning ? _distance - progress : progress);
	const float step = (target - current).dot(_direction);

	if ((returning && step > 0.f) || (!returning && step < 0.f)) {
		return current;
	}

	return target;
}
}
