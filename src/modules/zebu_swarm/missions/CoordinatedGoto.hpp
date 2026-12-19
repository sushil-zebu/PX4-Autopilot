#pragma once

#include "SwarmPeers.hpp"
#include "IndividualGoto.hpp"

namespace zebu
{
class CoordinatedGoto
{
public:
	bool plan(IndividualGoto &route, const SwarmPeers &peers, const MapProjection &projection,
		  const matrix::Vector2f &launch, const matrix::Vector2f &center, float eph, float range);
	matrix::Vector2f next(const SwarmPeers &peers, const MapProjection &projection,
			      const matrix::Vector2f &current, bool returning, uint64_t now) const;

private:
	matrix::Vector2f _launches[MaxFleet] {};
	matrix::Vector2f _direction{};
	float _distance{0.f};
};
}
