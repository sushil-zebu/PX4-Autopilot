#pragma once

#include <matrix/matrix/math.hpp>

namespace zebu
{
// Both routes use the local estimator's north/east frame, in metres.
class IndividualGoto
{
public:
	bool plan(const matrix::Vector2f &launch, const matrix::Vector2f &target, float range)
	{
		_launch = launch;
		_destination = target;
		return (_destination - _launch).norm() <= range;
	}

	const matrix::Vector2f &launch() const { return _launch; }
	const matrix::Vector2f &destination() const { return _destination; }

private:
	matrix::Vector2f _launch{};
	matrix::Vector2f _destination{};
};
}
