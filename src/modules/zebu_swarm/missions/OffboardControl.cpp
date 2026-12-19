#include "ZebuSwarmMission.hpp"

using matrix::Vector2f;

bool ZebuSwarmMission::publish_offboard(uint64_t now, const vehicle_local_position_s &local, bool in_offboard)
{
	if (in_offboard) {
		const Vector2f current(local.x, local.y);
		const bool returning = _phase == Phase::Return;
		const bool moving = _phase == Phase::GoTo || returning;
		Vector2f target = _phase == Phase::Hold ? _route.destination() : _route.launch();
		bool facing_travel = true;

		if (moving) {
			const Vector2f &endpoint = returning ? _route.launch() : _route.destination();
			const Vector2f direction = endpoint - current;
			target = _coordinated ? _formation.next(_peers, _projection, current, returning, now) : endpoint;

			if (direction.norm() > 0.5f) {
				_yaw = atan2f(direction(1), direction(0));
				facing_travel = local.heading_good_for_control && PX4_ISFINITE(local.heading)
						&& fabsf(matrix::wrap_pi(_yaw - local.heading)) < math::radians(15.f);
			}
		}

		const Vector2f delta = target - current;
		const Vector2f next = facing_travel ? current + delta / fmaxf(1.f, delta.norm()) : current;
		trajectory_setpoint_s setpoint{};
		setpoint.timestamp = now;
		setpoint.position[0] = next(0);
		setpoint.position[1] = next(1);
		setpoint.position[2] = local.z + math::constrain(height_above_launch(local) - _height, -0.7f, 0.7f);
		setpoint.yaw = _yaw;
		setpoint.yawspeed = NAN;

		for (int axis = 0; axis < 3; ++axis) {
			setpoint.velocity[axis] = setpoint.acceleration[axis] = setpoint.jerk[axis] = NAN;
		}

		if (!_setpoints.publish(setpoint)) {
			return false;
		}
	}

	offboard_control_mode_s mode{};
	mode.timestamp = now;
	mode.position = true;
	return _offboard.publish(mode);
}

