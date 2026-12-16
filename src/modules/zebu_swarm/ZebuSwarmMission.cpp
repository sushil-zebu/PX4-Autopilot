#include "ZebuSwarmMission.hpp"
#include "CommandGate.hpp"

#include <modules/commander/px4_custom_mode.h>
#include <px4_platform_common/log.h>
#include <cstring>

using Drone = zebu_swarm_drone_state_s;
using Status = vehicle_status_s;
using Command = vehicle_command_s;
using matrix::Vector2f;

namespace
{
constexpr uint8_t SourceComponent = 192;
constexpr uint64_t PeerTimeout = 1000000;


constexpr bool IndependentGoals = true;
constexpr uint64_t LandTimeout = 2500000; // Land detector republishes once per second when unchanged.
constexpr float MaxPositionError = 1.f;
constexpr float ProgressAllowance = 0.6f;

// A silent peer (link lost, drone reset or gone) still has to be avoided, but must not stop the others.
constexpr float LostPeerExtrapolation = 2.f; // s: assume it keeps its last velocity this long, then stands still
constexpr float LostPeerGrowth = 0.5f;       // m/s: growth of its keep-out radius while it stays silent
constexpr float LostPeerMaxGrowth = 2.f;     // m: cap of that growth, so the formation spacing stays usable

bool released(const Drone &peer)
{
	return peer.swarm_mission_state == Drone::MISSION_RELEASED || peer.swarm_mission_state == Drone::MISSION_ABORTED;
}

bool peer_lost(const Drone &peer, uint64_t now)
{
	return !CommandGate::fresh(peer.timestamp, now, PeerTimeout);
}

bool position_valid(uint64_t now, const vehicle_global_position_s &global, const vehicle_local_position_s &local)
{
	return CommandGate::fresh(global.timestamp, now, PeerTimeout) && CommandGate::fresh(local.timestamp, now, PeerTimeout)
	       && global.lat_lon_valid && global.alt_valid && local.xy_valid && local.z_valid && local.xy_global && local.z_global
	       && local.v_xy_valid && local.v_z_valid && !local.dead_reckoning
	       && PX4_ISFINITE(global.lat) && PX4_ISFINITE(global.lon) && PX4_ISFINITE(global.alt)
	       && global.eph >= 0.f && global.eph <= MaxPositionError && PX4_ISFINITE(local.ref_lat)
	       && PX4_ISFINITE(local.ref_lon) && PX4_ISFINITE(local.ref_alt)
	       && PX4_ISFINITE(local.x) && PX4_ISFINITE(local.y) && PX4_ISFINITE(local.z)
	       && PX4_ISFINITE(local.vx) && PX4_ISFINITE(local.vy) && PX4_ISFINITE(local.vz);
}
}

void ZebuSwarmMission::enter(Phase phase, uint64_t now)
{
	_phase = phase;
	_since = now;
	PX4_INFO("mission %lu phase %u", (unsigned long)_goal.mission_id, (unsigned)phase);
}

uint32_t ZebuSwarmMission::signature(const zebu_swarm_goal_s &goal, const Config &config) const
{
	uint32_t height_bits;
	memcpy(&height_bits, &goal.target_height_agl, sizeof(height_bits));
	// const uint32_t fields[] = {static_cast<uint32_t>(goal.target_lat), static_cast<uint32_t>(goal.target_lon), height_bits,
	// 			   goal.mission_type, static_cast<uint32_t>(config.first_system), static_cast<uint32_t>(config.count)};
	// uint32_t hash = 2166136261u;

	const uint32_t fields[] = {goal.mission_type, static_cast<uint32_t>(config.first_system), static_cast<uint32_t>(config.count)};
	uint32_t hash = 2166136261u;


	for (const uint32_t field : fields) {
		hash = (hash ^ field) * 16777619u;
	}

	return hash;
}

bool ZebuSwarmMission::prepare(const zebu_swarm_goal_s &goal, const Config &config,
		const vehicle_global_position_s &global, const vehicle_local_position_s &local, const Status &status, uint64_t now)
{
	const int slot = status.system_id - config.first_system;

	if (config.count < 1 || config.count > MaxFleet || config.first_system < 1 || config.first_system > 254
	    || config.first_system + config.count > 255 || slot < 0 || slot >= config.count
	    || !(config.max_agl <= 120.f) || config.range < 5 || config.range > 500
	    || goal.mission_type != zebu_swarm_goal_s::MISSION_TYPE_GOTO || !(goal.target_height_agl >= 2.f)
	    || !(goal.target_height_agl <= config.max_agl) || !position_valid(now, global, local)
	    || !CommandGate::fresh(status.timestamp, now, PeerTimeout) || !status.pre_flight_checks_pass || status.failsafe
	    || status.vehicle_type != Status::VEHICLE_TYPE_ROTARY_WING || status.is_vtol
	    || status.arming_state != Status::ARMING_STATE_DISARMED || !CommandGate::fresh(_land.timestamp, now, LandTimeout)
	    || !_land.landed || status.nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
		return false;
	}

	_config = config;
	_goal_projection.initReference(goal.target_lat * 1e-7, goal.target_lon * 1e-7);
	_launch_lat = static_cast<int32_t>(llround(global.lat * 1e7));
	_launch_lon = static_cast<int32_t>(llround(global.lon * 1e7));
	_launch = Vector2f(local.x, local.y);
	_launch_z = local.z;
	_takeoff_altitude = global.alt + goal.target_height_agl;
	_ref_timestamp = local.ref_timestamp;
	_xy_reset = local.xy_reset_counter;
	_z_reset = local.z_reset_counter;
	_slot = slot;
	_initial_mode = status.nav_state_user_intention;
	_takeoff_seen = false;
	_mode_requested = false;
	_post_landing_hold_requested = false;
	_last_command = 0;
	_goal = goal;
	_signature = signature(goal, config);
	_formation_signature = 0;
	_lost_mask = 0;
	_yaw = NAN;
	enter(Phase::Ready, now);
	return true;
}

void ZebuSwarmMission::update_peers(uint64_t now)
{
	Drone peer{};

	for (unsigned i = 0; i < Drone::ORB_QUEUE_LENGTH && _peer_states.update(&peer); ++i) {
		const int slot = peer.drone_id - _config.first_system;

		if (slot < 0 || slot >= _config.count || slot == _slot || peer.source_timestamp == 0) {
			continue;
		}

		Drone &previous = _peers[slot];

		// Retransmitted or reordered packets must not make a peer appear fresh.
		if (peer.source_timestamp > previous.source_timestamp || (!active() && now > previous.timestamp + PeerTimeout)) {
			previous = peer;
		}
	}
}

bool ZebuSwarmMission::build_formation(uint64_t now, const vehicle_global_position_s &global,
		const vehicle_local_position_s &local)
{
	Vector2f centroid;
	uint32_t hash = 2166136261u;

	for (int slot = 0; slot < _config.count; ++slot) {
		const Drone &peer = _peers[slot];
		const bool own = slot == _slot;
		const int32_t lat = own ? _launch_lat : peer.launch_lat;
		const int32_t lon = own ? _launch_lon : peer.launch_lon;

		if (!own && (!CommandGate::fresh(peer.timestamp, now, PeerTimeout) || peer.mission_id != _goal.mission_id
			     || peer.mission_signature != _signature
			     || (peer.swarm_mission_state != Drone::MISSION_READY && peer.formation_signature == 0)
			     || peer.eph > MaxPositionError || lat < -900000000 || lat > 900000000
			     || lon < -1800000000 || lon > 1800000000)) {
			return false;
		}

		Vector2f &launch = _launch_positions[slot];
		_goal_projection.project(lat * 1e-7, lon * 1e-7, launch(0), launch(1));
		centroid += launch;
		hash = (hash ^ static_cast<uint32_t>(lat)) * 16777619u;
		hash = (hash ^ static_cast<uint32_t>(lon)) * 16777619u;

		const float error = own ? global.eph : peer.eph;

		for (int other = 0; other < slot; ++other) {
			const float other_error = other == _slot ? global.eph : _peers[other].eph;

			if ((launch - _launch_positions[other]).norm() < MinSeparation + error + other_error) {
				return false;
			}
		}
	}

	centroid /= static_cast<float>(_config.count);
	// Formation: the centroid moves onto the goal. Individual goals: each drone moves onto its own goal.
	const Vector2f origin = IndependentGoals ? _launch_positions[_slot] : centroid;
	_distance = origin.norm();

	if (!PX4_ISFINITE(_distance) || _distance > _config.range) {
		return false;
	}

	// All aircraft translate by the same vector, so the goal is the centroid and slots stay fixed.
	_direction = -origin / fmaxf(0.01f, _distance);
	const Vector2f offset = IndependentGoals ? Vector2f() : _launch_positions[_slot] - centroid;
	double lat, lon;
	_goal_projection.reproject(offset(0), offset(1), lat, lon);
	MapProjection local_projection(local.ref_lat, local.ref_lon);
	local_projection.project(lat, lon, _destination(0), _destination(1));

	if (!PX4_ISFINITE(_destination(0)) || !PX4_ISFINITE(_destination(1))) {
		return false;
	}

	_formation_signature = hash == 0 ? 1 : hash;
	return true;
}

bool ZebuSwarmMission::peers_ready(uint64_t now, const Vector2f &position, const vehicle_global_position_s &global,
		const vehicle_local_position_s &local, uint8_t minimum_phase) const
{
	if (_formation_signature == 0) {
		return false;
	}

	for (int slot = 0; slot < _config.count; ++slot) {
		if (slot == _slot) {
			continue;
		}

		const Drone &peer = _peers[slot];

		const bool left = released(peer);
		// Before the start every peer must be present. After it, a silent peer only stays in the separation check.
		const bool lost = _phase > Phase::Ready && peer_lost(peer, now);

		if (!lost && (!CommandGate::fresh(peer.timestamp, now, PeerTimeout) || peer.mission_id != _goal.mission_id
			      || peer.mission_signature != _signature || peer.formation_signature != _formation_signature
			      || peer.swarm_mission_state > Drone::MISSION_RELEASED || peer.eph > MaxPositionError
			      || (!left && peer.swarm_mission_state < minimum_phase))) {
			return false;
		}

		Vector2f peer_position;
		_goal_projection.project(peer.lat * 1e-7, peer.lon * 1e-7, peer_position(0), peer_position(1));
		const float age = (now - peer.timestamp) * 1e-6f;
		const Vector2f last_velocity(peer.vel_ned[0], peer.vel_ned[1]);
		// A silent peer is assumed to keep its last velocity briefly and then to stand still where that took it.
		const Vector2f displacement = peer_position - position
					      + last_velocity * (lost ? fminf(age, LostPeerExtrapolation) : age);
		const Vector2f peer_velocity = lost && age > LostPeerExtrapolation ? Vector2f() : last_velocity;
		const Vector2f relative_velocity = peer_velocity - Vector2f(local.vx, local.vy);
		const float closest_time = math::constrain(-displacement.dot(relative_velocity)
					   / fmaxf(0.01f, relative_velocity.norm_squared()), 0.f, 1.f);

		// Released peers stop gating mission progress, but are still tracked as moving aircraft.
		const float keep_out = MinSeparation + global.eph + peer.eph
				       + (lost ? fminf(LostPeerGrowth * age, LostPeerMaxGrowth) : 0.f);

		if ((displacement + relative_velocity * closest_time).norm() < keep_out) {
			return false;
		}
	}

	return true;
}

float ZebuSwarmMission::group_progress(const Vector2f &position, bool returning) const
{
	const auto progress = [this, returning](const Vector2f &point, int slot) {
		const float outbound = (point - _launch_positions[slot]).dot(_direction);
		return math::constrain(returning ? _distance - outbound : outbound, 0.f, _distance);
	};
	float slowest = progress(position, _slot);
	const uint64_t now = hrt_absolute_time();

	for (int slot = 0; slot < _config.count; ++slot) {
		const Drone &peer = _peers[slot];

		if (slot == _slot || released(peer) || peer_lost(peer, now) || peer.swarm_mission_state == Drone::MISSION_COMPLETE) {
			continue;
		}

		Vector2f point;
		_goal_projection.project(peer.lat * 1e-7, peer.lon * 1e-7, point(0), point(1));
		slowest = fminf(slowest, progress(point, slot));
	}

	return fminf(_distance, slowest + ProgressAllowance);
}

bool ZebuSwarmMission::send_command(uint64_t now, const Status &status, uint16_t id,
				    float param1, float param2, float param3, float altitude)
{
	Command command{};
	command.timestamp = now;
	command.command = id;
	command.param1 = param1;
	command.param2 = param2;
	command.param3 = param3;
	command.param4 = NAN;
	command.param5 = NAN;
	command.param6 = NAN;
	command.param7 = altitude;
	command.target_system = status.system_id;
	command.target_component = status.component_id;
	command.source_system = status.system_id;
	command.source_component = SourceComponent;
	command.from_external = true;
	_last_command = id;
	_command_time = now;
	return _commands.publish(command);
}

void ZebuSwarmMission::abort(uint64_t now, const Status &status, const char *reason, bool request_recovery)
{
	PX4_WARN("mission %lu aborted: %s", (unsigned long)_goal.mission_id, reason);

	if (request_recovery && !status.failsafe && status.arming_state == Status::ARMING_STATE_ARMED) {
		if (status.nav_state == Status::NAVIGATION_STATE_OFFBOARD
		    && status.nav_state_user_intention == Status::NAVIGATION_STATE_OFFBOARD) {
			send_command(now, status, Command::VEHICLE_CMD_DO_SET_MODE, 1.f, PX4_CUSTOM_MAIN_MODE_AUTO,
				     PX4_CUSTOM_SUB_MODE_AUTO_LOITER);

		} else if (_phase == Phase::Takeoff && status.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF
			   && status.nav_state_user_intention == Status::NAVIGATION_STATE_AUTO_TAKEOFF) {
			send_command(now, status, Command::VEHICLE_CMD_NAV_LAND);

		} else if (_phase == Phase::Arming && status.nav_state_user_intention == _initial_mode && _land.landed
			   && CommandGate::fresh(_land.timestamp, now, LandTimeout)) {
			send_command(now, status, Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.f, 0.f);
		}
	}

	enter(Phase::Aborted, now);
}

bool ZebuSwarmMission::publish_offboard(uint64_t now, const vehicle_local_position_s &local, const Vector2f &position,
		bool in_offboard)
{
	if (in_offboard) {
		const Vector2f current(local.x, local.y);
		const bool returning = _phase == Phase::Return;
		const bool moving = _phase == Phase::GoTo || returning;
		Vector2f target = _phase == Phase::Hold ? _destination : _launch;
		bool facing_travel = true;

		if (moving) {
			const Vector2f direction = returning ? _launch - current : _destination - current;

			if (IndependentGoals) {
				target = returning ? _launch : _destination;

			} else {
				const float progress = group_progress(position, returning) / fmaxf(0.01f, _distance);
				target = _launch + (_destination - _launch) * (returning ? 1.f - progress : progress);

				if (_distance <= 0.01f || (target - current).dot(direction) < 0.f) {
					target = current;
				}
			}

			if (direction.norm() > 0.5f) {
				_yaw = atan2f(direction(1), direction(0));
				facing_travel = IndependentGoals || (local.heading_good_for_control && PX4_ISFINITE(local.heading)
						&& fabsf(matrix::wrap_pi(_yaw - local.heading)) < math::radians(15.f));
			}
		}

		const Vector2f delta = target - current;
		const Vector2f next = facing_travel ? current + delta / fmaxf(1.f, delta.norm()) : current;
		trajectory_setpoint_s setpoint{};
		setpoint.timestamp = now;
		setpoint.position[0] = next(0);
		setpoint.position[1] = next(1);
		setpoint.position[2] = local.z + math::constrain(height_above_launch(local) - _goal.target_height_agl, -0.7f, 0.7f);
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

void ZebuSwarmMission::update(uint64_t now, bool enabled, const Config &config, const vehicle_global_position_s &global,
			      const vehicle_local_position_s &local, const Status &status)
{
	_land_sub.update(&_land);
	_home_sub.update(&_home);
	update_peers(now);
	now = hrt_absolute_time();
	zebu_swarm_goal_s goal{};

	for (unsigned i = 0; i < zebu_swarm_goal_s::ORB_QUEUE_LENGTH && _goals.update(&goal); ++i) {
		now = hrt_absolute_time();
		const uint32_t advance = goal.mission_id - _last_id;

		if (enabled && !active() && goal.mission_id != 0 && CommandGate::fresh(goal.timestamp, now, PeerTimeout)
		    && (_last_id == 0 || (advance != 0 && advance < 0x80000000u))) {
			_last_id = goal.mission_id;

			if (!prepare(goal, config, global, local, status, now)) {
				PX4_WARN("mission %lu rejected: launch checks", (unsigned long)goal.mission_id);
			}
			// if (!prepare(goal, config))
			// {
			// 	PX4_WARN("goal not recived to peer");
			// } if (!prepare(global, local, status, now))
			// {
			// 	PX4_WARN("local and global position not estimated")
			// }


		}
	}

	if (!active()) {
		return;
	}

	const bool armed = status.arming_state == Status::ARMING_STATE_ARMED;
	const bool offboard = status.nav_state == Status::NAVIGATION_STATE_OFFBOARD;
	const bool feedback = CommandGate::fresh(status.timestamp, now, PeerTimeout);
	const bool land_feedback = CommandGate::fresh(_land.timestamp, now, LandTimeout);
	const bool landed = land_feedback && _land.landed;
	const uint64_t elapsed = now - _since;

	if (_phase == Phase::Recovery && feedback && !armed && landed) {
		// Commander can restore the previous Offboard intention after automatic disarm.
		// Leave the aircraft in a mode that can accept the next normal arming request.
		const uint8_t intention = status.nav_state_user_intention;
		const bool needs_hold = intention == Status::NAVIGATION_STATE_OFFBOARD
					|| intention == Status::NAVIGATION_STATE_AUTO_RTL
					|| intention == Status::NAVIGATION_STATE_AUTO_LAND;

		if (!status.failsafe && needs_hold && !_post_landing_hold_requested) {
			_post_landing_hold_requested = send_command(now, status, Command::VEHICLE_CMD_DO_SET_MODE, 1.f,
						       PX4_CUSTOM_MAIN_MODE_AUTO, PX4_CUSTOM_SUB_MODE_AUTO_LOITER);

			if (!_post_landing_hold_requested) {
				PX4_WARN("Post-landing Hold request could not be published");
			}
		}

		if (_post_landing_hold_requested && (needs_hold || !status.pre_flight_checks_pass)) {
			if (now - _command_time < 3000000) {
				return;
			}

			PX4_WARN("Post-landing preflight readiness was not confirmed");
		}

		enter(Phase::Complete, now);
		return;
	}

	if (feedback && status.failsafe) {
		// Commander owns this aircraft now. Peers still use its position for separation.
		abort(now, status, "PX4 local failsafe took control", false);
		return;
	}

	if (!enabled || !feedback || (!armed && _phase > Phase::Arming)) {
		abort(now, status, "disabled, lost vehicle status or disarmed", !enabled && feedback);
		return;
	}

	vehicle_command_ack_s ack{};

	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH && _ack_sub.update(&ack); ++i) {
		if (_last_command && ack.command == _last_command && ack.timestamp >= _command_time
		    && ack.target_system == status.system_id && ack.target_component == SourceComponent) {
			if (ack.result != vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED
			    && ack.result != vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS) {
				abort(now, status, "Commander rejected command", false);
				return;
			}

			_last_command = 0;
		}
	}

	if (_phase == Phase::Recovery) {
		const uint8_t mode = _rtl_requested ? Status::NAVIGATION_STATE_AUTO_RTL : Status::NAVIGATION_STATE_AUTO_LAND;

		if (elapsed > 3000000 && status.nav_state_user_intention != mode
		    && status.nav_state_user_intention != Status::NAVIGATION_STATE_AUTO_LAND) {
			abort(now, status, "recovery mode lost", false);
		}

		return;
	}

	if (_phase >= Phase::Staged && status.nav_state_user_intention != Status::NAVIGATION_STATE_OFFBOARD) {
		enter(Phase::Released, now);
		return;
	}

	if (!position_valid(now, global, local) || local.ref_timestamp != _ref_timestamp
	    || local.xy_reset_counter != _xy_reset || local.z_reset_counter != _z_reset) {
		abort(now, status, "position invalid or estimator reset", false);
		return;
	}

	Vector2f position;
	_goal_projection.project(global.lat, global.lon, position(0), position(1));

	if (_phase == Phase::Ready && _formation_signature == 0) {
		build_formation(now, global, local);
	}

	if (_phase > Phase::Ready) {
		uint8_t lost = 0;

		for (int slot = 0; slot < _config.count; ++slot) {
			if (slot != _slot && peer_lost(_peers[slot], now)) {
				lost |= static_cast<uint8_t>(1u << slot);
			}
		}

		for (int slot = 0; slot < _config.count; ++slot) {
			const uint8_t bit = static_cast<uint8_t>(1u << slot);

			if ((lost ^ _lost_mask) & bit) {
				if (lost & bit) {
					PX4_WARN("peer SYS %d state lost, continuing mission", _config.first_system + slot);

				} else {
					PX4_INFO("peer SYS %d state is back", _config.first_system + slot);
				}
			}
		}

		_lost_mask = lost;
	}

	const bool fleet_valid = peers_ready(now, position, global, local, Drone::MISSION_READY);

	if (_phase != Phase::Ready && !fleet_valid) {
		abort(now, status, "fleet data or separation", true);
		return;
	}

	if (_phase >= Phase::Staged && !offboard) {
		abort(now, status, "Offboard lost", offboard);
		return;
	}

	if (_phase >= Phase::GoTo && elapsed > 60000000u + _config.range * 3000000u) {
		abort(now, status, "transit or arrival timeout", true);
		return;
	}

	if (_phase == Phase::Prestream && (elapsed > 5000000
			|| (offboard && !_mode_requested)
			|| (!offboard && status.nav_state != Status::NAVIGATION_STATE_AUTO_TAKEOFF
			    && status.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER))) {
		abort(now, status, "cannot enter Offboard", offboard && _mode_requested);
		return;
	}

	if (_phase >= Phase::Prestream) {
		if (!publish_offboard(now, local, position, offboard)) {
			abort(now, status, "setpoint publication failed", false);
			return;
		}
	}

	const Vector2f here(local.x, local.y);
	const bool height_reached = fabsf(height_above_launch(local) - _goal.target_height_agl) <= 0.6f;

	switch (_phase) {
	case Phase::Ready:
		if (elapsed > 15000000 || armed || status.nav_state_user_intention != _initial_mode) {
			abort(now, status, "start window or mode changed", false);

		} else if (fleet_valid && status.pre_flight_checks_pass && landed) {
			if (send_command(now, status, Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f, 0.f)) {
				enter(Phase::Arming, now);
			}
		}

		break;

	case Phase::Arming:
		if (elapsed > 3000000 || status.nav_state_user_intention != _initial_mode) {
			abort(now, status, "arming timeout or mode changed", false);

		} else if (armed && landed
			   && send_command(now, status, Command::VEHICLE_CMD_NAV_TAKEOFF, NAN, NAN, NAN, _takeoff_altitude)) {
			enter(Phase::Takeoff, now);
		}

		break;

	case Phase::Takeoff:
		_takeoff_seen |= status.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF;

		if (elapsed > 45000000 || (elapsed > 3000000 && !_takeoff_seen)
		    || (_takeoff_seen && status.nav_state != Status::NAVIGATION_STATE_AUTO_TAKEOFF
			&& status.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER)) {
			abort(now, status, "takeoff mode or height not reached", true);

		} else if (_takeoff_seen && land_feedback && !landed && height_reached) {
			enter(Phase::Prestream, now);
		}

		break;

	case Phase::Prestream:
		if (offboard && _mode_requested) {
			enter(Phase::Staged, now);

		} else if (!_mode_requested && elapsed > 1100000) {
			_mode_requested = send_command(now, status, Command::VEHICLE_CMD_DO_SET_MODE, 1.f, PX4_CUSTOM_MAIN_MODE_OFFBOARD);
		}

		break;

	case Phase::Staged:
		if (elapsed > 45000000) {
			abort(now, status, "fleet did not finish takeoff", true);

		} else if (height_reached && peers_ready(now, position, global, local, Drone::MISSION_STAGED)) {
			enter(Phase::GoTo, now);
		}

		break;

	case Phase::GoTo:
	case Phase::Hold:
		if (_phase == Phase::GoTo && (here - _destination).norm() < 0.7f && height_reached) {
			enter(Phase::Hold, now);

		} else if (_phase == Phase::Hold && elapsed > 3000000
			   && peers_ready(now, position, global, local, Drone::MISSION_HOLD)) {
			enter(Phase::Return, now);
		}

		break;

	case Phase::Return:
		if ((here - _launch).norm() < 0.65f && Vector2f(local.vx, local.vy).norm() < 0.5f) {
			_rtl_requested = _home.valid_hpos && _home.valid_alt && _home.valid_lpos
					 && (here - Vector2f(_home.x, _home.y)).norm() < 1.f;
			const uint16_t command = _rtl_requested ? Command::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH : Command::VEHICLE_CMD_NAV_LAND;

			if (send_command(now, status, command)) {
				enter(Phase::Recovery, now);
			}
		}

		break;

	default:
		break;
	}
}

void ZebuSwarmMission::report(Drone &state) const
{
	const uint8_t wire_phase[] = {Drone::MISSION_IDLE, Drone::MISSION_READY, Drone::MISSION_TAKEOFF, Drone::MISSION_TAKEOFF,
				      Drone::MISSION_TAKEOFF, Drone::MISSION_STAGED, Drone::MISSION_TRANSIT, Drone::MISSION_HOLD,
				      Drone::MISSION_RETURN, Drone::MISSION_LANDING, Drone::MISSION_COMPLETE, Drone::MISSION_ABORTED,
				      Drone::MISSION_RELEASED};
	state.swarm_mission_state = wire_phase[static_cast<unsigned>(_phase)];
	state.mission_id = _goal.mission_id;
	state.mission_signature = _signature;
	state.formation_signature = _formation_signature;
	state.launch_lat = _launch_lat;
	state.launch_lon = _launch_lon;
}

void ZebuSwarmMission::print_status() const
{
	Drone state{};
	report(state);
	PX4_INFO("mission=%lu swarm_mission_state=%u", (unsigned long)state.mission_id, (unsigned)state.swarm_mission_state);
	const uint64_t now = hrt_absolute_time();

	for (int slot = 0; slot < _config.count && slot < MaxFleet; ++slot) {
		const Drone &peer = _peers[slot];

		if (slot == _slot) {
			continue;
		}

		if (peer.timestamp == 0) {
			PX4_INFO("peer SYS %d: no state received", _config.first_system + slot);

		} else {
			PX4_INFO("peer SYS %d: phase %u, state %.1f s old%s", _config.first_system + slot,
				 (unsigned)peer.swarm_mission_state, (double)((now - peer.timestamp) * 1e-6f),
				 peer_lost(peer, now) ? " (LOST)" : "");
		}
	}
}
