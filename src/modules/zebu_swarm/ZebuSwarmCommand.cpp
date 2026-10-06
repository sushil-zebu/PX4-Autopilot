#include "ZebuSwarmCommand.hpp"
#include <px4_platform_common/log.h>

void ZebuSwarmCommand::update(uint64_t now, uint8_t system_id, bool enabled,
			     const vehicle_status_s &status)
{
	_land_sub.update(&_land);
	vehicle_command_ack_s ack{};
	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH && _acks.update(&ack); ++i) {
		if (_pending && ack.command == _pending && ack.timestamp >= _sent_at &&
		    ack.target_system == system_id && ack.target_component == SOURCE_COMPONENT) {
			PX4_INFO("seq=%u Commander ACK cmd=%u result=%u detail=%ld", _pending_seq,
				 (unsigned)_pending, ack.result, (long)ack.result_param2);
			if (ack.result != vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS) { _pending = 0; }
		}
	}
	if (_pending && now - _sent_at > 3000000) {
		PX4_WARN("seq=%u Commander ACK timeout; no automatic retry", _pending_seq);
		_pending = 0;
	}

	zebu_swarm_command_s request{};
	for (unsigned i = 0; i < zebu_swarm_command_s::ORB_QUEUE_LENGTH && _commands.update(&request); ++i) {
		if (!CommandGate::fresh(request.timestamp, now, 1000000) ||
		    (request.target_drone_id != 0 && request.target_drone_id != system_id) ||
		    !_gate.accept(request.cmd_seq)) {
			++_rejected;
			continue;
		}
		if (request.command == zebu_swarm_command_s::CMD_NOP) {
			PX4_INFO("NOP seq=%u received (execution %s)", request.cmd_seq, enabled ? "enabled" : "disabled");
			continue;
		}
		if (!enabled || _pending || !CommandGate::fresh(status.timestamp, now, 2000000)) {
			PX4_WARN("seq=%u rejected: disabled, busy or stale VehicleStatus", request.cmd_seq);
			++_rejected;
			continue;
		}
		if (request.command != zebu_swarm_command_s::CMD_MODE_SWITCH && (request.param1 || request.param2)) {
			PX4_WARN("seq=%u rejected: unused parameters must be zero", request.cmd_seq);
			++_rejected;
			continue;
		}

		vehicle_command_s cmd{};
		switch (request.command) {
		case zebu_swarm_command_s::CMD_ARM:
			cmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
			cmd.param1 = 1.f; // param2 stays zero: NEVER force-arm
			break;
		case zebu_swarm_command_s::CMD_DISARM:
			if (!CommandGate::fresh(_land.timestamp, now, 1000000) || !_land.landed) {
				PX4_WARN("seq=%u disarm rejected: landing not confirmed", request.cmd_seq);
				++_rejected;
				continue;
			}
			cmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
			break;
		case zebu_swarm_command_s::CMD_RTL:
			cmd.command = vehicle_command_s::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH;
			break;
		case zebu_swarm_command_s::CMD_LAND:
			cmd.command = vehicle_command_s::VEHICLE_CMD_NAV_LAND;
			break;
		case zebu_swarm_command_s::CMD_MODE_SWITCH:
			cmd.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE;
			cmd.param1 = 1.f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
			cmd.param2 = request.param1;
			cmd.param3 = request.param2;
			break;
		default:
			PX4_WARN("seq=%u unsupported command=%u", request.cmd_seq, request.command);
			++_rejected;
			continue;
		}
		cmd.timestamp = now;
		cmd.target_system = system_id;
		cmd.target_component = status.component_id;
		cmd.source_system = system_id;
		cmd.source_component = SOURCE_COMPONENT;
		cmd.from_external = true; // retain Commander's external-command safety checks
		if (_vehicle_command.publish(cmd)) {
			_pending = cmd.command;
			_pending_seq = request.cmd_seq;
			_sent_at = now;
			++_sent;
			PX4_INFO("seq=%u submitted cmd=%u to Commander (not yet confirmed)",
				 request.cmd_seq, (unsigned)cmd.command);
		} else {
			++_rejected;
			PX4_ERR("vehicle_command publish failed");
		}
	}
}

void ZebuSwarmCommand::print_status() const
{
	PX4_INFO("commands submitted=%u rejected=%u pending=%u",
		 (unsigned)_sent, (unsigned)_rejected, (unsigned)_pending);
}
