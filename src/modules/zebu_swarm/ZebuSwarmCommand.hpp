#pragma once
#include "CommandGate.hpp"
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/zebu_swarm_command.h>


class ZebuSwarmCommand
{
public:
	void update(uint64_t now, uint8_t system_id, bool enabled, const vehicle_status_s &status);
	void print_status() const;
private:
	uORB::Subscription _commands{ORB_ID(zebu_swarm_command_rx)};
	uORB::Subscription _acks{ORB_ID(vehicle_command_ack)};
	uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_command_s> _vehicle_command{ORB_ID(vehicle_command)};
	vehicle_land_detected_s _land{};
	CommandGate _gate;
	uint64_t _sent_at{0};
	uint32_t _pending{0};
	uint16_t _pending_seq{0};
	uint32_t _sent{0};
	uint32_t _rejected{0};
	static constexpr uint16_t SOURCE_COMPONENT = 191; // Internal translator ACK address
};
