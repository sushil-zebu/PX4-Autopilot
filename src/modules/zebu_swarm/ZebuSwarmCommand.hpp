#pragma once

#include <uORB/Subscription.hpp>
#include <uORB/topics/zebu_swarm_mission_command.h>

class ZebuSwarmCommand
{
public:
	bool read(uint8_t system, uint32_t last_mission, zebu_swarm_mission_command_s &goal);

private:
	uORB::Subscription _requests{ORB_ID(zebu_swarm_mission_command_rx)};
};
