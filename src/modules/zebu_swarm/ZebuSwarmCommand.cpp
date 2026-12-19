#include "ZebuSwarmCommand.hpp"
#include "SwarmTime.hpp"

#include <cmath>
#include <drivers/drv_hrt.h>

bool ZebuSwarmCommand::read(uint8_t system, uint32_t last_mission, zebu_swarm_mission_command_s &goal)
{
	// A command is one assignment, not a stream of replacement setpoints.
	// Drain duplicates while busy or disabled; never queue a future launch.
	for (unsigned i = 0; i < zebu_swarm_mission_command_s::ORB_QUEUE_LENGTH && _requests.update(&goal); ++i) {
		const uint32_t advance = goal.mission_id - last_mission;

		if (!zebu::fresh(goal.timestamp, hrt_absolute_time(), zebu::PeerTimeout)
		    || (goal.target_system != 0 && goal.target_system != system)
		    || goal.mission_id == 0 || (last_mission != 0 && (advance == 0 || advance >= 0x80000000u))
		    || goal.target_lat < -900000000 || goal.target_lat > 900000000
		    || goal.target_lon < -1800000000 || goal.target_lon > 1800000000
		    || std::fpclassify(goal.param1) != FP_ZERO || std::fpclassify(goal.param2) != FP_ZERO) {
			continue;
		}

		return true;
	}

	return false;
}
