#ifndef ZEBU_SWARM_DRONE_STATE_HPP
#define ZEBU_SWARM_DRONE_STATE_HPP

#include <uORB/topics/zebu_swarm_drone_state.h>

class MavlinkStreamZebuSwarmDroneState : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink)
	{ return new MavlinkStreamZebuSwarmDroneState(mavlink); }

	static constexpr const char *get_name_static() { return "ZEBU_SWARM_DRONE_STATE"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_ZEBU_SWARM_DRONE_STATE; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _sub.advertised()
		       ? MAVLINK_MSG_ID_ZEBU_SWARM_DRONE_STATE_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES
		       : 0;
	}

private:
	explicit MavlinkStreamZebuSwarmDroneState(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _sub{ORB_ID(zebu_swarm_drone_state)};

	bool send() override
	{
		zebu_swarm_drone_state_s state;

		if (_sub.update(&state)) {
			mavlink_zebu_swarm_drone_state_t msg{};
			msg.timestamp           = state.timestamp;
			msg.drone_id            = state.drone_id;
			msg.x                   = state.x;
			msg.y                   = state.y;
			msg.z                   = state.z;
			msg.vx                  = state.vx;
			msg.vy                  = state.vy;
			msg.vz                  = state.vz;
			msg.arming_state        = state.arming_state;
			msg.swarm_state         = state.swarm_state;
			msg.num_completed_tasks = state.num_completed_tasks;

			for (int i = 0; i < 16; i++) {
				msg.completed_task_ids[i] = state.completed_task_ids[i];
			}

			mavlink_msg_zebu_swarm_drone_state_send_struct(_mavlink->get_channel(), &msg);
			return true;
		}

		return false;
	}
};

#endif 
