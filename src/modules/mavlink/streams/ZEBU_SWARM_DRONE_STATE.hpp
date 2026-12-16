#ifndef ZEBU_SWARM_DRONE_STATE_HPP
#define ZEBU_SWARM_DRONE_STATE_HPP

#include <uORB/topics/zebu_swarm_drone_state.h>
#include <drivers/drv_hrt.h>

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

	uORB::Subscription _sub{ORB_ID(zebu_swarm_drone_state_tx)};

	bool send() override
	{
		zebu_swarm_drone_state_s state;

		if (_sub.update(&state)) {
			// RX needs a queue for multiple peers, but TX must send the newest state.
			// Drain a bounded backlog instead of replaying old positions on a slow link.
			for (unsigned i = 1; i < zebu_swarm_drone_state_s::ORB_QUEUE_LENGTH && _sub.updated(); ++i) {
				_sub.update(&state);
			}
			const auto now = hrt_absolute_time();
			if (state.timestamp == 0 || state.timestamp > now || now - state.timestamp > 1000000) { return false; }

			mavlink_zebu_swarm_drone_state_t msg{};
			msg.timestamp           = state.timestamp;
			msg.lat                 = state.lat;
			msg.lon                 = state.lon;
			msg.alt                 = state.alt;
			msg.eph                 = state.eph;
			msg.epv                 = state.epv;
			msg.arming_state        = state.arming_state;
			msg.swarm_mission_state = state.swarm_mission_state;
			msg.mission_id          = state.mission_id;
			msg.mission_signature   = state.mission_signature;
			msg.formation_signature = state.formation_signature;
			msg.launch_lat          = state.launch_lat;
			msg.launch_lon          = state.launch_lon;
			for (int i = 0; i < 3; i++) {
				msg.vel_ned[i] = state.vel_ned[i];
			}

			mavlink_msg_zebu_swarm_drone_state_send_struct(_mavlink->get_channel(), &msg);
			return true;
		}

		return false;
	}
};

#endif 
