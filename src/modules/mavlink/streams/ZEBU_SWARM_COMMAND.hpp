#ifndef ZEBU_SWARM_COMMAND_HPP
#define ZEBU_SWARM_COMMAND_HPP

#include <uORB/topics/zebu_swarm_command.h>

class MavlinkStreamZebuSwarmCommand : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink)
	{ return new MavlinkStreamZebuSwarmCommand(mavlink); }

	static constexpr const char *get_name_static() { return "ZEBU_SWARM_COMMAND"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_ZEBU_SWARM_COMMAND; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _sub.advertised()
		       ? MAVLINK_MSG_ID_ZEBU_SWARM_COMMAND_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES
		       : 0;
	}

private:
	explicit MavlinkStreamZebuSwarmCommand(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _sub{ORB_ID(zebu_swarm_command)};

	bool send() override
	{
		zebu_swarm_command_s cmd;

		if (_sub.update(&cmd)) {
			mavlink_zebu_swarm_command_t msg{};
			msg.timestamp       = cmd.timestamp;
			msg.source_drone_id = cmd.source_drone_id;
			msg.target_drone_id = cmd.target_drone_id;
			msg.command         = cmd.command;
			msg.param1          = cmd.param1;
			msg.param2          = cmd.param2;

			mavlink_msg_zebu_swarm_command_send_struct(_mavlink->get_channel(), &msg);
			return true;
		}

		return false;
	}
};

#endif
