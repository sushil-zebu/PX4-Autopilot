#ifndef ZEBU_SWARM_PEER_STATE_HPP
#define ZEBU_SWARM_PEER_STATE_HPP

#include <drivers/drv_hrt.h>
#include <uORB/topics/zebu_swarm_peer_state.h>

class MavlinkStreamZebuSwarmPeerState : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamZebuSwarmPeerState(mavlink); }
	static constexpr const char *get_name_static() { return "ZEBU_SWARM_PEER_STATE"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_ZEBU_SWARM_PEER_STATE; }
	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _state_sub.advertised()
		       ? MAVLINK_MSG_ID_ZEBU_SWARM_PEER_STATE_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamZebuSwarmPeerState(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _state_sub{ORB_ID(zebu_swarm_peer_state_tx)};

	bool send() override
	{
		zebu_swarm_peer_state_s state{};

		if (!_state_sub.update(&state)) {
			return false;
		}

		// TX shares a queued message type with RX. Do not replay a backlog on a slow link.
		for (unsigned i = 1; i < zebu_swarm_peer_state_s::ORB_QUEUE_LENGTH && _state_sub.updated(); ++i) {
			_state_sub.update(&state);
		}

		const auto now = hrt_absolute_time();

		if (state.timestamp == 0 || state.timestamp > now || now - state.timestamp > 1000000) {
			return false;
		}

		mavlink_zebu_swarm_peer_state_t msg{};
		msg.timestamp = state.timestamp;
		msg.time_utc_usec = state.time_utc_usec;
		msg.lat = state.lat;
		msg.lon = state.lon;
		msg.alt = state.alt;
		memcpy(msg.vel_ned, state.vel_ned, sizeof(msg.vel_ned));
		msg.eph = state.eph;
		msg.epv = state.epv;
		msg.mission_id = state.mission_id;
		msg.mission_seq = state.mission_seq;
		msg.mission_state = state.mission_state;
		mavlink_msg_zebu_swarm_peer_state_send_struct(_mavlink->get_channel(), &msg);
		return true;
	}
};

#endif // ZEBU_SWARM_PEER_STATE_HPP
