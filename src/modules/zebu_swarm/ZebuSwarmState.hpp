#pragma once
#include "missions/ZebuSwarmMission.hpp"
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/zebu_swarm_peer_state.h>

class ZebuSwarmState : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	ZebuSwarmState();
	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;
private:
	void Run() override;
	void publish_state(uint64_t now);
	uORB::Subscription _params{ORB_ID(parameter_update)};
	uORB::Subscription _gps_sub{ORB_ID(vehicle_gps_position)};
	uORB::Subscription _global_sub{ORB_ID(vehicle_global_position)};
	uORB::Subscription _local_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
	uORB::Publication<zebu_swarm_peer_state_s> _state_pub{ORB_ID(zebu_swarm_peer_state_tx)};
	vehicle_global_position_s _global{};
	vehicle_local_position_s _local{};
	vehicle_status_s _status{};
	uint64_t _gps_stamp{0};
	uint64_t _gps_utc{0};
	ZebuSwarmMission _mission;
	uint64_t _last_publish{0};
	uint32_t _published{0};
	bool _position_valid{false};
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::MAV_SYS_ID>) _system_id,
		(ParamFloat<px4::params::ZSW_RATE>) _rate,
		(ParamInt<px4::params::ZSW_MIS_EN>) _mission_enable,
		(ParamInt<px4::params::MAV_FWDEXTSP>) _external_setpoints,
		(ParamInt<px4::params::ZSW_FIRST_SYS>) _first_system,
		(ParamInt<px4::params::ZSW_FLEET_SIZE>) _fleet_size,
		(ParamInt<px4::params::ZSW_RANGE>) _range,
		(ParamFloat<px4::params::ZSW_MAX_AGL>) _max_agl
	)
};
