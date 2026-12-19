/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "ZebuSwarmState.hpp"
#include "SwarmTime.hpp"
#include <px4_platform_common/log.h>
#include <cmath>

using namespace time_literals;
ModuleBase::Descriptor ZebuSwarmState::desc{task_spawn, custom_command, print_usage};

ZebuSwarmState::ZebuSwarmState() : ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default) {}

void ZebuSwarmState::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	parameter_update_s change{};

	if (_params.update(&change)) {
		updateParams();
	}

	_global_sub.update(&_global);
	_local_sub.update(&_local);
	_status_sub.update(&_status);
	const uint64_t now = hrt_absolute_time();
	const ZebuSwarmMission::Config config{_first_system.get(), _fleet_size.get(), _range.get(), _max_agl.get()};
	_mission.update(_mission_enable.get() && !_external_setpoints.get(), config, _global, _local, _status);
	const float rate = fmaxf(1.f, fminf(20.f, _rate.get()));

	if (now - _last_publish >= static_cast<uint64_t>(1000000.f / rate)) {
		publish_state(now);
		_last_publish = now;
	}
}

void ZebuSwarmState::publish_state(uint64_t now)
{
	sensor_gps_s gps{};

	if (_gps_sub.update(&gps)) {
		const int64_t sample_time = static_cast<int64_t>(gps.timestamp) + gps.timestamp_time_relative;
		_gps_stamp = sample_time > 0 ? static_cast<uint64_t>(sample_time) : 0;
		_gps_utc = gps.time_utc_usec;
	}

	_position_valid = zebu::fresh(_global.timestamp, now, 1000000) &&
			  zebu::fresh(_local.timestamp, now, 1000000) &&
			  _global.lat_lon_valid && _global.alt_valid && _local.v_xy_valid && _local.v_z_valid &&
			  PX4_ISFINITE(_global.lat) && fabs(_global.lat) <= 90.0 &&
			  PX4_ISFINITE(_global.lon) && fabs(_global.lon) <= 180.0 &&
			  PX4_ISFINITE(_global.alt) && PX4_ISFINITE(_global.eph) && _global.eph >= 0.f &&
			  PX4_ISFINITE(_global.epv) && _global.epv >= 0.f &&
			  PX4_ISFINITE(_local.vx) && PX4_ISFINITE(_local.vy) && PX4_ISFINITE(_local.vz);

	// An integer altitude cannot represent NaN. Never publish a synthetic zero fix.
	if (!_position_valid || fabsf(_global.alt) >= INT32_MAX / 1000.f) {
		_position_valid = false;
		return;
	}

	zebu_swarm_peer_state_s state{};
	state.timestamp = now;
	state.source_system = _system_id.get();

	if (_gps_utc != 0 && zebu::fresh(_gps_stamp, now, 1000000)) {
		state.time_utc_usec = _gps_utc + (now - _gps_stamp);
	}

	state.lat = static_cast<int32_t>(llround(_global.lat * 1e7));
	state.lon = static_cast<int32_t>(llround(_global.lon * 1e7));
	state.alt = lroundf(_global.alt * 1000.f);
	state.eph = _global.eph;
	state.epv = _global.epv;
	state.vel_ned[0] = _local.vx;
	state.vel_ned[1] = _local.vy;
	state.vel_ned[2] = _local.vz;
	_mission.report(state);

	if (_state_pub.publish(state)) {
		++_published;
	}
}

int ZebuSwarmState::task_spawn(int argc, char *argv[])
{
	ZebuSwarmState *instance = new ZebuSwarmState();

	if (!instance) {
		return PX4_ERROR;
	}

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;
	instance->ScheduleOnInterval(50000_us);
	return PX4_OK;
}

int ZebuSwarmState::print_status()
{
	PX4_INFO("sysid=%d published=%u position=%s missions=%s", (int)_system_id.get(),
		 (unsigned)_published, _position_valid ? "valid" : "invalid/no fix",
		 _mission_enable.get() ? "enabled" : "disabled");
	_mission.print_status();

	if (_mission_enable.get() && _external_setpoints.get()) {
		PX4_WARN("Mission blocked by MAV_FWDEXTSP");
	}

	return 0;
}

int ZebuSwarmState::custom_command(int argc, char *argv[]) { return print_usage("unknown command"); }

int ZebuSwarmState::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION("Native swarm telemetry and opt-in onboard GoTo missions.");
	PRINT_MODULE_USAGE_NAME("zebu_swarm", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int zebu_swarm_main(int argc, char *argv[])
{
	return ModuleBase::main(ZebuSwarmState::desc, argc, argv);
}

