uint64 timestamp # Local PX4 publication/receive time, microseconds since boot
uint64 source_timestamp # Sender boot timestamp for an RX sample, microseconds
uint32 mission_id # Active goal identifier, or 0 when idle
uint32 mission_signature # Fingerprint of the goal and fleet configuration
uint32 formation_signature # Fingerprint of the agreed launch positions, or 0 while collecting them
int32 launch_lat # Frozen launch latitude, WGS84 degrees * 1e7
int32 launch_lon # Frozen launch longitude, WGS84 degrees * 1e7
uint8 drone_id # MAVLink header system ID, NOT the radio node ID
int32 lat # WGS84 latitude, degrees * 1e7
int32 lon # WGS84 longitude, degrees * 1e7
float32 alt # Fused altitude above mean sea level, metres (NOT AGL)
float32[3] vel_ned # North, east, down velocity, m/s
float32 eph # Horizontal position uncertainty, metres
float32 epv # Vertical position uncertainty, metres
uint8 arming_state # PX4 VehicleStatus arming state
uint8 swarm_mission_state # Onboard mission phase

uint8 MISSION_IDLE = 0
uint8 MISSION_READY = 1
uint8 MISSION_TAKEOFF = 2
uint8 MISSION_STAGED = 3
uint8 MISSION_TRANSIT = 4
uint8 MISSION_HOLD = 5
uint8 MISSION_RETURN = 6
uint8 MISSION_LANDING = 7
uint8 MISSION_COMPLETE = 8
uint8 MISSION_ABORTED = 9
uint8 MISSION_RELEASED = 10 # Pilot took over this aircraft

uint8 ORB_QUEUE_LENGTH = 16
# TOPICS zebu_swarm_drone_state_tx zebu_swarm_drone_state_rx
