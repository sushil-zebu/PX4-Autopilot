uint64 timestamp # Local PX4 publication/receive time, microseconds since boot
uint8 drone_id # MAVLink header system ID, NOT the radio node ID
int32 lat # WGS84 latitude, degrees * 1e7
int32 lon # WGS84 longitude, degrees * 1e7
float32 alt # Fused altitude above mean sea level, metres (NOT AGL)
float32[3] vel_ned # North, east, down velocity, m/s
float32 eph # Horizontal position uncertainty, metres
float32 epv # Vertical position uncertainty, metres
uint8 arming_state # PX4 VehicleStatus arming state
uint8 swarm_state # 0 = unknown/idle; firmware does not infer ROS mission state

uint8 ORB_QUEUE_LENGTH = 16
# TOPICS zebu_swarm_drone_state_tx zebu_swarm_drone_state_rx
