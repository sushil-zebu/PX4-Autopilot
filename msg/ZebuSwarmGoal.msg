uint64 timestamp # Local PX4 receive time in microseconds since boot
uint32 mission_id # Nonzero identifier for this run, unchanged on retransmission
int32 target_lat # Formation center latitude, WGS84 degrees * 1e7
int32 target_lon # Formation center longitude, WGS84 degrees * 1e7
float32 target_height_agl # Height above this vehicle's launch surface, metres
uint8 mission_type # 1 = GoTo
uint8 target_system

uint8 MISSION_TYPE_GOTO = 1
uint8 ORB_QUEUE_LENGTH = 8
# TOPICS zebu_swarm_goal_rx
