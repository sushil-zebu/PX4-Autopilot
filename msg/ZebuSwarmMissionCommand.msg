uint64 timestamp # Local reception time, microseconds since boot
uint64 time_utc_usec # Sender UTC microseconds since Unix epoch, zero if unsynchronized
uint8 target_system # Recipient MAV_SYS_ID, zero for broadcast
uint32 mission_id # Nonzero mission execution ID
int32 target_lat # WGS84 latitude, degrees * 1e7
int32 target_lon # WGS84 longitude, degrees * 1e7
int32 target_height # Height above recipient launch surface, millimetres
float32 param1 # Reserved, zero
float32 param2 # Reserved, zero

uint8 ORB_QUEUE_LENGTH = 8
# TOPICS zebu_swarm_mission_command_rx
