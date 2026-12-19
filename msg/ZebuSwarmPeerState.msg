uint64 timestamp # Local publication or reception time, microseconds since boot
uint64 source_timestamp # Sender boot time in microseconds on RX; zero on local TX
uint64 time_utc_usec # UTC microseconds since Unix epoch, zero if unsynchronized
uint8 source_system # MAVLink header system ID on RX
int32 lat # WGS84 latitude, degrees * 1e7
int32 lon # WGS84 longitude, degrees * 1e7
int32 alt # Altitude above mean sea level, millimetres
float32[3] vel_ned # North, east, down velocity, m/s
float32 eph # Horizontal position uncertainty, metres
float32 epv # Vertical position uncertainty, metres
uint32 mission_id
uint16 mission_seq
uint8 mission_state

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
uint8 MISSION_RELEASED = 10
uint8 ORB_QUEUE_LENGTH = 16
# TOPICS zebu_swarm_peer_state_tx zebu_swarm_peer_state_rx
