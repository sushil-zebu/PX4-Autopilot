uint64 timestamp # Local receive time, microseconds since boot; not sender wall time
uint8 target_drone_id # MAV_SYS_ID; 0 = broadcast
uint8 command
uint8 param1 # MODE_SWITCH: PX4 custom main mode; otherwise 0
uint8 param2 # MODE_SWITCH: PX4 custom sub mode; otherwise 0
uint16 cmd_seq # GCS sequence shared across links, increment for each new command

uint8 CMD_NOP = 0
uint8 CMD_ARM = 1
uint8 CMD_DISARM = 2
uint8 CMD_RTL = 3
uint8 CMD_LAND = 4
# 5, 6, 7 reserved. No mission control or forced motor stop in this module.
uint8 CMD_MODE_SWITCH = 8

uint8 ORB_QUEUE_LENGTH = 8
# TOPICS zebu_swarm_command_tx zebu_swarm_command_rx
