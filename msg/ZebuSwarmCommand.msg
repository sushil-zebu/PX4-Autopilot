uint64 timestamp          # time since system start (microseconds)

uint8 source_drone_id     # Who sent this command (0 = GCS)
uint8 target_drone_id     # 0 = broadcast to all, 1..N = specific drone
uint8 command             # Command type (see constants below)
uint8 param1              # Command-specific parameter
uint8 param2              # Command-specific parameter

uint8 CMD_NOP = 0
uint8 CMD_ARM = 1
uint8 CMD_DISARM = 2
uint8 CMD_RTL = 3
uint8 CMD_LAND = 4
uint8 CMD_MISSION_START = 5
uint8 CMD_MISSION_ABORT = 6
uint8 CMD_EMERGENCY_STOP = 7
uint8 CMD_MODE_SWITCH = 8