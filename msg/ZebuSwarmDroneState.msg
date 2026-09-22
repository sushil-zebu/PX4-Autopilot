uint64 timestamp          # time since system start (microseconds)
uint8 drone_id            # Swarm ID: 1..N
float32 x                 # World NED position X (north, metres)
float32 y                 # World NED position Y (east, metres)
float32 z                 # World NED position Z (down, metres; negative = up)
float32 vx                # Velocity X (m/s)
float32 vy                # Velocity Y (m/s)
float32 vz                # Velocity Z (m/s)
uint8 arming_state        # 1=disarmed, 2=armed
uint8 swarm_state         # 0=idle, 1=takeoff, 2=hold, 3=surveying, 4=return, 5=land, 6=done
uint8 num_completed_tasks # Number of valid entries in completed_task_ids (max 16)
uint32[16] completed_task_ids  # Fixed-size array of completed task IDs