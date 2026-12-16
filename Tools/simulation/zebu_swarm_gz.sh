#!/usr/bin/env bash
# Run three PX4 px4_sitl_default instances in one Gazebo world, each in its own
# tmux window, visible in QGroundControl on UDP 14550.
set -euo pipefail

tool_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$tool_dir/../.." && pwd)
build="$repo/build/px4_sitl_default"
session="$repo/build/zebu_swarm_gazebo"
sides=(12 15 8)          # launch triangle AB BC CA, metres
model="gz_x500"
autostart=4001
headless=false
fresh=false
setup=true
qgc=""
tmux_name="zebu"
stop=false
instances=(1 2)        # PX4 -i values -> MAV_SYS_ID 2 3 4

# Typed into every pxh> once the instance is up. {N} = instance, {SYS} = sysid.
# Edit to match your module. Lines that fail (e.g. "already running") are harmless.
setup_cmds=(
	"param set MAV_FWDEXTSP 0"
	"param set COM_RC_IN_MODE 4"
	"param set NAV_RCL_ACT 0"
	"param set NAV_DLL_ACT 0"
	"param set ZSW_FIRST_SYS 2"
	"param set ZSW_FLEET_SIZE ${#instances[@]}"
	"param set ZSW_MIS_EN 1"
	"zebu_swarm start"
	"mavlink stream -u 1458{N} -s ZEBU_SWARM_DRONE_STATE -r 5"
	"mavlink stream -u 1458{N} -s POSITION_TARGET_LOCAL_NED -r 5"
	"zebu_swarm status"
)

usage() {
	cat <<'EOF'
Usage: zebu_swarm_gazebo.sh [--headless] [--build DIR] [--session DIR] [--sides AB BC CA]
                            [--model NAME] [--autostart ID] [--fresh] [--no-setup]
                            [--qgc PATH] [--name TMUX_SESSION] [--stop]

Starts the Gazebo server, then PX4 instances 1, 2, 3 (MAV_SYS_ID 2, 3, 4) as
  PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_MODEL_POSE=x,y build/px4_sitl_default/bin/px4 -i N
placed on a triangle with sides AB=12, BC=15, CA=8 m (A at 0,0, B on +x).

tmux windows:  0 gazebo | 1 sys2 | 2 sys3 | 3 sys4 | 4 monitor | 5 gazebo-gui | 6 qgc
Switch: Ctrl-b 1..4 (Ctrl-b w lists)   Detach: Ctrl-b d   Re-attach: tmux attach -t zebu
Stop everything: zebu_swarm_gazebo.sh --stop

  --fresh      delete saved parameters of the instances before starting
  --no-setup   do not type the setup commands (setup_cmds in this script)
  --qgc PATH   also start QGroundControl (AppImage) in window 6

QGroundControl: each instance sends its GCS link to 127.0.0.1:14550; open QGC
on this PC and pick the drone in the vehicle dropdown of the top toolbar.
EOF
}

while (($#)); do
	case "$1" in
		--headless) headless=true; shift ;;
		--fresh) fresh=true; shift ;;
		--no-setup) setup=false; shift ;;
		--build|--session|--qgc|--name|--model|--autostart)
			if (($# < 2)); then usage >&2; exit 2; fi
			case $1 in
				--build) build=$2 ;;
				--session) session=$2 ;;
				--qgc) qgc=$2 ;;
				--name) tmux_name=$2 ;;
				--model) model=$2 ;;
				--autostart) autostart=$2 ;;
			esac
			shift 2 ;;
		--sides)
			if (($# < 4)); then usage >&2; exit 2; fi
			sides=("$2" "$3" "$4")
			shift 4 ;;
		--stop) stop=true; shift ;;
		-h|--help) usage; exit 0 ;;
		*) printf 'Unknown argument: %s\n' "$1" >&2; usage >&2; exit 2 ;;
	esac
done

build=$(cd -- "$build" 2>/dev/null && pwd || printf '%s' "$build")
px4_bin="$build/bin/px4"
partition_prefix="zebu_swarm_${UID}_${tmux_name}"
partition="${partition_prefix}_$$"
partition_file="$session/gazebo.partition"

stop_all() {
	local old_partition=$partition_prefix pid
	if [[ -r $partition_file ]]; then
		read -r old_partition <"$partition_file" || true
	fi
	tmux kill-session -t "$tmux_name" 2>/dev/null || true
	if [[ $old_partition != "$partition_prefix" && $old_partition != "${partition_prefix}_"* ]]; then
		return
	fi
	for pid in $(pgrep -x px4 || true) $(pgrep -f 'gz sim' || true); do
		if grep -Fzxq -- "GZ_PARTITION=$old_partition" "/proc/$pid/environ" 2>/dev/null; then
			kill -TERM "$pid" 2>/dev/null || true
		fi
	done
}

if [[ $stop == true ]]; then
	stop_all
	printf 'Stopped tmux session %s, its PX4 instances and Gazebo.\n' "$tmux_name"
	exit 0
fi

command -v tmux >/dev/null || { printf 'tmux is required: sudo apt install tmux\n' >&2; exit 1; }

if [[ ! -x $px4_bin || ! -x $build/bin/px4-gz_bridge || ! -r $build/rootfs/gz_env.sh ]]; then
	printf 'Gazebo-enabled PX4 SITL build missing in %s. Build with: make px4_sitl_default\n' "$build" >&2
	exit 1
fi

if ! command -v gz >/dev/null || ! gz sim --versions >/dev/null 2>&1; then
	printf 'Gazebo Sim (gz sim) is required.\n' >&2
	exit 1
fi

if [[ -n $qgc && ! -x $qgc ]]; then
	printf 'QGroundControl not executable: %s (chmod +x it)\n' "$qgc" >&2
	exit 1
fi

if tmux has-session -t "$tmux_name" 2>/dev/null; then
	printf 'tmux session %s already running. Attach: tmux attach -t %s   Stop: %s --stop\n' \
		"$tmux_name" "$tmux_name" "$0" >&2
	exit 1
fi

if pgrep -f -- "^$px4_bin( |$)" >/dev/null; then
	printf 'PX4 instances from %s are already running (ports would clash). Stop them first: %s --stop\n' \
		"$build" "$0" >&2
	exit 1
fi

# Launch positions: A=(0,0), B=(AB,0), C from the three side lengths.
read -r -a poses < <(python3 - "${sides[@]}" <<'EOF'
import math, sys
ab, bc, ca = map(float, sys.argv[1:4])
if not (ab + bc > ca and bc + ca > ab and ca + ab > bc):
    sys.exit("sides do not form a triangle")
x = (ca * ca - bc * bc + ab * ab) / (2 * ab)
y = math.sqrt(max(0.0, ca * ca - x * x))
print(f"0,0 {ab:g},0 {x:.3f},{y:.3f}")
EOF
) || { printf 'Invalid --sides %s\n' "${sides[*]}" >&2; exit 2; }

mkdir -p -- "$session"
session=$(cd -- "$session" && pwd)
printf '%s\n' "$partition" >"$partition_file"
world_template="${PX4_GZ_WORLDS:-$repo/Tools/simulation/gz/worlds}/default.sdf"
world_file="$session/zebu-world.sdf"
# Keep the standard world origin and visuals. Use solid ground for repeatable
# landing contact on Gazebo installations that let X500s cross the plane.
python3 - "$world_template" "$world_file" <<'EOF'
import sys
import xml.etree.ElementTree as ET

world = ET.parse(sys.argv[1])
collision = world.find("./world/model[@name='ground_plane']/link/collision")
geometry = collision.find('geometry')
geometry.remove(geometry.find('plane'))
ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = '500 500 1'
ET.SubElement(collision, 'pose').text = '0 0 -0.5 0 0 0'
world.write(sys.argv[2], encoding='utf-8', xml_declaration=True)
EOF

if [[ $fresh == true ]]; then
	for instance in "${instances[@]}"; do
		rm -f -- "$build/rootfs/$instance"/parameters*.bson
	done
fi

# tmux windows inherit the tmux server's environment, so each window sources this.
env_file="$session/env.sh"
{
	printf 'export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-}\n'
	printf 'export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}\n'
	printf 'source %q\n' "$build/rootfs/gz_env.sh"
	printf 'export GZ_PARTITION=%q\n' "$partition"
	printf 'export PX4_GZ_WORLD=default\n'
} >"$env_file"
# shellcheck source=/dev/null
source "$env_file"

# Logged, non-interactive command; window stays open after exit.
window_cmd() {
	local log=$1
	shift
	local cmd
	printf -v cmd '%q ' "$@"
	printf 'source %q; %s 2>&1 | tee %q; echo; echo "[exited - press Enter to close]"; read -r' \
		"$env_file" "$cmd" "$log"
}

tmux new-session -d -s "$tmux_name" -n gazebo -c "$repo" \
	"bash -c $(printf '%q' "$(window_cmd "$session/gazebo-server.log" gz sim -r -s "$world_file")")"
tmux set-option -t "$tmux_name" mouse on >/dev/null
tmux set-option -t "$tmux_name" history-limit 50000 >/dev/null

printf 'Waiting for the Gazebo world'
ready=false
for ((attempt = 0; attempt < 30; attempt++)); do
	if ! tmux has-session -t "$tmux_name" 2>/dev/null; then break; fi
	if gz service -i --service /world/default/scene/info 2>/dev/null | grep -q 'Service providers'; then
		ready=true
		break
	fi
	printf '.'
	sleep 1
done
printf '\n'
if [[ $ready != true ]]; then
	printf 'Gazebo world did not start. See %s/gazebo-server.log\n' "$session" >&2
	exit 1
fi

if [[ $headless == false ]]; then
	tmux new-window -d -t "$tmux_name:5" -n gazebo-gui \
		"bash -c $(printf '%q' "$(window_cmd "$session/gazebo-gui.log" gz sim -g)")"
fi

for idx in "${!instances[@]}"; do
	instance=${instances[$idx]}
	sysid=$((instance + 1))
	pose=${poses[$idx]}
	# PX4 shell needs a real terminal: no pipe. PX4 itself writes a log per
	# instance under build/px4_sitl_default/rootfs/<N>/log.
	px4_cmd=$(printf 'source %q; cd %q; PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=%q PX4_SIM_MODEL=%q PX4_GZ_MODEL_POSE=%q %q -i %q; echo; echo "[PX4 exited - press Enter to close]"; read -r' \
		"$env_file" "$repo" "$autostart" "$model" "$pose,0.2,0,0,0" "$px4_bin" "$instance")
	tmux new-window -d -t "$tmux_name:$((idx + 1))" -n "sys$sysid" -c "$build" \
		"bash -c $(printf '%q' "$px4_cmd")"
	printf 'PX4 instance %s (sysid %s) at x,y = %s\n' "$instance" "$sysid" "$pose"
	sleep 3  # stagger so each model spawns before the next instance starts
done

# Monitor: command typed in, press Enter to run it.
monitor="$tool_dir/zebu_sitl_test.py"
tmux new-window -d -t "$tmux_name:4" -n monitor -c "$tool_dir"
sleep 1
if [[ -r $monitor ]]; then
	tmux send-keys -t "$tmux_name:monitor" \
		"python3 $(printf '%q' "$monitor") --instances ${instances[*]} --no-goal" ""
else
	tmux send-keys -t "$tmux_name:monitor" \
		"# put zebu_sitl_test.py in $tool_dir, then: python3 zebu_sitl_test.py --instances ${instances[*]} --no-goal" ""
fi

if [[ -n $qgc ]]; then
	tmux new-window -d -t "$tmux_name:6" -n qgc \
		"bash -c $(printf '%q' "$(window_cmd "$session/qgc.log" "$qgc")")"
fi

# Type the setup commands into each pxh> once PX4 reports it is up.
if [[ $setup == true ]]; then
	(
		for idx in "${!instances[@]}"; do
			instance=${instances[$idx]}
			sysid=$((instance + 1))
			win="$tmux_name:sys$sysid"
			for ((t = 0; t < 90; t++)); do
				if tmux capture-pane -p -S -500 -t "$win" 2>/dev/null | grep -q 'Ready for takeoff'; then
					break
				fi
				sleep 1
			done
			for line in "${setup_cmds[@]}"; do
				line=${line//\{N\}/$instance}
				line=${line//\{SYS\}/$sysid}
				tmux send-keys -t "$win" "$line" Enter 2>/dev/null || true
				sleep 0.3
			done
			Keep the default GCS and Offboard links. Use the two remaining
			MAVLink channels to exchange state directly with the other PX4s.
			for peer in "${instances[@]}"; do
				if [[ $peer == "$instance" ]]; then continue; fi
				local_port=$((30100 + 10 * instance + peer))
				remote_port=$((30100 + 10 * peer + instance))
				tmux send-keys -t "$win" \
					"mavlink start -u $local_port -o $remote_port -t 127.0.0.1 -m custom -r 100000" Enter 2>/dev/null || true
				sleep 0.3
				tmux send-keys -t "$win" "mavlink stream -u $local_port -s ZEBU_SWARM_DRONE_STATE -r 5"
			done
		done
	) >/dev/null 2>&1 &
	disown
fi

printf 'Started in tmux session %s.\n' "$tmux_name"
printf 'Windows: 0 gazebo | 1 sys2 | 2 sys3 | 3 sys4 | 4 monitor%s%s\n' \
	"$([[ $headless == false ]] && echo ' | 5 gazebo-gui')" "$([[ -n $qgc ]] && echo ' | 6 qgc')"
printf 'Switch: Ctrl-b 1..4   Detach: Ctrl-b d   Stop: %s --stop\n' "$0"
printf 'QGroundControl on this PC (UDP 14550) shows all three; pick one in the vehicle dropdown.\n'
sleep 1

tmux select-window -t "$tmux_name:1"
if [[ ! -t 0 || ! -t 1 ]]; then
	printf 'Attach from a terminal with: tmux attach -t %s\n' "$tmux_name"
elif [[ -n ${TMUX:-} ]]; then
	tmux switch-client -t "$tmux_name"
else
	tmux attach -t "$tmux_name"
fi
