#!/usr/bin/env python3
"""Send a Zebu goal to running PX4 SITL instances and record their telemetry."""

import argparse
from contextlib import ExitStack
import csv
import importlib.util
import itertools
import math
from pathlib import Path
import select
import socket
import subprocess
import sys
import time


REPO = Path(__file__).resolve().parents[2]
DIALECT = REPO / 'src/modules/mavlink/mavlink'
DEFAULT_XML = DIALECT / 'message_definitions/v1.0/common.xml'
INSTANCE_IDS = (1, 2)
METRES_PER_DEGREE = 111195.0
PHASES = ('idle', 'ready', 'takeoff', 'staged', 'transit', 'hold', 'return', 'landing', 'complete', 'aborted', 'released')
TERMINAL = {'complete', 'aborted', 'released'}


def load_dialect(out, xml_path=DEFAULT_XML):
    xml_path = xml_path.expanduser().resolve()
    if not xml_path.is_file():
        raise FileNotFoundError(f'MAVLink XML not found: {xml_path}')
    mavgen = xml_path.parents[2] / 'pymavlink/tools/mavgen.py'
    if not mavgen.is_file():
        raise FileNotFoundError(f'mavgen.py not found: {mavgen}')
    output = out / 'zebu_dialect.py'
    subprocess.run([sys.executable, str(mavgen), '--lang', 'Python3',
                    '--wire-protocol', '2.0', '--output', str(output),
                    str(xml_path)], check=True, stdout=subprocess.DEVNULL)
    spec = importlib.util.spec_from_file_location('zebu_dialect', output)
    if spec is None or spec.loader is None:
        raise ImportError('Could not load generated MAVLink dialect')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not all(hasattr(module.MAVLink, name) for name in
               ('zebu_swarm_command_encode', 'zebu_swarm_peer_state_encode')):
        raise ImportError('Dialect must define ZEBU_SWARM_COMMAND and ZEBU_SWARM_PEER_STATE')
    return module


def command_packet(tx, mission_id, target_system, lat, lon, height):
    packet = tx.zebu_swarm_command_encode(
        target_system=target_system, time_utc_usec=0, mission_id=mission_id,
        target_lat=round(lat * 1e7), target_lon=round(lon * 1e7),
        target_height=round(height * 1000), param1=0.0, param2=0.0).pack(tx)
    # pack() does not advance the sequence as MAVLink.send() would.
    tx.seq = (tx.seq + 1) % 256
    return packet


def read_states(links, dialect, decoders, systems, disarmed):
    ready, _, _ = select.select(links, [], [], 0.2)
    for link in ready:
        packet, address = link.recvfrom(65535)
        decoder = decoders.get(address)
        if decoder is None:
            decoder = decoders[address] = dialect.MAVLink(None)
            decoder.robust_parsing = True
        for msg in decoder.parse_buffer(packet) or []:
            system = msg.get_srcSystem()
            if system not in systems:
                continue
            if (msg.get_type() == 'HEARTBEAT' and msg.autopilot == dialect.MAV_AUTOPILOT_PX4
                    and msg.get_srcComponent() == dialect.MAV_COMP_ID_AUTOPILOT1):
                if msg.base_mode & dialect.MAV_MODE_FLAG_SAFETY_ARMED:
                    disarmed.pop(system, None)
                else:
                    disarmed[system] = time.monotonic()
            elif (msg.get_type() == 'ZEBU_SWARM_PEER_STATE' and msg.timestamp > 0
                  and 0 <= msg.eph and 0 <= msg.epv
                  and all(math.isfinite(value) for value in (msg.epv, msg.eph, *msg.vel_ned))):
                yield msg


def xy(lat, lon, ref_lat, ref_lon):
    north = (lat - ref_lat) * METRES_PER_DEGREE
    east = ((lon - ref_lon + 180) % 360 - 180) * METRES_PER_DEGREE * math.cos(math.radians(ref_lat))
    return east, north


def write_plot(path, tracks, separations, goals, reference, plt):
    fig, (map_ax, height_ax, distance_ax) = plt.subplots(1, 3, figsize=(15, 5), constrained_layout=True)
    for system, track in tracks.items():
        if not track:
            continue
        t, east, north, above_launch = zip(*track)
        label = f'SYS {system}'
        map_ax.plot(east, north, label=label)
        map_ax.scatter(east[0], north[0], color=map_ax.lines[-1].get_color(), s=18)
        height_ax.plot(t, above_launch, label=label)
    for system, (lat, lon, height) in goals.items():
        label = f'SYS {system} goal' if system else 'Formation center'
        map_ax.scatter(*xy(lat, lon, *reference), marker='*', s=130, label=label)
        height_ax.axhline(height, linestyle='--', label=label)
    map_ax.set(title='Ground tracks', xlabel='East of reference (m)', ylabel='North of reference (m)', aspect='equal')
    height_ax.set(title='Estimated height', xlabel='Time after send (s)', ylabel='Height above launch (m)')
    for pair, values in separations.items():
        if values:
            t, distance = zip(*values)
            distance_ax.plot(t, distance, label=f'{pair[0]}–{pair[1]}')
    distance_ax.axhline(5, color='black', linestyle='--', label='5 m baseline')
    distance_ax.set(title='Estimated peer separation', xlabel='Time after send (s)', ylabel='Horizontal distance (m)')
    for ax in (map_ax, height_ax, distance_ax):
        ax.grid(alpha=0.25)
        ax.legend()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def mission_goals(args, systems):
    shared = (args.lat, args.lon, args.alt)
    if args.goal:
        if any(value is not None for value in shared):
            raise ValueError('Use either --goal per system or --lat --lon --alt for the formation center')
        goals = {}
        for raw_id, lat, lon, alt in args.goal:
            system = int(raw_id)
            if (system != 0 and system not in systems) or system in goals:
                raise ValueError(f'Unexpected or duplicate SYS ID {system}')
            goals[system] = (float(lat), float(lon), float(alt))
        if 0 in goals and len(goals) != 1:
            raise ValueError('SYS 0 (formation center) cannot be combined with individual goals')
        if 0 not in goals and set(goals) != set(systems):
            raise ValueError(f'Provide one --goal SYS LAT LON ALT for each of {systems}')
    else:
        if None in shared:
            raise ValueError('Supply --lat --lon --alt for the shared center or --goal for each aircraft')
        goals = {0: shared}

    for lat, lon, alt in goals.values():
        if not (-90 <= lat <= 90 and -180 <= lon <= 180 and 2 <= alt <= 120):
            raise ValueError('Expected valid latitude and longitude and height of 2–120 m above launch')
    return goals


def send(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    if not 1 <= args.mission_id <= 0xffffffff or not math.isfinite(args.duration) or args.duration <= 0:
        raise ValueError('Expected a nonzero uint32 mission ID and a positive recording duration')
    instances = tuple(args.instances)
    if (not 1 <= len(instances) <= 4 or len(set(instances)) != len(instances)
            or any(not 0 <= i <= 253 for i in instances)
            or sorted(instances) != list(range(min(instances), min(instances) + len(instances)))):
        raise ValueError('Provide one to four contiguous PX4 instance numbers from 0 to 253, matching the firmware roster')
    systems = tuple(i + 1 for i in instances)
    goals = mission_goals(args, systems)
    reference = (sum(g[0] for g in goals.values()) / len(goals), sum(g[1] for g in goals.values()) / len(goals))
    # Match px4-rc.mavlink. PX4 shares its remote port 14549 for instances >= 9.
    receive_ports = {i: 14540 + min(i, 9) for i in instances}

    out = args.output or args.session / f'mission_{args.mission_id}_{time.time_ns()}'
    out.mkdir(parents=True, exist_ok=False)
    dialect = load_dialect(out)
    tx = dialect.MAVLink(None, srcSystem=255, srcComponent=190)
    decoders = {}
    disarmed = {}
    tracks = {system: [] for system in systems}
    separations = {pair: [] for pair in itertools.combinations(systems, 2)}
    phases = {}
    latest = {}
    initial = {}
    ports = sorted(set(receive_ports.values()))
    print(f'Waiting for disarmed SYS IDs {systems} on localhost UDP {ports}. Logs: {out}', flush=True)

    with ExitStack() as stack:
        links = {}
        for port in ports:
            link = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            try:
                link.bind(('127.0.0.1', port))
            except OSError as error:
                raise OSError(f'Cannot listen on SITL Offboard UDP port {port}: {error}') from error
            links[port] = link
        deadline = time.monotonic() + 15
        seen = {}
        while time.monotonic() < deadline:
            for msg in read_states(links.values(), dialect, decoders, systems, disarmed):
                system = msg.get_srcSystem()
                if msg.eph <= 1:
                    seen[system] = time.monotonic(), msg.alt / 1000.0
                else:
                    seen.pop(system, None)
            now = time.monotonic()
            initial = {system: alt for system, (stamp, alt) in seen.items()
                       if now - stamp < 2 and system in disarmed and now - disarmed[system] < 2}
            if len(initial) == len(systems):
                break
        if len(initial) != len(systems):
            missing = set(systems) - initial.keys()
            raise ValueError(f'No valid disarmed Zebu state from MAV_SYS_IDs {sorted(missing)}. '
                             'Check the PX4 heartbeat and ZEBU_SWARM_PEER_STATE streams on the Offboard link.')

        with (out / 'telemetry.csv').open('w', newline='') as stream, (out / 'separation.csv').open('w', newline='') as distances:
            telemetry = csv.writer(stream)
            telemetry.writerow(('time_s', 'sysid', 'mission_id', 'phase', 'lat_deg', 'lon_deg', 'alt_amsl_m',
                                'height_about_launch_m', 'vn_mps', 've_mps', 'vd_mps', 'eph_m'))
            distance_log = csv.writer(distances)
            distance_log.writerow(('time_s', 'sysid_a', 'sysid_b', 'horizontal_m'))
            start = time.monotonic()
            for instance in instances:
                target = 0 if 0 in goals else instance + 1
                lat, lon, height = goals[target]
                packet = command_packet(tx, args.mission_id, target, lat, lon, height)
                links[receive_ports[instance]].sendto(packet, ('127.0.0.1', 14580 + instance))
            print(f'Sent mission {args.mission_id} to SYS IDs {systems}', flush=True)

            try:
                while time.monotonic() - start < args.duration:
                    for msg in read_states(links.values(), dialect, decoders, systems, disarmed):
                        system = msg.get_srcSystem()
                        t = time.monotonic() - start
                        lat, lon = msg.lat * 1e-7, msg.lon * 1e-7
                        east, north = xy(lat, lon, *reference)
                        phase = PHASES[msg.mission_state] if msg.mission_state < len(PHASES) else 'unknown'
                        alt_amsl = msg.alt / 1000.0
                        above_launch = alt_amsl - initial[system]
                        tracks[system].append((t, east, north, above_launch))
                        latest[system] = t, east, north
                        telemetry.writerow((t, system, msg.mission_id, phase, lat, lon, alt_amsl, above_launch,
                                            *msg.vel_ned, msg.eph))
                        if msg.mission_id == args.mission_id and phases.get(system) != phase:
                            phases[system] = phase
                            print(f'{t:6.1f}s SYS {system}: {phase}', flush=True)
                        for pair in separations:
                            if system in pair and all(peer in latest and t - latest[peer][0] <= 1 for peer in pair):
                                a, b = (latest[peer] for peer in pair)
                                distance = math.hypot(a[1] - b[1], a[2] - b[2])
                                separations[pair].append((t, distance))
                                distance_log.writerow((t, *pair, distance))
                    stream.flush()
                    distances.flush()
                    if all(phases.get(system) in TERMINAL for system in systems):
                        break
            except KeyboardInterrupt:
                print('Recording stopped by operator', flush=True)

    write_plot(out / 'flight.png', tracks, separations, goals, reference, plt)
    print(f'Final phases: {phases}. Plot and CSV files: {out}', flush=True)
    good_end = 'complete' in phases.values() and all(phases.get(system) in ('complete', 'released') for system in systems)
    return 0 if good_end else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest='action', required=True)
    goal = subcommands.add_parser('send', help='Send a formation center or individual goals and record telemetry')
    goal.add_argument('--goal', nargs=4, action='append', metavar=('SYS', 'LAT', 'LON', 'ALT'),
                      help='Repeat for each aircraft for individual destinations')
    goal.add_argument('--lat', type=float, help='Formation center latitude')
    goal.add_argument('--lon', type=float, help='Formation center longitude')
    goal.add_argument('--alt', type=float, help='Height above launch in metres')
    goal.add_argument('--mission-id', type=int, default=int(time.time()))
    goal.add_argument('--duration', type=float, default=300, help='Maximum recording time in seconds (default: 300)')
    goal.add_argument('--output', type=Path, help='New directory for logs and figure')
    goal.add_argument('--session', type=Path, default=REPO / 'build/zebu_swarm')
    goal.add_argument('--instances', type=int, nargs='+', default=INSTANCE_IDS, metavar='N',
                      help='PX4 -i instance numbers, matching the firmware roster. Default: 1 2')
    args = parser.parse_args()
    try:
        return send(args)
    except (OSError, ValueError, ImportError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    sys.exit(main())
