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
INSTANCE_IDS = (1, 2, 3)
METRES_PER_DEGREE = 111195.0
PHASES = ('idle', 'ready', 'takeoff', 'staged', 'transit', 'hold', 'return', 'landing', 'complete', 'aborted', 'released')
TERMINAL = {'complete', 'aborted', 'released'}


def load_dialect(out):
    output = out / 'zebu_dialect.py'
    subprocess.run([sys.executable, str(DIALECT / 'pymavlink/tools/mavgen.py'), '--lang', 'Python3',
                    '--wire-protocol', '2.0', '--output', str(output),
                    str(DIALECT / 'message_definitions/v1.0/common.xml')], check=True, stdout=subprocess.DEVNULL)
    spec = importlib.util.spec_from_file_location('zebu_dialect', output)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_states(links, dialect, decoders, systems):
    ready, _, _ = select.select(links, [], [], 0.2)
    for link in ready:
        packet, address = link.recvfrom(65535)
        decoder = decoders.get(address)
        if decoder is None:
            decoder = decoders[address] = dialect.MAVLink(None)
            decoder.robust_parsing = True
        for msg in decoder.parse_buffer(packet) or []:
            if (msg.get_type() == 'ZEBU_SWARM_DRONE_STATE' and msg.get_srcSystem() in systems
                    and all(math.isfinite(value) for value in (msg.alt, msg.eph, *msg.vel_ned))):
                yield msg


def xy(lat, lon, ref_lat, ref_lon):
    north = (lat - ref_lat) * METRES_PER_DEGREE
    east = ((lon - ref_lon + 180) % 360 - 180) * METRES_PER_DEGREE * math.cos(math.radians(ref_lat))
    return east, north


def write_plot(path, tracks, separations, goals, ref, plt):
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
        east, north = xy(lat, lon, *ref)
        map_ax.scatter(east, north, marker='*', s=130, label=f'Goal SYS {system}')
        height_ax.axhline(height, linestyle='--', label=f'Requested height SYS {system}')
    map_ax.set(title='Ground tracks', xlabel='East of mean goal (m)', ylabel='North of mean goal (m)', aspect='equal')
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


def send(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    if not 1 <= args.mission_id <= 0xffffffff or not math.isfinite(args.duration) or args.duration <= 0:
        raise ValueError('Expected a nonzero uint32 mission ID and a positive recording duration')
    instances = tuple(args.instances)
    if len(instances) > 4 or len(set(instances)) != len(instances) or any(not 0 <= i <= 253 for i in instances):
        raise ValueError('Provide one to four distinct PX4 instance numbers from 0 to 253')
    systems = tuple(i + 1 for i in instances)
    # One goal per drone: --goal SYS LAT LON ALT (repeatable); --lat/--lon/--alt fill any drone without one.
    default = (args.lat, args.lon, args.alt) if None not in (args.lat, args.lon, args.alt) else None
    goals = {system: default for system in systems if default}
    for system, lat, lon, alt in args.goal or ():
        if int(system) not in systems:
            raise ValueError(f'--goal SYS {system:g} is not one of the selected SYS IDs {systems}')
        goals[int(system)] = (lat, lon, alt)
    if set(goals) != set(systems):
        raise ValueError(f'Give --lat/--lon/--alt for all, or --goal SYS LAT LON ALT for each of {systems}')
    for system, (lat, lon, alt) in goals.items():
        if not (-90 <= lat <= 90 and -180 <= lon <= 180 and 2 <= alt <= 120):
            raise ValueError(f'SYS {system}: expected valid latitude and longitude and a height in the firmware range of 2–120 m')
    ref = (sum(g[0] for g in goals.values()) / len(goals), sum(g[1] for g in goals.values()) / len(goals))
    # Match px4-rc.mavlink. PX4 shares its remote port 14549 for instances >= 9.
    receive_ports = {i: 14540 + min(i, 9) for i in instances}

    out = args.output or args.session / f'mission_{args.mission_id}_{time.time_ns()}'
    out.mkdir(parents=True, exist_ok=False)
    dialect = load_dialect(out)
    tx = dialect.MAVLink(None, srcSystem=255, srcComponent=190)
    decoders = {}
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
        while time.monotonic() < deadline and len(initial) < len(systems):
            for msg in read_states(links.values(), dialect, decoders, systems):
                if msg.arming_state == 1 and msg.eph <= 1:
                    initial[msg.get_srcSystem()] = msg.alt
        if len(initial) != len(systems):
            missing = set(systems) - initial.keys()
            raise ValueError(f'No valid disarmed Zebu state from MAV_SYS_IDs {sorted(missing)}. '
                             'Check that zebu_swarm is running and that its state stream is enabled on the Offboard link.')

        packets = {system: tx.zebu_swarm_goal_encode(args.mission_id, round(lat * 1e7), round(lon * 1e7), alt,
                                                    dialect.ZEBU_SWARM_MISSION_TYPE_GOTO).pack(tx)
                   for system, (lat, lon, alt) in goals.items()}
        with (out / 'telemetry.csv').open('w', newline='') as stream, (out / 'separation.csv').open('w', newline='') as distances:
            telemetry = csv.writer(stream)
            telemetry.writerow(('time_s', 'sysid', 'mission_id', 'phase', 'lat_deg', 'lon_deg', 'alt_amsl_m',
                                'height_about_launch_m', 'vn_mps', 've_mps', 'vd_mps', 'eph_m'))
            distance_log = csv.writer(distances)
            distance_log.writerow(('time_s', 'sysid_a', 'sysid_b', 'horizontal_m'))
            start = time.monotonic()
            for instance in instances:
                links[receive_ports[instance]].sendto(packets[instance + 1], ('127.0.0.1', 14580 + instance))
            print(f'Sent mission {args.mission_id} to SYS IDs {systems}', flush=True)
            for system, (lat, lon, alt) in goals.items():
                print(f'  SYS {system}: lat {lat:.7f} lon {lon:.7f} height {alt:g} m', flush=True)

            try:
                while time.monotonic() - start < args.duration:
                    for msg in read_states(links.values(), dialect, decoders, systems):
                        system = msg.get_srcSystem()
                        t = time.monotonic() - start
                        lat, lon = msg.lat * 1e-7, msg.lon * 1e-7
                        east, north = xy(lat, lon, *ref)
                        phase = PHASES[msg.swarm_mission_state] if msg.swarm_mission_state < len(PHASES) else 'unknown'
                        above_launch = msg.alt - initial[system]
                        tracks[system].append((t, east, north, above_launch))
                        latest[system] = t, east, north
                        telemetry.writerow((t, system, msg.mission_id, phase, lat, lon, msg.alt, above_launch,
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

    write_plot(out / 'flight.png', tracks, separations, goals, ref, plt)
    print(f'Final phases: {phases}. Plot and CSV files: {out}', flush=True)
    good_end = 'complete' in phases.values() and all(phases.get(system) in ('complete', 'released') for system in systems)
    return 0 if good_end else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest='action', required=True)
    goal = subcommands.add_parser('send', help='Upload one goal and record telemetry and separation')
    goal.add_argument('--lat', type=float, help='Goal latitude for every drone without its own --goal')
    goal.add_argument('--lon', type=float, help='Goal longitude for every drone without its own --goal')
    goal.add_argument('--alt', type=float, help='Height above launch in metres for every drone without its own --goal')
    goal.add_argument('--goal', type=float, nargs=4, action='append', metavar=('SYS', 'LAT', 'LON', 'ALT'),
                      help='Individual goal for one MAV_SYS_ID; repeat for each drone')
    goal.add_argument('--mission-id', type=int, default=int(time.time()))
    goal.add_argument('--duration', type=float, default=120)
    goal.add_argument('--output', type=Path, help='New directory for logs and figure')
    goal.add_argument('--session', type=Path, default=REPO / 'build/zebu_swarm')
    goal.add_argument('--instances', type=int, nargs='+', default=INSTANCE_IDS, metavar='N',
                      help='PX4 -i instance numbers. Default: 1 2 3')
    args = parser.parse_args()
    try:
        return send(args)
    except (OSError, ValueError, ImportError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    sys.exit(main())
