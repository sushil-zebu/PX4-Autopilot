#!/usr/bin/env python3
"""Send onboard Zebu GoTo assignments or monitor state over a serial radio.

SYS 0 assigns a formation center; addressed goals assign individual destinations.
All aircraft in ZSW_FIRST_SYS / ZSW_FLEET_SIZE must receive the same mission ID.
Heights are metres above each aircraft's launch surface, limited by ZSW_MAX_AGL
(15 m by default). A send can arm and launch the aircraft through the onboard mission.
"""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from zebu_swarm import DEFAULT_XML, PHASES, command_packet, load_dialect, mission_goals


DEFAULT_DEVICE = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def read_states(port, decoder, systems):
    packet = port.read(port.in_waiting or 1)
    for msg in decoder.parse_buffer(packet) or []:
        if msg.get_type() == 'ZEBU_SWARM_PEER_STATE' and msg.get_srcSystem() in systems and msg.timestamp > 0:
            yield msg


def report(msg):
    phase = PHASES[msg.mission_state] if msg.mission_state < len(PHASES) else 'unknown'
    print(f'SYS {msg.get_srcSystem()}: mission={msg.mission_id} phase={phase} '
          f'lat={msg.lat * 1e-7:.7f} lon={msg.lon * 1e-7:.7f} '
          f'alt_amsl={msg.alt * 0.001:.2f} m eph={msg.eph:.2f} m', flush=True)


def run(args, serial):
    systems = tuple(args.systems)
    if (not 1 <= len(systems) <= 4 or len(set(systems)) != len(systems)
            or any(not 1 <= system <= 254 for system in systems)
            or sorted(systems) != list(range(min(systems), min(systems) + len(systems)))):
        raise ValueError('--systems must be 1–4 contiguous SYS IDs in 1..254, matching the firmware roster')
    if args.baud <= 0 or not 1 <= args.source_system <= 255 or not 1 <= args.source_component <= 255:
        raise ValueError('Baud must be positive and source system/component must be 1..255')
    if args.source_system in systems:
        raise ValueError('The GCS source system must differ from the aircraft SYS IDs')
    goals = None
    if args.command == 'send':
        if not 1 <= args.mission_id <= 0xffffffff:
            raise ValueError('--mission-id must be a nonzero uint32; use a newer ID for a new mission')
        goals = mission_goals(args, systems)
    duration = args.timeout if goals is not None else args.duration
    if not 0 < duration < float('inf'):
        raise ValueError('Timeout/duration must be finite and positive')

    # Keep dialect generation outside the serial connection and clean up its files.
    with tempfile.TemporaryDirectory(prefix='zebu_serial_dialect_') as temp:
        dialect = load_dialect(Path(temp), args.dialect_xml)
        tx = dialect.MAVLink(None, srcSystem=args.source_system, srcComponent=args.source_component)
        decoder = dialect.MAVLink(None)
        decoder.robust_parsing = True
        with serial.Serial(args.device, args.baud, timeout=0.2, write_timeout=2, exclusive=True) as port:
            print(f'{args.device} at {args.baud} baud; aircraft SYS IDs {systems}', flush=True)
            if goals is not None:
                print(f'Mission ID: {args.mission_id}; GCS system: {args.source_system} '
                      '(must match ZSW_GCS_SYS)', flush=True)
                for system, (lat, lon, height) in goals.items():
                    packet = command_packet(tx, args.mission_id, system, lat, lon, height)
                    count = port.write(packet)
                    port.flush()
                    if count != len(packet):
                        raise OSError(f'Incomplete serial write: {count}/{len(packet)} bytes')
                    print(f'Sent {count} bytes: target_system={system} lat={lat:.7f} '
                          f'lon={lon:.7f} height_above_launch={height:g} m', flush=True)
                if args.no_wait:
                    print('Packets written; receipt and mission acceptance have not been confirmed.')
                    return 0

            accepted = set()
            phases = {}
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                for msg in read_states(port, decoder, systems):
                    system = msg.get_srcSystem()
                    state = (msg.mission_id, msg.mission_state)
                    if goals is None or phases.get(system) != state:
                        report(msg)
                        phases[system] = state
                    if goals is not None and msg.mission_id == args.mission_id:
                        if msg.mission_state in (9, 10):
                            raise ValueError(f'SYS {system}: mission {args.mission_id} {PHASES[msg.mission_state]}')
                        if 1 <= msg.mission_state <= 8:
                            accepted.add(system)
                if goals is not None and accepted == set(systems):
                    print(f'Mission {args.mission_id} acceptance confirmed by all aircraft. '
                          'Use monitor to follow the flight through completion.', flush=True)
                    return 0
            if goals is not None:
                missing = sorted(set(systems) - accepted)
                raise ValueError(f'No mission acceptance confirmation from SYS IDs {missing}. '
                                 'Check radio routing, ZEBU_SWARM_PEER_STATE stream, ZSW_GCS_SYS, '
                                 'ZSW_MIS_EN, MAV_FWDEXTSP=0, roster, launch checks and a newer mission ID. '
                                 'Other aircraft may already have accepted the mission.')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    send = sub.add_parser('send', help='Assign a goal and wait for matching onboard mission state')
    send.add_argument('--goal', nargs=4, action='append', metavar=('SYS', 'LAT', 'LON', 'ALT'),
                      help='Repeat for each SYS; SYS 0 is a shared formation center')
    send.add_argument('--lat', type=float, help='Formation center latitude')
    send.add_argument('--lon', type=float, help='Formation center longitude')
    send.add_argument('--alt', type=float, help='Height above launch in metres')
    send.add_argument('--mission-id', type=int, default=int(time.time()))
    send.add_argument('--timeout', type=float, default=10, help='Seconds to wait for acceptance (default: 10)')
    send.add_argument('--no-wait', action='store_true', help='Only write packets; do not confirm acceptance')
    monitor = sub.add_parser('monitor', help='Print aircraft positions and mission phases without sending a goal')
    monitor.add_argument('--duration', type=float, default=300)
    for command in (send, monitor):
        command.add_argument('--device', default=DEFAULT_DEVICE, help='GCS radio device, not a device already open by PX4')
        command.add_argument('--baud', type=int, default=115200)
        command.add_argument('--systems', type=int, nargs='+', default=(2, 3),
                             help='Complete fleet roster, matching ZSW_FIRST_SYS/ZSW_FLEET_SIZE (default: 2 3)')
        command.add_argument('--dialect-xml', type=Path, default=DEFAULT_XML)
        command.add_argument('--source-system', type=int, default=255, help='Must match ZSW_GCS_SYS (default: 255)')
        command.add_argument('--source-component', type=int, default=190)
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(1, 'pyserial is required for serial radio communication.\n')
    try:
        return run(args, serial)
    except (OSError, ValueError, ImportError, subprocess.CalledProcessError, serial.SerialException) as error:
        parser.exit(1, f'{error}\n')
    except KeyboardInterrupt:
        print('Stopped by operator; any onboard mission continues independently.', flush=True)
        return 130


if __name__ == '__main__':
    sys.exit(main())
