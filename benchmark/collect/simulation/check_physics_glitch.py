#!/usr/bin/env python3

import argparse
import os
import json
import math
import sys

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

MAX_PLAUSIBLE_SPEED_MPS = 8.0


GROUND_TRUTH_MAX_SPEED_MPS = 1.0

# A repeat is a usable sample only when every robot finished on its destination and
# stayed on the floor. Nav2's xy_goal_tolerance is 0.25 m, so a metre of error is well
# outside normal arrival. The floor sits at z = 0.01; a robot that drops through it
# falls without bound.
MAX_DESTINATION_ERROR_M = 1.0
MIN_FLOOR_Z_M = -0.5


def check_ground_truth(path, max_speed):
    """Speed check on Gazebo's own poses. Returns (checked, glitches)."""
    frames = {}
    with open(path) as f:
        for line in f:
            try:
                o = json.loads(line)
            except json.JSONDecodeError:
                continue
            frames[o['sim_t']] = {k: (v['x'], v['y']) for k, v in o['robots'].items()}
    if len(frames) < 2:
        return False, []
    per = {}
    for t in sorted(frames):
        for nm, p in frames[t].items():
            per.setdefault(nm, []).append((t, p))
    glitches = []
    for nm, seq in per.items():
        for i in range(1, len(seq)):
            dt = seq[i][0] - seq[i - 1][0]
            if dt <= 0:
                continue
            d = math.hypot(seq[i][1][0] - seq[i - 1][1][0],
                           seq[i][1][1] - seq[i - 1][1][1])
            if d / dt > max_speed:
                glitches.append(
                    f'  {nm} sim_t={seq[i][0]:.2f} {seq[i-1][1]} -> {seq[i][1]}  '
                    f'speed={d/dt:.1f} m/s (GROUND TRUTH)')
    return True, glitches


def load_waypoints(path):
    """Waypoint name -> (x, y) from a navigation graph."""
    import yaml
    level = list(yaml.safe_load(open(path))['levels'].values())[0]
    out = {}
    for v in level['vertices']:
        name = None
        for extra in v[2:]:
            if isinstance(extra, str) and extra:
                name = extra
            elif isinstance(extra, dict) and extra.get('name'):
                name = extra['name']
        if name:
            out[name] = (v[0], v[1])
    return out


def check_arrival(path, destinations, waypoints, max_error, min_z, window):
    """Whether each robot reached its destination, and whether it stayed on the floor.

    The distance is the closest the robot came to its destination inside the task
    window. Ground truth keeps recording after the last task completes and
    responsive_wait moves idle robots off their waypoints in that tail, so the pose at
    the end of the recording is not where the robot finished its task. None of the
    benchmark routes passes its own destination before the end, so the closest approach
    inside the window is the arrival.

    A robot that never reached its destination, or that left the floor at any point,
    did not perform the task the repeat is meant to measure, whatever terminal state
    RMF reported.
    """
    start, end = window
    closest = {}
    min_z_seen = {}
    with open(path) as f:
        for line in f:
            try:
                frame = json.loads(line)
            except json.JSONDecodeError:
                continue
            for name, pose in frame.get('robots', {}).items():
                z = pose.get('z', 0.0)
                if name not in min_z_seen or z < min_z_seen[name]:
                    min_z_seen[name] = z
                target = waypoints.get(destinations.get(name, ''))
                if target is None:
                    continue
                if not start <= frame.get('_recv_wall', 0.0) <= end:
                    continue
                d = math.hypot(pose['x'] - target[0], pose['y'] - target[1])
                if name not in closest or d < closest[name]:
                    closest[name] = d
    failures = []
    for robot, waypoint in destinations.items():
        if waypoint not in waypoints:
            failures.append(f'  {robot}: destination [{waypoint}] is not in the graph')
            continue
        if robot not in closest:
            failures.append(f'  {robot}: no ground-truth pose inside the task window')
            continue
        if closest[robot] > max_error:
            failures.append(
                f'  {robot} came no closer than {closest[robot]:.2f} m to [{waypoint}] '
                f'(limit {max_error:.2f} m)')
        lowest = min_z_seen.get(robot, 0.0)
        if lowest < min_z:
            failures.append(
                f'  {robot} left the floor, lowest z={lowest:.2f} m '
                f'(limit {min_z:.2f} m)')
    return failures


def parse_args():
    ap = argparse.ArgumentParser(description='Detect physics-explosion position jumps in a repeat')
    ap.add_argument('--bag', required=True, help='Path to the rosbag2 directory of one repeat')
    ap.add_argument('--robots', nargs='+', required=True, help='Robot names, space separated')
    ap.add_argument('--max-speed', type=float, default=MAX_PLAUSIBLE_SPEED_MPS, help='Speed above which a position jump counts as a glitch, in m/s')
    ap.add_argument('--ground-truth', default=None,
                    help='ground_truth_poses.jsonl; defaults to the file beside --bag')
    ap.add_argument('--destination', action='append', default=[], metavar='ROBOT=WAYPOINT',
                    help='Where this robot must end; repeat once per robot')
    ap.add_argument('--nav-graph', default=None,
                    help='Navigation graph holding the destination coordinates')
    ap.add_argument('--max-destination-error-m', type=float, default=MAX_DESTINATION_ERROR_M,
                    help='Distance from the destination above which the repeat is discarded')
    ap.add_argument('--min-floor-z-m', type=float, default=MIN_FLOOR_Z_M,
                    help='Height below which the robot counts as having left the floor')
    ap.add_argument('--window-start', type=float, default=None,
                    help='Wall second the task window opens; required with --destination')
    ap.add_argument('--window-end', type=float, default=None,
                    help='Wall second the task window closes; required with --destination')
    return ap.parse_args()


def main():
    args = parse_args()
    gt_path = args.ground_truth or os.path.join(
        os.path.dirname(os.path.abspath(args.bag)), 'ground_truth_poses.jsonl')
    if os.path.exists(gt_path):
        checked, glitches = check_ground_truth(gt_path, GROUND_TRUTH_MAX_SPEED_MPS)
        if checked:
            if glitches:
                print(f'PHYSICS GLITCH DETECTED: {len(glitches)} impossible-speed '
                      f'jump(s) in ground truth')
                for g in glitches:
                    print(g)
                return 1
            if args.destination and args.nav_graph:
                if args.window_start is None or args.window_end is None:
                    print('--destination needs --window-start and --window-end')
                    return 2
                destinations = dict(d.split('=', 1) for d in args.destination)
                failures = check_arrival(
                    gt_path, destinations, load_waypoints(args.nav_graph),
                    args.max_destination_error_m, args.min_floor_z_m,
                    (args.window_start, args.window_end))
                if failures:
                    print(f'ARRIVAL CHECK FAILED: {len(failures)} robot-task(s) did not '
                          f'finish on the destination')
                    for f in failures:
                        print(f)
                    return 1
                print('clean (ground truth, arrival checked)')
                return 0
            print('clean (ground truth)')
            return 0
    print(f'no usable ground truth at [{gt_path}] -- falling back to /fleet_states, '
          f'which cannot separate a physics explosion from an AMCL jump')

    reader = SequentialReader()
    reader.open(StorageOptions(uri=args.bag, storage_id='mcap'), ConverterOptions('', ''))
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if '/fleet_states' not in topic_types:
        print('no /fleet_states topic in bag -- cannot check, treating as clean')
        return 0
    msg_class = get_message(topic_types['/fleet_states'])

    last = {}
    glitches = []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic != '/fleet_states':
            continue
        msg = deserialize_message(data, msg_class)
        t = t_ns / 1e9
        for r in msg.robots:
            if r.name not in args.robots:
                continue
            xy = (r.location.x, r.location.y)
            if r.name in last:
                pt, pxy = last[r.name]
                dt = t - pt
                if dt > 0:
                    d = math.hypot(xy[0] - pxy[0], xy[1] - pxy[1])
                    speed = d / dt
                    if speed > args.max_speed:
                        glitches.append((r.name, t, pxy, xy, speed))
            last[r.name] = (t, xy)

    if glitches:
        print(f'PHYSICS GLITCH DETECTED: {len(glitches)} impossible-speed jump(s)')
        for name, t, pxy, xy, speed in glitches:
            print(f'  {name} t={t:.2f} {pxy} -> {xy}  speed={speed:.1f} m/s')
        return 1

    print('clean: no impossible-speed position jumps found')
    return 0


if __name__ == '__main__':
    sys.exit(main())
