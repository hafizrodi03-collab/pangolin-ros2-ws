#!/usr/bin/env python3
"""
patrol.py - the robot drives round 3-4 saved points, again and again (ROS 2 Humble + Nav2).

Run it in a terminal where ROS is set up, while "Start navigation (Gazebo + Nav2 + RViz)" is running
and the Navigation 2 panel in RViz says "active".

  STEP 1 - teach the points (once):
      cd ~/ros2_ws && source .vscode/ros_env.sh && python3 patrol.py --teach
    Move the robot to a place (keyboard, or click "Nav2 Goal" in RViz), press Enter to save it.
    Do this for 3 or 4 places, then type  q  and press Enter.  The points are saved in patrol_points.yaml.

  STEP 2 - patrol:
      cd ~/ros2_ws && source .vscode/ros_env.sh && python3 patrol.py
    The robot goes P1 -> P2 -> P3 -> P4 -> P1 -> ... until you press Ctrl+C (the robot stops).

Options:   --once   one round only        --laps N   N rounds (0 = forever, the default)
           --pause S   wait S seconds at each point (default 3)
           --retries N   extra tries when a point cannot be reached, then it is skipped (default 1)
           --log   save the result of every leg in patrol_log.csv and patrol_path.csv (for the dashboard),
                   and what the robot does right now in patrol_live.json (for the dashboard's live mode)

This script only sends the same goals as "Nav2 Goal" in RViz. It never sets the initial pose,
so it cannot make the robot "lost".
"""
import argparse
import csv
import json
import math
import os
import re
import select
import signal
import sys
import time
from pathlib import Path
from types import SimpleNamespace

DEFAULT_FILE = Path(__file__).resolve().parent / 'patrol_points.yaml'
MAP_FRAME = 'map'
BASE_FRAME = 'base_footprint'
ACTION_NAME = 'navigate_to_pose'
REJECT_TRIES = 10          # "Nav2 refused the goal" usually means "not started yet": wait for it this many times
REPORT_EVERY = 10.0        # seconds between "x m to go" lines
LOG_NAME = 'patrol_log.csv'
PATH_NAME = 'patrol_path.csv'
LOG_COLUMNS = ['run', 'lap', 'leg', 'point', 'goal_x', 'goal_y', 'goal_yaw_deg', 'result', 'reason', 'attempts',
               'sim_s', 'wall_s', 'driven_m', 'recoveries', 'final_x', 'final_y', 'pos_err_m', 'yaw_err_deg']
PATH_COLUMNS = ['run', 'lap', 'leg', 'point', 'sim_s', 'x', 'y']
PATH_STEP_M = 0.05         # one point of the driven path is saved every 5 cm
LIVE_NAME = 'patrol_live.json'
LIVE_EVERY_S = 0.5         # patrol_live.json (what the robot does now) is rewritten at most this often

HOW_TO_TEACH = '''
TEACH MODE - save the places the robot will visit.
  1. Move the robot to the first place: drive it with the keyboard, or click "Nav2 Goal" in RViz.
  2. Press Enter here to save the place (the way the robot faces is saved too).
  3. Do the same for the other places (3 or 4 is fine).
  4. Type  q  and press Enter to save the file.       d = remove the last point.
  (If you type a word, like  door , before pressing Enter, the point is saved with that name.)
'''


def say(text=''):
    print(text, flush=True)


def die(text, code=1):
    print('\nERROR: ' + text, file=sys.stderr, flush=True)
    sys.exit(code)


# ------------------------------------------------------------------------------------------ points file
def need_yaml():
    try:
        import yaml
    except ImportError:
        die('The Python package "yaml" is missing.  Install it with:   sudo apt install python3-yaml')
    return yaml


def read_points(path):
    yaml = need_yaml()
    if not path.is_file():
        die('There is no points file yet: %s\nSave your points first:   python3 patrol.py --teach' % path)
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except Exception as err:                       # unreadable file or broken YAML
        die('Cannot read %s\n(%s)\nFix the file, or make it again with:   python3 patrol.py --teach' % (path, err))
    items = data.get('points') if isinstance(data, dict) else data
    if not isinstance(items, list):
        die('%s: expected a list called "points".' % path)
    points = []
    for number, item in enumerate(items, 1):
        try:
            x = float(item['x'])
            y = float(item['y'])
            yaw = float(item.get('yaw_deg', 0.0))
            name = str(item.get('name', 'P%d' % number))
        except (TypeError, KeyError, ValueError, AttributeError):
            die('%s: point %d is not valid. Each point needs x and y (numbers), like this:\n'
                '  - {name: P1, x: 2.0, y: 1.5, yaw_deg: 90}' % (path, number))
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            die('%s: point %d has a number that is not valid.' % (path, number))
        points.append({'name': name, 'x': x, 'y': y, 'yaw_deg': yaw})
    if len(points) < 2:
        die('%s has %d point(s). A loop needs at least 2.\nAdd points with:   python3 patrol.py --teach'
            % (path, len(points)))
    return points


def write_points(path, points):
    lines = ['# Patrol points, in map coordinates. The robot visits them in this order, then goes back to the first.',
             '# x, y in metres.  yaw_deg = the way the robot faces at the point (0 = right, 90 = up, 180 = left,',
             '# -90 = down on the RViz map).  You can edit this file by hand.',
             'points:']
    for p in points:
        lines.append('  - {name: %s, x: %.2f, y: %.2f, yaw_deg: %.1f}'
                     % (json.dumps(p['name']), p['x'], p['y'], p['yaw_deg']))
    text = '\n'.join(lines) + '\n'
    try:
        if path.exists():
            (path.parent / (path.name + '.bak')).write_bytes(path.read_bytes())    # keep the old points
        tmp = path.parent / (path.name + '.tmp')
        tmp.write_text(text, encoding='utf-8')
        os.replace(str(tmp), str(path))
    except OSError as err:
        die('Cannot write %s (%s)' % (path, err))


# ------------------------------------------------------------------------------------------ ROS helpers
def import_ros():
    try:
        import rclpy
        import tf2_ros
        from action_msgs.msg import GoalStatus
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.time import Time
    except ImportError as err:
        die('ROS 2 is not set up in this terminal (%s).\n'
            'Run this first, then try again:   cd ~/ros2_ws && source .vscode/ros_env.sh' % err)
    return SimpleNamespace(rclpy=rclpy, tf2_ros=tf2_ros, GoalStatus=GoalStatus, NavigateToPose=NavigateToPose,
                           ActionClient=ActionClient, Node=Node, Time=Time)


def start_ros(ros, name):
    try:
        from rclpy.signals import SignalHandlerOptions
        # Ctrl+C then raises a normal KeyboardInterrupt, so we still can cancel the goal before we leave.
        ros.rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        ros.rclpy.init()
    return ros.Node(name)


def stop_ros(ros, node):
    try:
        node.destroy_node()
    except Exception:
        pass
    try:
        if ros.rclpy.ok():
            ros.rclpy.shutdown()
    except Exception:
        pass


def spin(ctx, seconds):
    if not ctx.ros.rclpy.ok():
        raise KeyboardInterrupt
    ctx.ros.rclpy.spin_once(ctx.node, timeout_sec=seconds)


def pause(ctx, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        spin(ctx, 0.1)
        if getattr(ctx, 'recorder', None) is not None:
            log_call(ctx, 'heartbeat')          # keeps patrol_live.json fresh while the robot waits


def yaw_deg_of(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def robot_pose(ros, buf):
    """(x, y, yaw in degrees) of the robot in the map. Raises TransformException when not known yet."""
    t = buf.lookup_transform(MAP_FRAME, BASE_FRAME, ros.Time())
    return t.transform.translation.x, t.transform.translation.y, yaw_deg_of(t.transform.rotation)


def wait_for_pose(ctx, buf, seconds):
    end = time.monotonic() + seconds
    while True:
        spin(ctx, 0.2)
        try:
            return robot_pose(ctx.ros, buf)
        except ctx.ros.tf2_ros.TransformException:
            pass
        if time.monotonic() >= end:
            return None


def stop_listening(ctx):
    """The patrol needs TF only for the start check. Stop listening, so the PC does not work for nothing."""
    try:
        ctx.listener.unregister()
    except Exception:
        pass


# ------------------------------------------------------------------------------------------ teach
class LineReader:
    """Reads what you type without waiting, so ROS keeps spinning (and no extra thread is needed)."""

    def __init__(self):
        self.buffer = b''
        self.closed = False

    def poll(self):
        """One typed line ('' for an empty line), or None when nothing new. Raises EOFError when input is closed."""
        if not self.closed:
            try:
                if select.select([0], [], [], 0)[0]:
                    data = os.read(0, 4096)
                    if data:
                        self.buffer += data
                    else:
                        self.closed = True
            except (OSError, ValueError):
                self.closed = True
        if b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            return line.decode('utf-8', 'replace')
        if self.closed:
            if self.buffer:
                line, self.buffer = self.buffer, b''
                return line.decode('utf-8', 'replace')
            raise EOFError
        return None


def teach(args):
    ros = import_ros()
    node = start_ros(ros, 'patrol_teach')
    ctx = SimpleNamespace(ros=ros, node=node)
    try:
        buf = ros.tf2_ros.Buffer()
        ctx.listener = ros.tf2_ros.TransformListener(buf, node)
        say('Looking for the robot position ...')
        if wait_for_pose(ctx, buf, 30.0) is None:
            die('Cannot see the robot position (map -> %s).\n'
                'Is "Start navigation" running, and does the Navigation 2 panel say "active"?' % BASE_FRAME)
        say(HOW_TO_TEACH)
        reader = LineReader()
        points = []

        def prompt():
            sys.stdout.write('Point %d > ' % (len(points) + 1))
            sys.stdout.flush()

        prompt()
        while True:
            spin(ctx, 0.1)
            try:
                line = reader.poll()
            except EOFError:
                die('The input was closed. Nothing was saved.')
            if line is None:
                continue
            text = line.strip()
            word = text.lower()
            if word in ('q', 'quit'):
                if len(points) < 2:
                    say('  A loop needs at least 2 points (you have %d). Add more, or press Ctrl+C to cancel.'
                        % len(points))
                    prompt()
                    continue
                break
            if word in ('d', 'del', 'delete'):
                if points:
                    say('  removed %s' % points.pop()['name'])
                else:
                    say('  there is nothing to remove')
                prompt()
                continue
            try:
                x, y, yaw = robot_pose(ros, buf)
            except ros.tf2_ros.TransformException:
                say('  cannot read the robot position right now - try again')
                prompt()
                continue
            name = re.sub(r'[^A-Za-z0-9 _.-]', '', text).strip()[:30] or 'P%d' % (len(points) + 1)
            points.append({'name': name, 'x': x, 'y': y, 'yaw_deg': yaw})
            say('  saved %s: x=%.2f  y=%.2f  facing %.0f deg' % (name, x, y, yaw))
            prompt()
        write_points(args.file, points)
        say('\nSaved %d points in %s' % (len(points), args.file))
        for p in points:
            say('  %-8s x=%6.2f  y=%6.2f  facing %4.0f deg' % (p['name'], p['x'], p['y'], p['yaw_deg']))
        say('\nNow start the patrol:   python3 patrol.py')
        return 0
    except KeyboardInterrupt:
        say('\nStopped. Nothing was saved.')
        return 1
    finally:
        stop_ros(ros, node)


# ------------------------------------------------------------------------------------------ results log
def wrap_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def mean(values):
    return sum(values) / len(values) if values else None


def open_csv(path, columns):
    """Open a CSV file for adding lines. The first line (the column names) is written only once."""
    fresh = (not path.exists()) or path.stat().st_size == 0
    glue = False
    if not fresh:
        try:
            with open(str(path), encoding='utf-8-sig', newline='') as old:
                first = old.readline().strip()
            with open(str(path), 'rb') as old:
                old.seek(-1, os.SEEK_END)
                glue = old.read(1) != b'\n'
        except OSError as err:
            die('Cannot read %s (%s)' % (path, err))
        if [name.strip().strip('"') for name in first.split(',')] != columns:
            die('%s has other columns than this version of patrol.py writes.\n'
                'Move or rename that file, then run again.' % path)
    try:
        handle = open(str(path), 'a', encoding='utf-8', newline='')
    except OSError as err:
        die('Cannot write %s (%s)' % (path, err))
    writer = csv.writer(handle)
    if glue:
        handle.write('\r\n')                # the last line had no end: do not glue our first line to it
    if fresh:
        writer.writerow(columns)
        handle.flush()
    return handle, writer


class Recorder:
    """--log: one line per leg in patrol_log.csv and the driven path in patrol_path.csv (for the dashboard)."""

    def __init__(self, folder, points_per_lap, laps_total=0):
        self.run = time.strftime('%Y-%m-%dT%H:%M:%S')
        self.legs_path = folder / LOG_NAME
        self.path_path = folder / PATH_NAME
        self.live_path = folder / LIVE_NAME
        self.legs_file, self.legs = open_csv(self.legs_path, LOG_COLUMNS)
        self.path_file, self.path = open_csv(self.path_path, PATH_COLUMNS)
        self.points_per_lap = points_per_lap
        self.laps_total = laps_total
        self.rows = []
        self.lap = 0
        self.leg = 0
        self.goal = None
        self.stats = None
        self.attempt = None
        self.pose = None                # the last robot position Nav2 told us: (x, y, yaw in degrees)
        self.last_result = None
        self.state = 'starting'
        self.live_ok = True
        self.live_at = 0.0
        self.status('starting')

    def status(self, state, force=True):
        """patrol_live.json: what the robot is doing right now. The dashboard reads it in live mode.
        A problem with this file must never stop the patrol or the results log."""
        self.state = state
        if not self.live_ok:
            return
        now = time.monotonic()
        if not force and now - self.live_at < LIVE_EVERY_S:
            return
        self.live_at = now
        try:
            g, pose = self.goal, self.pose
            doc = {
                'version': 1, 'run': self.run, 'state': state, 'lap': self.lap, 'laps_total': self.laps_total,
                'leg': self.leg, 'legs_per_lap': self.points_per_lap, 'point': g['name'] if g else '',
                'goal': {'x': round(g['x'], 3), 'y': round(g['y'], 3), 'yaw_deg': round(g['yaw_deg'], 1)} if g else None,
                'attempt': self.stats['attempts'] if self.stats else 0, 'last_result': self.last_result,
                'pose': {'x': round(pose[0], 3), 'y': round(pose[1], 3), 'yaw_deg': round(pose[2], 1)} if pose else None,
                'updated': round(time.time(), 2),
            }
            tmp = self.live_path.with_name(self.live_path.name + '.tmp')
            with open(str(tmp), 'w', encoding='utf-8') as handle:
                json.dump(doc, handle)
            os.replace(str(tmp), str(self.live_path))          # replaced in one piece: the page never reads half a file
        except Exception as err:
            self.live_ok = False
            say('  (the live status file stopped: %s)' % err)

    def heartbeat(self):
        self.status(self.state, force=False)

    def start_leg(self, lap, leg, point):
        self.lap, self.leg, self.goal = lap, leg, point
        self.stats = {'attempts': 0, 'n': 0, 'sim_s': 0.0, 'wall_s': 0.0, 'driven_m': 0.0, 'recoveries': 0,
                      'pose': None}
        self.attempt = None
        self.last_result = None
        self.status('driving')

    def start_attempt(self):
        self.stats['attempts'] += 1
        self.attempt = {'t0': time.monotonic(), 'n': 0, 'sim_s': 0.0, 'recoveries': 0, 'driven_m': 0.0,
                        'pose': None, 'last_xy': None}
        self.status('driving')

    def feedback(self, fb):
        a = self.attempt
        if a is None:
            return
        a['n'] += 1
        a['sim_s'] = fb.navigation_time.sec + fb.navigation_time.nanosec * 1e-9
        a['recoveries'] = int(fb.number_of_recoveries)
        if not fb.current_pose.header.frame_id:         # Nav2 could not read the robot position this time
            return
        pos = fb.current_pose.pose.position
        a['pose'] = (pos.x, pos.y, yaw_deg_of(fb.current_pose.pose.orientation))
        self.pose = a['pose']
        last = a['last_xy']
        if last is None or math.hypot(pos.x - last[0], pos.y - last[1]) >= PATH_STEP_M:
            if last is not None:
                a['driven_m'] += math.hypot(pos.x - last[0], pos.y - last[1])
            a['last_xy'] = (pos.x, pos.y)
            self.path.writerow([self.run, self.lap, self.leg, self.goal['name'], '%.2f' % a['sim_s'],
                                '%.3f' % pos.x, '%.3f' % pos.y])
            self.path_file.flush()          # saved at once, so the live dashboard can draw the trail while the robot drives
        self.status('driving', force=False)

    def end_attempt(self):
        a, s = self.attempt, self.stats
        if a is None or s is None:
            return
        self.attempt = None
        if a['pose'] is not None and a['last_xy'] is not None:       # the last piece, shorter than one path step
            a['driven_m'] += math.hypot(a['pose'][0] - a['last_xy'][0], a['pose'][1] - a['last_xy'][1])
        s['n'] += a['n']
        s['sim_s'] += a['sim_s']
        s['wall_s'] += time.monotonic() - a['t0']
        s['recoveries'] += a['recoveries']
        s['driven_m'] += a['driven_m']
        s['pose'] = a['pose']
        self.path_file.flush()
        self.status('waiting')

    def finish_leg(self, result, reason):
        s, g = self.stats, self.goal
        if s is None:
            return
        self.end_attempt()
        timed = s['attempts'] > 0 and s['n'] > 0         # the robot really drove and Nav2 told us about it
        seen = timed and s['pose'] is not None         # ... and told us where the robot was
        pos_err = yaw_err = final = None
        if result == 'reached' and s['pose'] is not None:
            final = s['pose']
            pos_err = math.hypot(final[0] - g['x'], final[1] - g['y'])
            yaw_err = abs(wrap_deg(final[2] - g['yaw_deg']))

        def cell(value, fmt):
            return '' if value is None else fmt % value

        self.legs.writerow([
            self.run, self.lap, self.leg, g['name'], '%.3f' % g['x'], '%.3f' % g['y'], '%.1f' % g['yaw_deg'],
            result, reason, s['attempts'],
            cell(s['sim_s'] if timed else None, '%.2f'), cell(s['wall_s'] if s['attempts'] else None, '%.2f'),
            cell(s['driven_m'] if seen else None, '%.2f'), s['recoveries'],
            cell(final[0] if final else None, '%.3f'), cell(final[1] if final else None, '%.3f'),
            cell(pos_err, '%.3f'), cell(yaw_err, '%.1f')])
        self.legs_file.flush()
        self.last_result = result
        self.status('waiting')
        self.rows.append({'lap': self.lap, 'result': result, 'attempts': s['attempts'], 'recoveries': s['recoveries'],
                          'sim_s': s['sim_s'] if timed else None, 'driven_m': s['driven_m'] if seen else None,
                          'pos_err': pos_err, 'yaw_err': yaw_err})
        self.stats = None

    def summary(self):
        rows = self.rows
        if not rows:
            return ['No leg was finished in this run, so there is nothing new in the log.']
        reached = [r for r in rows if r['result'] == 'reached']
        per_lap = {}
        for r in rows:
            per_lap[r['lap']] = per_lap.get(r['lap'], 0) + 1
        full_laps = sum(1 for n in per_lap.values() if n >= self.points_per_lap)
        lines = ['laps finished: %d     legs reached: %d of %d (%.0f%%)'
                 % (full_laps, len(reached), len(rows), 100.0 * len(reached) / len(rows))]
        times = [r['sim_s'] for r in reached if r['sim_s'] is not None]
        if times:
            lines.append('time per leg: %.1f s on average (simulation time)' % mean(times))
        drive = [r for r in reached if r['sim_s'] and r['driven_m'] is not None]
        if drive:
            lines.append('driven per leg: %.1f m on average, speed %.2f m/s'
                         % (mean([r['driven_m'] for r in drive]),
                            sum(r['driven_m'] for r in drive) / sum(r['sim_s'] for r in drive)))
        errors = [r for r in reached if r['pos_err'] is not None]
        if errors:
            lines.append('stop error: %.2f m and %.0f deg on average (worst %.2f m)'
                         % (mean([r['pos_err'] for r in errors]), mean([r['yaw_err'] for r in errors]),
                            max(r['pos_err'] for r in errors)))
        retried = sum(1 for r in rows if r['attempts'] > 1)
        lines.append('recoveries: %d     legs that needed a second try: %d'
                     % (sum(r['recoveries'] for r in rows), retried))
        return lines

    def close(self, outcome='stopped'):
        self.status(outcome)                 # finished (all laps done) or stopped (Ctrl+C or a problem)
        for handle in (self.legs_file, self.path_file):
            try:
                handle.close()
            except Exception:
                pass


def log_call(ctx, method, *call_args):
    """Call a Recorder method. A problem with the log must never stop the patrol."""
    rec = ctx.recorder
    if rec is None:
        return
    try:
        getattr(rec, method)(*call_args)
    except Exception as err:
        say('  (the results log stopped: %s)' % err)
        ctx.recorder = None


def finish_log(recorder, still_working, outcome='stopped'):
    try:
        lines = recorder.summary() if still_working else [
            'The results log stopped because of the problem above, so the files may be incomplete.']
    except Exception as err:
        lines = ['Could not make the summary (%s). The log files are still saved.' % err]
    say('\nResults of this run:')
    for line in lines:
        say('  ' + line)
    say('Log files:  %s\n            %s' % (recorder.legs_path, recorder.path_path))
    say('Load both files in the dashboard page to see them as charts.')
    recorder.close(outcome)


# ------------------------------------------------------------------------------------------ patrol
def make_goal(ctx, p):
    goal = ctx.ros.NavigateToPose.Goal()
    goal.pose.header.frame_id = MAP_FRAME            # time stamp stays 0 = "latest", Nav2 needs no TF for map goals
    goal.pose.pose.position.x = p['x']
    goal.pose.pose.position.y = p['y']
    half = math.radians(p['yaw_deg']) / 2.0
    goal.pose.pose.orientation.z = math.sin(half)
    goal.pose.pose.orientation.w = math.cos(half)
    return goal


def cancel_current(ctx):
    handle = getattr(ctx, 'handle', None)
    if handle is None:
        return
    ctx.handle = None
    try:
        future = handle.cancel_goal_async()            # the request is sent right here ...
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:     # ... this loop only waits for the answer
            ctx.ros.rclpy.spin_once(ctx.node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except Exception:
        say('  (could not cancel the last goal. If the robot keeps moving, click Cancel in the Navigation 2 panel)')


def go_to(ctx, p, leg_timeout):
    """Send one goal and wait for it. Returns (outcome, reason text, reason code); outcome = ok | rejected | failed."""
    ctx.feedback = None

    def on_feedback(msg):
        ctx.feedback = msg.feedback
        log_call(ctx, 'feedback', msg.feedback)

    started = time.monotonic()
    send = ctx.client.send_goal_async(make_goal(ctx, p), feedback_callback=on_feedback)
    while not send.done():
        spin(ctx, 0.2)
        if time.monotonic() - started > 20.0:
            return 'failed', 'Nav2 did not answer', 'no_answer'
    handle = send.result()
    if not handle.accepted:
        return 'rejected', 'Nav2 refused the goal', 'rejected'
    ctx.handle = handle
    log_call(ctx, 'start_attempt')
    result = handle.get_result_async()
    next_report = started + REPORT_EVERY
    while not result.done():
        spin(ctx, 0.2)
        now = time.monotonic()
        if now - started > leg_timeout:
            cancel_current(ctx)
            return 'failed', 'took longer than %d s, giving up on it' % leg_timeout, 'timeout'
        if now >= next_report:
            next_report = now + REPORT_EVERY
            if ctx.feedback is not None:
                say('  ... %.1f m to go' % ctx.feedback.distance_remaining)
            else:
                say('  ... still going')
    ctx.handle = None
    status = result.result().status
    if status == ctx.ros.GoalStatus.STATUS_SUCCEEDED:
        return 'ok', '', ''
    if status == ctx.ros.GoalStatus.STATUS_ABORTED:
        return 'failed', 'Nav2 could not get there (no path, or the robot got stuck)', 'aborted'
    if status == ctx.ros.GoalStatus.STATUS_CANCELED:
        return 'failed', 'the goal was canceled', 'canceled'
    return 'failed', 'Nav2 stopped with status %s' % status, 'status_%s' % status


def visit(ctx, p, args, lap, leg):
    """Go to one point (with retries). True when reached."""
    log_call(ctx, 'start_leg', lap, leg, p)
    tries = 0
    rejects = 0
    while True:
        say('Going to %s  (x=%.2f, y=%.2f)' % (p['name'], p['x'], p['y']))
        outcome, why, code = go_to(ctx, p, args.leg_timeout)
        log_call(ctx, 'end_attempt')
        if outcome == 'ok':
            say('  reached %s' % p['name'])
            log_call(ctx, 'finish_leg', 'reached', '')
            pause(ctx, args.pause)
            return True
        if outcome == 'rejected':
            rejects += 1
            if rejects <= REJECT_TRIES:
                say('  Nav2 is not ready yet - waiting ...')
                pause(ctx, args.retry_wait)
                continue
            say('  Nav2 keeps refusing the goal - skipping %s' % p['name'])
            log_call(ctx, 'finish_leg', 'skipped', 'rejected')
            return False
        tries += 1
        say('  %s' % why)
        if tries <= args.retries:
            say('  trying again ...')
            pause(ctx, args.retry_wait)
            continue
        say('  skipping %s' % p['name'])
        log_call(ctx, 'finish_leg', 'skipped', code)
        return False


def run_laps(ctx, points, args):
    lap = 0
    while True:
        lap += 1
        say('\n=== lap %d ===' % lap)
        reached = 0
        for leg, p in enumerate(points, 1):
            if visit(ctx, p, args, lap, leg):
                reached += 1
        say('lap %d: reached %d of %d points' % (lap, reached, len(points)))
        if reached == 0:
            die('Not one point could be reached in a whole lap.\n'
                'Check: (1) in RViz the red laser dots sit on the walls (the robot is localized),\n'
                '       (2) the points are free spots (see patrol_points.yaml), (3) the Navigation 2 panel says active.')
        if args.laps and lap >= args.laps:
            return


def patrol(args):
    points = read_points(args.file)
    ros = import_ros()
    recorder = Recorder(args.file.parent, len(points), args.laps) if args.log else None
    outcome = 'stopped'
    node = start_ros(ros, 'patrol')
    ctx = SimpleNamespace(ros=ros, node=node, handle=None, feedback=None, client=None, recorder=recorder)
    try:
        ctx.client = ros.ActionClient(node, ros.NavigateToPose, ACTION_NAME)
        buf = ros.tf2_ros.Buffer()
        ctx.listener = ros.tf2_ros.TransformListener(buf, node)
        say('Patrol: %d points, %s' % (len(points), 'forever (Ctrl+C to stop)' if not args.laps
                                       else '%d lap(s)' % args.laps))
        for p in points:
            say('  %-8s x=%6.2f  y=%6.2f  facing %4.0f deg' % (p['name'], p['x'], p['y'], p['yaw_deg']))
        say('\nWaiting for Nav2 ...')
        waited_from = time.monotonic()
        told = False
        while not ctx.client.wait_for_server(timeout_sec=1.0):
            if not ctx.ros.rclpy.ok():
                raise KeyboardInterrupt
            waited = time.monotonic() - waited_from
            if waited > 3 and not told:
                told = True
                say('  Nav2 does not answer yet. Start "Start navigation (Gazebo + Nav2 + RViz)" first\n'
                    '  and wait until the Navigation 2 panel says "active".')
            if waited > args.server_timeout:
                die('Nav2 did not start within %d s. Start navigation first, then run the patrol again.'
                    % args.server_timeout)
        pose = wait_for_pose(ctx, buf, 10.0)
        stop_listening(ctx)
        if pose is None:
            say('WARNING: cannot see the robot position (map -> %s). Is AMCL running? Trying anyway.' % BASE_FRAME)
        else:
            say('Robot is at x=%.2f  y=%.2f.   Check in RViz that the red laser dots sit on the walls.' % pose[:2])
        run_laps(ctx, points, args)
        say('\nPatrol finished.')
        outcome = 'finished'
        return 0
    except KeyboardInterrupt:
        say('\nStopping - canceling the goal ...')
        cancel_current(ctx)
        say('Patrol stopped.')
        return 0
    finally:
        cancel_current(ctx)
        stop_ros(ros, node)
        if recorder is not None:
            finish_log(recorder, ctx.recorder is not None, outcome)


# ------------------------------------------------------------------------------------------ main
def terminate(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Drive the robot round saved points again and again (Nav2). '
                    'First save the points with --teach, then run without options.')
    parser.add_argument('--teach', action='store_true', help='save the points: move the robot, press Enter, repeat')
    parser.add_argument('--once', action='store_true', help='go round one time and stop')
    parser.add_argument('--laps', type=int, default=0, help='go round N times and stop (0 = forever, default)')
    parser.add_argument('--pause', type=float, default=3.0, help='seconds to wait at each point (default 3)')
    parser.add_argument('--log', action='store_true',
                        help='save the result of every leg in patrol_log.csv and patrol_path.csv (for the dashboard)')
    parser.add_argument('--retries', type=int, default=1,
                        help='extra tries when a point cannot be reached, then skip it (default 1)')
    parser.add_argument('--retry-wait', type=float, default=3.0, dest='retry_wait',
                        help='seconds to wait before a retry (default 3)')
    parser.add_argument('--leg-timeout', type=float, default=600.0, dest='leg_timeout',
                        help='give up on one point after this many seconds (default 600)')
    parser.add_argument('--server-timeout', type=float, default=60.0, dest='server_timeout',
                        help='wait this many seconds for Nav2 to start (default 60)')
    parser.add_argument('--file', default=str(DEFAULT_FILE), help='points file (default: %s)' % DEFAULT_FILE)
    args = parser.parse_args(argv)
    if args.once:
        args.laps = 1
    if args.laps < 0 or args.retries < 0 or args.pause < 0 or args.retry_wait < 0:
        parser.error('--laps, --retries, --pause and --retry-wait cannot be negative')
    if args.leg_timeout <= 0 or args.server_timeout <= 0:
        parser.error('--leg-timeout and --server-timeout must be more than 0')
    args.file = Path(os.path.expanduser(args.file)).resolve()
    signal.signal(signal.SIGTERM, terminate)
    return teach(args) if args.teach else patrol(args)


if __name__ == '__main__':
    try:
        code = main()
    except KeyboardInterrupt:
        code = 1
    sys.exit(code)
