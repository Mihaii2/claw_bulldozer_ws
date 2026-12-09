"""Teach by demonstration: record a manual session, turn it into replayable steps.

Recorded while active:
  joints - firmware /bulldozer/joint_state samples (commanded positions after the
           firmware's collision limits: cam, arm %, cup, claw), ~10 Hz
  drive  - manual drive commands (teleop keys / cockpit), as sent
A step is a stretch of motion; steps are split where nothing moved for PAUSE_S.
Replay (ReplaySkill) plays each step at the original speed.
"""
import json
import re
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

JOINTS = ('cam', 'arm', 'cup', 'claw')
NAME_PATTERN = re.compile(r'^[a-z0-9][a-z0-9_-]{0,39}$')
PAUSE_S = 0.5        # this long without motion splits steps
MOVE_EPS = 0.3       # joint change (deg / %) that counts as motion between samples
DRIVE_HOLD_S = 0.16  # firmware watchdog: a drive command lasts this long without repeats
MAX_RECORD_S = 300
DEFAULT_DIR = Path(__file__).resolve().parents[2] / 'recordings'


def check_name(name):
    if not isinstance(name, str) or not NAME_PATTERN.match(name):
        raise ValueError('Name: 1-40 characters, lowercase letters, digits, - or _ (e.g. pickup_bottle)')
    return name


class Recorder:
    def __init__(self, directory=DEFAULT_DIR, clock=time.monotonic):
        self.directory, self.clock = Path(directory), clock
        self.lock = threading.Lock()
        self.active = None  # dict while recording

    # ------------------------------------------------------------ feed
    def on_joints(self, values):
        with self.lock:
            if self.active and all(k in values for k in JOINTS):
                self.active['joints'].append([round(self.clock() - self.active['t0'], 3)]
                                             + [round(float(values[k]), 1) for k in JOINTS])

    def on_drive(self, command):
        with self.lock:
            if self.active and not command.startswith(('LIMIT:', 'GEAR:')):
                self.active['drive'].append([round(self.clock() - self.active['t0'], 3), command])

    # --------------------------------------------------------- control
    def start(self, name, joints=None, tof_mm=None, limit_mm=0):
        check_name(name)
        with self.lock:
            if self.active:
                raise ValueError(f'Already recording "{self.active["name"]}"')
            if joints is None or not all(k in joints for k in JOINTS):
                raise ValueError('No /bulldozer/joint_state from the robot (flash the current firmware)')
            self.active = {'name': name, 't0': self.clock(), 'joints': [], 'drive': [],
                           'start_pose': {k: round(float(joints[k]), 1) for k in JOINTS},
                           'tof_mm': tof_mm, 'limit_mm': limit_mm,
                           'created': datetime.now(timezone.utc).isoformat()}
            self.active['joints'].append([0.0] + [self.active['start_pose'][k] for k in JOINTS])

    def status(self):
        with self.lock:
            if not self.active:
                return {'recording': False}
            a = self.active
            elapsed = self.clock() - a['t0']
            if elapsed > MAX_RECORD_S:
                return {'recording': True, 'name': a['name'], 'elapsed_s': round(elapsed, 1), 'too_long': True}
            return {'recording': True, 'name': a['name'], 'elapsed_s': round(elapsed, 1),
                    'samples': len(a['joints']), 'drive_commands': len(a['drive'])}

    def cancel(self):
        with self.lock:
            self.active = None

    def stop(self):
        with self.lock:
            if not self.active:
                raise ValueError('Not recording')
            raw, self.active = self.active, None
        raw['duration_s'] = round(self.clock() - raw['t0'], 2)
        recording = build(raw)
        if not recording['steps']:
            raise ValueError('Nothing moved during the recording; nothing saved')
        self.directory.mkdir(parents=True, exist_ok=True)
        path = self.directory / f'{raw["name"]}.json'
        path.write_text(json.dumps(recording, indent=1))
        return summary(recording)

    # -------------------------------------------------------- library
    def list(self):
        if not self.directory.is_dir():
            return []
        result = []
        for path in sorted(self.directory.glob('*.json')):
            try:
                result.append(summary(json.loads(path.read_text())))
            except (OSError, ValueError, KeyError):
                result.append({'name': path.stem, 'error': 'unreadable file'})
        return result

    def load(self, name):
        return load(self.directory, name)

    def delete(self, name):
        path = self.directory / f'{check_name(name)}.json'
        if not path.is_file():
            raise ValueError(f'No recording "{name}"')
        path.unlink()


def load(directory, name):
    path = Path(directory) / f'{check_name(name)}.json'
    try:
        recording = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f'No recording "{name}" in {Path(directory).name}/') from None
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path.name} is not valid JSON (line {exc.lineno})') from None
    validate(recording)
    return recording


def drive_segments(drive, end_s):
    """[(t, cmd)] as sent -> [(start, end, cmd)] of non-STOP commands, using the firmware watchdog."""
    segments = []
    for (t, cmd), nxt in zip(drive, drive[1:] + [[end_s, 'STOP']]):
        if cmd == 'STOP':
            continue
        end = min(nxt[0], t + DRIVE_HOLD_S)
        if segments and segments[-1][2] == cmd and t - segments[-1][1] <= 0.02:
            segments[-1][1] = end
        else:
            segments.append([t, end, cmd])
    return [(round(a, 3), round(b, 3), c) for a, b, c in segments]


def build(raw):
    """Raw samples -> {'start_pose', 'steps': [{'duration_s', 'servo', 'drive', 'end_pose'}]}."""
    joints, end_s = raw['joints'], raw['duration_s']
    drives = drive_segments(raw['drive'], end_s)
    # Times where something moves.
    moving = []
    for prev, cur in zip(joints, joints[1:]):
        if any(abs(a - b) > MOVE_EPS for a, b in zip(prev[1:], cur[1:])):
            moving.append((prev[0], cur[0]))
    moving += [(a, b) for a, b, _ in drives]
    moving.sort()
    windows = []
    for a, b in moving:
        if windows and a - windows[-1][1] < PAUSE_S:
            windows[-1][1] = max(windows[-1][1], b)
        else:
            windows.append([a, b])
    steps = []
    for a, b in windows:
        a, b = max(0.0, a - 0.05), min(end_s, b + 0.05)
        before = [j for j in joints if j[0] <= a]
        inside = [j for j in joints if a < j[0] <= b]
        start = before[-1] if before else joints[0]
        servo = [[0.0] + start[1:]] + [[round(j[0] - a, 3)] + j[1:] for j in inside]
        step_drives = [[round(max(s, a) - a, 3), round(min(e, b) - a, 3), c] for s, e, c in drives if s < b and e > a]
        steps.append({'duration_s': round(b - a, 3), 'servo': servo, 'drive': step_drives,
                      'end_pose': dict(zip(JOINTS, servo[-1][1:]))})
    return {'name': raw['name'], 'created': raw['created'], 'duration_s': end_s,
            'start_pose': raw['start_pose'], 'tof_mm_at_start': raw['tof_mm'], 'limit_mm': raw['limit_mm'],
            'steps': steps, 'raw': {'joints': joints, 'drive': raw['drive']}}


def validate(recording):
    from .runner import valid_drive
    try:
        pose = recording['start_pose']
        steps = recording['steps']
        if not all(type(pose[k]) in (int, float) for k in JOINTS) or not steps:
            raise ValueError
        for step in steps:
            if not step['servo'] or step['duration_s'] <= 0:
                raise ValueError
            for row in step['servo']:
                if len(row) != 1 + len(JOINTS):
                    raise ValueError
            for start, end, cmd in step['drive']:
                if not (0 <= start <= end <= step['duration_s'] + 1e-6) or not valid_drive(cmd) or cmd == 'STOP':
                    raise ValueError
        limit = recording.get('limit_mm', 0)
        if type(limit) is not int or not 0 <= limit <= 2000:
            raise ValueError
    except (KeyError, TypeError, ValueError):
        raise ValueError(f'Recording "{recording.get("name", "?")}" is malformed') from None
    return recording


def describe_step(step):
    """Short human description, e.g. 'arm 40→12 %, claw 90→45°, FORWARD:100 1.4 s'."""
    first, last = step['servo'][0][1:], step['servo'][-1][1:]
    parts = []
    for name, a, b in zip(JOINTS, first, last):
        if abs(a - b) > MOVE_EPS:
            unit = ' %' if name == 'arm' else '°'
            parts.append(f'{"phone" if name == "cam" else name} {a:g}→{b:g}{unit}')
    totals = {}
    for start, end, cmd in step['drive']:
        totals[cmd] = totals.get(cmd, 0) + end - start
    parts += [f'{cmd} {seconds:.1f} s' for cmd, seconds in totals.items()]
    return ', '.join(parts) or 'hold'


def summary(recording):
    return {'name': recording['name'], 'created': recording.get('created'),
            'duration_s': recording.get('duration_s'), 'steps': len(recording['steps']),
            'limit_mm': recording.get('limit_mm', 0),
            'step_text': [describe_step(s) for s in recording['steps']]}
