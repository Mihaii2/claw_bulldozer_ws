"""Move phone tilt, arm, cup and claw to a named pose from config/poses.json.

All joints move together at manual (teleop) speed, then the skill waits until
/bulldozer/joint_state reports the pose. Firmware collision limits still apply;
if they keep a joint elsewhere the result is pose_not_reached.
"""
import json
from pathlib import Path

from .base import FAILED, STOP, SUCCEEDED, Command, Skill
from .recording import JOINTS
from .replay import (JOINTS_MAX_AGE_S, MANUAL_RATE, PREFIX, SEND_EPS, SEND_PERIOD_S, SETTLE_TIMEOUT_S,
                     TOLERANCE, interpolate)

DEFAULT_PATH = Path(__file__).resolve().parents[2] / 'config' / 'poses.json'
LIMITS = {'cam': 180.0, 'arm': 100.0, 'cup': 180.0, 'claw': 180.0}


def load_pose(name, path=DEFAULT_PATH):
    path = Path(path)
    try:
        poses = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f'Poses file not found: {path}') from None
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path.name} is not valid JSON (line {exc.lineno})') from None
    pose = poses.get(name) if isinstance(poses, dict) else None
    if not isinstance(pose, dict):
        raise ValueError(f'No pose "{name}" in {path.name}')
    if set(pose) != set(JOINTS):
        raise ValueError(f'Pose "{name}" needs exactly {", ".join(JOINTS)}')
    for joint, value in pose.items():
        if type(value) not in (int, float) or not 0 <= value <= LIMITS[joint]:
            raise ValueError(f'Pose "{name}": {joint} must be 0..{LIMITS[joint]:g}')
    return {k: float(pose[k]) for k in JOINTS}


class PoseSkill(Skill):
    """One instance per named pose (registered as its own skill)."""
    params_schema = {'type': 'object', 'properties': {}, 'additionalProperties': False}

    def __init__(self, name, pose_name, description, path=DEFAULT_PATH):
        super().__init__()
        self.name, self.pose_name, self.description, self.path = name, pose_name, description, path
        self.target, self.message = None, 'idle'

    def start(self, params, now):
        if params:
            raise ValueError(f'Unknown parameter {sorted(params)[0]}')
        self.target = load_pose(self.pose_name, self.path)
        self.started, self.now, self.result = now, now, None
        self.pose, self.joints_stamp, self.phase = None, None, 'decide'
        self.message = f'Moving to "{self.pose_name}"'

    def _fail(self, reason, message):
        self.message = message
        return self.finish(FAILED, reason, message, pose=self.pose, wanted=self.target)

    def _at_target(self):
        return all(abs(self.pose[k] - self.target[k]) <= TOLERANCE for k in JOINTS)

    def step(self, x):
        self._pending = None
        if self.result is not None:
            return STOP
        self.now = now = x.now
        j = x.joints
        if j is not None and all(k in j.values for k in JOINTS):
            self.pose, self.joints_stamp = {k: float(j.values[k]) for k in JOINTS}, j.stamp
        if self.joints_stamp is None or now - self.joints_stamp > JOINTS_MAX_AGE_S:
            if now - self.started > JOINTS_MAX_AGE_S:
                return self._fail('no_joint_state', 'No /bulldozer/joint_state from the robot (flash the current firmware)')
            self.message = 'Waiting for robot joint state'
            return STOP

        if self.phase == 'decide':
            if self._at_target():
                self.message = f'Already at "{self.pose_name}"'
                return self.finish(SUCCEEDED, 'reached', self.message, pose=self.pose)
            changes = ', '.join(f'{"phone" if k == "cam" else k} {self.pose[k]:g}→{self.target[k]:g}{" %" if k == "arm" else "°"}'
                                for k in JOINTS if abs(self.pose[k] - self.target[k]) > TOLERANCE)
            if not self.gate(x, f'pose:{self.pose_name}', f'Move to "{self.pose_name}": {changes}'):
                self.message = 'Waiting for approval'
                return STOP
            here = [self.pose[k] for k in JOINTS]
            there = [self.target[k] for k in JOINTS]
            self.duration = max([abs(b - a) / MANUAL_RATE[k] for k, a, b in zip(JOINTS, here, there)] + [0.1])
            self.rows, self.move_started, self.phase = [[0.0] + here, [self.duration] + there], now, 'move'
            self.sent, self.sent_at = {}, -1.0

        if self.phase == 'move':
            t = now - self.move_started
            done = t >= self.duration
            if done:
                self.phase, self.settle_started = 'settle', now
            self.message = f'Moving ({min(t, self.duration):.1f}/{self.duration:.1f} s)'
            return Command(arm=self._commands(interpolate(self.rows, t), force=done))

        if self._at_target():
            self.message = f'At "{self.pose_name}"'
            return self.finish(SUCCEEDED, 'reached', self.message, pose=self.pose)
        if now - self.settle_started > SETTLE_TIMEOUT_S:
            off = ', '.join(f'{k} {self.pose[k]:g} (wanted {self.target[k]:g})' for k in JOINTS
                            if abs(self.pose[k] - self.target[k]) > TOLERANCE)
            return self._fail('pose_not_reached', f'Firmware limits kept {off}')
        self.message = 'Settling'
        return STOP

    def _commands(self, values, force=False):
        """Changed targets only, ~12 Hz (micro-ROS link); force sends all (final target)."""
        if not force and self.now - self.sent_at < SEND_PERIOD_S:
            return ()
        out = []
        for k, v in zip(JOINTS, values):
            v = round(v, 1)
            if force or k not in self.sent or abs(self.sent[k] - v) >= SEND_EPS:
                self.sent[k] = v
                out.append(f'{PREFIX[k]}:{v:g}')
        self.sent_at = self.now
        return tuple(out)

    def interrupt(self):
        if self.phase == 'move':
            self.phase = 'decide'  # re-approve from wherever the arm stopped

    def progress(self):
        return {'state': 'pose', 'message': self.message, 'pose': self.pose, 'target': self.target}
