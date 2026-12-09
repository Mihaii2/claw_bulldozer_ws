"""Replay a recorded manual motion (see recording.py) at the original speed.

0. Move to the recorded start pose at manual (teleop) speed, unless already there.
1..n. Each recorded step: servo targets follow the recorded trajectory, drive
   commands are re-sent for their recorded time windows. Then wait until the
   firmware reports the step's end pose.

Each step is an approval point. Pause mid-step -> resume from that point.
Arm/cup/claw replay exactly (commanded positions); drive replays time only.
"""
from .base import FAILED, STOP, SUCCEEDED, Command, Requirements, Skill
from .recording import DEFAULT_DIR, JOINTS, describe_step, load

PREFIX = {'cam': 'CAM', 'arm': 'ARM', 'cup': 'CUP', 'claw': 'CLAW'}
MANUAL_RATE = {'cam': 160.0, 'arm': 45.0, 'cup': 70.0, 'claw': 70.0}  # per second, as teleop keys
TOLERANCE = 3.0          # deg / % between commanded and reported pose
SEND_PERIOD_S = 0.08     # servo target updates ~12 Hz (recorded at ~10 Hz)
SEND_EPS = 0.2
SETTLE_TIMEOUT_S = 1.5
JOINTS_MAX_AGE_S = 1.0


def interpolate(rows, t):
    """rows: [[t, v1..vn], ...] sorted by t -> values at t (held at the ends)."""
    if t <= rows[0][0]:
        return rows[0][1:]
    for a, b in zip(rows, rows[1:]):
        if t <= b[0]:
            f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
            return [x + f * (y - x) for x, y in zip(a[1:], b[1:])]
    return rows[-1][1:]


class ReplaySkill(Skill):
    name = 'replay'
    description = ('Replay a motion recorded from manual control (arm, cup, claw, phone tilt and driving) '
                   'at the original speed, after moving to its recorded start pose. Arm and claw are '
                   'exact; driving replays durations only. Fails with no_joint_state or pose_not_reached.')
    params_schema = {
        'type': 'object',
        'properties': {'recording': {'type': 'string', 'description': 'Name of a saved recording'}},
        'required': ['recording'],
        'additionalProperties': False,
    }

    def __init__(self, directory=DEFAULT_DIR):
        super().__init__()
        self.directory = directory
        self.recording, self.message = None, 'idle'

    def start(self, params, now):
        unknown = set(params) - {'recording'}
        if unknown:
            raise ValueError(f'Unknown parameter {sorted(unknown)[0]}')
        self.recording = load(self.directory, params.get('recording'))
        self.steps = self.recording['steps']
        self.index = 0             # 0 = start pose, 1..n = recorded steps
        self.phase = 'decide'      # decide -> run -> settle -> (next) decide
        self.offset = 0.0          # resume point inside the running step
        self.started, self.now, self.result = now, now, None
        self.pose, self.joints_stamp, self.sent, self.sent_at = None, None, {}, -1.0
        self.message = 'Ready'

    def requirements(self):
        return Requirements(tof_limit_mm=self.recording.get('limit_mm', 0))

    # ------------------------------------------------------------ helpers
    def _trajectory(self):
        """Servo rows and drive windows of the current step (index 0 = move to start pose)."""
        if self.index == 0:
            target = [self.recording['start_pose'][k] for k in JOINTS]
            here = [self.pose[k] for k in JOINTS]
            duration = max([abs(t - h) / MANUAL_RATE[k] for k, t, h in zip(JOINTS, target, here)] + [0.1])
            return [[0.0] + here, [duration] + target], [], duration
        step = self.steps[self.index - 1]
        return step['servo'], step['drive'], step['duration_s']

    def _end_pose(self):
        if self.index == 0:
            return self.recording['start_pose']
        return self.steps[self.index - 1]['end_pose']

    def _at(self, pose):
        return self.pose is not None and all(abs(self.pose[k] - pose[k]) <= TOLERANCE for k in JOINTS)

    def _step_text(self):
        if self.index == 0:
            target = self.recording['start_pose']
            parts = [f'{"phone" if k == "cam" else k} {self.pose[k]:g}→{target[k]:g}{" %" if k == "arm" else "°"}'
                     for k in JOINTS if abs(self.pose[k] - target[k]) > TOLERANCE]
            text = 'Move to the recorded start pose: ' + ', '.join(parts)
            tof = self.recording.get('tof_mm_at_start')
            if tof is not None and self.tof_mm is not None:
                text += f' (recorded at ToF {tof} mm, now {self.tof_mm} mm)'
            return text
        step = self.steps[self.index - 1]
        text = f'Step {self.index}/{len(self.steps)}: {describe_step(step)} ({step["duration_s"]:.1f} s)'
        return text + (f', resume at {self.offset:.1f} s' if self.offset else '')

    def _servo_commands(self, values, force=False):
        if not force and self.now - self.sent_at < SEND_PERIOD_S:
            return ()
        commands = []
        for k, v in zip(JOINTS, values):
            v = round(max(0.0, min(100.0 if k == 'arm' else 180.0, v)), 1)
            if force or k not in self.sent or abs(self.sent[k] - v) >= SEND_EPS:
                self.sent[k] = v
                commands.append(f'{PREFIX[k]}:{v:g}')
        if commands:
            self.sent_at = self.now
        return tuple(commands)

    def _fail(self, reason, message):
        self.message = message
        return self.finish(FAILED, reason, message, step=self.index, pose=self.pose)

    # --------------------------------------------------------------- step
    def interrupt(self):
        if self.phase == 'run':
            self.offset = min(self.now - self.run_started, self._trajectory()[2])
            self.phase = 'decide'

    def step(self, x):
        self._pending = None
        if self.result is not None:
            return STOP
        self.now = now = x.now
        self.tof_mm = x.tof.mm if x.tof is not None and x.tof.mm > 0 else None
        j = x.joints
        if j is not None and all(k in j.values for k in JOINTS):
            self.pose, self.joints_stamp = {k: float(j.values[k]) for k in JOINTS}, j.stamp
        if self.joints_stamp is None or now - self.joints_stamp > JOINTS_MAX_AGE_S:
            if now - self.started > JOINTS_MAX_AGE_S:
                return self._fail('no_joint_state', 'No /bulldozer/joint_state from the robot (flash the current firmware)')
            self.message = 'Waiting for robot joint state'
            return STOP

        if self.phase == 'decide':
            if self.index == 0 and self._at(self.recording['start_pose']):
                self.index, self.message = 1, 'Already at the start pose'
            if self.index > len(self.steps):
                self.message = 'Replay finished'
                return self.finish(SUCCEEDED, 'replayed', self.message, steps=len(self.steps), pose=self.pose)
            if not self.gate(x, f'replay:{self.index}', self._step_text()):
                self.message = 'Waiting for approval'
                return STOP
            self.phase, self.run_started = 'run', now - self.offset
            self._rows = self._trajectory()
            self.sent, self.sent_at = {}, -1.0
            return Command(arm=self._servo_commands(interpolate(self._rows[0], self.offset), force=True))

        rows, drives, duration = self._rows
        if self.phase == 'run':
            t = now - self.run_started
            if t >= duration:
                self.phase, self.settle_started, self.offset = 'settle', now, 0.0
                return Command(arm=self._servo_commands(rows[-1][1:], force=True))
            drive = next((cmd for start, end, cmd in drives if start <= t < end), 'STOP')
            self.message = f'{"Moving to start pose" if self.index == 0 else f"Step {self.index}/{len(self.steps)}"} ({t:.1f}/{duration:.1f} s)'
            return Command(drive=drive, arm=self._servo_commands(interpolate(rows, t)))

        # settle: robot stopped, wait for the reported pose to match the step's end pose
        if self._at(self._end_pose()):
            self.index, self.phase = self.index + 1, 'decide'
            return STOP
        if now - self.settle_started > SETTLE_TIMEOUT_S:
            want = self._end_pose()
            off = ', '.join(f'{k} {self.pose[k]:g} (wanted {want[k]:g})' for k in JOINTS
                            if abs(self.pose[k] - want[k]) > TOLERANCE)
            return self._fail('pose_not_reached', f'Step {self.index}: firmware limits kept {off}. '
                              'Start the replay from the same arm/phone position as the recording.')
        self.message = 'Settling'
        return STOP

    def progress(self):
        if self.recording is None:
            return {'state': 'idle'}
        return {'state': 'replay', 'recording': self.recording['name'], 'step': self.index,
                'steps': len(self.steps), 'phase': self.phase, 'message': self.message, 'pose': self.pose}
