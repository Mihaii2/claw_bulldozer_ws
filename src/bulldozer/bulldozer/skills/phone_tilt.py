"""Move the phone camera tilt servo to an absolute angle and wait until it is there.

Needs firmware with the "CAM:<deg>" arm command and /bulldozer/joint_state.
The firmware may clamp the angle when the arm is raised above ~70 %; that is
reported as tilt_blocked instead of waiting for the timeout.
"""
from .base import FAILED, STOP, SUCCEEDED, Command, Skill

JOINTS_MAX_AGE_S = 1.0
RESEND_S = 1.0
CLAMP_CHECK_S = 0.4  # after this, a firmware target different from ours means it was clamped


class PhoneTiltSkill(Skill):
    name = 'phone_tilt'
    description = ('Tilt the phone camera to an angle in degrees (0..180) and wait until it is there. '
                   'Fails with tilt_blocked if the firmware limits the angle (arm raised), or '
                   'no_joint_state if the firmware does not report servo positions.')
    params_schema = {
        'type': 'object',
        'properties': {'deg': {'type': 'number', 'minimum': 0, 'maximum': 180, 'description': 'Phone tilt angle'}},
        'required': ['deg'],
        'additionalProperties': False,
    }

    def __init__(self, tolerance_deg=2.0, timeout_s=3.0):
        super().__init__()
        self.tolerance_deg, self.timeout_s = tolerance_deg, timeout_s
        self.deg, self.cam, self.message = None, None, 'idle'

    def start(self, params, now):
        unknown = set(params) - {'deg'}
        if unknown:
            raise ValueError(f'Unknown parameter {sorted(unknown)[0]}')
        deg = params.get('deg')
        if type(deg) not in (int, float) or not 0 <= deg <= 180:
            raise ValueError('deg must be a number from 0 to 180')
        self.deg = round(float(deg), 1)
        self.started, self.first_sent, self.sent_at = now, None, None
        self.result, self.cam, self.message = None, None, f'Moving phone to {self.deg:g}°'

    def step(self, x):
        self._pending = None
        if self.result is not None:
            return STOP
        now, j = x.now, x.joints
        fresh = j is not None and now - j.stamp <= JOINTS_MAX_AGE_S and 'cam' in j.values
        if fresh:
            self.cam = j.values['cam']
            target = j.values.get('cam_target', self.cam)
            if abs(self.cam - self.deg) <= self.tolerance_deg and abs(target - self.deg) <= self.tolerance_deg:
                self.message = f'Phone at {self.cam:g}°'
                return self.finish(SUCCEEDED, 'reached', self.message, cam_deg=self.cam)
            if (self.first_sent is not None and now - self.first_sent > CLAMP_CHECK_S and j.stamp > self.first_sent
                    and abs(target - self.deg) > self.tolerance_deg):
                return self._fail('tilt_blocked', f'Firmware limited the phone to {target:g}° instead of '
                                  f'{self.deg:g}° (arm probably raised too high). Lower the arm first.')
        if self.first_sent is None:
            # Already there -> success above without asking. Otherwise the move is a gated step.
            if not self.gate(x, f'CAM:{self.deg:g}', f'Tilt phone to {self.deg:g}°'
                             + (f' (now {self.cam:g}°)' if self.cam is not None else '')):
                self.message = 'Waiting for approval to tilt the phone'
                return STOP
            self.started = now  # timeout counts from the move, not from waiting
        if now - self.started > self.timeout_s:
            if not fresh:
                return self._fail('no_joint_state', 'No /bulldozer/joint_state from the robot. Flash the new '
                                  'firmware, or set phone.tilt_deg to null in approach.json.')
            return self._fail('tilt_blocked', f'Phone stuck at {self.cam:g}° (wanted {self.deg:g}°)')
        if self.sent_at is None or now - self.sent_at >= RESEND_S:
            self.sent_at = now
            if self.first_sent is None:
                self.first_sent = now
            return Command(arm=(f'CAM:{self.deg:g}',))
        return STOP

    def _fail(self, reason, message):
        self.message = message
        return self.finish(FAILED, reason, message, cam_deg=self.cam, wanted_deg=self.deg)

    def progress(self):
        return {'state': 'tilt', 'message': self.message, 'cam_deg': self.cam, 'wanted_deg': self.deg}
