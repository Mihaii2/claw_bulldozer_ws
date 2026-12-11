"""Bounded drive primitive: one short, timed motion, then brake.

Meant for planners (LLM agents) that need a small move no other skill covers.
Limits (no wheel odometry, no rear sensor):
  forward / arc_left / arc_right : <= 1000 ms, speed creep or slow
  backward                       : <=  500 ms, speed creep or slow
  spin_left / spin_right         : <=  500 ms, any speed
The forward ToF hard stop (operator's LIMIT) stays active for forward and arcs.
"""
from .base import FAILED, STOP, SUCCEEDED, Command, Skill

DIRECTIONS = {
    'forward': 'FORWARD', 'backward': 'REVERSE', 'spin_left': 'SPIN_LEFT', 'spin_right': 'SPIN_RIGHT',
    'arc_left': 'FWD_LEFT', 'arc_right': 'FWD_RIGHT',
}
# Straight/arc and spin duties per speed. 'slow' spins use 166: 155 can stall when skid-steering.
DUTY = {'creep': (100, 100), 'slow': (155, 166), 'fast': (255, 255)}
MAX_MS = {'forward': 1000, 'arc_left': 1000, 'arc_right': 1000, 'backward': 500, 'spin_left': 500, 'spin_right': 500}
SPEEDS = {'forward': ('creep', 'slow'), 'arc_left': ('creep', 'slow'), 'arc_right': ('creep', 'slow'),
          'backward': ('creep', 'slow'), 'spin_left': ('creep', 'slow', 'fast'), 'spin_right': ('creep', 'slow', 'fast')}


class DriveSkill(Skill):
    name = 'drive'
    description = ('One short timed drive, then brake. direction: forward, backward, spin_left, spin_right, '
                   'arc_left, arc_right (one track drives). speed: creep (pulsed, slowest), slow, fast '
                   '(spins only). duration_ms: forward/arcs <= 1000, backward and spins <= 500. '
                   'Forward and arcs stop early if the front ToF hard stop triggers. No odometry: '
                   'distance and angle are not measured; check with the camera afterwards.')
    params_schema = {
        'type': 'object',
        'properties': {
            'direction': {'type': 'string', 'enum': list(DIRECTIONS)},
            'speed': {'type': 'string', 'enum': ['creep', 'slow', 'fast']},
            'duration_ms': {'type': 'integer', 'minimum': 50, 'maximum': 1000},
        },
        'required': ['direction', 'speed', 'duration_ms'],
        'additionalProperties': False,
    }

    def __init__(self):
        super().__init__()
        self.command, self.message = None, 'idle'

    def start(self, params, now):
        unknown = set(params) - set(self.params_schema['properties'])
        if unknown:
            raise ValueError(f'Unknown parameter {sorted(unknown)[0]}')
        direction, speed, ms = params.get('direction'), params.get('speed'), params.get('duration_ms')
        if direction not in DIRECTIONS:
            raise ValueError(f'direction must be one of {", ".join(DIRECTIONS)}')
        if speed not in SPEEDS[direction]:
            raise ValueError(f'{direction} allows speed {" or ".join(SPEEDS[direction])}')
        if type(ms) is not int or not 50 <= ms <= MAX_MS[direction]:
            raise ValueError(f'{direction} duration_ms must be 50..{MAX_MS[direction]}')
        straight, spin = DUTY[speed]
        duty = spin if direction.startswith('spin') else straight
        self.command, self.duration = f'{DIRECTIONS[direction]}:{duty}', ms / 1000
        self.text = f'Drive {direction.replace("_", " ")} at {speed} ({self.command}) for {ms} ms'
        self.result, self.phase, self.driven = None, 'decide', 0.0
        self.tof_before = self.tof_after = None
        self.message = self.text

    def interrupt(self):
        if self.phase == 'drive':
            self.driven += self.now - self.drive_started
            self.phase = 'paused'

    def step(self, x):
        self._pending = None
        if self.result is not None:
            return STOP
        self.now = now = x.now
        tof = x.tof.mm if x.tof is not None and 0 < x.tof.mm < 4000 else None
        if self.phase == 'decide':
            if not self.gate(x, f'drive:{self.command}/{round(self.duration * 1000)}', self.text):
                self.message = 'Waiting for approval'
                return STOP
            self.phase, self.drive_started, self.tof_before = 'drive', now, tof
        if self.phase == 'paused':
            self.message = f'Paused after {round(self.driven * 1000)} ms (not resumed)'
            return self.finish(FAILED, 'paused', self.message, driven_ms=round(self.driven * 1000))
        if self.phase == 'drive':
            if now - self.drive_started >= self.duration:
                self.driven = self.duration
                self.phase, self.settle_until = 'settle', now + 0.4  # brake + let the camera catch up
                return STOP
            self.message = f'{self.command} ({now - self.drive_started:.1f}/{self.duration:.1f} s)'
            return Command(drive=self.command)
        if now < self.settle_until:
            return STOP
        self.message = 'Done'
        return self.finish(SUCCEEDED, 'done', self.text, driven_ms=round(self.driven * 1000),
                           tof_before_mm=self.tof_before, tof_after_mm=tof)

    def progress(self):
        return {'state': 'drive', 'message': self.message}
