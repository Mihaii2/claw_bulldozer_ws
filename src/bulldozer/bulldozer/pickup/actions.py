"""Actions match firmware arm_callback, not assumed absolute servo positions."""
from dataclasses import dataclass, asdict

DRIVE = {'forward': 'FORWARD', 'backward': 'REVERSE', 'left': 'SPIN_LEFT', 'right': 'SPIN_RIGHT'}
JOINT = {'arm_up': 'ARM_UP', 'arm_down': 'ARM_DOWN', 'cup_up': 'CUP_UP',
         'cup_down': 'CUP_DOWN', 'claw_open': 'CLAW_OPEN', 'claw_close': 'CLAW_CLOSE'}
DESCRIPTION = {
    'drive': 'direction forward/backward/left/right, duration_ms 50..750, duty 166..220; normally use 300..600 ms and duty 190..220 for approach, shorter pulses near contact',
    'joint': 'direction arm_up/arm_down/cup_up/cup_down/claw_open/claw_close, steps 1..6; normally use 3..5 steps for preparation, 1..2 for fine adjustment',
    'cup_claw': 'direction cup_up/cup_down; secondary claw_open/claw_close; steps 1..4',
    'observe': 'Request another observation without moving',
    'ask_operator': 'Ask a question in reason and wait for feedback',
    'success': 'Report apparent success, not verified physical contact',
    'stop': 'Stop the attempt',
    'units': 'Each arm step changes height intent by 2.25 percentage points; cup/claw steps change intent by 3.5 degrees. Firmware may clamp these. No ground or level calibration; no measured joints; claw camera is fixed.'}

@dataclass(frozen=True)
class Proposal:
    action: str
    direction: str
    secondary: str
    duration_ms: int
    duty: int
    steps: int
    strategy: str
    reason: str
    expected: str

    def validate(self):
        if self.action not in DESCRIPTION or self.action == 'units':
            raise ValueError('Unknown action')
        if any(type(v) is not int for v in (self.duration_ms, self.duty, self.steps)):
            raise ValueError('Action quantities must be integers')
        if self.action == 'drive':
            if self.direction not in DRIVE or not 50 <= self.duration_ms <= 750 or not 166 <= self.duty <= 220:
                raise ValueError('Drive pulse outside allowed bounds')
        elif self.action == 'joint':
            if self.direction not in JOINT or not 1 <= self.steps <= 6:
                raise ValueError('Joint command outside allowed bounds')
        elif self.action == 'cup_claw':
            if self.direction not in ('cup_up', 'cup_down') or self.secondary not in ('claw_open', 'claw_close') or not 1 <= self.steps <= 4:
                raise ValueError('Invalid coordinated cup/claw action')
        if any(not isinstance(v, str) or len(v) > 2000 for v in (self.strategy, self.reason, self.expected)):
            raise ValueError('Invalid action explanation')
        return self

    def to_dict(self):
        return asdict(self)
