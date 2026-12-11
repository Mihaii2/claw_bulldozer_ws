"""Skill interface shared by every behaviour the runner (or a future LLM planner) can invoke.

A skill is a pure state machine: ``step(inputs) -> Command``. It never talks to
ROS, threads or the camera directly. The runner gathers inputs, enforces
safety, sends commands and stops the robot on every exit path.

Approval: at each decision point (before a turn, a drive segment, a servo move)
the skill calls ``self.gate(inputs, action, text)``. In auto mode it passes.
Otherwise the skill stays stopped and exposes ``pending`` until the operator
approves exactly that (seq, action); the approval is single-use.
"""
from dataclasses import dataclass, field
from typing import Any

SUCCEEDED, FAILED, CANCELLED = 'succeeded', 'failed', 'cancelled'


@dataclass(frozen=True)
class Box:
    """Detection box in normalized image coordinates (0..1, origin top-left)."""
    x1: float
    y1: float
    x2: float
    y2: float
    label: str = ''
    score: float = 0.0

    @property
    def center_x(self):
        return (self.x1 + self.x2) / 2

    @property
    def bottom(self):
        return self.y2


@dataclass(frozen=True)
class Frame:
    """One camera frame that has been through the detector."""
    sequence: int
    stamp: float  # time.monotonic() when the laptop received the frame
    detections: tuple[Box, ...]


@dataclass(frozen=True)
class TofSample:
    mm: int        # firmware value: -1 = not ready, 4000 = no valid zone
    stamp: float   # time.monotonic() when the reading arrived


@dataclass(frozen=True)
class JointSample:
    """Commanded servo positions from firmware /bulldozer/joint_state (no encoders).
    Keys: cam, cam_target (degrees), arm (percent), cup, claw (degrees)."""
    values: dict
    stamp: float


@dataclass(frozen=True)
class Inputs:
    now: float
    frame: Frame | None = None
    vision_state: str = 'off'
    vision_error: str | None = None
    tof: TofSample | None = None
    joints: JointSample | None = None
    auto: bool = True                  # False: every gated step needs approval
    approval: tuple | None = None      # (seq, action) approved by the operator


@dataclass(frozen=True)
class Command:
    """What the robot should do this tick. ``drive`` is refreshed by the runner
    every tick (firmware watchdog is 160 ms); ``arm`` commands are sent once."""
    drive: str = 'STOP'
    arm: tuple[str, ...] = ()


STOP = Command()


@dataclass(frozen=True)
class Requirements:
    """Set up by the runner before the first step and undone afterwards."""
    camera: str | None = None
    vision_config: Any = None      # bulldozer.vision.detector.Config
    tof_limit_mm: int | None = None


@dataclass(frozen=True)
class SkillResult:
    status: str                    # succeeded / failed / cancelled
    reason: str                    # short machine-readable code, e.g. 'arrived', 'target_lost'
    message: str = ''
    data: dict = field(default_factory=dict)

    def to_dict(self):
        return {'status': self.status, 'reason': self.reason, 'message': self.message, 'data': self.data}


class Skill:
    """Base class. Subclasses set name/description/params_schema and implement
    start(), requirements(), step() and progress(). Set ``self.result`` to finish."""
    name = ''
    description = ''
    params_schema: dict = {}

    def __init__(self):
        self.result: SkillResult | None = None
        self._pending = None
        self._gate_seq = 0

    @property
    def pending(self):
        """Step waiting for approval this tick: {'seq', 'action', 'text'}; action None = nothing to approve."""
        return self._pending

    def gate(self, inputs, action, text):
        """Call at a decision point, every tick, before starting a step. True = start it now."""
        if inputs.auto or inputs.approval == (self._gate_seq, action):
            self._pending = None
            self._gate_seq += 1
            return True
        self._pending = {'seq': self._gate_seq, 'action': action, 'text': text}
        return False

    def wait(self, text):
        """Show a waiting message with nothing to approve (e.g. target not visible)."""
        self._pending = {'seq': self._gate_seq, 'action': None, 'text': text}

    def interrupt(self):
        """Operator paused mid-step: drop the current step and return to a decision point."""

    def start(self, params: dict, now: float) -> None:
        """Validate params and reset state. Raise ValueError for bad input."""
        raise NotImplementedError

    def requirements(self) -> Requirements:
        return Requirements()

    def step(self, inputs: Inputs) -> Command:
        raise NotImplementedError

    def progress(self) -> dict:
        return {}

    def finish(self, status, reason, message='', **data):
        self.result = SkillResult(status, reason, message, data)
        return STOP


CONFIDENCE_SCHEMA = {'type': 'number', 'minimum': 0.05, 'maximum': 0.95,
                     'description': 'Optional detector confidence threshold; default vision.confidence in approach.json'}


def confidence_param(params, default):
    """Optional 'confidence' skill parameter (0.05..0.95), else the configured default."""
    if 'confidence' not in params:
        return default
    value = params['confidence']
    if type(value) not in (int, float) or not 0.05 <= value <= 0.95:
        raise ValueError('confidence must be a number from 0.05 to 0.95')
    return float(value)
