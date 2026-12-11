"""Search: spin in place in fixed steps until the target is seen (up to `spins` steps).

  tilt  - phone to phone.tilt_deg from approach.json first (if set)
  look  - stopped: wait settle_s, then check look_frames fresh frames; found if
          the target is detected in look_hits of them
  spin  - one burst: SPIN_<direction>:<spin_duty> for spin_ms, then brake
Looks once before the first spin, so a target already in view costs no turning.
Spin settings: config/search.json. Detector and phone tilt: config/approach.json.
There is no odometry: spins x spin_ms is tuned by watching a full turn.
"""
import json
from dataclasses import asdict, dataclass, fields
from pathlib import Path

from ..vision.detector import Config as DetectorConfig
from .approach.config import DEFAULT_PATH as APPROACH_CONFIG, load as load_approach
from .base import CONFIDENCE_SCHEMA, FAILED, STOP, SUCCEEDED, Command, Requirements, Skill, confidence_param
from .phone_tilt import PhoneTiltSkill

DEFAULT_PATH = Path(__file__).resolve().parents[2] / 'config' / 'search.json'


@dataclass(frozen=True)
class SearchConfig:
    spins: int = 12               # spin steps for a full turn (tune by watching)
    spin_ms: int = 150            # burst length per step
    spin_duty: int = 255
    direction: str = 'left'
    settle_s: float = 0.4         # wait after braking before trusting the camera
    look_frames: int = 3          # fresh frames checked at each stop
    look_hits: int = 2            # detections among them needed to count as found
    look_timeout_s: float = 2.0   # max time to collect look_frames
    detector_timeout_s: float = 15.0  # first look waits this long for the model to load

    def validate(self):
        checks = [
            (1 <= self.spins <= 72, 'spins must be 1..72'),
            (40 <= self.spin_ms <= 2000, 'spin_ms must be 40..2000'),
            (121 <= self.spin_duty <= 255, 'spin_duty must be 121..255 (<=120 is creep)'),
            (self.direction in ('left', 'right'), "direction must be 'left' or 'right'"),
            (0 <= self.settle_s <= 3, 'settle_s must be 0..3'),
            (1 <= self.look_hits <= self.look_frames <= 10, 'need 1 <= look_hits <= look_frames <= 10'),
            (0.2 <= self.look_timeout_s <= 10, 'look_timeout_s must be 0.2..10'),
            (1 <= self.detector_timeout_s <= 120, 'detector_timeout_s must be 1..120'),
        ]
        for ok, message in checks:
            if not ok:
                raise ValueError(message)
        return self


def load(path=DEFAULT_PATH):
    path = Path(path)
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f'Search config not found: {path}') from None
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path.name} is not valid JSON (line {exc.lineno}): {exc.msg}') from None
    if not isinstance(data, dict):
        raise ValueError(f'{path.name} must be an object')
    known = {f.name for f in fields(SearchConfig)}
    for key, value in data.items():
        if key not in known:
            raise ValueError(f'Unknown setting {key} in {path.name}')
        expected = SearchConfig.__dataclass_fields__[key].default
        if isinstance(expected, int) and type(value) is not int:
            raise ValueError(f'{key} must be a whole number')
        if isinstance(expected, float) and type(value) not in (int, float):
            raise ValueError(f'{key} must be a number')
        if isinstance(expected, str) and not isinstance(value, str):
            raise ValueError(f'{key} must be text')
    values = {k: float(v) if isinstance(SearchConfig.__dataclass_fields__[k].default, float) else v
              for k, v in data.items()}
    return SearchConfig(**values).validate()


class SearchSkill(Skill):
    name = 'search'
    description = ('Spin in place in steps (config/search.json, about one full turn) until the named '
                   'object is seen by the phone camera, then stop facing roughly towards it. '
                   'Fails with not_found after the last step, or vision_error / camera_stale.')
    params_schema = {
        'type': 'object',
        'properties': {'target': {'type': 'string', 'minLength': 1, 'maxLength': 100,
                                  'description': 'Text prompt for the object, e.g. "blue bottle"'},
                       'confidence': CONFIDENCE_SCHEMA},
        'required': ['target'],
        'additionalProperties': False,
    }

    def __init__(self, config_path=DEFAULT_PATH, approach_config_path=APPROACH_CONFIG):
        super().__init__()
        self.config_path, self.approach_config_path = config_path, approach_config_path
        self.config, self.state, self.message = None, 'idle', 'idle'

    def start(self, params, now):
        unknown = set(params) - {'target', 'confidence'}
        if unknown:
            raise ValueError(f'Unknown parameter {sorted(unknown)[0]}')
        target = params.get('target')
        if not isinstance(target, str) or not target.strip() or len(target) > 100:
            raise ValueError('Enter the target object (1-100 characters)')
        self.config = load(self.config_path)
        shared = load_approach(self.approach_config_path)
        v = shared.vision
        confidence = confidence_param(params, v.confidence)
        self.camera, self.max_frame_age = v.camera, shared.safety.max_frame_age_s
        self.vision_config = DetectorConfig(backend='yoloe', model=v.model, device=v.device,
                                            confidence=confidence, prompts=(target.strip(),))
        self.config_dict = {'search': asdict(self.config), 'vision': {**asdict(v), 'confidence': confidence}}
        self.target, self.result, self.now, self.started = target.strip(), None, now, now
        self.spins_done, self.spin_until, self.look_since = 0, 0.0, now
        self.frames_seen, self.hits, self.best, self.last_sequence = 0, 0, None, None
        self.first_look = True
        self.tilt = None
        self.state = 'look'
        if shared.phone.tilt_deg is not None:
            self.tilt = PhoneTiltSkill(shared.phone.tolerance_deg, shared.phone.timeout_s)
            self.tilt.start({'deg': shared.phone.tilt_deg}, now)
            self.state = 'tilt'
        self.message = f'Looking for "{self.target}"'

    def requirements(self):
        return Requirements(camera=self.camera, vision_config=self.vision_config)

    @property
    def pending(self):
        if self.state == 'tilt' and self.tilt is not None:
            return self.tilt.pending
        return self._pending

    def interrupt(self):
        if self.state == 'spin':
            self._begin_look()  # the interrupted burst still counts as a step

    def _begin_look(self):
        self.state, self.look_since = 'look', self.now
        self.frames_seen, self.hits, self.best = 0, 0, None

    def _fail(self, reason, message):
        self.message = message
        return self.finish(FAILED, reason, message, spins_done=self.spins_done)

    def step(self, x):
        self._pending = None
        if self.result is not None:
            return STOP
        self.now = now = x.now
        c = self.config
        if self.state == 'tilt':
            command = self.tilt.step(x)
            self.message = self.tilt.message
            if self.tilt.result is None:
                return Command(arm=command.arm)
            if self.tilt.result.status != SUCCEEDED:
                return self._fail(self.tilt.result.reason, self.tilt.result.message)
            self._begin_look()
            return STOP
        if x.vision_state == 'error':
            return self._fail('vision_error', x.vision_error or 'Detector failed')

        if self.state == 'spin':
            if now >= self.spin_until:
                self.spins_done += 1
                self._begin_look()
                return STOP
            return Command(drive=f'SPIN_{c.direction.upper()}:{c.spin_duty}')

        # look: robot stopped
        if self.first_look and x.vision_state == 'loading':
            self.look_since = now  # model still loading: don't count this time
            if now - self.started > c.detector_timeout_s:
                return self._fail('vision_error', f'Detector still loading after {c.detector_timeout_s} s')
            self.message = 'Loading detector'
            return STOP
        settled_at = self.look_since + c.settle_s
        frame = x.frame
        if (frame is not None and frame.sequence != self.last_sequence and frame.stamp >= settled_at
                and now - frame.stamp <= self.max_frame_age):
            self.last_sequence = frame.sequence
            self.frames_seen += 1
            if frame.detections:
                self.hits += 1
                best = max(frame.detections, key=lambda d: d.score)
                if self.best is None or best.score > self.best.score:
                    self.best = best
        if self.hits >= c.look_hits:
            self.first_look = False
            b = self.best
            self.message = f'Found "{self.target}" after {self.spins_done} spin(s)'
            return self.finish(SUCCEEDED, 'found', self.message, spins_done=self.spins_done,
                               spin_ms_total=self.spins_done * c.spin_ms, label=b.label, score=round(b.score, 2),
                               center_x=round(b.center_x, 3), box=[round(v, 3) for v in (b.x1, b.y1, b.x2, b.y2)])
        looked = self.frames_seen >= c.look_frames
        if not looked and now - settled_at > c.look_timeout_s:
            if self.frames_seen == 0:
                return self._fail('camera_stale', 'No fresh phone camera detections while stopped')
            looked = True
        if not looked:
            self.message = f'Looking ({self.spins_done}/{c.spins} spins done)'
            return STOP
        self.first_look = False
        if self.spins_done >= c.spins:
            return self._fail('not_found', f'"{self.target}" not seen after {c.spins} spins '
                              f'({c.spins} x {c.spin_ms} ms at {c.spin_duty})')
        if not self.gate(x, f'spin:{self.spins_done + 1}',
                         f'Spin {c.direction} {c.spin_ms} ms at {c.spin_duty} (spin {self.spins_done + 1}/{c.spins})'):
            self.message = 'Not in view; waiting for approval to spin'
            return STOP
        self.state, self.spin_until = 'spin', now + c.spin_ms / 1000
        self.message = f'Spinning ({self.spins_done + 1}/{c.spins})'
        return Command(drive=f'SPIN_{c.direction.upper()}:{c.spin_duty}')

    def progress(self):
        if self.config is None:
            return {'state': 'idle'}
        return {'state': self.state, 'message': self.message, 'target': self.target,
                'spins_done': self.spins_done, 'spins': self.config.spins,
                'hits': self.hits, 'frames_seen': self.frames_seen}
