"""Tunable approach settings, loaded from config/approach.json at every start.

Missing keys use the defaults below. Unknown keys (typos) and contradictory
values are rejected with a message naming the setting.
"""
import json
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

DEFAULT_PATH = Path(__file__).resolve().parents[3] / 'config' / 'approach.json'
FIRMWARE_CREEP_MAX = 120     # firmware: duty <= 120 means pulsed creep
FIRMWARE_CREEP_MARGIN = 100  # firmware auto-creeps forward within LIMIT + 100 mm
OPTIONAL_NUMBERS = {'phone.tilt_deg'}  # number or null


@dataclass(frozen=True)
class Image:
    center_x: float = 0.5        # image x (0 left .. 1 right) in line with the scoop
    slow_down_line: float = 0.6  # box bottom below this -> creep
    arrived_line: float = 0.9    # box bottom below this -> stop (when ToF can't see the object)


@dataclass(frozen=True)
class Align:
    start_correcting: float = 0.08    # |error| above this stops driving and corrects heading
    aligned: float = 0.04             # |error| below this counts as aligned
    big_error: float = 0.2            # above this, use a spin burst instead of creep pulses
    invert_turn: bool = False         # set true if the robot turns away from the target
    creep_error_per_pulse: float = 0.03  # starting guess of image shift per creep spin pulse; learned during a run
    max_creep_pulses: int = 3
    burst_ms: int = 120               # spin burst length for big errors
    settle_s: float = 0.3             # wait after a turn before trusting the camera
    settle_frames: int = 2            # fresh frames needed after settling
    max_attempts: int = 15            # turns per alignment before giving up


@dataclass(frozen=True)
class Steer:
    """Correct small heading errors while rolling, with FWD_LEFT / FWD_RIGHT (teleop W+A / W+D):
    one track drives, the other coasts. Each period, a share of the time proportional to the
    error is spent arcing, the rest straight. Bigger errors still stop and turn-then-look."""
    enabled: bool = True
    deadband: float = 0.03       # |error| below this: straight
    full_error: float = 0.2      # |error| at/above this: max_fraction of each period arcing
    max_fraction: float = 1.0
    period_s: float = 0.4        # while driving; while creeping the period is creep_slots pulses
    creep_slots: int = 3
    duty: int = 166              # arc duty while driving (one track carries the load)
    lookahead_s: float = 0.0     # steer on the error predicted this far ahead (camera lag); 0 = off
    stop_to_align: float = 0.4   # far (above slow_down_line): spin in place only beyond this (near frame edge)
    stop_to_align_near: float = 0.15  # near the object: spin in place beyond this, so the scoop doesn't sweep it


@dataclass(frozen=True)
class Drive:
    approach_duty: int = 155
    spin_duty: int = 166
    creep_duty: int = 100
    creep_period_ms: int = 200        # firmware CREEP_ON_MS + CREEP_OFF_MS


@dataclass(frozen=True)
class Tof:
    limit_mm: int = 100        # firmware hard stop and laptop arrival distance (sensor face)
    floor_mm: int = 220        # fallback floor reading; normally measured at start while stopped
    floor_margin_mm: int = 40  # ToF locks on only when this much closer than the floor
    lock_frames: int = 3       # consecutive stable readings needed to lock
    jump_mm: int = 80          # reading rising by more than this while locked = beam slipped off


@dataclass(frozen=True)
class Vision:
    camera: str = 'phone'
    model: str = 'yoloe-26n-seg.pt'
    device: str = 'cuda:0'
    confidence: float = 0.25


@dataclass(frozen=True)
class Phone:
    tilt_deg: float | None = 30.0    # phone tilt to move to before looking; null = leave it (firmware boots at 30)
    tolerance_deg: float = 2.0
    timeout_s: float = 3.0


@dataclass(frozen=True)
class Tracking:
    gate: float = 0.25         # max center jump between frames (fraction of frame)
    smoothing: float = 0.6     # weight of the newest box (1 = no smoothing)
    acquire_hits: int = 3
    acquire_window: int = 5


@dataclass(frozen=True)
class Safety:
    miss_tolerance_s: float = 0.25   # keep driving through short detection dropouts
    lost_grace_s: float = 0.5        # stopped and waiting; then fail target_lost
    sensor_fail_s: float = 1.0       # stale camera/ToF for this long -> fail
    max_frame_age_s: float = 0.5
    max_tof_age_s: float = 0.3
    stall_s: float = 2.0             # driving forward with no progress for this long -> fail
    acquire_timeout_s: float = 10.0  # includes detector model loading
    timeout_s: float = 60.0
    arrive_settle_s: float = 0.5     # stopped wait before the final measurement


@dataclass(frozen=True)
class ApproachConfig:
    image: Image = field(default_factory=Image)
    align: Align = field(default_factory=Align)
    drive: Drive = field(default_factory=Drive)
    steer: Steer = field(default_factory=Steer)
    tof: Tof = field(default_factory=Tof)
    vision: Vision = field(default_factory=Vision)
    phone: Phone = field(default_factory=Phone)
    tracking: Tracking = field(default_factory=Tracking)
    safety: Safety = field(default_factory=Safety)

    def to_dict(self):
        return asdict(self)

    def realign_threshold(self, near=False):
        """|error| above which the robot stops to turn in place instead of arcing."""
        if not self.steer.enabled:
            return self.align.start_correcting
        return self.steer.stop_to_align_near if near else self.steer.stop_to_align

    def overlay(self):
        return {'camera': self.vision.camera, 'center_x': self.image.center_x,
                'aligned': self.align.aligned, 'start_correcting': self.realign_threshold(near=True),
                'stop_far': self.realign_threshold(),
                'slow_down_line': self.image.slow_down_line, 'arrived_line': self.image.arrived_line}

    def validate(self):
        i, a, d, t, s, k = self.image, self.align, self.drive, self.tof, self.safety, self.tracking
        checks = [
            (0 < i.center_x < 1, 'image.center_x must be between 0 and 1'),
            (0 < i.slow_down_line < i.arrived_line <= 1, 'image: need 0 < slow_down_line < arrived_line <= 1'),
            (0 < a.aligned < a.start_correcting < a.big_error < 1, 'align: need 0 < aligned < start_correcting < big_error < 1'),
            (a.creep_error_per_pulse > 0 and 1 <= a.max_creep_pulses <= 10, 'align: creep_error_per_pulse > 0, max_creep_pulses 1..10'),
            (40 <= a.burst_ms <= 500, 'align.burst_ms must be 40..500'),
            (0 <= a.settle_s <= 3 and 1 <= a.settle_frames <= 10, 'align: settle_s 0..3, settle_frames 1..10'),
            (1 <= a.max_attempts <= 100, 'align.max_attempts must be 1..100'),
            (0 < self.steer.deadband < self.steer.full_error and self.steer.stop_to_align < 1
             and self.steer.deadband < self.steer.stop_to_align_near <= self.steer.stop_to_align,
             'steer: need 0 < deadband < full_error, deadband < stop_to_align_near <= stop_to_align < 1'),
            (not self.steer.enabled or self.steer.stop_to_align_near > a.start_correcting,
             'steer.stop_to_align_near must be larger than align.start_correcting'),
            (0 <= self.steer.lookahead_s <= 1, 'steer.lookahead_s must be 0..1'),
            (0 < self.steer.max_fraction <= 1 and 0.1 <= self.steer.period_s <= 2 and 1 <= self.steer.creep_slots <= 10,
             'steer: max_fraction 0..1, period_s 0.1..2, creep_slots 1..10'),
            (FIRMWARE_CREEP_MAX < self.steer.duty <= 255, 'steer.duty must be 121..255'),
            (FIRMWARE_CREEP_MAX < d.approach_duty <= 255, 'drive.approach_duty must be 121..255 (<=120 is creep)'),
            (FIRMWARE_CREEP_MAX < d.spin_duty <= 255, 'drive.spin_duty must be 121..255 (<=120 is creep)'),
            (1 <= d.creep_duty <= FIRMWARE_CREEP_MAX, 'drive.creep_duty must be 1..120 to trigger firmware creep'),
            (50 <= d.creep_period_ms <= 1000, 'drive.creep_period_ms must be 50..1000'),
            (t.floor_margin_mm > 0 and 20 <= t.limit_mm < t.floor_mm - t.floor_margin_mm and t.floor_mm <= 2000,
             'tof: need 20 <= limit_mm < floor_mm - floor_margin_mm'),
            (t.limit_mm + FIRMWARE_CREEP_MARGIN <= t.floor_mm,
             'tof.limit_mm + 100 must not exceed floor_mm, or the floor puts the firmware into creep/hard stop'),
            (1 <= t.lock_frames <= 10 and t.jump_mm > 0, 'tof: lock_frames 1..10, jump_mm > 0'),
            (self.vision.camera in ('phone', 'claw'), "vision.camera must be 'phone' or 'claw'"),
            (self.phone.tilt_deg is None or 0 <= self.phone.tilt_deg <= 180, 'phone.tilt_deg must be null or 0..180'),
            (0 < self.phone.tolerance_deg <= 20 and 0 < self.phone.timeout_s <= 20,
             'phone: tolerance_deg 0..20, timeout_s 0..20'),
            (0 < k.gate <= 1 and 0 < k.smoothing <= 1, 'tracking: gate and smoothing must be in (0, 1]'),
            (1 <= k.acquire_hits <= k.acquire_window <= 20, 'tracking: need 1 <= acquire_hits <= acquire_window <= 20'),
            (0 < s.miss_tolerance_s < s.lost_grace_s, 'safety: need 0 < miss_tolerance_s < lost_grace_s'),
            (0 < s.max_frame_age_s <= s.sensor_fail_s and 0 < s.max_tof_age_s <= s.sensor_fail_s,
             'safety: max_frame_age_s and max_tof_age_s must be > 0 and <= sensor_fail_s'),
            (s.stall_s > 0 and s.acquire_timeout_s > 0 and s.timeout_s > 0 and s.arrive_settle_s >= 0,
             'safety: stall_s, acquire_timeout_s, timeout_s must be > 0'),
        ]
        for ok, message in checks:
            if not ok:
                raise ValueError(message)
        return self


def _build(cls, data, prefix):
    if not isinstance(data, dict):
        raise ValueError(f'{prefix or "config"} must be an object')
    known = {f.name: f for f in fields(cls)}
    unknown = sorted(set(data) - set(known))
    if unknown:
        raise ValueError(f'Unknown setting {prefix}{unknown[0]}')
    values = {}
    for name, value in data.items():
        default = getattr(cls(), name)
        key = prefix + name
        if hasattr(default, '__dataclass_fields__'):
            values[name] = _build(type(default), value, key + '.')
        elif key in OPTIONAL_NUMBERS:
            if value is not None and type(value) not in (int, float):
                raise ValueError(f'{key} must be a number or null')
            values[name] = None if value is None else float(value)
        elif isinstance(default, bool):
            if not isinstance(value, bool):
                raise ValueError(f'{key} must be true or false')
            values[name] = value
        elif isinstance(default, int):
            if type(value) is not int:
                raise ValueError(f'{key} must be a whole number')
            values[name] = value
        elif isinstance(default, float):
            if type(value) not in (int, float):
                raise ValueError(f'{key} must be a number')
            values[name] = float(value)
        else:
            if not isinstance(value, str):
                raise ValueError(f'{key} must be text')
            values[name] = value
    return cls(**values)


def load(path=DEFAULT_PATH):
    path = Path(path)
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f'Approach config not found: {path}') from None
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path.name} is not valid JSON (line {exc.lineno}): {exc.msg}') from None
    return _build(ApproachConfig, data, '').validate()
