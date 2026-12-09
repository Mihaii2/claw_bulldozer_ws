"""Pickup: replay the taught pickup motion named in config/pickup.json.

The recording is arm/cup/claw motion taught from manual control (see
recording.py); this skill exists so planners and the UI have one stable
"pickup" action while the taught motion can be swapped by editing the file.
Assumes the robot is already in front of the object (e.g. after "approach").
Physical success is not verified: no grasp sensor.
"""
import json
from pathlib import Path

from .recording import DEFAULT_DIR, check_name
from .replay import ReplaySkill

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / 'config' / 'pickup.json'


def configured_recording(path=DEFAULT_CONFIG):
    try:
        data = json.loads(Path(path).read_text())
    except FileNotFoundError:
        raise ValueError(f'Pickup config not found: {path}') from None
    except json.JSONDecodeError as exc:
        raise ValueError(f'{Path(path).name} is not valid JSON (line {exc.lineno})') from None
    if not isinstance(data, dict) or set(data) != {'recording'}:
        raise ValueError(f'{Path(path).name} must be {{"recording": "<name>"}}')
    return check_name(data['recording'])


class PickupSkill(ReplaySkill):
    name = 'pickup'
    description = ('Pick up the object in front of the scoop by replaying the taught pickup motion '
                   '(config/pickup.json). Run after approach. Moves arm, cup and claw only. '
                   'Success means the motion completed; the grasp itself is not verified.')
    params_schema = {
        'type': 'object',
        'properties': {'recording': {'type': 'string', 'description': 'Optional: use this recording instead'}},
        'additionalProperties': False,
    }

    def __init__(self, directory=DEFAULT_DIR, config_path=DEFAULT_CONFIG):
        super().__init__(directory)
        self.config_path = config_path

    def start(self, params, now):
        unknown = set(params) - {'recording'}
        if unknown:
            raise ValueError(f'Unknown parameter {sorted(unknown)[0]}')
        name = params.get('recording') or configured_recording(self.config_path)
        super().start({'recording': name}, now)
        self.message = f'Pickup using "{name}"'

    def step(self, x):
        command = super().step(x)
        if self.result is not None and self.result.status == 'succeeded' and self.result.reason == 'replayed':
            self.result = type(self.result)('succeeded', 'motion_done',
                                            f'Pickup motion "{self.recording["name"]}" completed (grasp not verified)',
                                            self.result.data)
        return command

    def progress(self):
        return {**super().progress(), 'state': 'pickup'}
