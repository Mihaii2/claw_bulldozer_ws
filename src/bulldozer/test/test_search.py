import json
import math

import pytest

from bulldozer.skills.base import Box, Frame, Inputs, JointSample
from bulldozer.skills.search import DEFAULT_PATH, SearchConfig, SearchSkill, load

HALF_FOV = math.radians(30)  # phone sees +-30 degrees


@pytest.fixture(autouse=True)
def fixed_search_config(tmp_path, monkeypatch):
    """Tests use fixed values, not the operator's tuned config/search.json."""
    path = tmp_path / 'search_fixed.json'
    path.write_text(json.dumps({'spins': 12, 'spin_ms': 150, 'spin_duty': 255, 'direction': 'left'}))
    original = SearchSkill.__init__
    def init(self, config_path=path, *args, **kwargs):
        original(self, config_path, *args, **kwargs)
    monkeypatch.setattr(SearchSkill, '__init__', init)


class Room:
    """Robot spinning in place; object at bearing `target` (rad, None = absent)."""
    def __init__(self, target=math.radians(100), rate=2.8, latency=0.15, fps=15):
        self.t, self.heading, self.target, self.rate, self.latency, self.fps = 0.0, 0.0, target, rate, latency, fps
        self.history, self.sequence, self.next_frame, self.frame = [(0.0, 0.0)], 0, 0.0, None
        self.commands = []

    def apply(self, drive, dt):
        self.commands.append(drive)
        if drive.startswith('SPIN_'):
            self.heading += self.rate * dt * (1 if drive.startswith('SPIN_LEFT') else -1)
        self.t += dt
        self.history.append((self.t, self.heading))

    def frames(self):
        if self.t >= self.next_frame:
            self.next_frame += 1 / self.fps
            self.sequence += 1
            past = [h for h in self.history if h[0] <= self.t - self.latency] or self.history[:1]
            heading = past[-1][1]
            boxes = ()
            if self.target is not None:
                off = (self.target - heading + math.pi) % (2 * math.pi) - math.pi
                if abs(off) < HALF_FOV:
                    cx = 0.5 - off / (2 * HALF_FOV)
                    boxes = (Box(cx - .05, .3, cx + .05, .5, 'bottle', .7),)
            self.frame = Frame(self.sequence, self.t, boxes)
        return self.frame


def run(skill, room, params=None, auto=True, approve=True, vision='running', max_s=60, dt=0.04, joints=True):
    skill.start(params or {'target': 'bottle'}, 0.0)
    while skill.result is None and room.t < max_s:
        approval = None
        if not auto and approve and skill.pending and skill.pending['action']:
            approval = (skill.pending['seq'], skill.pending['action'])
        state = vision(room.t) if callable(vision) else vision
        j = JointSample({'cam': 30.0, 'cam_target': 30.0}, room.t) if joints else None
        command = skill.step(Inputs(now=room.t, frame=room.frames(), vision_state=state, joints=j,
                                    auto=auto, approval=approval))
        if skill.pending is not None:
            assert command.drive == 'STOP'
        room.apply(command.drive, dt)
    return skill


def spins(room):
    return sum(1 for a, b in zip(room.commands, room.commands[1:]) if not a.startswith('SPIN') and b.startswith('SPIN'))


def test_target_in_view_found_without_spinning():
    room = Room(target=math.radians(10))
    skill = run(SearchSkill(), room)
    assert skill.result.reason == 'found' and skill.result.data['spins_done'] == 0
    assert not any(c.startswith('SPIN') for c in room.commands)


def test_target_behind_found_after_spins_at_full_duty():
    room = Room(target=math.radians(200))
    skill = run(SearchSkill(), room)
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['spins_done'] >= 3
    assert {c for c in room.commands if c != 'STOP'} == {'SPIN_LEFT:255'}
    off = (room.target - room.heading + math.pi) % (2 * math.pi) - math.pi
    assert abs(off) < HALF_FOV  # stopped with the object in view


def test_absent_target_does_all_spins_then_fails():
    room = Room(target=None)
    skill = run(SearchSkill(), room)
    assert skill.result.reason == 'not_found'
    assert spins(room) == 12 and room.commands[-1] == 'STOP'
    assert 'spins' in skill.result.message


def test_default_config_covers_a_full_turn_in_the_model():
    """12 x 150 ms at the model's 2.8 rad/s ~ 289 deg + one look per stop with a 60 deg view."""
    room = Room(target=None)
    run(SearchSkill(), room)
    assert math.degrees(room.heading) + 2 * math.degrees(HALF_FOV) >= 340


def test_approve_mode_each_spin_needs_approval():
    room = Room(target=math.radians(200))
    skill = run(SearchSkill(), room, auto=False, approve=False, max_s=4)
    assert skill.result is None and not any(c.startswith('SPIN') for c in room.commands)
    assert skill.pending['action'] == 'spin:1'
    assert skill.pending['text'].startswith('Spin left 150 ms at 255')
    room = Room(target=math.radians(200))
    assert run(SearchSkill(), room, auto=False).result.reason == 'found'


def test_waits_for_detector_to_load_before_first_spin():
    room = Room(target=math.radians(10))
    skill = run(SearchSkill(), room, vision=lambda t: 'loading' if t < 5 else 'running')
    assert skill.result.reason == 'found' and skill.result.data['spins_done'] == 0


def test_vision_error_and_stale_camera():
    assert run(SearchSkill(), Room(), vision='error').result.reason == 'vision_error'
    room = Room(fps=0.0001)
    room.next_frame = 1e9  # never a frame
    assert run(SearchSkill(), room).result.reason == 'camera_stale'


def test_single_false_detection_is_not_enough(monkeypatch):
    room = Room(target=None)
    original = room.frames
    def one_blip():
        frame = original()
        if frame.sequence == 8:
            return Frame(frame.sequence, frame.stamp, (Box(.4, .3, .5, .5, 'bottle', .3),))
        return frame
    room.frames = one_blip
    assert run(SearchSkill(), room).result.reason == 'not_found'


def test_requirements_and_phone_tilt_first(tmp_path):
    skill = SearchSkill()
    skill.start({'target': ' red cup '}, 0.0)
    req = skill.requirements()
    assert req.camera == 'phone' and req.vision_config.prompts == ('red cup',) and req.tof_limit_mm is None
    assert skill.state == 'tilt'  # approach.json phone.tilt_deg = 30


@pytest.mark.parametrize('change, message', [
    ({'spins': 0}, 'spins'), ({'spin_ms': 10}, 'spin_ms'), ({'spin_duty': 100}, 'spin_duty'),
    ({'direction': 'up'}, 'direction'), ({'look_hits': 5}, 'look_hits'), ({'spins': 12.5}, 'whole number'),
    ({'spinz': 3}, 'Unknown setting'),
])
def test_bad_search_config(tmp_path, change, message):
    data = json.loads(DEFAULT_PATH.read_text())
    data.update(change)
    path = tmp_path / 'search.json'
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match=message):
        load(path)


def test_repo_config_valid_and_complete():
    load(DEFAULT_PATH)
    assert set(json.loads(DEFAULT_PATH.read_text())) == set(SearchConfig().__dataclass_fields__)


def test_params():
    for params in ({}, {'target': ''}, {'target': 'x', 'spins': 3}):
        with pytest.raises(ValueError):
            SearchSkill().start(params, 0.0)


def test_confidence_parameter_reaches_detector_config():
    from bulldozer.skills.approach import ApproachSkill
    for skill in (SearchSkill(), ApproachSkill()):
        skill.start({'target': 'bottle', 'confidence': 0.6}, 0.0)
        assert skill.requirements().vision_config.confidence == 0.6
        skill.start({'target': 'bottle'}, 0.0)
        assert skill.requirements().vision_config.confidence == 0.25  # approach.json default
        for bad in (0.0, 1.0, '0.5', None):
            with pytest.raises(ValueError, match='confidence'):
                skill.start({'target': 'bottle', 'confidence': bad}, 0.0)
