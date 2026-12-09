import json
import threading
import time
from dataclasses import replace
from pathlib import Path

import pytest

from bulldozer.skills.approach import ApproachSkill
from bulldozer.skills.approach.config import DEFAULT_PATH, ApproachConfig, load
from bulldozer.skills.base import STOP, Box, Command, Frame, Inputs, JointSample, Requirements, Skill, TofSample
from bulldozer.skills.perception import TargetTracker
from bulldozer.skills.registry import Registry
from bulldozer.skills.runner import SkillRunner, valid_drive


# ------------------------------------------------------------------ simulator
class World:
    """1-D distance + heading model of the robot in front of one object.

    theta > 0 means the target is to the right of the scoop. Camera frames show
    the state ``latency`` seconds ago; the ToF only sees tall, centered objects
    closer than the floor reading.
    """
    def __init__(self, d=1200.0, theta=0.2, tall=True, invert=False, drift=0.0, limit=100, floor=300):
        self.t, self.d, self.theta, self.floor = 0.0, d, theta, floor
        self.tall, self.invert, self.drift, self.limit = tall, invert, drift, limit
        self.history = [(0.0, d, theta)]
        self.detect, self.tof_override = True, None

    def tof(self):
        if self.tof_override is not None:
            return self.tof_override
        return int(self.d) if self.tall and abs(self.theta) < 0.19 and self.d < self.floor else self.floor

    def apply(self, command, dt):
        name, _, duty = command.partition(':')
        creep = bool(duty) and int(duty) <= 120
        if command != getattr(self, 'last_command', None):
            self.last_command, self.command_start = command, self.t
        # Firmware creep: 65 ms pulse every 200 ms, braked in between.
        pulse = not creep or (self.t - self.command_start) % 0.2 < 0.065
        v = w = 0.0
        blocked = self.limit and 0 < self.tof() <= self.limit  # firmware hard stop (all forward commands)
        if name == 'FORWARD' and pulse and not blocked:
            v = 120.0 if creep else 300.0
        elif name in ('FWD_LEFT', 'FWD_RIGHT') and pulse and not blocked:
            # One track drives, the other coasts: half speed, turning like the matching spin.
            v = 60.0 if creep else 150.0
            w = (0.6 if creep else getattr(self, 'arc_w', 0.8)) * (1 if name == 'FWD_LEFT' else -1) * (-1 if self.invert else 1)
        elif name in ('SPIN_LEFT', 'SPIN_RIGHT') and pulse:
            w = (1.2 if creep else 1.5) * (1 if name == 'SPIN_LEFT' else -1) * (-1 if self.invert else 1)
        self.d = max(0.0, self.d - v * dt)
        self.theta += w * dt + (self.drift * dt if v else 0.0)
        self.t += dt
        self.history.append((self.t, self.d, self.theta))

    def frame(self, sequence, latency=0.15):
        past = [h for h in self.history if h[0] <= self.t - latency] or self.history[:1]
        _, d, theta = past[-1]
        cx, bottom = 0.5 + theta / 1.2, 1 - 0.7 * d / 1500
        boxes = ()
        if self.detect and 0 < cx < 1 and bottom <= 0.95:
            boxes = (Box(cx - .05, bottom - .15, cx + .05, bottom, 'bottle', .8),)
        return Frame(sequence, self.t, boxes)


def simulate(world, skill=None, params=None, max_s=45.0, dt=0.04, fps=15, events=(), operator=None):
    """operator(skill, t) -> (seq, action) or None. Given: approve mode; otherwise auto."""
    skill = skill or ApproachSkill()
    skill.start(params or {'target': 'bottle'}, 0.0)
    commands, frame, tof, sequence = [], None, None, 0
    next_frame = next_tof = 0.0
    tof_alive = True
    while world.t < max_s and skill.result is None:
        for at, action in events:
            if abs(world.t - at) < dt / 2:
                action(world)
                if action is stop_tof:
                    tof_alive = False
        if world.t >= next_frame:
            sequence += 1
            frame, next_frame = world.frame(sequence), next_frame + 1 / fps
        if world.t >= next_tof and tof_alive:
            tof, next_tof = TofSample(world.tof(), world.t), next_tof + 0.1
        joints = JointSample({'cam': 30.0, 'cam_target': 30.0}, world.t)  # phone already at approach tilt
        approval = operator(skill, world.t) if operator else None
        command = skill.step(Inputs(now=world.t, frame=frame, vision_state='running', tof=tof, joints=joints,
                                    auto=operator is None, approval=approval))
        if skill.pending is not None:
            assert command.drive == 'STOP', 'robot must be stopped while waiting'
        commands.append(command.drive)
        world.apply(command.drive, dt)
    return skill, commands


def stop_tof(world):
    pass


def hide_target(world):
    world.detect = False


# --------------------------------------------------------------- approach
def test_tall_object_stops_by_tof_at_limit():
    world = World(tall=True)
    skill, commands = simulate(world)
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['stop_source'] == 'tof'
    assert 60 <= world.d <= 101  # ToF reports whole mm
    assert commands[-1] == 'STOP'
    assert all(valid_drive(c) and not c.startswith(('GEAR', 'LIMIT')) for c in commands)
    assert 'FORWARD:155' in commands and 'FORWARD:100' in commands


def test_small_object_stops_at_camera_line():
    world = World(tall=False)
    skill, _ = simulate(world)
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['stop_source'] == 'camera'
    # arrived_line 0.9 -> ~214 mm in this camera model (plus camera latency while creeping)
    assert 180 <= world.d <= 240


def test_heading_drift_is_corrected_on_the_way():
    world = World(theta=0.0, drift=0.03)
    skill, commands = simulate(world)
    assert skill.result.status == 'succeeded', skill.result
    first_forward = commands.index('FORWARD:155')
    assert any(c.startswith(('SPIN', 'FWD_LEFT', 'FWD_RIGHT')) for c in commands[first_forward:])
    assert abs(world.theta) < 0.1


def test_wrong_turn_direction_is_detected():
    skill, commands = simulate(World(theta=0.1, invert=True))
    assert skill.result.reason == 'turning_wrong_way'
    assert commands[-1] == 'STOP'


def test_invert_turn_config_fixes_reversed_wiring(tmp_path):
    data = json.loads(DEFAULT_PATH.read_text())
    data['align']['invert_turn'] = True
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    skill, _ = simulate(World(theta=0.1, invert=True), skill=ApproachSkill(path))
    assert skill.result.status == 'succeeded', skill.result


def test_target_lost_while_driving_stops_and_fails():
    world = World(theta=0.0)
    skill, commands = simulate(world, events=[(2.0, hide_target)])
    assert skill.result.reason == 'target_lost'
    assert skill.result.data['elapsed_s'] < 3.0
    assert commands[-1] == 'STOP'


def test_tof_stale_fails():
    skill, commands = simulate(World(theta=0.0), events=[(2.0, stop_tof)])
    assert skill.result.reason == 'tof_stale'
    assert commands[-1] == 'STOP'


def test_obstacle_close_while_target_far_is_not_arrival():
    def obstacle(world):
        world.tof_override = 90
    skill, _ = simulate(World(theta=0.0), events=[(1.0, obstacle)])
    assert skill.result.reason == 'blocked'


def test_target_not_found():
    world = World()
    world.detect = False
    skill, commands = simulate(world)
    assert skill.result.reason == 'target_not_found'
    assert set(commands) == {'STOP'}


def test_target_disappearing_under_scoop_with_tof_lock_still_arrives():
    # Object leaves the camera view below 0.95 (~107 mm); ToF lock carries it to a 60 mm limit.
    world = World(theta=0.0, tall=True, limit=60)
    skill, _ = simulate(world, params={'target': 'bottle', 'limit_mm': 60})
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['tof_locked']
    assert world.d <= 61


def test_params_are_validated():
    skill = ApproachSkill()
    for params in ({}, {'target': ''}, {'target': 'x', 'speed': 3}, {'target': 'x', 'limit_mm': 250},
                   {'target': 'x', 'limit_mm': 1.5}):
        with pytest.raises(ValueError):
            skill.start(params, 0.0)


def test_requirements_configure_phone_detector_with_prompt():
    skill = ApproachSkill()
    skill.start({'target': ' blue bottle '}, 0.0)
    req = skill.requirements()
    assert req.camera == 'phone' and req.tof_limit_mm == 100
    assert req.vision_config.backend == 'yoloe' and req.vision_config.prompts == ('blue bottle',)


# ------------------------------------------------------------------ config
def test_repo_config_is_valid_and_lists_every_setting():
    """approach.json is the operator's tuning file: values may differ from defaults, but every
    setting must be present so it doubles as the reference."""
    load(DEFAULT_PATH)
    data, defaults = json.loads(DEFAULT_PATH.read_text()), ApproachConfig().to_dict()
    for section, values in defaults.items():
        assert set(data.get(section, {})) == set(values), section


@pytest.mark.parametrize('change, message', [
    (lambda c: c['image'].update(slow_down_line=0.95), 'slow_down_line'),
    (lambda c: c['tof'].update(limit_mm=220), 'floor'),
    (lambda c: c['drive'].update(creep_duty=150), 'creep_duty'),
    (lambda c: c['drive'].update(approach_duty=100), 'approach_duty'),
    (lambda c: c['image'].update(slowdown_line=0.5), 'Unknown setting image.slowdown_line'),
    (lambda c: c['tof'].update(limit_mm='100'), 'whole number'),
    (lambda c: c['align'].update(invert_turn=1), 'true or false'),
])
def test_bad_config_is_rejected_with_named_setting(tmp_path, change, message):
    data = json.loads(DEFAULT_PATH.read_text())
    change(data)
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match=message):
        load(path)


def test_missing_keys_use_defaults_and_bad_json_is_reported(tmp_path):
    path = tmp_path / 'approach.json'
    path.write_text('{"image": {"arrived_line": 0.85}}')
    assert load(path).image.arrived_line == 0.85 and load(path).tof.limit_mm == 100
    path.write_text('{"image": {')
    with pytest.raises(ValueError, match='not valid JSON'):
        load(path)


# ----------------------------------------------------------------- tracker
def frame(sequence, stamp, *centers):
    return Frame(sequence, stamp, tuple(Box(x - .05, .4, x + .05, .5, 't', .9) for x in centers))


def test_tracker_needs_repeated_sightings_and_ignores_far_jumps():
    tracker = TargetTracker(acquire_hits=3, acquire_window=5)
    tracker.update(frame(1, 0.0, .5))
    tracker.update(frame(1, 0.0, .5))  # repeated sequence ignored
    tracker.update(frame(2, 0.1, .52))
    assert not tracker.locked
    tracker.update(frame(3, 0.2, .54))
    assert tracker.locked
    tracker.update(frame(4, 0.3, .95, .56))  # second object far away is not taken
    assert tracker.center_x < .6


def test_tracker_regates_after_target_missing():
    tracker = TargetTracker(acquire_hits=1, regate_s=0.25)
    tracker.update(frame(1, 0.0, .2))
    tracker.update(frame(2, 0.1, .8))
    assert tracker.center_x < .3  # jump rejected
    tracker.update(frame(3, 0.4, .8))
    assert tracker.center_x > .5  # long enough unseen: re-acquired anywhere


# ------------------------------------------------------------------ runner
class FakeRobot:
    def __init__(self):
        self.commands, self.limit, self.lock = [], 0, threading.Lock()
        self.is_connected = True

    def send_drive(self, command):
        with self.lock:
            self.commands.append(command)
        if command.startswith('LIMIT:'):
            self.limit = int(command[6:])

    def send_arm(self, command):
        with self.lock:
            self.commands.append('ARM ' + command)

    def connected(self):
        return self.is_connected

    def tof_sample(self):
        return (500, time.monotonic())

    def tof_status(self):
        return {'limit_mm': self.limit}

    def set_tof_limit(self, mm):
        self.send_drive(f'LIMIT:{mm}')


class FakeVision:
    def __init__(self):
        self.configured = []
        self.request = (None, 'claw')

    def current(self):
        return self.request

    def configure(self, config, camera):
        self.configured.append((config, camera))
        self.request = (config, camera)

    def state(self):
        return {'state': 'running'}

    def latest(self, camera):
        return Frame(1, time.monotonic(), ())


class Scripted(Skill):
    name, description = 'scripted', 'test skill'
    params_schema = {'type': 'object'}

    def __init__(self, commands, forever=False, limit=150):
        super().__init__()
        self.commands, self.forever, self.limit = list(commands), forever, limit

    def start(self, params, now):
        if params.get('bad'):
            raise ValueError('bad params')

    def requirements(self):
        return Requirements(camera='phone', vision_config='cfg', tof_limit_mm=self.limit)

    def step(self, inputs):
        if self.commands:
            return self.commands.pop(0)
        if self.forever:
            return Command(drive='FORWARD:155')
        return self.finish('succeeded', 'done')

    def progress(self):
        return {'state': 'running'}


def runner_with(skill, **kwargs):
    robot, vision, registry = FakeRobot(), FakeVision(), Registry()
    registry.register('scripted', lambda: skill)
    robot.limit = 40  # operator's limit before the skill
    return SkillRunner(robot, vision, registry, rate_hz=200, **kwargs), robot, vision


def wait_done(runner, timeout=2.0):
    deadline = time.monotonic() + timeout
    while runner.active():
        assert time.monotonic() < deadline
        time.sleep(0.005)
    runner.thread.join(1)


def test_runner_runs_skill_sets_and_restores_limit(tmp_path):
    runner, robot, vision = runner_with(Scripted([Command(drive='FORWARD:155'), Command(arm=('CUP_DOWN',))]))
    runner.results = tmp_path
    runner.start('scripted', {})
    wait_done(runner)
    assert runner.status()['state'] == 'succeeded'
    assert vision.configured == [('cfg', 'phone')]
    assert robot.commands[0] == 'LIMIT:150' and 'FORWARD:155' in robot.commands and 'ARM CUP_DOWN' in robot.commands
    assert robot.commands[-2:] == ['STOP', 'LIMIT:40']
    log = next(tmp_path.glob('*/events.jsonl')).read_text().splitlines()
    assert json.loads(log[0])['event'] == 'start' and json.loads(log[-1])['event'] == 'result'


def test_runner_stop_sends_stop_and_nothing_after():
    runner, robot, _ = runner_with(Scripted([], forever=True))
    runner.start('scripted', {})
    time.sleep(0.05)
    runner.stop('manual_override')
    with robot.lock:
        count = len(robot.commands)
        assert robot.commands[-2:] == ['STOP', 'LIMIT:40']
    time.sleep(0.05)
    assert len(robot.commands) == count
    assert runner.status()['result']['reason'] == 'manual_override'
    assert runner.status()['state'] == 'cancelled'


def test_runner_rejects_gear_or_limit_commands_from_skills():
    for bad in ('GEAR:3', 'LIMIT:0', 'FORWARD', 'FORWARD:300'):
        runner, robot, _ = runner_with(Scripted([Command(drive=bad)]))
        runner.start('scripted', {})
        wait_done(runner)
        assert runner.status()['result']['reason'] == 'internal_error'
        assert bad not in robot.commands and robot.commands[-2:] == ['STOP', 'LIMIT:40']


def test_runner_heartbeat_loss_cancels():
    runner, robot, _ = runner_with(Scripted([], forever=True), heartbeat_s=0.05)
    runner.start('scripted', {})
    wait_done(runner)
    assert runner.status()['result']['reason'] == 'heartbeat_lost'
    assert robot.commands[-2:] == ['STOP', 'LIMIT:40']


def test_runner_disconnect_and_blocker_and_bad_params():
    runner, robot, _ = runner_with(Scripted([]), blocker=lambda: 'AI pickup is busy')
    with pytest.raises(ValueError, match='pickup'):
        runner.start('scripted', {})
    runner, robot, _ = runner_with(Scripted([]))
    robot.is_connected = False
    with pytest.raises(ValueError, match='not connected'):
        runner.start('scripted', {})
    with pytest.raises(ValueError, match='bad params'):
        runner.start('scripted', {'bad': True})
    assert not any(c.startswith('LIMIT') for c in robot.commands)  # nothing changed on rejected starts


def test_runner_only_one_skill_at_a_time():
    runner, _, _ = runner_with(Scripted([], forever=True))
    runner.start('scripted', {})
    with pytest.raises(ValueError, match='already running'):
        runner.start('scripted', {})
    runner.stop()


def test_runner_skill_exception_stops_robot():
    class Broken(Scripted):
        def step(self, inputs):
            raise RuntimeError('boom')
    runner, robot, _ = runner_with(Broken([]))
    runner.start('scripted', {})
    wait_done(runner)
    assert runner.status()['result']['reason'] == 'internal_error'
    assert robot.commands[-2:] == ['STOP', 'LIMIT:40']


def test_registry_describes_skills_for_planners():
    registry = Registry()
    registry.register('approach', ApproachSkill)
    [entry] = registry.describe()
    assert entry['name'] == 'approach' and 'target' in entry['params_schema']['required']
    with pytest.raises(ValueError):
        registry.register('approach', ApproachSkill)


def test_approach_through_runner_with_fake_robot():
    runner, robot, vision = runner_with(None)
    runner.registry = Registry()
    runner.registry.register('approach', ApproachSkill)
    runner.start('approach', {'target': 'bottle'})
    assert vision.configured[-1][1] == 'phone' and robot.commands[0] == 'LIMIT:100'
    runner.stop('stopped')
    assert robot.commands[-2:] == ['STOP', 'LIMIT:40']


# --------------------------------------------------------------- web glue
def test_manual_input_cancels_running_skill(monkeypatch):
    pytest.importorskip('rclpy')
    import importlib.util
    from types import SimpleNamespace
    path = Path(__file__).parents[1] / 'web' / 'web_server.py'
    spec = importlib.util.spec_from_file_location('skills_cockpit', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    events = []
    monkeypatch.setattr(module, 'skills', SimpleNamespace(active=lambda: True, stop=lambda r: events.append(('cancel', r))))
    bridge = SimpleNamespace(send_drive=lambda c: events.append(('drive', c)), send_arm=lambda c: events.append(('arm', c)))
    module.TeleopBridge.manual_command(bridge, 'drive', 'FORWARD:155')
    assert events == [('cancel', 'manual_override'), ('drive', 'FORWARD:155')]


def test_skill_http_endpoints_and_limit_change_cancels(monkeypatch):
    pytest.importorskip('rclpy')
    import asyncio
    import importlib.util
    from types import SimpleNamespace
    import httpx
    path = Path(__file__).parents[1] / 'web' / 'web_server.py'
    spec = importlib.util.spec_from_file_location('skills_http', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    runner, robot, _ = runner_with(Scripted([], forever=True))
    robot.tof_status = lambda: {'limit_mm': robot.limit, 'distance_mm': 500}
    monkeypatch.setattr(module, 'skills', runner)
    monkeypatch.setattr(module, 'bridge', robot, raising=False)
    monkeypatch.setattr(module, 'pickup', SimpleNamespace(status=lambda: {'state': 'idle'}))

    def call(method, url, **kwargs):
        async def run():
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=module.app), base_url='http://t') as client:
                return await client.request(method, url, **kwargs)
        return asyncio.run(run())

    assert call('POST', '/api/skills/nope/start', json={}).status_code == 400
    assert call('POST', '/api/skills/scripted/start', json={'params': {}}).json()['state'] == 'running'
    assert call('POST', '/api/pickup/start', json={'goal': 'x'}).status_code == 400  # exclusive
    assert call('POST', '/api/skills/heartbeat').json() == {'ok': True}
    call('POST', '/api/tof/limit', json={'limit_mm': 70})
    status = call('GET', '/api/skills/status').json()
    assert status['state'] == 'cancelled' and status['result']['reason'] == 'manual_override'
    # Skill limit restored first, then the operator's new value wins.
    assert robot.commands[-3:] == ['STOP', 'LIMIT:40', 'LIMIT:70']
    runner.thread.join(1)


def test_bridge_tof_sample():
    pytest.importorskip('rclpy')
    import importlib.util
    from types import SimpleNamespace
    path = Path(__file__).parents[1] / 'web' / 'web_server.py'
    spec = importlib.util.spec_from_file_location('skills_tof', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    bridge = SimpleNamespace(tof_lock=threading.Lock(), tof_dist_mm=None, tof_updated_at=0.0, tof_stamp=None)
    assert module.TeleopBridge.tof_sample(bridge) is None
    module.TeleopBridge._tof_callback(bridge, SimpleNamespace(data=187))
    mm, stamp = module.TeleopBridge.tof_sample(bridge)
    assert mm == 187 and abs(stamp - time.monotonic()) < 1


# -------------------------------------------------------------- phone tilt
from bulldozer.skills.base import JointSample
from bulldozer.skills.phone_tilt import PhoneTiltSkill
from bulldozer.skills.runner import valid_arm


class Servo:
    """Firmware-like phone servo: CAM:<deg> sets the target (optionally clamped), slews 60 deg/s."""
    def __init__(self, cam=0.0, clamp=None, reports=True):
        self.cam = self.target = cam
        self.clamp, self.reports = clamp, reports

    def apply(self, command, dt):
        for arm in command.arm:
            if arm.startswith('CAM:'):
                wanted = float(arm[4:])
                self.target = min(wanted, self.clamp) if self.clamp is not None else wanted
        step = 60 * dt
        self.cam += max(-step, min(step, self.target - self.cam))

    def joints(self, now):
        return JointSample({'cam': self.cam, 'cam_target': self.target, 'arm': 40, 'cup': 90, 'claw': 90}, now) if self.reports else None


def run_tilt(skill, servo, max_s=10, dt=0.04):
    t, sent = 0.0, []
    while skill.result is None and t < max_s:
        command = skill.step(Inputs(now=t, joints=servo.joints(t)))
        sent += list(command.arm)
        servo.apply(command, dt)
        t += dt
    return sent


def test_phone_tilt_reaches_angle():
    skill = PhoneTiltSkill()
    skill.start({'deg': 47}, 0.0)
    servo = Servo(cam=100)
    sent = run_tilt(skill, servo)
    assert skill.result.status == 'succeeded' and abs(servo.cam - 47) <= 2
    assert sent[0] == 'CAM:47' and all(valid_arm(a) for a in sent)


def test_phone_tilt_reports_firmware_clamp_quickly():
    skill = PhoneTiltSkill()
    skill.start({'deg': 120}, 0.0)
    run_tilt(skill, Servo(cam=60, clamp=95))
    assert skill.result.reason == 'tilt_blocked' and '95' in skill.result.message


def test_phone_tilt_without_joint_state_fails_with_hint():
    skill = PhoneTiltSkill(timeout_s=1.0)
    skill.start({'deg': 30}, 0.0)
    run_tilt(skill, Servo(reports=False))
    assert skill.result.reason == 'no_joint_state' and 'firmware' in skill.result.message


def test_phone_tilt_params():
    for params in ({}, {'deg': 181}, {'deg': '30'}, {'deg': 30, 'x': 1}):
        with pytest.raises(ValueError):
            PhoneTiltSkill().start(params, 0.0)


def test_arm_command_validation():
    assert valid_arm('CAM:45') and valid_arm('CAM:47.5') and valid_arm('CLAW_OPEN')
    assert not valid_arm('CAM:181') and not valid_arm('CAM:-5') and not valid_arm('CAM:') and not valid_arm('ARM:101') and not valid_arm('LIFT:50')


def test_approach_tilts_phone_first_when_configured(tmp_path):
    data = json.loads(DEFAULT_PATH.read_text())
    data['phone']['tilt_deg'] = 52
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    skill = ApproachSkill(path)
    skill.start({'target': 'bottle'}, 0.0)
    assert skill.state == 'tilt'
    servo, t, arm = Servo(cam=10), 0.0, []
    while skill.state == 'tilt' and t < 5:
        command = skill.step(Inputs(now=t, joints=servo.joints(t)))
        assert command.drive == 'STOP'
        arm += list(command.arm)
        servo.apply(command, 0.04)
        t += 0.04
    assert skill.state == 'acquire' and arm[0] == 'CAM:52'
    assert skill.acquire_started == pytest.approx(t - 0.04)


def test_approach_fails_if_phone_cannot_tilt(tmp_path):
    data = json.loads(DEFAULT_PATH.read_text())
    data['phone']['tilt_deg'] = 52
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    skill = ApproachSkill(path)
    skill.start({'target': 'bottle'}, 0.0)
    t = 0.0
    while skill.result is None and t < 5:
        skill.step(Inputs(now=t))
        t += 0.04
    assert skill.result.reason == 'no_joint_state'


@pytest.mark.parametrize('value, ok', [(None, True), (45, True), (45.5, True), (200, False), ('45', False)])
def test_phone_tilt_config(tmp_path, value, ok):
    data = json.loads(DEFAULT_PATH.read_text())
    data['phone']['tilt_deg'] = value
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    if ok:
        assert load(path).phone.tilt_deg == value
    else:
        with pytest.raises(ValueError, match='tilt_deg'):
            load(path)


def load_web_module(name):
    import importlib.util
    path = Path(__file__).parents[1] / 'web' / 'web_server.py'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_bridge_parses_joint_state_and_tracks_last_drive():
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    module = load_web_module('skills_joints')
    bridge = SimpleNamespace(tof_lock=threading.Lock(), joint_values=None, joint_stamp=None)
    assert module.TeleopBridge.joint_sample(bridge) is None
    module.TeleopBridge._joint_callback(bridge, SimpleNamespace(data='cam=47.5,cam_target=50.0,arm=40.0,cup=90.0,claw=88.5,junk'))
    values, stamp = module.TeleopBridge.joint_sample(bridge)
    assert values == {'cam': 47.5, 'cam_target': 50.0, 'arm': 40.0, 'cup': 90.0, 'claw': 88.5}
    sent = []
    bridge = SimpleNamespace(last_drive='STOP', drive_pub=SimpleNamespace(publish=lambda m: sent.append(m.data)))
    module.TeleopBridge.send_drive(bridge, 'FORWARD:155')
    module.TeleopBridge.send_drive(bridge, 'LIMIT:100')
    assert bridge.last_drive == 'FORWARD:155' and sent == ['FORWARD:155', 'LIMIT:100']


def test_health_endpoint(monkeypatch):
    pytest.importorskip('rclpy')
    import asyncio
    from types import SimpleNamespace
    import httpx
    module = load_web_module('skills_health')
    robot = SimpleNamespace(connected=lambda: True, last_drive='STOP',
                            tof_status=lambda: {'distance_mm': 244, 'limit_mm': 0, 'blocked': False, 'stale': False},
                            joint_sample=lambda: ({'cam': 47.0, 'cam_target': 47.0, 'arm': 40.0, 'cup': 90.0, 'claw': 90.0}, time.monotonic()))
    monkeypatch.setattr(module, 'bridge', robot, raising=False)
    async def run():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=module.app), base_url='http://t') as client:
            return await client.get('/api/health')
    body = asyncio.run(run()).json()
    assert body['robot_connected'] and body['joints']['cam'] == 47.0 and body['joints_age_s'] < 1
    assert body['tof']['distance_mm'] == 244 and set(body['cameras']) == {'phone', 'claw'}
    assert body['cameras']['phone'] is None  # no frames in tests
    assert body['phone_default_deg'] == 30.0  # from config/approach.json


# ------------------------------------------------------------ approve mode
class Operator:
    """Approves each shown step after `delay` seconds; records what it approved."""
    def __init__(self, delay=0.5):
        self.delay, self.approved, self.seen_at = delay, [], {}

    def __call__(self, skill, t):
        pending = skill.pending
        if not pending or pending['action'] is None:
            return None
        key = (pending['seq'], pending['action'])
        self.seen_at.setdefault(key, t)
        if t - self.seen_at[key] >= self.delay:
            if not self.approved or self.approved[-1][0] != key:
                self.approved.append((key, pending['text']))
            return key
        return None


def test_approve_mode_waits_for_each_step_and_arrives():
    operator = Operator(delay=0.5)
    world = World(theta=0.2, drift=0.02)
    skill, commands = simulate(world, operator=operator, max_s=90)
    assert skill.result.status == 'succeeded', skill.result
    kinds = [key[1].split(':')[0].split('/')[0] for key, _ in operator.approved]
    assert kinds[:2] == ['CAM', 'drive'] or kinds[0] == 'drive'  # medium error: arcs, no spin needed
    assert 'creep' in kinds
    texts = [text for _, text in operator.approved]
    assert any(t.startswith('Drive forward') and 'W+A/W+D' in t for t in texts)
    assert any(c.startswith(('FWD_LEFT', 'FWD_RIGHT')) for c in commands)
    assert commands[0] == 'STOP'  # nothing moved before the first approval


def test_waiting_does_not_count_toward_timeout(tmp_path):
    auto, _ = simulate(World(theta=0.2), max_s=90)
    moving_s = auto.result.data['elapsed_s']
    data = json.loads(DEFAULT_PATH.read_text())
    timeout = 1.3 * moving_s + 5
    data['safety']['timeout_s'] = timeout
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    skill, _ = simulate(World(theta=0.2), skill=ApproachSkill(path), operator=Operator(delay=8.0), max_s=300)
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['elapsed_s'] > timeout  # wall time exceeds the timeout, waits not counted


def test_target_lost_while_waiting_waits_instead_of_failing():
    world = World(theta=0.0)
    operator = Operator(delay=100.0)  # never approves within this test
    skill, _ = simulate(world, operator=operator, events=[(1.0, hide_target)], max_s=6)
    assert skill.result is None
    assert skill.pending['action'] is None and 'not visible' in skill.pending['text']


def test_stale_or_wrong_approval_does_not_start_a_step():
    skill = ApproachSkill()
    skill.start({'target': 'bottle'}, 0.0)
    world = World(theta=0.2)
    wrong = lambda sk, t: (sk.pending['seq'], 'creep') if sk.pending and sk.pending['action'] else None
    skill, commands = simulate(world, skill=skill, operator=wrong, max_s=3)
    assert set(commands) == {'STOP'} and skill.pending['action'] == 'drive'


def test_interrupt_mid_drive_requires_new_approval():
    operator = Operator(delay=0.0)
    world = World(theta=0.0)
    skill = ApproachSkill()
    skill.start({'target': 'bottle'}, 0.0)
    # Run until it is driving, then interrupt and check it waits for a new 'drive' approval.
    commands, frame, sequence = [], None, 0
    while world.t < 10 and skill.segment != 'drive':
        sequence += 1
        frame = world.frame(sequence)
        tof = TofSample(world.tof(), world.t)
        joints = JointSample({'cam': 30.0, 'cam_target': 30.0}, world.t)
        command = skill.step(Inputs(now=world.t, frame=frame, vision_state='running', tof=tof, joints=joints,
                                    auto=False, approval=operator(skill, world.t)))
        world.apply(command.drive, 0.04)
    assert skill.segment == 'drive'
    skill.interrupt()
    command = skill.step(Inputs(now=world.t, frame=world.frame(sequence + 1), vision_state='running',
                                tof=TofSample(world.tof(), world.t), joints=JointSample({'cam': 30.0}, world.t),
                                auto=False, approval=None))
    assert command.drive == 'STOP' and skill.pending['action'] == 'drive'


def test_phone_tilt_needs_approval_unless_already_there():
    skill = PhoneTiltSkill()
    skill.start({'deg': 30}, 0.0)
    servo = Servo(cam=10)
    command = skill.step(Inputs(now=0.0, joints=servo.joints(0.0), auto=False))
    assert command.arm == () and skill.pending['action'] == 'CAM:30' and '10' in skill.pending['text']
    command = skill.step(Inputs(now=0.1, joints=servo.joints(0.1), auto=False, approval=(0, 'CAM:30')))
    assert command.arm == ('CAM:30',) and skill.pending is None
    already = PhoneTiltSkill()
    already.start({'deg': 30}, 0.0)
    already.step(Inputs(now=0.0, joints=Servo(cam=30).joints(0.0), auto=False))
    assert already.result.status == 'succeeded'


class Gated(Scripted):
    """Waits for approval of 'go', then drives forever."""
    def __init__(self):
        super().__init__([], forever=True)
        self.interrupted = 0

    def step(self, inputs):
        self._pending = None
        if not getattr(self, 'going', False):
            if not self.gate(inputs, 'go', 'Drive forward'):
                return STOP
            self.going = True
        return Command(drive='FORWARD:155')

    def interrupt(self):
        self.interrupted += 1
        self.going = False


def wait_for(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.005)


def test_runner_approve_pause_and_modes():
    skill = Gated()
    runner, robot, _ = runner_with(skill)
    runner.start('scripted', {})
    assert runner.status()['mode'] == 'approve'
    wait_for(lambda: runner.status()['pending'] is not None)
    pending = runner.status()['pending']
    assert 'FORWARD:155' not in robot.commands
    with pytest.raises(ValueError, match='changed'):
        runner.approve(pending['seq'], 'other')
    runner.approve(pending['seq'], pending['action'])
    wait_for(lambda: 'FORWARD:155' in robot.commands)
    with pytest.raises(ValueError, match='Nothing'):
        runner.approve(pending['seq'], pending['action'])  # single use, nothing pending now
    runner.set_mode('auto')
    runner.pause()
    with robot.lock:
        after_pause = len(robot.commands)
        assert robot.commands[-1] == 'STOP'
    wait_for(lambda: runner.status()['pending'] is not None)
    assert skill.interrupted == 1 and runner.status()['mode'] == 'approve'
    time.sleep(0.03)
    assert 'FORWARD:155' not in robot.commands[after_pause:]
    with pytest.raises(ValueError):
        runner.set_mode('fast')
    runner.stop()


def test_runner_auto_mode_needs_no_approval():
    runner, robot, _ = runner_with(Gated())
    runner.start('scripted', {}, mode='auto')
    wait_for(lambda: 'FORWARD:155' in robot.commands)
    runner.stop()
    with pytest.raises(ValueError, match='mode'):
        runner.start('scripted', {}, mode='fast')


def test_skill_approval_endpoints(monkeypatch):
    pytest.importorskip('rclpy')
    import asyncio
    from types import SimpleNamespace
    import httpx
    module = load_web_module('skills_approve_http')
    runner, robot, _ = runner_with(Gated())
    monkeypatch.setattr(module, 'skills', runner)
    monkeypatch.setattr(module, 'pickup', SimpleNamespace(status=lambda: {'state': 'idle'}))

    def call(method, url, **kwargs):
        async def run():
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=module.app), base_url='http://t') as client:
                return await client.request(method, url, **kwargs)
        return asyncio.run(run())

    assert call('POST', '/api/skills/scripted/start', json={'params': {}, 'mode': 'approve'}).json()['mode'] == 'approve'
    wait_for(lambda: runner.status()['pending'] is not None)
    pending = call('GET', '/api/skills/status').json()['pending']
    assert call('POST', '/api/skills/approve', json={'seq': pending['seq'], 'action': 'x'}).status_code == 400
    assert call('POST', '/api/skills/approve', json={'seq': pending['seq'], 'action': pending['action']}).status_code == 200
    wait_for(lambda: 'FORWARD:155' in robot.commands)
    assert call('POST', '/api/skills/mode', json={'mode': 'auto'}).json()['mode'] == 'auto'
    assert call('POST', '/api/skills/pause').json()['mode'] == 'approve'
    assert call('POST', '/api/skills/mode', json={'mode': 'nope'}).status_code == 400
    call('POST', '/api/skills/stop')


# ------------------------------------------------------------- floor ToF
@pytest.mark.parametrize('floor', [217, 245, 300])
def test_floor_reading_never_counts_as_the_object(floor):
    """Regression: with the floor at ~217-245 mm the ToF locked on while the object was far
    away and the run failed with 'ToF distance not shrinking'."""
    world = World(floor=floor, tall=True)
    skill, _ = simulate(world)
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['tof_floor_mm'] == floor and skill.result.data['floor_source'] == 'measured'
    if floor == 300:
        assert skill.result.data['stop_source'] == 'tof' and world.d <= 101
    else:
        # Object only distinguishable below floor - margin (~177-205 mm); the camera line (~214 mm) comes first.
        assert skill.result.data['stop_source'] == 'camera' and world.d > 150


def test_low_floor_with_lower_arrived_line_lets_tof_stop(tmp_path):
    data = json.loads(DEFAULT_PATH.read_text())
    data['image']['arrived_line'] = 0.95
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    world = World(floor=217, tall=True)
    skill, _ = simulate(world, skill=ApproachSkill(path))
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['stop_source'] == 'tof' and world.d <= 101


def test_floor_reading_with_small_object_uses_camera_stop():
    world = World(floor=217, tall=False)
    skill, _ = simulate(world)
    assert skill.result.status == 'succeeded', skill.result
    assert skill.result.data['stop_source'] == 'camera' and not skill.result.data['tof_locked']


def test_tof_lock_never_happens_before_final():
    world = World(floor=217, theta=0.0)
    skill = ApproachSkill()
    skill.start({'target': 'bottle'}, 0.0)
    states_when_locked = set()
    original = skill._update_tof
    def watch(tof):
        original(tof)
        if skill.tof_locked:
            states_when_locked.add(skill.state)
    skill._update_tof = watch
    simulate(world, skill=skill)
    assert states_when_locked <= {'final', 'align', 'arrived'}



# ---------------------------------------------------------- steer while driving
def steering_config(tmp_path, **steer):
    data = json.loads(DEFAULT_PATH.read_text())
    data['steer'].update(steer)
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    return path


def count_stops_while_moving(commands):
    """Transitions from a moving command to STOP (each one is a stop-and-go)."""
    return sum(1 for a, b in zip(commands, commands[1:]) if a != 'STOP' and b == 'STOP')


def test_drift_is_corrected_with_arcs_without_stopping():
    world = World(theta=0.0, drift=0.03)
    skill, commands = simulate(world)
    assert skill.result.status == 'succeeded', skill.result
    assert any(c.startswith(('FWD_LEFT', 'FWD_RIGHT')) for c in commands)
    first_move = next(i for i, c in enumerate(commands) if c != 'STOP')
    assert not any(c.startswith('SPIN') for c in commands[first_move:]), 'small drift must not need a stop-and-turn'
    assert abs(world.theta) < 0.1


def test_steering_needs_fewer_stops_than_turn_then_look(tmp_path):
    on, on_commands = simulate(World(theta=0.0, drift=0.04))
    off, off_commands = simulate(World(theta=0.0, drift=0.04), skill=ApproachSkill(steering_config(tmp_path, enabled=False)))
    assert on.result.status == off.result.status == 'succeeded'
    assert count_stops_while_moving(on_commands) < count_stops_while_moving(off_commands)


def test_medium_error_at_start_arcs_without_spinning():
    skill, commands = simulate(World(theta=0.35))  # error ~0.29 of the frame
    assert skill.result.status == 'succeeded', skill.result
    assert not any(c.startswith('SPIN') for c in commands)


def test_target_near_frame_edge_spins_first():
    skill, commands = simulate(World(theta=0.55))  # error ~0.46, beyond stop_to_align 0.4
    assert skill.result.status == 'succeeded', skill.result
    assert next(c for c in commands if c != 'STOP').startswith('SPIN')


def test_large_error_close_to_object_spins_instead_of_sweeping():
    world = World(d=350, theta=0.25)  # box bottom ~0.84 (past slow_down_line), error ~0.21 > 0.15
    skill, commands = simulate(world)
    assert next(c for c in commands if c != 'STOP').startswith('SPIN')
    assert skill.result.status == 'succeeded', skill.result


def test_arc_direction_follows_invert_turn(tmp_path):
    data = json.loads(DEFAULT_PATH.read_text())
    data['align']['invert_turn'] = True
    path = tmp_path / 'approach.json'
    path.write_text(json.dumps(data))
    world = World(theta=0.0, drift=0.03, invert=True)
    skill, commands = simulate(world, skill=ApproachSkill(path))
    assert skill.result.status == 'succeeded', skill.result
    assert abs(world.theta) < 0.1


@pytest.mark.parametrize('latency', [0.1, 0.2, 0.35])
def test_arc_steering_is_stable_with_camera_latency(latency, monkeypatch):
    monkeypatch.setattr(World, 'frame', lambda self, seq, latency=latency: _frame(self, seq, latency))
    world = World(theta=0.1, drift=0.03)
    skill, commands = simulate(world, max_s=70)
    assert skill.result.status == 'succeeded', skill.result
    assert abs(world.theta) < 0.12


_frame = World.frame


@pytest.mark.parametrize('change, message', [
    ({'stop_to_align': 0.05}, 'stop_to_align'),
    ({'deadband': 0.2}, 'deadband'),
    ({'duty': 100}, 'steer.duty'),
    ({'max_fraction': 1.5}, 'max_fraction'),
])
def test_bad_steer_config(tmp_path, change, message):
    with pytest.raises(ValueError, match=message):
        load(steering_config(tmp_path, **change))



@pytest.mark.parametrize('arc_w', [0.3, 2.0])
@pytest.mark.parametrize('theta', [-0.35, 0.1, 0.3])
def test_arc_gain_adapts_to_unknown_turn_rate(arc_w, theta, monkeypatch):
    """Real arc turn rate is unknown: too-strong arcs must calm down, too-weak ones speed up."""
    monkeypatch.setattr(World, 'frame', lambda self, seq, latency=0.35: _frame(self, seq, latency))
    world = World(theta=theta, drift=0.04)
    world.arc_w = arc_w
    skill, commands = simulate(world, max_s=90)
    assert skill.result.status == 'succeeded', skill.result
    arcs = [c.split(':')[0] for c in commands if c.startswith('FWD_')]
    assert sum(1 for a, b in zip(arcs, arcs[1:]) if a != b) <= 6, 'weaving'
