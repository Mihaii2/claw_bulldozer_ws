import json

import pytest

from bulldozer.skills.base import Inputs, JointSample, TofSample
from bulldozer.skills.recording import Recorder, build, describe_step, load
from bulldozer.skills.replay import ReplaySkill
from bulldozer.skills.runner import valid_arm, valid_drive


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class Firmware:
    """Absolute targets (ARM:/CUP:/CLAW:/CAM:), incremental keys, slew like the ESP32."""
    STEP = {'ARM': ('arm', 2.25), 'CUP': ('cup', 3.5), 'CLAW': ('claw', 3.5), 'CAM': ('cam', 8.0)}

    def __init__(self, cam=30.0, arm=40.0, cup=90.0, claw=90.0, arm_max=100.0):
        self.target = {'cam': cam, 'arm': arm, 'cup': cup, 'claw': claw}
        self.pose = dict(self.target)
        self.arm_max = arm_max
        self.drive_log = []

    def arm_cmd(self, cmd):
        if ':' in cmd:
            prefix, value = cmd.split(':')
            joint = self.STEP[prefix][0]
            self.target[joint] = min(float(value), self.arm_max) if joint == 'arm' else float(value)
        else:  # e.g. ARM_UP, CLAW_CLOSE
            prefix, direction = cmd.split('_')
            joint, step = self.STEP[prefix]
            sign = 1 if direction in ('UP', 'CLOSE') else -1
            if joint == 'cup':
                sign = -sign  # firmware: CUP_UP decreases the cup angle
            self.target[joint] = max(0.0, min(self.arm_max if joint == 'arm' else 180.0, self.target[joint] + sign * step))

    def tick(self, dt):
        for k, rate in (('cam', 1600), ('arm', 375), ('cup', 500), ('claw', 500)):
            delta = self.target[k] - self.pose[k]
            self.pose[k] += max(-rate * dt, min(rate * dt, delta))

    def joints(self):
        return {k: round(v, 1) for k, v in self.pose.items()}


def demonstrate(recorder, clock, firmware, name='pickup_bottle'):
    """Manual session: arm down + claw open, creep forward 1.4 s, close claw, lift. 20 Hz like teleop."""
    recorder.start(name, firmware.joints(), tof_mm=112, limit_mm=60)
    plan = [(0.5, None, None)]                            # idle
    plan += [(1.0, 'ARM_DOWN', None)]                    # hold K for 1 s
    plan += [(0.6, 'CLAW_OPEN', None)]                   # hold L
    plan += [(0.8, None, None)]                          # pause
    plan += [(1.4, None, 'FORWARD:100')]                 # creep
    plan += [(0.8, None, None)]
    plan += [(0.8, 'CLAW_CLOSE', None)]
    plan += [(0.8, None, None)]
    plan += [(1.2, 'ARM_UP', None)]
    plan += [(0.6, None, None)]
    next_joint = 0.0
    for seconds, key, drive in plan:
        end = clock.t + seconds
        while clock.t < end - 1e-9:
            if key:
                firmware.arm_cmd(key)
            if drive:
                recorder.on_drive(drive)
            for _ in range(5):
                firmware.tick(0.01)
                clock.t += 0.01
                if clock.t >= next_joint:
                    recorder.on_joints(firmware.joints())
                    next_joint += 0.1
        if drive:
            recorder.on_drive('STOP')
    return recorder.stop()


def replay(skill, firmware, auto=True, approve_all=True, max_s=60, dt=0.04, start_t=100.0):
    t, drives, arms = start_t, [], []
    skill.start({'recording': 'pickup_bottle'}, t)
    while skill.result is None and t < start_t + max_s:
        approval = None
        if not auto and approve_all and skill.pending and skill.pending['action']:
            approval = (skill.pending['seq'], skill.pending['action'])
        command = skill.step(Inputs(now=t, joints=JointSample(firmware.joints(), t), tof=TofSample(115, t),
                                    auto=auto, approval=approval))
        assert valid_drive(command.drive) and all(valid_arm(a) for a in command.arm), command
        for a in command.arm:
            firmware.arm_cmd(a)
        drives.append((round(t - start_t, 2), command.drive))
        arms += list(command.arm)
        for _ in range(4):
            firmware.tick(0.01)
        t += dt
    return drives, arms


@pytest.fixture
def recorded(tmp_path):
    clock = Clock()
    recorder = Recorder(tmp_path, clock=clock)
    firmware = Firmware()
    saved = demonstrate(recorder, clock, firmware)
    return recorder, firmware, saved, tmp_path


def test_demonstration_becomes_steps(recorded):
    recorder, firmware, saved, path = recorded
    assert saved['name'] == 'pickup_bottle' and saved['steps'] == 4, saved
    texts = saved['step_text']
    assert texts[0].startswith('arm 40→') and 'claw 90→' in texts[0]
    assert texts[1] == 'FORWARD:100 1.4 s'
    assert texts[2].startswith('claw ') and texts[3].startswith('arm ')
    data = load(path, 'pickup_bottle')
    assert data['limit_mm'] == 60 and data['tof_mm_at_start'] == 112
    assert data['start_pose'] == {'cam': 30.0, 'arm': 40.0, 'cup': 90.0, 'claw': 90.0}
    assert recorder.list()[0]['name'] == 'pickup_bottle'


def test_replay_reproduces_poses_drive_and_timing(recorded):
    recorder, demo_firmware, saved, path = recorded
    target_end = demo_firmware.joints()
    firmware = Firmware()
    drives, arms = replay(ReplaySkill(path), firmware)
    for k in ('arm', 'cup', 'claw', 'cam'):
        assert abs(firmware.pose[k] - target_end[k]) <= 3, (k, firmware.pose, target_end)
    forward = [t for t, d in drives if d == 'FORWARD:100']
    assert 1.3 <= len(forward) * 0.04 <= 1.5  # same creep duration
    assert drives[-1][1] == 'STOP'
    # Arm went down then up at about the recorded speed (2.25 % per 50 ms = 45 %/s).
    arm_targets = [float(a[4:]) for a in arms if a.startswith('ARM:')]
    assert min(arm_targets) < 5 and arm_targets[-1] > min(arm_targets) + 40
    # Total replay ~ recorded motion (pauses shortened to settle time only).
    assert drives[-1][0] < 12


def test_replay_moves_to_start_pose_first(recorded):
    _, _, _, path = recorded
    firmware = Firmware(arm=80.0, claw=150.0, cam=50.0)
    skill = ReplaySkill(path)
    drives, arms = replay(skill, firmware)
    assert skill.result.status == 'succeeded', skill.result
    assert arms[:3] == ['CAM:50', 'ARM:80', 'CLAW:150'] or arms[0].startswith(('CAM:', 'ARM:', 'CLAW:'))
    first_forward = next(t for t, d in drives if d != 'STOP')
    assert first_forward > 1.0  # start-pose move (40 % of arm at 45 %/s) and step 1 come first


def test_replay_approve_mode_waits_and_nothing_moves_unapproved(recorded):
    _, _, _, path = recorded
    firmware = Firmware()
    skill = ReplaySkill(path)
    drives, arms = replay(skill, firmware, auto=False, approve_all=False, max_s=3)
    assert skill.result is None and set(d for _, d in drives) == {'STOP'} and not arms
    assert skill.pending['action'] == 'replay:1' and skill.pending['text'].startswith('Step 1/4: arm 40→')
    drives, arms = replay(ReplaySkill(path), Firmware(), auto=False, approve_all=True)
    assert 'FORWARD:100' in [d for _, d in drives]


def test_replay_pause_resumes_mid_step_without_repeating_drive(recorded):
    _, _, _, path = recorded
    firmware, skill, t = Firmware(), ReplaySkill(path), 0.0
    skill.start({'recording': 'pickup_bottle'}, t)
    forward_ticks, paused = 0, False
    while skill.result is None and t < 60:
        approval = (skill.pending['seq'], skill.pending['action']) if skill.pending and skill.pending['action'] else None
        command = skill.step(Inputs(now=t, joints=JointSample(firmware.joints(), t), auto=False, approval=approval))
        if command.drive == 'FORWARD:100':
            forward_ticks += 1
            if forward_ticks == 10 and not paused:
                skill.interrupt()
                paused = True
                assert 'resume at' in skill._step_text()
        for a in command.arm:
            firmware.arm_cmd(a)
        for _ in range(4):
            firmware.tick(0.01)
        t += 0.04
    assert skill.result.status == 'succeeded' and paused
    assert 1.3 <= forward_ticks * 0.04 <= 1.55


def test_replay_reports_firmware_limit(recorded):
    _, _, _, path = recorded
    data = json.loads((path / 'pickup_bottle.json').read_text())
    data['steps'][3]['servo'][-1][2] = 95.0  # last step wants arm 95 %
    data['steps'][3]['end_pose']['arm'] = 95.0
    (path / 'pickup_bottle.json').write_text(json.dumps(data))
    skill = ReplaySkill(path)
    replay(skill, Firmware(arm_max=70.0))
    assert skill.result.reason == 'pose_not_reached' and 'arm' in skill.result.message


def test_replay_without_joint_state_fails(recorded):
    _, _, _, path = recorded
    skill = ReplaySkill(path)
    skill.start({'recording': 'pickup_bottle'}, 0.0)
    t = 0.0
    while skill.result is None and t < 3:
        skill.step(Inputs(now=t))
        t += 0.04
    assert skill.result.reason == 'no_joint_state'


def test_recorder_rules(tmp_path):
    clock = Clock()
    recorder = Recorder(tmp_path, clock=clock)
    for bad in ('', '../x', 'Pickup', 'a' * 41, 'a b'):
        with pytest.raises(ValueError):
            recorder.start(bad, Firmware().joints())
    with pytest.raises(ValueError, match='joint_state'):
        recorder.start('x', None)
    recorder.start('still', Firmware().joints())
    with pytest.raises(ValueError, match='Already'):
        recorder.start('other', Firmware().joints())
    clock.t = 2.0
    recorder.on_joints(Firmware().joints())
    with pytest.raises(ValueError, match='Nothing moved'):
        recorder.stop()
    assert not (tmp_path / 'still.json').exists()
    with pytest.raises(ValueError, match='No recording'):
        ReplaySkill(tmp_path).start({'recording': 'missing'}, 0.0)


def test_malformed_recording_is_rejected(recorded):
    _, _, _, path = recorded
    data = json.loads((path / 'pickup_bottle.json').read_text())
    data['steps'][1]['drive'][0][2] = 'GEAR:3'
    (path / 'pickup_bottle.json').write_text(json.dumps(data))
    with pytest.raises(ValueError, match='malformed'):
        ReplaySkill(path).start({'recording': 'pickup_bottle'}, 0.0)


def test_absolute_servo_commands_are_valid():
    assert valid_arm('ARM:12.5') and valid_arm('CUP:85') and valid_arm('CLAW:110.5') and valid_arm('CAM:30')
    assert not valid_arm('ARM:101') and not valid_arm('CLAW:181') and not valid_arm('CUP:-1') and not valid_arm('ARM:1e3')


def test_recording_http_endpoints(tmp_path, monkeypatch):
    pytest.importorskip('rclpy')
    import asyncio
    import importlib.util
    import time
    from pathlib import Path
    from types import SimpleNamespace
    import httpx
    path = Path(__file__).parents[1] / 'web' / 'web_server.py'
    spec = importlib.util.spec_from_file_location('recording_http', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    recorder = Recorder(tmp_path)
    monkeypatch.setattr(module, 'recorder', recorder)
    firmware = Firmware()
    bridge = SimpleNamespace(joint_sample=lambda: (firmware.joints(), time.monotonic()),
                             tof_status=lambda: {'distance_mm': 120, 'limit_mm': 60})
    monkeypatch.setattr(module, 'bridge', bridge, raising=False)

    def call(method, url, **kwargs):
        async def run():
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=module.app), base_url='http://t') as client:
                return await client.request(method, url, **kwargs)
        return asyncio.run(run())

    assert call('POST', '/api/recordings/start', json={'name': '../evil'}).status_code == 400
    assert call('POST', '/api/recordings/start', json={'name': 'grab'}).json()['recording']
    recorder.on_drive('FORWARD:100')
    time.sleep(0.2)
    recorder.on_drive('STOP')
    saved = call('POST', '/api/recordings/stop').json()['saved']
    assert saved['name'] == 'grab' and saved['limit_mm'] == 60
    assert [r['name'] for r in call('GET', '/api/recordings').json()['recordings']] == ['grab']
    assert call('DELETE', '/api/recordings/grab').json()['recordings'] == []


# ------------------------------------------------------------------ pickup
from bulldozer.skills.pickup import PickupSkill, configured_recording


def test_pickup_replays_configured_recording(recorded):
    _, demo, _, path = recorded
    config = path / 'pickup.json'
    config.write_text(json.dumps({'recording': 'pickup_bottle'}))
    firmware, skill, t = Firmware(), PickupSkill(path, config), 0.0
    skill.start({}, t)
    while skill.result is None and t < 60:
        command = skill.step(Inputs(now=t, joints=JointSample(firmware.joints(), t)))
        for a in command.arm:
            firmware.arm_cmd(a)
        for _ in range(4):
            firmware.tick(0.01)
        t += 0.04
    assert skill.result.status == 'succeeded' and skill.result.reason == 'motion_done'
    assert 'not verified' in skill.result.message
    assert abs(firmware.pose['claw'] - demo.pose['claw']) <= 3
    assert skill.progress()['state'] == 'pickup'


def test_pickup_config_errors(tmp_path):
    config = tmp_path / 'pickup.json'
    with pytest.raises(ValueError, match='not found'):
        configured_recording(config)
    for bad in ('{', '{"recording": "../x"}', '{"recording": "a", "x": 1}'):
        config.write_text(bad)
        with pytest.raises(ValueError):
            configured_recording(config)
    config.write_text('{"recording": "missing"}')
    with pytest.raises(ValueError, match='No recording'):
        PickupSkill(tmp_path, config).start({}, 0.0)


def test_repo_pickup_config_uses_pickup_5():
    from pathlib import Path
    root = Path(__file__).parents[1]
    assert configured_recording(root / 'config' / 'pickup.json') == 'pickup_5'
    load(root / 'recordings', 'pickup_5')  # the recording itself is valid
