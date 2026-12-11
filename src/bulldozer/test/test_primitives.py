import json

import pytest

from bulldozer.skills.base import Inputs, JointSample, TofSample
from bulldozer.skills.drive import DriveSkill
from bulldozer.skills.pose import DEFAULT_PATH, PoseSkill, load_pose
from bulldozer.skills.runner import valid_arm, valid_drive
from test_recording import Firmware


def run(skill, firmware=None, auto=True, max_s=20, dt=0.04, joints=True):
    t, drives, arms = 0.0, [], []
    while skill.result is None and t < max_s:
        approval = None
        if not auto and skill.pending and skill.pending['action']:
            approval = (skill.pending['seq'], skill.pending['action'])
        j = JointSample(firmware.joints(), t) if firmware and joints else None
        command = skill.step(Inputs(now=t, joints=j, tof=TofSample(400, t), auto=auto, approval=approval))
        assert valid_drive(command.drive) and all(valid_arm(a) for a in command.arm), command
        assert len(command.arm) <= 4
        for a in command.arm:
            firmware.arm_cmd(a)
        drives.append(command.drive)
        arms += list(command.arm)
        if firmware:
            for _ in range(4):
                firmware.tick(0.01)
        t += dt
    return drives, arms


def clear_view(path=DEFAULT_PATH):
    return PoseSkill('clear_view', 'clear_view', 'test', path)


def test_repo_clear_view_pose():
    assert load_pose('clear_view') == {'cam': 30.0, 'arm': 100.0, 'cup': 45.0, 'claw': 101.8}


def test_clear_view_moves_all_joints_at_manual_speed():
    firmware, skill = Firmware(cam=30, arm=10, cup=150, claw=40), clear_view()
    skill.start({}, 0.0)
    drives, arms = run(skill, firmware)
    assert skill.result.reason == 'reached', skill.result
    assert all(abs(firmware.pose[k] - v) <= 3 for k, v in load_pose('clear_view').items())
    assert set(drives) == {'STOP'}
    # arm 10 -> 100 % at 45 %/s takes ~2 s: not one jump
    assert len([a for a in arms if a.startswith('ARM:')]) >= 10
    # ~12 Hz updates, never all four joints every tick
    assert len(arms) < 4 * len(drives) / 2


def test_clear_view_already_there_does_nothing():
    target = load_pose('clear_view')
    firmware, skill = Firmware(**target), clear_view()
    skill.start({}, 0.0)
    _, arms = run(skill, firmware, auto=False)
    assert skill.result.reason == 'reached' and not arms


def test_clear_view_needs_approval_and_reports_limits():
    firmware, skill = Firmware(arm=10), clear_view()
    skill.start({}, 0.0)
    for t in (0.0, 0.04, 0.08):
        command = skill.step(Inputs(now=t, joints=JointSample(firmware.joints(), t), auto=False))
        assert command.arm == () and command.drive == 'STOP'
    assert skill.pending['action'] == 'pose:clear_view' and 'arm 10→100 %' in skill.pending['text']
    skill = clear_view()
    skill.start({}, 0.0)
    run(skill, Firmware(arm=10, arm_max=70))
    assert skill.result.reason == 'pose_not_reached' and 'arm' in skill.result.message


def test_bad_poses_file(tmp_path):
    path = tmp_path / 'poses.json'
    for bad, message in (('{', 'valid JSON'), ('{}', 'No pose'), ('{"clear_view": {"cam": 30}}', 'exactly'),
                         ('{"clear_view": {"cam": 30, "arm": 150, "cup": 1, "claw": 1}}', 'arm must')):
        path.write_text(bad)
        with pytest.raises(ValueError, match=message):
            clear_view(path).start({}, 0.0)


@pytest.mark.parametrize('params, command, ms', [
    ({'direction': 'forward', 'speed': 'slow', 'duration_ms': 400}, 'FORWARD:155', 400),
    ({'direction': 'forward', 'speed': 'creep', 'duration_ms': 1000}, 'FORWARD:100', 1000),
    ({'direction': 'arc_left', 'speed': 'slow', 'duration_ms': 300}, 'FWD_LEFT:155', 300),
    ({'direction': 'spin_right', 'speed': 'fast', 'duration_ms': 200}, 'SPIN_RIGHT:255', 200),
    ({'direction': 'spin_left', 'speed': 'slow', 'duration_ms': 200}, 'SPIN_LEFT:166', 200),
    ({'direction': 'backward', 'speed': 'creep', 'duration_ms': 500}, 'REVERSE:100', 500),
])
def test_drive_runs_exact_command_and_duration(params, command, ms):
    skill = DriveSkill()
    skill.start(params, 0.0)
    drives, _ = run(skill)
    assert skill.result.reason == 'done'
    moving = [d for d in drives if d != 'STOP']
    assert set(moving) == {command}
    assert abs(len(moving) * 40 - ms) <= 40
    assert drives[-1] == 'STOP' and skill.result.data['tof_before_mm'] == 400


@pytest.mark.parametrize('params', [
    {'direction': 'forward', 'speed': 'fast', 'duration_ms': 300},
    {'direction': 'backward', 'speed': 'fast', 'duration_ms': 300},
    {'direction': 'forward', 'speed': 'slow', 'duration_ms': 1500},
    {'direction': 'backward', 'speed': 'slow', 'duration_ms': 600},
    {'direction': 'spin_left', 'speed': 'fast', 'duration_ms': 600},
    {'direction': 'sideways', 'speed': 'slow', 'duration_ms': 100},
    {'direction': 'forward', 'speed': 'slow', 'duration_ms': 30},
    {'direction': 'forward', 'speed': 'slow', 'duration_ms': 300.0},
    {'direction': 'forward', 'speed': 'slow'},
    {'direction': 'forward', 'speed': 'slow', 'duration_ms': 300, 'duty': 255},
])
def test_drive_limits(params):
    with pytest.raises(ValueError):
        DriveSkill().start(params, 0.0)


def test_drive_approval_and_pause():
    skill = DriveSkill()
    skill.start({'direction': 'forward', 'speed': 'slow', 'duration_ms': 800}, 0.0)
    assert skill.step(Inputs(now=0.0, auto=False)).drive == 'STOP'
    assert skill.pending['text'] == 'Drive forward at slow (FORWARD:155) for 800 ms'
    pending = skill.pending
    assert skill.step(Inputs(now=0.04, auto=False, approval=(pending['seq'], pending['action']))).drive == 'FORWARD:155'
    skill.step(Inputs(now=0.3, auto=False))
    skill.interrupt()
    assert skill.step(Inputs(now=0.34, auto=False)).drive == 'STOP'
    assert skill.result.reason == 'paused' and skill.result.data['driven_ms'] == 260  # 0.04 -> 0.30 s
