"""Runs one skill at a time and owns every safety concern skills share.

- One active skill; refuses to start while another autonomy (AI pickup) is busy.
- 25 Hz loop: gather inputs, call skill.step(), send the command.
- Drive commands are validated (explicit duty, no GEAR/LIMIT) and refreshed for
  the firmware watchdog. Commands are sent under the lock only while not cancelled.
- STOP and restoring the operator's ToF LIMIT happen on every exit path:
  success, failure, exception, stop(), manual override, heartbeat loss.
- Modes: 'approve' (each gated step waits for approve(seq, action)) or 'auto'.
  pause() brakes immediately, switches to 'approve' and makes the skill drop
  its current step.
"""
import json
import re
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

from .base import CANCELLED, FAILED, Inputs, JointSample, SkillResult, TofSample

DRIVE_PATTERN = re.compile(r'^(STOP|(FORWARD|REVERSE|SPIN_LEFT|SPIN_RIGHT|FWD_LEFT|FWD_RIGHT|REV_LEFT|REV_RIGHT):([1-9]\d{0,2}))$')
ARM_COMMANDS = frozenset({'ARM_UP', 'ARM_DOWN', 'CUP_UP', 'CUP_DOWN', 'CLAW_OPEN', 'CLAW_CLOSE'})
ABS_PATTERN = re.compile(r'^(CAM|CUP|CLAW|ARM):(\d{1,3}(\.\d)?)$')  # absolute servo targets (deg, ARM in %)
STOP_REFRESH_S = 0.5
MODES = ('approve', 'auto')
CONNECTION_CHECK_S = 1.0


def valid_arm(command):
    match = ABS_PATTERN.match(command)
    if not match:
        return command in ARM_COMMANDS
    return float(match.group(2)) <= (100 if match.group(1) == 'ARM' else 180)


def valid_drive(command):
    match = DRIVE_PATTERN.match(command)
    return bool(match) and (command == 'STOP' or int(match.group(3)) <= 255)


class SkillRunner:
    def __init__(self, robot, vision, registry, results=None, rate_hz=25, heartbeat_s=None,
                 blocker=None, clock=time.monotonic):
        """robot: send_drive, send_arm, connected, tof_sample, tof_status, set_tof_limit, joint_sample (optional).
        vision: latest(camera), current(), configure(config, camera), state().
        heartbeat_s: if set, stop when no heartbeat() for that long (browser lease).
        blocker: callable returning a reason string when another autonomy is busy."""
        self.robot, self.vision, self.registry = robot, vision, registry
        self.results = Path(results) if results else None
        self.period = 1 / rate_hz
        self.heartbeat_s = heartbeat_s
        self.blocker = blocker
        self.clock = clock
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.cancel.set()
        self.thread = None
        self.skill = None
        self.saved_limit = None
        self.heartbeat_at = 0.0
        self.log_stream = None
        self.mode = 'approve'
        self.approval = None
        self._interrupt = False
        self.state = {'state': 'idle'}

    # ---------------------------------------------------------------- public
    def active(self):
        with self.lock:
            return self.state['state'] == 'running'

    def heartbeat(self):
        with self.lock:
            self.heartbeat_at = self.clock()

    def status(self):
        with self.lock:
            state = dict(self.state, mode=self.mode)
            if self.skill is not None:
                state['progress'] = self.skill.progress()
                state['pending'] = self.skill.pending if state['state'] == 'running' else None
            return state

    def approve(self, seq, action):
        """Approve exactly the step currently shown. Single use."""
        with self.lock:
            pending = self.skill.pending if self.active() else None
            if not pending or pending['action'] is None:
                raise ValueError('Nothing is waiting for approval')
            if pending['seq'] != seq or pending['action'] != action:
                raise ValueError('The next step changed; check it and approve again')
            self.approval = (seq, action)
            self._log('approve', seq=seq, action=action, text=pending['text'])

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError(f'mode must be one of {MODES}')
        with self.lock:
            if mode == 'approve' and self.mode == 'auto' and self.active():
                self.pause()
                return
            self.mode = mode
            self._log('mode', mode=mode)

    def pause(self):
        """Brake now and switch to approve mode; the skill drops its current step."""
        with self.lock:
            self.mode = 'approve'
            self.approval = None
            if not self.active():
                return
            self._interrupt = True
            self.robot.send_drive('STOP')
            self._log('pause')

    def start(self, name, params, mode='approve'):
        if not isinstance(params, dict):
            raise ValueError('params must be an object')
        if mode not in MODES:
            raise ValueError(f'mode must be one of {MODES}')
        with self.lock:
            if self.active() or (self.thread and self.thread.is_alive()):
                raise ValueError('A skill is already running; stop it first')
            busy = self.blocker() if self.blocker else None
            if busy:
                raise ValueError(busy)
            skill = self.registry.create(name)
            skill.start(params, self.clock())
            requirements = skill.requirements()
            if not self.robot.connected():
                raise ValueError('Robot command subscribers are not connected')
            self._open_log(name)
            self._prepare(requirements)
            self.skill, self.requirements = skill, requirements
            self.cancel = threading.Event()
            self.heartbeat_at = self.clock()
            self.mode, self.approval, self._interrupt = mode, None, False
            self.state = {'state': 'running', 'skill': name, 'params': params, 'result': None,
                          'started_at': datetime.now(timezone.utc).isoformat()}
            self._log('start', skill=name, params=params, mode=mode, config=getattr(skill, 'config_dict', None))
            self.thread = threading.Thread(target=self._loop, args=(skill, self.cancel), daemon=True)
            self.thread.start()
        return self.status()

    def stop(self, reason='stopped'):
        """Cancel immediately: STOP is sent before this returns. Safe to call any time."""
        with self.lock:
            if self.state['state'] != 'running':
                self.robot.send_drive('STOP')
                return
            self._finish(SkillResult(CANCELLED, reason))

    def close(self):
        self.stop('shutdown')
        if self.thread:
            self.thread.join(timeout=2)

    # --------------------------------------------------------------- internal
    def _prepare(self, requirements):
        if requirements.camera and requirements.vision_config is not None:
            config, camera = self.vision.current()
            if config != requirements.vision_config or camera != requirements.camera:
                self.vision.configure(requirements.vision_config, requirements.camera)
        self.saved_limit = None
        if requirements.tof_limit_mm is not None:
            self.saved_limit = self.robot.tof_status()['limit_mm']
            self.robot.set_tof_limit(requirements.tof_limit_mm)

    def _inputs(self, camera, auto, approval):
        now = self.clock()
        frame, vision_state, vision_error = None, 'off', None
        if camera:
            config, current_camera = self.vision.current()
            if current_camera == camera and config is not None:
                status = self.vision.state()
                vision_state, vision_error = status.get('state', 'off'), status.get('error')
                frame = self.vision.latest(camera)
        sample = self.robot.tof_sample()
        tof = TofSample(*sample) if sample else None
        joint_sample = getattr(self.robot, 'joint_sample', lambda: None)()
        joints = JointSample(*joint_sample) if joint_sample else None
        return Inputs(now=now, frame=frame, vision_state=vision_state, vision_error=vision_error,
                      tof=tof, joints=joints, auto=auto, approval=approval)

    def _loop(self, skill, cancel):
        last_drive, last_drive_at, last_check = None, 0.0, self.clock()
        last_state = None
        try:
            while not cancel.is_set():
                tick = self.clock()
                if self.heartbeat_s and tick - self.heartbeat_at > self.heartbeat_s:
                    with self.lock:
                        if not cancel.is_set():
                            self._finish(SkillResult(CANCELLED, 'heartbeat_lost', 'Cockpit stopped responding'))
                    return
                if tick - last_check > CONNECTION_CHECK_S:
                    last_check = tick
                    if not self.robot.connected():
                        with self.lock:
                            if not cancel.is_set():
                                self._finish(SkillResult(FAILED, 'robot_disconnected'))
                        return
                with self.lock:
                    if self._interrupt:
                        self._interrupt = False
                        skill.interrupt()
                    auto, approval = self.mode == 'auto', self.approval
                inputs = self._inputs(self.requirements.camera, auto, approval)
                command = skill.step(inputs)
                if not valid_drive(command.drive) or not all(valid_arm(a) for a in command.arm):
                    raise ValueError(f'Skill produced an invalid command: {command}')
                with self.lock:
                    if cancel.is_set():
                        return
                    if self._interrupt or (auto and self.mode != 'auto'):
                        continue  # paused while this tick was computed: don't send its command
                    if approval is not None and self.approval == approval and skill.pending is None:
                        self.approval = None  # consumed
                    now = self.clock()
                    if command.drive != 'STOP' or last_drive != 'STOP' or now - last_drive_at > STOP_REFRESH_S:
                        self.robot.send_drive(command.drive)
                        last_drive, last_drive_at = command.drive, now
                    for arm in command.arm:
                        self.robot.send_arm(arm)
                    progress = skill.progress()
                    self._log('tick', drive=command.drive, arm=list(command.arm), progress=progress)
                    if progress.get('state') != last_state:
                        last_state = progress.get('state')
                        self._log('state', state=last_state)
                    if skill.result is not None:
                        self._finish(skill.result)
                        return
                cancel.wait(max(0.0, self.period - (self.clock() - tick)))
        except Exception as exc:  # never leave the robot moving after a bug
            with self.lock:
                if not cancel.is_set():
                    self._finish(SkillResult(FAILED, 'internal_error', f'{type(exc).__name__}: {exc}'[:400]))

    def _finish(self, result):
        """Caller holds the lock. Idempotent per run."""
        if self.cancel.is_set():
            return
        self.cancel.set()
        self.robot.send_drive('STOP')
        if self.saved_limit is not None:
            self.robot.set_tof_limit(self.saved_limit)
            self.saved_limit = None
        self.state.update(state=result.status, result=result.to_dict())
        self._log('result', **result.to_dict())
        if self.log_stream:
            self.log_stream.close()
            self.log_stream = None

    def _open_log(self, name):
        self.log_stream = None
        if self.results:
            folder = self.results / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ') + '_' + name)
            folder.mkdir(parents=True, exist_ok=True)
            self.log_stream = (folder / 'events.jsonl').open('a')

    def _log(self, kind, **data):
        if self.log_stream:
            self.log_stream.write(json.dumps({'t': round(self.clock(), 3), 'event': kind, **data}, default=str) + '\n')
