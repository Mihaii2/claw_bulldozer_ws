"""Cockpit-side agent gateway. Every agent tool call goes through here.

Rules (the agent cannot change any of them):
- Agent access is off until the operator turns it on in the cockpit.
- Agents can only start skills listed in config/agent.json, with the skill's own
  limits. No raw motor commands, no approvals, no mode changes, no ToF limit.
- Skills start in "approve each step" mode unless the operator allowed Auto.
- Operator STOP / Esc / manual keys still cancel the skill; the agent is told.
- Every call is recorded in the trace (input, output, images, timing).
"""
import json
import threading
import time
import uuid
from pathlib import Path

REASON_MAX = 500


class AgentError(Exception):
    """A refusal or failure the agent should read (returned as an error, logged)."""


def load_agent_config(path):
    path = Path(path)
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f'Agent config not found: {path}') from None
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path.name} is not valid JSON (line {exc.lineno})') from None
    allowed = data.get('allowed_skills')
    if not isinstance(allowed, list) or not all(isinstance(s, str) for s in allowed):
        raise ValueError('agent.json: allowed_skills must be a list of skill names')
    max_wait = data.get('max_wait_s', 120)
    look_timeout = data.get('look_detector_timeout_s', 15)
    if type(max_wait) not in (int, float) or not 1 <= max_wait <= 600:
        raise ValueError('agent.json: max_wait_s must be 1..600')
    if type(look_timeout) not in (int, float) or not 1 <= look_timeout <= 120:
        raise ValueError('agent.json: look_detector_timeout_s must be 1..120')
    unknown = set(data) - {'allowed_skills', 'max_wait_s', 'look_detector_timeout_s'}
    if unknown:
        raise ValueError(f'agent.json: unknown setting {sorted(unknown)[0]}')
    return {'allowed_skills': allowed, 'max_wait_s': float(max_wait), 'look_detector_timeout_s': float(look_timeout)}


class Gateway:
    def __init__(self, robot, vision, skills, trace, config_path, detector_config, clock=time.monotonic, poll_s=0.1):
        """robot: tof_status, joint_sample, connected. vision: snapshot, latest, current, configure, state,
        frame_age, cameras. skills: SkillRunner. detector_config(prompt, confidence) -> detector Config."""
        self.robot, self.vision, self.skills, self.trace = robot, vision, skills, trace
        self.config_path, self.detector_config = config_path, detector_config
        self.clock, self.poll_s = clock, poll_s
        self.lock = threading.Lock()
        self.enabled, self.allow_auto = False, False
        self.question = None          # {'id', 'agent', 'text', 'asked', 'answer'}
        self.answered = threading.Condition(self.lock)
        self.owned_run = None         # 'started_at' of the skill run the agent started

    # ------------------------------------------------------- operator side
    def settings(self):
        with self.lock:
            return {'enabled': self.enabled, 'allow_auto': self.allow_auto}

    def set_settings(self, enabled=None, allow_auto=None):
        with self.lock:
            if enabled is not None:
                self.enabled = bool(enabled)
            if allow_auto is not None:
                self.allow_auto = bool(allow_auto)
            settings = {'enabled': self.enabled, 'allow_auto': self.allow_auto}
        if enabled is False and self._agent_skill_running():
            self.skills.stop('agent_access_off')
        self.trace.note('settings', **settings)
        return settings

    def open_question(self):
        with self.lock:
            q = self.question
            return None if q is None or q['answer'] is not None else {k: q[k] for k in ('id', 'agent', 'text')}

    def answer(self, question_id, text):
        if not isinstance(text, str) or not text.strip() or len(text) > 2000:
            raise ValueError('Type an answer (up to 2000 characters)')
        with self.lock:
            q = self.question
            if q is None or q['id'] != question_id or q['answer'] is not None:
                raise ValueError('That question is no longer open')
            q['answer'] = text.strip()
            self.answered.notify_all()
        self.trace.note('operator_answer', question_id=question_id, question=q['text'], answer=text.strip())

    # ---------------------------------------------------------- agent side
    def call(self, agent, tool, arguments):
        """Entry point for every agent request. Returns (output, images); raises AgentError."""
        handlers = {'get_robot_state': self.state, 'look': self.look, 'list_skills': self.list_skills,
                    'run_skill': self.run_skill, 'get_skill_status': self.status, 'wait_for_skill': self.wait,
                    'stop_skill': self.stop, 'ask_operator': self.ask}
        if not isinstance(arguments, dict):
            arguments = {}
        record = self.trace.begin(agent, tool, arguments)
        try:
            if tool not in handlers:
                raise AgentError(f'Unknown tool {tool}')
            output, images = handlers[tool](agent, **arguments)
        except AgentError as exc:
            self.trace.finish(record, error=str(exc))
            raise
        except TypeError as exc:  # wrong/missing arguments
            message = f'Bad arguments for {tool}: {exc}'
            self.trace.finish(record, error=message)
            raise AgentError(message) from None
        except Exception as exc:  # bug: keep the trace honest, give the agent something readable
            message = f'{type(exc).__name__}: {exc}'[:400]
            self.trace.finish(record, error=message)
            raise AgentError(message) from None
        self.trace.finish(record, output=output, images=images)
        return output, images

    def _config(self):
        try:
            return load_agent_config(self.config_path)
        except ValueError as exc:
            raise AgentError(str(exc)) from None

    def _require_enabled(self):
        if not self.settings()['enabled']:
            raise AgentError('Agent access is off. Ask the operator to enable it in the cockpit (Agent card).')

    def _agent_skill_running(self):
        status = self.skills.status()
        return status['state'] == 'running' and status.get('started_at') == self.owned_run

    def _skill_summary(self):
        s = self.skills.status()
        progress = s.get('progress') or {}
        summary = {'state': s['state'], 'skill': s.get('skill'), 'mode': s.get('mode'),
                   'message': progress.get('message'), 'result': s.get('result'),
                   'started_by_agent': s.get('started_at') is not None and s.get('started_at') == self.owned_run}
        pending = s.get('pending')
        if s['state'] == 'running' and pending:
            summary['waiting_for_operator'] = pending['text'] if pending.get('action') else None
            summary['note'] = pending['text']
        return summary

    def state(self, agent):
        tof = self.robot.tof_status()
        sample = self.robot.joint_sample()
        joints = None
        if sample is not None and time.monotonic() - sample[1] < 1.5:
            joints = {k: sample[0].get(k) for k in ('cam', 'arm', 'cup', 'claw')}
        return {
            'agent_access': self.settings(),
            'robot_connected': self.robot.connected(),
            'front_tof_mm': tof['distance_mm'] if not tof['stale'] else None,
            'front_tof_note': 'Front ToF faces forward from behind the scoop; beyond ~25 cm it mostly sees the floor (~220-300 mm).',
            'tof_hard_stop_mm': tof['limit_mm'],
            'joints': joints,
            'joints_note': 'cam = phone tilt deg, arm = lift %, cup and claw deg. Commanded positions, no encoders.',
            'camera_frame_age_s': {name: self.vision.frame_age(name) for name in self.vision.cameras},
            'skill': self._skill_summary(),
        }, []

    def look(self, agent, camera='phone', prompt=None, confidence=None):
        if camera not in self.vision.cameras:
            raise AgentError(f'camera must be one of {", ".join(self.vision.cameras)}')
        note = None
        if prompt is not None:
            if not isinstance(prompt, str) or not prompt.strip() or len(prompt) > 100:
                raise AgentError('prompt must be 1-100 characters')
            try:
                wanted = self.detector_config(prompt.strip(), confidence)
            except ValueError as exc:
                raise AgentError(str(exc)) from None
            if self.vision.current() != (wanted, camera):
                if self.skills.active():
                    raise AgentError('A skill is using the detector. Call look without a prompt, or wait for the skill.')
                self.vision.configure(wanted, camera)
            deadline = self.clock() + self._config()['look_detector_timeout_s']
            while self.vision.latest(camera) is None:
                state = self.vision.state()
                if state.get('state') == 'error':
                    raise AgentError(f'Detector error: {state.get("error")}')
                if self.clock() > deadline:
                    raise AgentError('Detector did not produce a result in time (model may still be loading); try again')
                time.sleep(self.poll_s)
        try:
            observation, jpeg, _ = self.vision.snapshot(camera)
        except ValueError as exc:
            raise AgentError(str(exc)) from None
        config, current_camera = self.vision.current()
        detector = None
        if config is not None and current_camera == camera:
            detector = {'prompts': list(config.prompts), 'confidence': config.confidence, 'model': config.model}
        elif prompt is None:
            note = 'No detector running on this camera: image only. Pass prompt to detect an object.'
        detections = [{'label': d['label'], 'score': round(d['score'], 2), 'box': [round(v, 3) for v in d['bbox_xyxy']]}
                      for d in observation['detections']]
        output = {'camera': camera, 'frame_age_ms': observation['frame_age_ms'], 'image_size': observation['image_size'],
                  'detector': detector, 'detections': detections,
                  'box_format': '[x1, y1, x2, y2] as fractions of the image (0,0 = top-left)'}
        if note:
            output['note'] = note
        return output, [(camera, jpeg)]

    def list_skills(self, agent):
        allowed = self._config()['allowed_skills']
        skills = [s for s in self.skills.registry.describe() if s['name'] in allowed]
        return {'skills': skills, 'mode': 'auto' if self.settings()['allow_auto'] else 'approve',
                'note': 'In approve mode the operator confirms each step in the cockpit; run_skill waits for that.'}, []

    def run_skill(self, agent, name, reason, params=None, wait_s=60):
        self._require_enabled()
        config = self._config()
        if name not in config['allowed_skills']:
            raise AgentError(f'Skill {name!r} is not available to agents. Call list_skills.')
        if not isinstance(reason, str) or not reason.strip() or len(reason) > REASON_MAX:
            raise AgentError(f'reason is required (1-{REASON_MAX} characters): say why you chose this skill')
        params = {} if params is None else params
        mode = 'auto' if self.settings()['allow_auto'] else 'approve'
        try:
            status = self.skills.start(name, params, mode)
        except ValueError as exc:
            raise AgentError(str(exc)) from None
        with self.lock:
            self.owned_run = status.get('started_at')
        return self._wait_until_done(wait_s, config['max_wait_s'])

    def status(self, agent):
        return self._skill_summary(), []

    def wait(self, agent, wait_s=60):
        return self._wait_until_done(wait_s, self._config()['max_wait_s'])

    def _wait_until_done(self, wait_s, max_wait):
        if type(wait_s) not in (int, float) or wait_s < 0:
            raise AgentError('wait_s must be a number >= 0')
        deadline = self.clock() + min(float(wait_s), max_wait)
        while self.skills.status()['state'] == 'running' and self.clock() < deadline:
            time.sleep(self.poll_s)
        summary = self._skill_summary()
        if summary['state'] == 'running':
            summary['note'] = (summary.get('note') or '') + ' Still running: call wait_for_skill to keep waiting.'
        return summary, []

    def stop(self, agent, reason):
        if not isinstance(reason, str) or not reason.strip() or len(reason) > REASON_MAX:
            raise AgentError(f'reason is required (1-{REASON_MAX} characters)')
        self.skills.stop('stopped_by_agent')
        return self._skill_summary(), []

    def ask(self, agent, question, wait_s=120):
        if not isinstance(question, str) or not question.strip() or len(question) > 1000:
            raise AgentError('question must be 1-1000 characters')
        if type(wait_s) not in (int, float) or wait_s < 0:
            raise AgentError('wait_s must be a number >= 0')
        question = question.strip()
        with self.lock:
            q = self.question
            if q is None or q['answer'] is not None or q['text'] != question:
                q = self.question = {'id': uuid.uuid4().hex[:8], 'agent': agent, 'text': question,
                                     'asked': self.clock(), 'answer': None}
            deadline = self.clock() + min(float(wait_s), self._config()['max_wait_s'])
            while q['answer'] is None:
                remaining = deadline - self.clock()
                if remaining <= 0:
                    break
                self.answered.wait(timeout=min(remaining, self.poll_s * 5))
            if q['answer'] is None:
                return {'answer': None, 'question_id': q['id'],
                        'note': 'No answer yet; the question stays open. Ask the same question again to keep waiting.'}, []
            return {'answer': q['answer'], 'question_id': q['id']}, []
