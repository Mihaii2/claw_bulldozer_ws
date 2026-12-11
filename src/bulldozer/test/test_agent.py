import json
import threading
import time
from pathlib import Path

import pytest

from bulldozer.agent.gateway import AgentError, Gateway, load_agent_config
from bulldozer.agent.trace import Trace
from bulldozer.skills.base import STOP, Command, Frame, Requirements, Skill
from bulldozer.skills.registry import Registry
from bulldozer.skills.runner import SkillRunner
from bulldozer.vision.detector import Config

ROOT = Path(__file__).parents[1]


class Robot:
    def __init__(self):
        self.commands, self.limit = [], 0

    def send_drive(self, c): self.commands.append(c)
    def send_arm(self, c): self.commands.append('ARM ' + c)
    def connected(self): return True
    def tof_sample(self): return (230, time.monotonic())
    def tof_status(self): return {'distance_mm': 230, 'limit_mm': self.limit, 'blocked': False, 'stale': False}
    def set_tof_limit(self, mm): self.limit = mm
    def joint_sample(self): return ({'cam': 30.0, 'arm': 100.0, 'cup': 45.0, 'claw': 101.8}, time.monotonic())


class Vision:
    cameras = {'phone': None, 'claw': None}

    def __init__(self):
        self.request, self.configured, self.ready = (None, 'claw'), [], False

    def current(self): return self.request
    def state(self): return {'state': 'running'}
    def frame_age(self, camera): return 0.1

    def configure(self, config, camera):
        self.request, self.ready = (config, camera), False
        self.configured.append((config, camera))
        threading.Timer(0.05, lambda: setattr(self, 'ready', True)).start()

    def latest(self, camera):
        return Frame(1, time.monotonic(), ()) if self.ready else None

    def snapshot(self, camera):
        boxes = [{'label': 'blue bottle', 'score': 0.71234, 'bbox_xyxy': [0.41, 0.3, 0.52, 0.61]}] if self.ready else []
        return ({'camera': camera, 'frame_age_ms': 40, 'image_size': [640, 480], 'detections': boxes},
                b'\xff\xd8jpeg-' + camera.encode() + b'\xff\xd9', time.monotonic())


class Steps(Skill):
    """Waits for one approval ('go'), drives a few ticks, succeeds."""
    name, description = 'drive', 'test drive'
    params_schema = {'type': 'object'}

    def start(self, params, now):
        if params.get('bad'):
            raise ValueError('bad params')
        self.ticks, self.go = 0, False

    def step(self, x):
        self._pending = None
        if not self.go:
            if not self.gate(x, 'go', 'Drive forward a bit'):
                return STOP
            self.go = True
        self.ticks += 1
        if self.ticks > 5:
            return self.finish('succeeded', 'done', 'drove')
        return Command(drive='FORWARD:155')


class Forever(Steps):
    name = 'search'

    def step(self, x):
        return Command(drive='SPIN_LEFT:255')


def make(tmp_path, allowed=('drive', 'search')):
    registry = Registry()
    registry.register('drive', Steps)
    registry.register('search', Forever)
    registry.register('secret', Steps)
    robot, vision = Robot(), Vision()
    runner = SkillRunner(robot, vision, registry, rate_hz=200)
    config = tmp_path / 'agent.json'
    config.write_text(json.dumps({'allowed_skills': list(allowed), 'max_wait_s': 5, 'look_detector_timeout_s': 2}))
    detector = lambda prompt, confidence=None: Config(backend='yoloe', model='m.pt', device='cpu',
                                                      prompts=(prompt,), confidence=confidence or 0.25)
    gateway = Gateway(robot, vision, runner, Trace(tmp_path / 'sessions'), config, detector, poll_s=0.01)
    return gateway, runner, robot, vision


def approve_when_shown(runner, timeout=3):
    def worker():
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            pending = runner.status().get('pending')
            if pending and pending.get('action'):
                runner.approve(pending['seq'], pending['action'])
                return
            time.sleep(0.01)
    threading.Thread(target=worker, daemon=True).start()


def test_access_off_refuses_movement_but_allows_reading(tmp_path):
    gateway, runner, robot, _ = make(tmp_path)
    with pytest.raises(AgentError, match='Agent access is off'):
        gateway.call('kiro', 'run_skill', {'name': 'drive', 'reason': 'test'})
    assert not any(c.startswith('FORWARD') for c in robot.commands)
    state, _ = gateway.call('kiro', 'get_robot_state', {})
    assert state['front_tof_mm'] == 230 and state['joints']['claw'] == 101.8
    assert state['agent_access'] == {'enabled': False, 'allow_auto': False}


def test_run_skill_waits_for_operator_approval_and_returns_result(tmp_path):
    gateway, runner, robot, _ = make(tmp_path)
    gateway.set_settings(enabled=True)
    approve_when_shown(runner)
    out, _ = gateway.call('kiro', 'run_skill', {'name': 'drive', 'reason': 'Move closer', 'wait_s': 3})
    assert out['state'] == 'succeeded' and out['result']['reason'] == 'done' and out['mode'] == 'approve'
    assert out['started_by_agent']
    assert 'FORWARD:155' in robot.commands


def test_without_approval_skill_stays_waiting_and_agent_is_told(tmp_path):
    gateway, runner, robot, _ = make(tmp_path)
    gateway.set_settings(enabled=True)
    out, _ = gateway.call('kiro', 'run_skill', {'name': 'drive', 'reason': 'Move closer', 'wait_s': 0.2})
    assert out['state'] == 'running' and out['waiting_for_operator'] == 'Drive forward a bit'
    assert 'wait_for_skill' in out['note']
    assert not any(c.startswith('FORWARD') for c in robot.commands)
    runner.stop()


def test_auto_only_when_operator_allows(tmp_path):
    gateway, runner, robot, _ = make(tmp_path)
    gateway.set_settings(enabled=True, allow_auto=True)
    out, _ = gateway.call('kiro', 'run_skill', {'name': 'drive', 'reason': 'go', 'wait_s': 3})
    assert out['state'] == 'succeeded' and out['mode'] == 'auto'


def test_only_allowed_skills_and_reason_required(tmp_path):
    gateway, runner, _, _ = make(tmp_path)
    gateway.set_settings(enabled=True)
    names = [s['name'] for s in gateway.call('a', 'list_skills', {})[0]['skills']]
    assert sorted(names) == ['drive', 'search']
    for args, message in (({'name': 'secret', 'reason': 'x'}, 'not available'),
                          ({'name': 'drive', 'reason': ''}, 'reason is required'),
                          ({'name': 'drive', 'reason': 'x', 'params': {'bad': True}}, 'bad params'),
                          ({'name': 'drive'}, 'Bad arguments')):
        with pytest.raises(AgentError, match=message):
            gateway.call('a', 'run_skill', args)
    with pytest.raises(AgentError, match='Unknown tool'):
        gateway.call('a', 'send_drive', {'command': 'FORWARD:255'})


def test_operator_stop_and_access_off_cancel_agent_skill(tmp_path):
    gateway, runner, robot, _ = make(tmp_path)
    gateway.set_settings(enabled=True, allow_auto=True)
    threading.Timer(0.2, lambda: runner.stop('manual_override')).start()
    out, _ = gateway.call('a', 'run_skill', {'name': 'search', 'reason': 'look around', 'wait_s': 3})
    assert out['state'] == 'cancelled' and out['result']['reason'] == 'manual_override'
    threading.Timer(0.2, lambda: gateway.set_settings(enabled=False)).start()
    out, _ = gateway.call('a', 'run_skill', {'name': 'search', 'reason': 'again', 'wait_s': 3})
    assert out['result']['reason'] == 'agent_access_off'
    assert robot.commands[-1] == 'STOP'


def test_agent_stop_skill(tmp_path):
    gateway, runner, robot, _ = make(tmp_path)
    gateway.set_settings(enabled=True, allow_auto=True)
    gateway.call('a', 'run_skill', {'name': 'search', 'reason': 'look', 'wait_s': 0.1})
    out, _ = gateway.call('a', 'stop_skill', {'reason': 'found it on screen'})
    assert out['result']['reason'] == 'stopped_by_agent' and robot.commands[-1] == 'STOP'


def test_look_with_prompt_runs_detector_and_returns_image(tmp_path):
    gateway, runner, _, vision = make(tmp_path)
    out, images = gateway.call('a', 'look', {'camera': 'phone', 'prompt': 'blue bottle', 'confidence': 0.4})
    assert vision.configured[-1][1] == 'phone' and vision.configured[-1][0].prompts == ('blue bottle',)
    assert out['detector']['confidence'] == 0.4 and out['detections'][0]['score'] == 0.71
    assert images == [('phone', b'\xff\xd8jpeg-phone\xff\xd9')]
    out, images = gateway.call('a', 'look', {'camera': 'claw'})
    assert 'No detector' in out['note'] and images[0][0] == 'claw'
    with pytest.raises(AgentError, match='camera must be'):
        gateway.call('a', 'look', {'camera': 'rear'})


def test_look_with_new_prompt_refused_while_skill_uses_detector(tmp_path):
    gateway, runner, _, vision = make(tmp_path)
    gateway.set_settings(enabled=True, allow_auto=True)
    gateway.call('a', 'run_skill', {'name': 'search', 'reason': 'x', 'wait_s': 0})
    with pytest.raises(AgentError, match='skill is using the detector'):
        gateway.call('a', 'look', {'prompt': 'red cup'})
    gateway.call('a', 'look', {})  # image only is fine
    runner.stop()


def test_ask_operator_round_trip(tmp_path):
    gateway, _, _, _ = make(tmp_path)
    def answer():
        deadline = time.monotonic() + 3
        while gateway.open_question() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        gateway.answer(gateway.open_question()['id'], 'The bottle is the blue one on the left')
    threading.Thread(target=answer, daemon=True).start()
    out, _ = gateway.call('a', 'ask_operator', {'question': 'Which bottle?', 'wait_s': 3})
    assert out['answer'] == 'The bottle is the blue one on the left'
    assert gateway.open_question() is None
    out, _ = gateway.call('a', 'ask_operator', {'question': 'Still there?', 'wait_s': 0.05})
    assert out['answer'] is None and gateway.open_question()['text'] == 'Still there?'
    with pytest.raises(ValueError):
        gateway.answer('wrong-id', 'x')


def test_trace_records_exact_inputs_outputs_images_and_timing(tmp_path):
    gateway, runner, _, _ = make(tmp_path)
    gateway.call('haiku', 'look', {'camera': 'phone', 'prompt': 'blue bottle'})
    time.sleep(0.05)
    with pytest.raises(AgentError):
        gateway.call('haiku', 'run_skill', {'name': 'drive', 'reason': 'try it'})
    trace = gateway.trace
    [session] = trace.sessions()
    assert session.endswith('_haiku')
    events = trace.read(session)
    look, run = events
    assert look['tool'] == 'look' and look['input'] == {'camera': 'phone', 'prompt': 'blue bottle'}
    assert look['output']['detections'][0]['label'] == 'blue bottle' and look['think_s'] is None
    assert trace.image(session, look['images'][0]).read_bytes() == b'\xff\xd8jpeg-phone\xff\xd9'
    assert run['input']['reason'] == 'try it' and 'Agent access is off' in run['error']
    assert run['think_s'] >= 0.05
    assert trace.current()['session']['agent'] == 'haiku' and len(trace.current(after=1)['events']) == 1
    for bad in ('../x', 'x/y'):
        with pytest.raises(ValueError):
            trace.read(bad)
    with pytest.raises(ValueError):
        trace.image(session, '../events.jsonl')


def test_agent_config_validation(tmp_path):
    path = tmp_path / 'agent.json'
    for bad in ('{', '{"allowed_skills": "drive"}', '{"allowed_skills": [], "max_wait_s": 0}', '{"allowed_skills": [], "x": 1}'):
        path.write_text(bad)
        with pytest.raises(ValueError):
            load_agent_config(path)
    assert 'drive' in load_agent_config(ROOT / 'config' / 'agent.json')['allowed_skills']


def test_agent_http_requires_local_client_and_token(tmp_path, monkeypatch):
    pytest.importorskip('rclpy')
    import asyncio
    import importlib.util
    import httpx
    spec = importlib.util.spec_from_file_location('agent_http', ROOT / 'web' / 'web_server.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    gateway, runner, _, _ = make(tmp_path)
    token_file = tmp_path / 'token'
    monkeypatch.setattr(module, 'AGENT_TOKEN_FILE', token_file)
    monkeypatch.setattr(module, 'agent', gateway)
    token = module.ensure_agent_token()
    assert len(token) > 20 and oct(token_file.stat().st_mode)[-3:] == '600'

    def call(path, client=('127.0.0.1', 5000), headers=None, json_body=None, method='POST'):
        async def run():
            transport = httpx.ASGITransport(app=module.app, client=client)
            async with httpx.AsyncClient(transport=transport, base_url='http://t') as c:
                return await c.request(method, path, json=json_body, headers=headers)
        return asyncio.run(run())

    body = {'agent': 'kiro', 'arguments': {'camera': 'phone'}}
    auth = {'Authorization': f'Bearer {token}'}
    assert call('/api/agent/call/look', json_body=body).status_code == 401
    assert call('/api/agent/call/look', json_body=body, headers={'Authorization': 'Bearer nope'}).status_code == 401
    assert call('/api/agent/call/look', client=('10.42.0.7', 5000), json_body=body, headers=auth).status_code == 403
    response = call('/api/agent/call/look', json_body=body, headers=auth)
    assert response.status_code == 200 and response.json()['images'][0]['camera'] == 'phone'
    refused = call('/api/agent/call/run_skill', json_body={'agent': 'kiro', 'arguments': {'name': 'drive', 'reason': 'x'}}, headers=auth)
    assert refused.status_code == 409 and 'Agent access is off' in refused.json()['detail']
    panel = call('/api/agent/panel', method='GET').json()
    assert panel['session']['agent'] == 'kiro' and len(panel['events']) == 2
    assert call('/api/agent/settings', json_body={'enabled': True}).json()['enabled']
    assert call('/api/agent/settings', json_body={'enabled': 'yes'}).status_code == 400
    sessions = call('/api/agent/sessions', method='GET').json()['sessions']
    image = panel['events'][0]['images'][0]
    assert call(f'/api/agent/sessions/{sessions[0]}/images/{image}', method='GET').content.startswith(b'\xff\xd8')
