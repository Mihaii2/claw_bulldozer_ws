import threading
import time
import numpy as np
import pytest
from bulldozer.pickup.actions import Proposal
from bulldozer.pickup.executor import Executor
from bulldozer.pickup.controller import Controller
from bulldozer.vision.runtime import Runtime


def proposal(action='observe', **kwargs):
    return Proposal(**dict(dict(action=action, direction='', secondary='', duration_ms=0, duty=0,
                               steps=0, strategy='inspect', reason='test', expected='fresh frame'), **kwargs))

class Robot:
    def __init__(self): self.commands = []
    def connected(self): return True
    def send_drive(self, cmd): self.commands.append(('drive', cmd))
    def send_arm(self, cmd): self.commands.append(('arm', cmd))

class Vision:
    def snapshot(self, camera): return {'camera':camera}, b'image', time.monotonic()

class Planner:
    def propose(self, observation, jpeg, model): return proposal(), {}


def wait_state(controller, wanted):
    deadline = time.monotonic()+2
    while controller.status()['state'] != wanted:
        assert time.monotonic() < deadline, controller.status()
        time.sleep(.005)
    if controller.worker: controller.worker.join(.2)

@pytest.mark.parametrize('p', [proposal('drive',direction='forward',duration_ms=1000,duty=166),
                               proposal('joint',direction='claw_open',steps=7),
                               proposal('cup_claw',direction='arm_up',secondary='claw_open',steps=1),
                               proposal('invented')])
def test_bounds(p):
    with pytest.raises(ValueError): p.validate()


def test_executor_stop_after_drive():
    robot=Robot()
    Executor(robot).execute(proposal('drive',direction='forward',duration_ms=50,duty=166), threading.Event())
    assert ('drive','FORWARD:166') in robot.commands
    assert robot.commands[-1] == ('drive','STOP')


def test_cancelled_executor_sends_no_movement():
    robot=Robot(); cancel=threading.Event(); cancel.set()
    Executor(robot).execute(proposal('joint',direction='claw_close',steps=1),cancel)
    assert not robot.commands


def test_no_execution_before_approval_and_expiry(tmp_path):
    robot=Robot(); controller=Controller(Vision(),robot,Planner(),tmp_path)
    controller.start('pick up bottle','gpt-6-luna')
    wait_state(controller,'awaiting_approval')
    assert all(cmd == 'STOP' for _,cmd in robot.commands)
    with pytest.raises(ValueError): controller.approve('wrong-id')
    pid=controller.pending['id']
    controller.pending['expires']=time.monotonic()-1
    with pytest.raises(ValueError,match='expired'): controller.approve(pid)
    controller.close()


def test_stop_discards_inflight_response(tmp_path):
    entered=threading.Event(); release=threading.Event()
    class SlowPlanner:
        def propose(self,*args):
            entered.set(); release.wait(2)
            return proposal('joint',direction='claw_close',steps=1), {}
    controller=Controller(Vision(),Robot(),SlowPlanner(),tmp_path)
    controller.start('bottle','gpt-6-luna')
    assert entered.wait(1)
    controller.stop(); release.set(); controller.worker.join(1)
    assert controller.status()['state']=='stopped'
    assert controller.pending is None


def test_approve_once_and_terminal_action(tmp_path):
    class StopPlanner:
        def propose(self,*args): return proposal('success'), {}
    controller=Controller(Vision(),Robot(),StopPlanner(),tmp_path)
    controller.start('bottle','gpt-6-luna'); wait_state(controller,'awaiting_approval')
    pid=controller.pending['id']
    controller.approve(pid)
    with pytest.raises(ValueError): controller.approve(pid)
    wait_state(controller,'reported_success')
    assert (controller.session/'events.jsonl').exists()
    controller.close()


def test_snapshot_drops_stale_detections():
    runtime=Runtime({'claw':('unused',False)})
    image=np.zeros((100,200,3),np.uint8)
    runtime.frames['claw']=(2,time.monotonic(),image,b'jpeg')
    runtime.observations['claw']=((1,time.monotonic()-1,image,b'jpeg'),['obsolete'])
    observation,jpeg,stamp=runtime.snapshot()
    assert observation['sequence']==2 and observation['detections']==[]
    assert jpeg.startswith(b'\xff\xd8')
    runtime.frames['claw']=(3,time.monotonic()-5,image,b'jpeg')
    with pytest.raises(ValueError,match='fresh'): runtime.snapshot()


def test_quota_error_shown_without_request_data(tmp_path):
    class RateLimitError(Exception): pass
    class NoCreditPlanner:
        def propose(self,*args): raise RateLimitError('sensitive request body')
    controller=Controller(Vision(),Robot(),NoCreditPlanner(),tmp_path)
    controller.start('bottle','gpt-6-luna'); wait_state(controller,'error')
    assert 'billing' in controller.status()['error']
    assert 'sensitive' not in controller.status()['error']
    controller.close()


def test_cockpit_api_with_fake_robot(tmp_path, monkeypatch):
    pytest.importorskip('rclpy', reason='Optional cockpit integration check requires sourced ROS')
    import importlib.util
    import asyncio
    import httpx
    from pathlib import Path
    path=Path(__file__).parents[1]/'web'/'web_server.py'
    spec=importlib.util.spec_from_file_location('test_cockpit',path)
    app_module=importlib.util.module_from_spec(spec); spec.loader.exec_module(app_module)
    monkeypatch.setattr(app_module,'pickup',Controller(Vision(),Robot(),Planner(),tmp_path))
    monkeypatch.setattr(app_module,'bridge',app_module.pickup.robot,raising=False)
    # No lifespan: this test must never initialize ROS or camera hardware.
    # ASGI transport avoids version coupling between system Starlette's old
    # TestClient and the installed httpx client; it does not run lifespan.
    class Client:
        def request(self, method, url, **kwargs):
            async def run():
                async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app_module.app), base_url='http://testserver') as client:
                    return await client.request(method, url, **kwargs)
            return asyncio.run(run())
        def get(self, url): return self.request('GET', url)
        def post(self, url, **kwargs): return self.request('POST',url,**kwargs)
    client=Client()
    assert client.get('/api/pickup').json()['camera']=='claw'
    assert client.post('/api/pickup/start',json={'goal':'bottle'}).status_code==200
    wait_state(app_module.pickup,'awaiting_approval')
    state=client.get('/api/pickup').json()
    pid=state['proposal']['id']
    assert client.get('/api/pickup/observation/'+pid).content==b'image'
    assert client.post('/api/pickup/approve',json={'id':'old'}).status_code==400
    assert client.post('/api/pickup/pause',json={}).json()['state']=='paused'
    assert client.post('/api/pickup/approve',json={'id':pid}).status_code==400
    assert client.get('/api/pickup/observation/'+pid).status_code==404
    app_module.pickup.close()


def test_codex_adapter_structured_output_and_isolation(monkeypatch):
    import json
    import subprocess
    from pathlib import Path
    from bulldozer.pickup.planner import CodexPlanner
    import shutil
    monkeypatch.setenv('OPENAI_API_KEY','must-not-reach-codex')
    monkeypatch.setenv('T3_TEST_TOKEN','must-not-reach-codex')
    monkeypatch.setattr(shutil,'which',lambda name:'/bin/codex')
    class Process:
        returncode = 0
        def __init__(self, command, **kwargs):
            assert '--ignore-user-config' in command and '--ephemeral' in command
            assert 'read-only' in command and 'features.shell_tool=false' in command
            assert 'OPENAI_API_KEY' not in kwargs['env'] and 'T3_TEST_TOKEN' not in kwargs['env']
            assert kwargs['start_new_session']
            path=Path(command[command.index('--output-last-message')+1])
            path.write_text(json.dumps(proposal().to_dict()))
        def communicate(self, *args, **kwargs):
            return json.dumps({'type':'turn.completed','usage':{'input_tokens':10}}), ''
        def poll(self): return 0
    monkeypatch.setattr(subprocess,'Popen',Process)
    result,metadata=CodexPlanner().propose({'goal':'test'},b'image','gpt-6-luna')
    assert result.action=='observe'
    assert metadata['backend']=='codex' and metadata['usage']['input_tokens']==10


def test_codex_cli_failure_does_not_expose_stderr(monkeypatch):
    import subprocess
    import shutil
    from bulldozer.pickup.planner import CodexPlanner
    monkeypatch.setattr(shutil,'which',lambda name:'/bin/codex')
    class Process:
        returncode=1
        def __init__(self,*args,**kwargs): pass
        def communicate(self,*args,**kwargs): return '', 'private prompt or auth data'
        def poll(self): return 1
    monkeypatch.setattr(subprocess,'Popen',Process)
    with pytest.raises(ValueError,match='login status') as exc:
        CodexPlanner().propose({},b'image','gpt-6-luna')
    assert 'private' not in str(exc.value)


def test_manual_override_is_not_stopped_by_cancelled_ai(tmp_path):
    robot=Robot()
    controller=Controller(Vision(),robot,Planner(),tmp_path)
    original_send=robot.send_drive
    def send(command):
        original_send(command)
        if command.startswith('FORWARD:'):
            controller.stop('manual_override')
            original_send('REVERSE:166')
    robot.send_drive=send
    pending={'revision':controller.revision, 'proposal':proposal('drive',direction='forward',duration_ms=50,duty=166)}
    controller._execute(pending,controller.cancel)
    assert robot.commands[-1]==('drive','REVERSE:166')
    assert controller.status()['state']=='manual_override'


def test_automatic_executes_without_approval_then_stops(tmp_path, monkeypatch):
    from bulldozer.pickup import controller as module
    calls=[]
    class FakeExecutor:
        def __init__(self,robot): pass
        def execute(self,p,cancel): calls.append(p.action)
    class SequencePlanner:
        def propose(self,*args): return proposal('observe' if not calls else 'stop'), {}
    monkeypatch.setattr(module,'Executor',FakeExecutor)
    controller=Controller(Vision(),Robot(),SequencePlanner(),tmp_path)
    controller.start('bottle','gpt-6-luna',mode='automatic')
    wait_state(controller,'stopped')
    assert calls==['observe','stop']
    assert controller.pending is None
    controller.close()


def test_automatic_action_limit(tmp_path, monkeypatch):
    from bulldozer.pickup import controller as module
    class FakeExecutor:
        def __init__(self,robot): pass
        def execute(self,p,cancel): pass
    monkeypatch.setattr(module,'Executor',FakeExecutor)
    controller=Controller(Vision(),Robot(),Planner(),tmp_path)
    controller.start('bottle','gpt-6-luna',mode='automatic')
    wait_state(controller,'action_limit')
    assert controller.status()['actions_executed']==20
    assert controller.status()['mode']=='supervised'
    controller.close()


def test_explicit_manual_channel_cancels_before_forwarding(monkeypatch):
    pytest.importorskip('rclpy')
    import importlib.util
    from pathlib import Path
    from types import SimpleNamespace
    path=Path(__file__).parents[1]/'web'/'web_server.py'
    spec=importlib.util.spec_from_file_location('manual_cockpit',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    events=[]
    state={'state':'planning'}
    def stop(value):
        state['state']=value
        events.append(('cancel',value))
    monkeypatch.setattr(module,'pickup',SimpleNamespace(status=lambda:state,stop=stop,lock=threading.RLock(),log=lambda *args,**kwargs:None))
    bridge=SimpleNamespace(send_drive=lambda cmd:events.append(('drive',cmd)),
                           send_arm=lambda cmd:events.append(('arm',cmd)))
    module.TeleopBridge.manual_command(bridge,'drive','FORWARD:166')
    assert events==[('cancel','manual_override'),('drive','FORWARD:166')]
    # Repeated manual arm commands must not be duplicated or repeatedly cancelled.
    module.TeleopBridge.manual_command(bridge,'arm','CLAW_OPEN')
    assert events[-1]==('arm','CLAW_OPEN') and len(events)==3


def test_ros_own_stop_does_not_cancel_planning(tmp_path, monkeypatch):
    rclpy=pytest.importorskip('rclpy')
    import importlib.util
    import uuid
    from pathlib import Path
    from std_msgs.msg import String
    path=Path(__file__).parents[1]/'web'/'web_server.py'
    spec=importlib.util.spec_from_file_location('ros_manual_regression',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    unique='pickup_regression_'+uuid.uuid4().hex
    # Remap EVERY command topic: this integration test cannot reach firmware.
    arguments=['--ros-args','-r','__node:='+unique]
    for topic in ('drive_cmd','arm_cmd','manual/drive_cmd','manual/arm_cmd'):
        arguments += ['-r', '/bulldozer/'+topic+':=/'+unique+'/'+topic]
    rclpy.init(args=arguments)
    node=None
    controller=None
    try:
        node=module.TeleopBridge()
        controller=Controller(Vision(),node,Planner(),tmp_path)
        monkeypatch.setattr(module,'pickup',controller)
        controller.start('bottle','gpt-6-luna')
        wait_state(controller,'awaiting_approval')
        for _ in range(5): rclpy.spin_once(node,timeout_sec=.02)
        assert controller.status()['state']=='awaiting_approval'
        manual=node.create_publisher(String,'/bulldozer/manual/drive_cmd',10)
        deadline=time.monotonic()+2
        while controller.status()['state']!='manual_override' and time.monotonic()<deadline:
            manual.publish(String(data='STOP'))
            rclpy.spin_once(node,timeout_sec=.05)
        assert controller.status()['state']=='manual_override'
        assert controller.pending is None
    finally:
        if controller: controller.close()
        if node: node.destroy_node()
        rclpy.try_shutdown()


def test_questions_need_no_approval_and_feedback_persists(tmp_path):
    observations=[]
    class QuestionPlanner:
        def propose(self,observation,*args):
            observations.append(observation)
            return proposal('ask_operator'), {}
    controller=Controller(Vision(),Robot(),QuestionPlanner(),tmp_path)
    controller.start('bottle','gpt-6-luna')
    wait_state(controller,'needs_operator')
    assert controller.pending is None
    assert controller.status()['proposal']['action']=='ask_operator'
    controller.replan('The bottle in the center is the target. Approach a short step.')
    wait_state(controller,'needs_operator')
    assert observations[-1]['feedback'].startswith('The bottle')
    assert observations[-1]['operator_feedback']==['The bottle in the center is the target. Approach a short step.']
    controller.replan('')
    wait_state(controller,'needs_operator')
    assert observations[-1]['operator_feedback']==observations[-2]['operator_feedback']
    assert observations[-1]['previous_proposal']['action']=='ask_operator'
    controller.close()


def test_larger_actions_are_valid_and_excess_rejected():
    proposal('drive',direction='forward',duration_ms=750,duty=220).validate()
    proposal('joint',direction='cup_down',steps=6).validate()
    proposal('cup_claw',direction='cup_up',secondary='claw_close',steps=4).validate()
    for p in (proposal('drive',direction='forward',duration_ms=751,duty=220),
              proposal('drive',direction='forward',duration_ms=500,duty=221),
              proposal('cup_claw',direction='cup_up',secondary='claw_close',steps=5)):
        with pytest.raises(ValueError): p.validate()


def test_longer_drive_can_be_cancelled_promptly():
    robot=Robot(); cancel=threading.Event()
    timer=threading.Timer(.05,cancel.set)
    start=time.monotonic()
    timer.start()
    try:
        Executor(robot).execute(proposal('drive',direction='forward',duration_ms=750,duty=220),cancel)
    finally: timer.join()
    assert time.monotonic()-start < .5
    assert robot.commands[-1]==('drive','STOP')
