"""One proposal at a time; approvals bind to a revision and expire."""
import json
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from .executor import Executor

class Controller:
    def __init__(self, vision, robot, planner, results):
        self.vision, self.robot, self.planner = vision, robot, planner
        self.results = Path(results)
        self.lock = threading.RLock()
        self.revision = 0
        self.cancel = threading.Event()
        self.state = {'state':'idle', 'camera':'claw', 'mode':'supervised', 'history':[]}
        self.pending = None
        self.worker = None
        self.session = None
        self.minimum_stamp = 0

    def status(self):
        with self.lock:
            state = dict(self.state)
            if self.pending and time.monotonic() > self.pending['expires']:
                self.pending = None
                self.state.update(state='expired', proposal=None)
                state = dict(self.state)
            return state

    def log(self, kind, **data):
        if self.session:
            with (self.session/'events.jsonl').open('a') as stream:
                stream.write(json.dumps({'timestamp':datetime.now(timezone.utc).isoformat(), 'event':kind, **data})+'\n')

    def stop(self, state='stopped'):
        with self.lock:
            self.cancel.set()
            if hasattr(self.planner, 'cancel'):
                self.planner.cancel()
            self.revision += 1
            self.pending = None
            self.state.update(state=state, proposal=None, mode='supervised')
            self.robot.send_drive('STOP')
            self.log('stop', state=state)

    def start(self, goal, model, backend='codex', mode='supervised'):
        if not isinstance(goal, str) or not goal.strip() or len(goal) > 2000:
            raise ValueError('Enter a pickup goal (up to 2000 characters)')
        if mode not in ('supervised', 'automatic'):
            raise ValueError('Unknown execution mode')
        if backend not in ('codex','api'):
            raise ValueError('Unknown planner connection')
        if model not in ('gpt-6-luna','gpt-6.1-sol','gpt-6.1-terra'):
            raise ValueError('Unsupported planner model')
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError('Previous action/request is finishing; wait before starting again')
            self.stop()
            self.session = self.results/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'_'+uuid.uuid4().hex[:6])
            self.session.mkdir(parents=True)
            self.state.update(goal=goal.strip(), model=model, backend=backend, mode=mode, actions_executed=0, history=[], operator_feedback=[], last_proposal=None, error=None)
            self.log('start', goal=goal, model=model, backend=backend, mode=mode)
            self._plan('')

    def replan(self, feedback=''):
        if not isinstance(feedback, str) or len(feedback) > 2000:
            raise ValueError('Feedback too long')
        with self.lock:
            if not self.session:
                raise ValueError('Start a goal first')
            if self.worker and self.worker.is_alive():
                raise ValueError('Wait for current action/request, or press Stop')
            rejected = self.state.get('proposal')
            self.stop('paused')
            if feedback.strip():
                self.state['operator_feedback'] = (self.state.get('operator_feedback', [])+[feedback.strip()])[-8:]
                self.log('operator_feedback', feedback=feedback.strip())
            self._plan(feedback if feedback.strip() else 'Choose a different useful next action from the previous proposal: '+json.dumps(rejected or self.state.get('last_proposal')))

    def _plan(self, feedback):
        self.cancel = threading.Event()
        self.revision += 1
        revision = self.revision
        self.pending = None
        self.state.update(state='planning', proposal=None, error=None)
        self.worker = threading.Thread(target=self._request, args=(revision, feedback), daemon=True)
        self.worker.start()

    def _request(self, revision, feedback):
        try:
            # Require a camera observation newer than completion of the last action.
            deadline = time.monotonic()+3
            while True:
                observation, jpeg, stamp = self.vision.snapshot('claw')
                if stamp > self.minimum_stamp:
                    break
                if time.monotonic() > deadline:
                    raise ValueError('Waiting for a fresh claw-camera frame; try again')
                time.sleep(.05)
            with self.lock:
                if revision != self.revision:
                    return
                observation.update(goal=self.state['goal'], feedback=feedback, operator_feedback=self.state.get('operator_feedback',[]), previous_proposal=self.state.get('last_proposal'), planner_backend=self.state.get('backend','codex'),
                    robot_state={'joint_positions':'unknown; no firmware joint feedback',
                                 'recent_actions':self.state['history'][-8:], 'camera':'fixed claw camera'},
                    history=self.state['history'][-8:])
                tag = uuid.uuid4().hex
                (self.session/(tag+'.jpg')).write_bytes(jpeg)
                self.log('observation', image=tag+'.jpg', observation=observation)
                model = self.state['model']
            start = time.monotonic()
            proposal, metadata = self.planner.propose(observation, jpeg, model)
            proposal.validate()
            with self.lock:
                if revision != self.revision:
                    return
                if time.monotonic()-stamp > 30:
                    raise ValueError('Observation became too old during planning; request a fresh plan')
                self.pending = {'id':tag, 'proposal':proposal, 'expires':stamp+30, 'revision':revision}
                self.state.update(state='awaiting_approval', proposal={'id':tag, **proposal.to_dict()},
                                  latency_ms=round((time.monotonic()-start)*1000), error=None)
                self.state['last_proposal'] = proposal.to_dict()
                self.log('proposal', id=tag, proposal=proposal.to_dict(), metadata=metadata)
                if proposal.action == 'ask_operator':
                    self.pending = None
                    self.state.update(state='needs_operator', mode='supervised')
                    return
                if self.state['mode'] == 'automatic':
                    self.approve(tag)
        except Exception as exc:
            with self.lock:
                if revision == self.revision:
                    # SDK exceptions can embed request data; never log raw image/key data.
                    if isinstance(exc, ValueError):
                        error = str(exc)[:400]
                    elif type(exc).__name__ == 'RateLimitError':
                        error = 'OpenAI quota/rate limit reached. Check API billing credits and limits before retrying.'
                    elif type(exc).__name__ == 'AuthenticationError':
                        error = 'OpenAI API key was rejected. Update the server key.'
                    else:
                        error = type(exc).__name__+': planner request failed; check connection and model access'
                    self.state.update(state='error', error=error, proposal=None, mode='supervised')
                    self.log('error', error=error)

    def approve(self, proposal_id):
        with self.lock:
            pending = self.pending
            if not pending or pending['id'] != proposal_id or pending['revision'] != self.revision:
                raise ValueError('Proposal is no longer current')
            if time.monotonic() > pending['expires']:
                self.pending = None
                self.state.update(state='expired', proposal=None)
                raise ValueError('Proposal expired; request a fresh plan')
            self.vision.snapshot('claw')  # reject a disconnected/stale camera
            if self.worker and self.worker.is_alive() and self.worker is not threading.current_thread():
                raise ValueError('Planner is still finishing; try again')
            self.pending = None
            self.state.update(state='executing', proposal=None)
            self.log('approved', id=proposal_id, mode=self.state['mode'])
            self.worker = threading.Thread(target=self._execute, args=(pending, self.cancel), daemon=True)
            self.worker.start()

    def _execute(self, pending, cancel):
        controller = self
        class GuardedRobot:
            def connected(self): return controller.robot.connected()
            def send_drive(self, command):
                with controller.lock:
                    if not cancel.is_set():
                        controller.robot.send_drive(command)
            def send_arm(self, command):
                with controller.lock:
                    if not cancel.is_set():
                        controller.robot.send_arm(command)
        try:
            proposal = pending['proposal']
            Executor(GuardedRobot()).execute(proposal, cancel)
            with self.lock:
                if cancel.is_set() or pending['revision'] != self.revision:
                    return
                self.minimum_stamp = time.monotonic()
                entry = proposal.to_dict()
                self.state['history'] = (self.state['history']+[entry])[-30:]
                self.log('executed', proposal=entry, delivery='command sent, physical outcome unverified')
                self.state['actions_executed'] = self.state.get('actions_executed', 0)+1
                if proposal.action in ('success','stop','ask_operator'):
                    self.state.update(state={'success':'reported_success','stop':'stopped','ask_operator':'needs_operator'}[proposal.action])
                elif self.state['mode'] == 'automatic' and self.state['actions_executed'] >= 20:
                    self.state.update(state='action_limit', mode='supervised')
                    self.log('action_limit', limit=20)
                else:
                    self._plan('Previous action sent. Assess the new image before choosing the next action.')
        except Exception as exc:
            with self.lock:
                if pending['revision'] == self.revision:
                    self.state.update(state='error', error=str(exc)[:400], mode='supervised')
                    self.robot.send_drive('STOP')
                    self.log('execution_error', error=str(exc)[:400])

    def close(self):
        self.stop()
        if self.worker:
            self.worker.join(timeout=2)
