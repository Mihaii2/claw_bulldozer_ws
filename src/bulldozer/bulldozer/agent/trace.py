"""Agent trace: every tool call an agent makes, with exactly what it sent and got back.

One session = one folder: agent_sessions/<UTC time>_<agent>/
  events.jsonl  one JSON object per event (tool calls, operator answers, settings)
  NNN_<camera>.jpg  each image exactly as it was returned to the agent
For each tool call: input (arguments, incl. the agent's stated reason), output
(the JSON returned), duration_s (cockpit time to answer) and think_s (time from
the previous answer to this call: the agent/model's own time).
"""
import json
import re
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

SAFE = re.compile(r'[^a-zA-Z0-9_-]+')
RECENT = 300


class Trace:
    def __init__(self, directory, clock=time.monotonic):
        self.directory, self.clock = Path(directory), clock
        self.lock = threading.Lock()
        self.session = None      # {'id', 'agent', 'folder', 'started'}
        self.events = []         # recent events of the current session (for the UI)
        self.seq = 0
        self.last_answer_at = None

    # ------------------------------------------------------------- sessions
    def _open(self, agent):
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        session_id = f'{stamp}_{SAFE.sub("-", agent)[:40] or "agent"}'
        folder = self.directory / session_id
        folder.mkdir(parents=True, exist_ok=True)
        self.session = {'id': session_id, 'agent': agent, 'folder': folder,
                        'started': datetime.now(timezone.utc).isoformat()}
        self.events, self.seq, self.last_answer_at = [], 0, None

    def close(self):
        with self.lock:
            self.session, self.last_answer_at = None, None

    def ensure(self, agent):
        with self.lock:
            if self.session is None or self.session['agent'] != agent:
                self._open(agent)
            return self.session['id']

    # ---------------------------------------------------------------- events
    def _write(self, event):
        self.seq += 1
        event = {'seq': self.seq, 'time': datetime.now(timezone.utc).isoformat(), **event}
        with (self.session['folder'] / 'events.jsonl').open('a') as stream:
            stream.write(json.dumps(event, default=str) + '\n')
        self.events = (self.events + [event])[-RECENT:]
        return event

    def begin(self, agent, tool, arguments):
        """Call when a request arrives. Returns a token for finish()."""
        self.ensure(agent)
        now = self.clock()
        with self.lock:
            think = None if self.last_answer_at is None else round(now - self.last_answer_at, 2)
        return {'agent': agent, 'tool': tool, 'arguments': arguments, 'started': now, 'think_s': think}

    def finish(self, call, output=None, error=None, images=()):
        """images: [(camera, jpeg bytes)] exactly as returned to the agent."""
        now = self.clock()
        with self.lock:
            if self.session is None or self.session['agent'] != call['agent']:
                self._open(call['agent'])
            files = []
            for camera, jpeg in images:
                name = f'{self.seq + 1:04d}_{SAFE.sub("-", camera)}.jpg'
                (self.session['folder'] / name).write_bytes(jpeg)
                files.append(name)
            event = self._write({'kind': 'tool_call', 'agent': call['agent'], 'tool': call['tool'],
                                 'input': call['arguments'], 'output': output, 'error': error, 'images': files,
                                 'duration_s': round(now - call['started'], 2), 'think_s': call['think_s']})
            self.last_answer_at = now
            return event

    def note(self, kind, **data):
        """Operator-side events (answers, settings) so the trace shows both sides."""
        with self.lock:
            if self.session is not None:
                return self._write({'kind': kind, **data})

    # ------------------------------------------------------------------ read
    def current(self, after=0):
        with self.lock:
            session = None if self.session is None else {k: v for k, v in self.session.items() if k != 'folder'}
            return {'session': session, 'events': [e for e in self.events if e['seq'] > after]}

    def sessions(self):
        if not self.directory.is_dir():
            return []
        return sorted((p.name for p in self.directory.iterdir() if (p / 'events.jsonl').is_file()), reverse=True)[:100]

    def read(self, session_id):
        folder = self._folder(session_id)
        events = []
        for line in (folder / 'events.jsonl').read_text().splitlines():
            try:
                events.append(json.loads(line))
            except ValueError:
                continue
        return events

    def image(self, session_id, name):
        if not re.fullmatch(r'\d{4}_[a-zA-Z0-9_-]+\.jpg', name):
            raise ValueError('Bad image name')
        path = self._folder(session_id) / name
        if not path.is_file():
            raise ValueError('No such image')
        return path

    def _folder(self, session_id):
        if not isinstance(session_id, str) or not re.fullmatch(r'[0-9TZ]+_[a-zA-Z0-9_-]+', session_id):
            raise ValueError('Bad session id')
        folder = self.directory / session_id
        if not (folder / 'events.jsonl').is_file():
            raise ValueError('No such session')
        return folder
