import os
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from std_msgs.msg import String, Bool, Int32
from fastapi import FastAPI, Request
from fastapi.responses import StreamingResponse, FileResponse
from fastapi.staticfiles import StaticFiles
import uvicorn
import threading

from contextlib import asynccontextmanager
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bulldozer.vision.runtime import Runtime
from bulldozer.vision.detector import Config
from fastapi import HTTPException
from bulldozer.skills.registry import Registry
from bulldozer.skills.runner import SkillRunner
from bulldozer.skills.approach import ApproachSkill
from bulldozer.skills.phone_tilt import PhoneTiltSkill
from bulldozer.skills.recording import Recorder
from bulldozer.skills.replay import ReplaySkill
from bulldozer.skills.pickup import PickupSkill, configured_recording
from bulldozer.skills.search import SearchSkill, load as load_search_config
from bulldozer.skills.pose import PoseSkill
from bulldozer.skills.drive import DriveSkill
from bulldozer.skills.approach.config import load as load_approach_config
from bulldozer.skills.base import confidence_param
from bulldozer.agent.gateway import AgentError, Gateway
from bulldozer.agent.trace import Trace
import base64
import hmac
import secrets
skills = None
agent = None
recorder = Recorder(Path(__file__).resolve().parents[1] / 'recordings')
AGENT_TOKEN_FILE = Path(os.environ.get('BULLDOZER_AGENT_TOKEN_FILE', Path.home() / '.config/bulldozer/agent_token'))
LOCAL_CLIENTS = {'127.0.0.1', '::1'}
CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'


vision = Runtime({
    'phone': (os.environ.get('PHONE_STREAM_URL', 'http://10.42.0.50:8081/video'), True),
    'claw': (os.environ.get('ESP_CAM_URL', 'http://10.42.0.60/'), False),
})

def spin_bridge(executor):
    try:
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass

@asynccontextmanager
async def lifespan(app):
    global bridge, skills, agent
    rclpy.init()
    bridge = TeleopBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    ros_thread = threading.Thread(target=spin_bridge, args=(executor,), daemon=True)
    ros_thread.start()
    registry = Registry()
    registry.register('approach', lambda: ApproachSkill(CONFIG_DIR / 'approach.json'))
    registry.register('phone_tilt', PhoneTiltSkill)
    registry.register('replay', lambda: ReplaySkill(recorder.directory))
    registry.register('pickup', lambda: PickupSkill(recorder.directory, CONFIG_DIR / 'pickup.json'))
    registry.register('search', lambda: SearchSkill(CONFIG_DIR / 'search.json', CONFIG_DIR / 'approach.json'))
    registry.register('clear_view', lambda: PoseSkill(
        'clear_view', 'clear_view',
        'Move arms & cup out of the phone camera view (pose "clear_view" in config/poses.json).',
        CONFIG_DIR / 'poses.json'))
    registry.register('drive', DriveSkill)
    skills = SkillRunner(bridge, vision, registry, Path(__file__).resolve().parents[3] / 'skill_results',
                         heartbeat_s=1.5)
    agent = Gateway(bridge, vision, skills, Trace(Path(__file__).resolve().parents[3] / 'agent_sessions'),
                    CONFIG_DIR / 'agent.json', agent_detector_config)
    ensure_agent_token()
    vision.start()
    try:
        yield
    finally:
        skills.close()
        vision.close()
        executor.shutdown(timeout_sec=2)
        ros_thread.join(timeout=3)
        bridge.destroy_node()
        rclpy.try_shutdown()

app = FastAPI(lifespan=lifespan)

@app.get('/api/vision')
def vision_status():
    with vision.lock:
        return dict(vision.status)

@app.get('/api/benchmarks')
def benchmark_results():
    import json
    root = Path(__file__).resolve().parents[3] / 'benchmark_results'
    results = []
    for path in sorted(root.glob('*/summary.json'), reverse=True)[:50]:
        try:
            results.append(json.loads(path.read_text()))
        except (OSError, ValueError):
            continue
    return results

@app.post('/api/vision')
def vision_config(body: dict):
    try:
        vision.configure(Config(**body.get('config', {})) if body.get('enabled') else None,
                         body.get('camera', 'claw'))
    except (ValueError, TypeError) as exc:
        raise HTTPException(400, str(exc))
    return {'accepted': True}

WEB_DIR = os.path.dirname(os.path.abspath(__file__))
app.mount("/static", StaticFiles(directory=WEB_DIR), name="static")

class TeleopBridge(Node):
    def __init__(self):
        super().__init__('web_teleop_bridge')
        self.drive_pub = self.create_publisher(String, '/bulldozer/drive_cmd', 10)
        self.arm_pub = self.create_publisher(String, '/bulldozer/arm_cmd', 10)
        self.focus_pub = self.create_publisher(Bool, '/bulldozer/keyboard_text_focus', 10)
        # Jazzy metadata may omit publisher_gid. Explicit manual-input topics
        # avoid classifying our own STOP/inference commands as manual input.
        self.command_monitors = [self.create_subscription(String, topic,
            self.manual_callback(kind), 10)
            for kind, topic in (('drive', '/bulldozer/manual/drive_cmd'),
                                ('arm', '/bulldozer/manual/arm_cmd'))]

        self.tof_lock = threading.Lock()
        self.tof_dist_mm = None
        self.tof_updated_at = 0.0
        self.tof_stamp = None  # time.monotonic() of the latest reading
        self.tof_limit_mm = 0
        self.tof_sub = self.create_subscription(
            Int32, '/bulldozer/front_dist_mm', self._tof_callback, 10)

        self.joint_values = None
        self.joint_stamp = None
        self.joint_sub = self.create_subscription(
            String, '/bulldozer/joint_state', self._joint_callback, 10)
        self.last_drive = 'STOP'

    def _joint_callback(self, msg):
        values = {}
        for part in msg.data.split(','):
            key, _, value = part.partition('=')
            try:
                values[key.strip()] = float(value)
            except ValueError:
                continue
        with self.tof_lock:
            self.joint_values, self.joint_stamp = values, time.monotonic()
        recorder.on_joints(values)

    def joint_sample(self):
        """(values, monotonic stamp) of the latest commanded servo positions, or None."""
        with self.tof_lock:
            return None if self.joint_stamp is None else (dict(self.joint_values), self.joint_stamp)

    def _tof_callback(self, msg):
        with self.tof_lock:
            self.tof_dist_mm = int(msg.data)
            self.tof_updated_at = time.time()
            self.tof_stamp = time.monotonic()

    def tof_sample(self):
        """(raw mm, monotonic stamp) of the latest reading, or None. Raw: -1 not ready, 4000 no return."""
        with self.tof_lock:
            if self.tof_stamp is None:
                return None
            return self.tof_dist_mm, self.tof_stamp

    def set_tof_limit(self, limit_mm: int):
        limit_mm = max(0, min(2000, int(limit_mm)))
        with self.tof_lock:
            self.tof_limit_mm = limit_mm
        self.send_drive(f'LIMIT:{limit_mm}')

    def tof_status(self):
        with self.tof_lock:
            dist = self.tof_dist_mm
            lim = self.tof_limit_mm
            stale = (time.time() - self.tof_updated_at) > 2.0
        ready = (dist is not None) and (dist >= 0) and (not stale)
        blocked = ready and (lim > 0) and (dist <= lim)
        return {
            'distance_mm': dist if ready else None,
            'limit_mm': lim,
            'blocked': blocked,
            'stale': stale,
        }

    def manual_callback(self, kind):
        def callback(msg):
            self.manual_command(kind, msg.data)
        return callback

    def manual_command(self, kind, command):
        if skills and skills.active():
            skills.stop('manual_override')
        if kind == 'drive':
            recorder.on_drive(command)
            self.send_drive(command)
        else:
            self.send_arm(command)

    def connected(self):
        # Exclude this node's monitoring subscriptions.
        return all(any(info.node_name != self.get_name()
                       for info in self.get_subscriptions_info_by_topic(topic))
                   for topic in ('/bulldozer/drive_cmd','/bulldozer/arm_cmd'))

    def send_drive(self, cmd: str):
        if not cmd.startswith(('LIMIT:', 'GEAR:')):
            self.last_drive = cmd
        msg = String()
        msg.data = cmd
        self.drive_pub.publish(msg)

    def send_arm(self, cmd: str):
        msg = String()
        msg.data = cmd
        self.arm_pub.publish(msg)

@app.post('/api/manual/text-focus')
def keyboard_text_focus(body: dict):
    bridge.focus_pub.publish(Bool(data=bool(body.get('focused', False))))
    return {'ok': True}

@app.get('/api/health')
def health():
    """Everything the cockpit status bar and telemetry need, in one poll."""
    sample = bridge.joint_sample()
    joints_age = None if sample is None else round(time.monotonic() - sample[1], 2)
    return {
        'robot_connected': bridge.connected(),
        'tof': bridge.tof_status(),
        'joints': None if sample is None else sample[0],
        'joints_age_s': joints_age,
        'cameras': {name: vision.frame_age(name) for name in vision.cameras},
        'last_drive': bridge.last_drive,
        'skill': skills.status()['state'] if skills else 'idle',
        **approach_settings(),
        **pickup_settings(),
        'search_config_error': search_config_error(),
    }

def search_config_error():
    try:
        load_search_config(CONFIG_DIR / 'search.json')
    except ValueError as exc:
        return str(exc)
    return None

def pickup_settings():
    try:
        name = configured_recording(CONFIG_DIR / 'pickup.json')
    except ValueError as exc:
        return {'pickup_recording': None, 'pickup_error': str(exc)}
    exists = (recorder.directory / f'{name}.json').is_file()
    return {'pickup_recording': name, 'pickup_error': None if exists else f'Recording "{name}" not found'}

def approach_settings():
    """Live values from approach.json for the UI (re-read every poll, so edits show immediately)."""
    try:
        c = load_approach_config(CONFIG_DIR / 'approach.json')
    except ValueError as exc:
        return {'phone_default_deg': None, 'approach_overlay': None, 'approach_config_error': str(exc)}
    return {'phone_default_deg': c.phone.tilt_deg, 'approach_config_error': None,
            'default_confidence': c.vision.confidence,
            'approach_overlay': c.overlay()}

def ensure_agent_token():
    """Shared secret for the MCP adapter; created once, readable only by this user."""
    if not AGENT_TOKEN_FILE.is_file():
        AGENT_TOKEN_FILE.parent.mkdir(parents=True, exist_ok=True)
        AGENT_TOKEN_FILE.touch(mode=0o600)
        AGENT_TOKEN_FILE.write_text(secrets.token_urlsafe(32))
    AGENT_TOKEN_FILE.chmod(0o600)
    return AGENT_TOKEN_FILE.read_text().strip()

def agent_detector_config(prompt, confidence=None):
    """Detector for look(prompt): same model/device as the skills (approach.json)."""
    v = load_approach_config(CONFIG_DIR / 'approach.json').vision
    params = {} if confidence is None else {'confidence': confidence}
    return Config(backend='yoloe', model=v.model, device=v.device, prompts=(prompt,),
                  confidence=confidence_param(params, v.confidence))

def check_agent_request(request: Request):
    if request.client is None or request.client.host not in LOCAL_CLIENTS:
        raise HTTPException(403, 'Agent API accepts local connections only')
    header = request.headers.get('authorization', '')
    token = AGENT_TOKEN_FILE.read_text().strip() if AGENT_TOKEN_FILE.is_file() else ''
    if not token or not hmac.compare_digest(header.encode(), f'Bearer {token}'.encode()):
        raise HTTPException(401, 'Missing or wrong agent token')

@app.post('/api/agent/call/{tool}')
def agent_call(tool: str, body: dict, request: Request):
    """Used by the MCP adapter (bulldozer/agent/mcp_server.py). Blocking calls run in the threadpool."""
    check_agent_request(request)
    name = body.get('agent')
    name = name.strip()[:60] if isinstance(name, str) and name.strip() else 'unknown-agent'
    try:
        output, images = agent.call(name, tool, body.get('arguments') or {})
    except AgentError as exc:
        raise HTTPException(409, str(exc))
    return {'output': output, 'images': [{'camera': camera, 'jpeg_base64': base64.b64encode(jpeg).decode()}
                                         for camera, jpeg in images]}

@app.get('/api/agent/panel')
def agent_panel(after: int = 0):
    return {**agent.settings(), 'question': agent.open_question(), **agent.trace.current(after)}

@app.post('/api/agent/settings')
def agent_settings(body: dict):
    enabled, allow_auto = body.get('enabled'), body.get('allow_auto')
    if any(v is not None and not isinstance(v, bool) for v in (enabled, allow_auto)):
        raise HTTPException(400, 'enabled and allow_auto must be true or false')
    return agent.set_settings(enabled, allow_auto)

@app.post('/api/agent/answer')
def agent_answer(body: dict):
    try:
        agent.answer(body.get('id'), body.get('text'))
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    return {'ok': True}

@app.get('/api/agent/sessions')
def agent_sessions():
    return {'sessions': agent.trace.sessions()}

@app.get('/api/agent/sessions/{session_id}')
def agent_session(session_id: str):
    try:
        return {'id': session_id, 'events': agent.trace.read(session_id)}
    except ValueError as exc:
        raise HTTPException(404, str(exc))

@app.get('/api/agent/sessions/{session_id}/images/{name}')
def agent_session_image(session_id: str, name: str):
    try:
        return FileResponse(agent.trace.image(session_id, name), media_type='image/jpeg')
    except ValueError as exc:
        raise HTTPException(404, str(exc))

@app.get('/api/recordings')
def recordings_list():
    return {'recordings': recorder.list(), **recorder.status()}

@app.post('/api/recordings/start')
def recordings_start(body: dict):
    sample = bridge.joint_sample()
    fresh = sample is not None and time.monotonic() - sample[1] < 1.5
    tof = bridge.tof_status()
    try:
        recorder.start(body.get('name'), sample[0] if fresh else None, tof['distance_mm'], tof['limit_mm'])
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    return recorder.status()

@app.post('/api/recordings/stop')
def recordings_stop():
    try:
        return {'saved': recorder.stop(), **recorder.status()}
    except ValueError as exc:
        raise HTTPException(400, str(exc))

@app.post('/api/recordings/cancel')
def recordings_cancel():
    recorder.cancel()
    return recorder.status()

@app.delete('/api/recordings/{name}')
def recordings_delete(name: str):
    try:
        recorder.delete(name)
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    return {'recordings': recorder.list()}

@app.get('/api/tof')
def tof_status():
    return bridge.tof_status()

@app.post('/api/tof/limit')
def tof_set_limit(body: dict):
    try:
        limit_mm = int(body.get('limit_mm', 0))
    except (ValueError, TypeError):
        raise HTTPException(400, 'limit_mm must be an integer (0 to 2000)')
    if skills and skills.active():
        # Operator input: cancel first (restores the old limit), then apply the new one.
        skills.stop('manual_override')
    bridge.set_tof_limit(limit_mm)
    return bridge.tof_status()

@app.get('/api/skills')
def skills_list():
    return {'skills': skills.registry.describe(), **skills.status()}

@app.get('/api/skills/status')
def skills_status():
    return skills.status()

@app.post('/api/skills/heartbeat')
def skills_heartbeat():
    skills.heartbeat()
    return {'ok': True}

@app.post('/api/skills/stop')
def skills_stop():
    skills.stop('stopped')
    return skills.status()

@app.post('/api/skills/pause')
def skills_pause():
    skills.pause()
    return skills.status()

@app.post('/api/skills/approve')
def skills_approve(body: dict):
    try:
        skills.approve(body.get('seq'), body.get('action'))
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    return skills.status()

@app.post('/api/skills/mode')
def skills_mode(body: dict):
    try:
        skills.set_mode(body.get('mode'))
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    return skills.status()

@app.post('/api/skills/{name}/start')
def skills_start(name: str, body: dict):
    try:
        return skills.start(name, body.get('params', {}), body.get('mode', 'approve'))
    except ValueError as exc:
        raise HTTPException(400, str(exc))

@app.get('/video_feed')
def video_feed():
    return StreamingResponse(vision.video('phone'),
                             media_type='multipart/x-mixed-replace; boundary=frame')

@app.get('/cam2_feed')
def cam2_feed():
    return StreamingResponse(vision.video('claw'),
                             media_type='multipart/x-mixed-replace; boundary=frame')

@app.get('/cmd/drive/{cmd}')
def drive_cmd(cmd: str):
    bridge.manual_command('drive', cmd)
    return {"status": "ok", "cmd": cmd}

@app.get('/cmd/arm/{cmd}')
def arm_cmd(cmd: str):
    bridge.manual_command('arm', cmd)
    return {"status": "ok", "cmd": cmd}

@app.get('/')
def serve_index():
    return FileResponse(os.path.join(WEB_DIR, "index.html"), headers={"Cache-Control":"no-store"})

if __name__ == '__main__':
    uvicorn.run(app, host="0.0.0.0", port=5000, log_level="warning", timeout_graceful_shutdown=3)