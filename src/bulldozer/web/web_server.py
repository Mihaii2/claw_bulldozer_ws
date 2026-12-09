import os
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from std_msgs.msg import String, Bool, Int32
from fastapi import FastAPI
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
from bulldozer.pickup.controller import Controller
from bulldozer.pickup.planner import PlannerRouter, configured, codex_configured
from bulldozer.skills.registry import Registry
from bulldozer.skills.runner import SkillRunner
from bulldozer.skills.approach import ApproachSkill
from bulldozer.skills.phone_tilt import PhoneTiltSkill
from bulldozer.skills.recording import Recorder
from bulldozer.skills.replay import ReplaySkill
from bulldozer.skills.pickup import PickupSkill, configured_recording
from bulldozer.skills.approach.config import load as load_approach_config
pickup = None
skills = None
recorder = Recorder(Path(__file__).resolve().parents[1] / 'recordings')
codex_ready = False
PICKUP_BUSY = ('planning', 'awaiting_approval', 'executing')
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
    global bridge, pickup, skills, codex_ready
    rclpy.init()
    bridge = TeleopBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    ros_thread = threading.Thread(target=spin_bridge, args=(executor,), daemon=True)
    ros_thread.start()
    pickup = Controller(vision, bridge, PlannerRouter(), Path(__file__).resolve().parents[3]/"pickup_results")
    registry = Registry()
    registry.register('approach', lambda: ApproachSkill(CONFIG_DIR / 'approach.json'))
    registry.register('phone_tilt', PhoneTiltSkill)
    registry.register('replay', lambda: ReplaySkill(recorder.directory))
    registry.register('pickup', lambda: PickupSkill(recorder.directory, CONFIG_DIR / 'pickup.json'))
    skills = SkillRunner(bridge, vision, registry, Path(__file__).resolve().parents[3] / 'skill_results',
                         heartbeat_s=1.5,
                         blocker=lambda: 'Pause or stop AI pickup first' if pickup.status()['state'] in PICKUP_BUSY else None)
    codex_ready = codex_configured()
    vision.start()
    try:
        yield
    finally:
        skills.close()
        pickup.close()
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
        # Publish directly so changing the safety limit does not abort AI pickup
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
        if pickup and pickup.status()['state'] not in ('idle', 'stopped', 'manual_override'):
            with pickup.lock:
                pickup.log('manual_input', channel=kind, command=command)
                pickup.stop('manual_override')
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
    }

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
            'approach_overlay': c.overlay()}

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

@app.get('/api/pickup')
def pickup_status():
    return {**pickup.status(), 'api_configured':configured(), 'codex_configured':codex_ready, 'robot_connected':bridge.connected()}

@app.get('/api/pickup/observation/{proposal_id}')
def pickup_observation(proposal_id: str):
    with pickup.lock:
        if not pickup.state.get('proposal') or pickup.state['proposal']['id'] != proposal_id:
            raise HTTPException(404, 'Observation is no longer current')
        return FileResponse(pickup.session/(proposal_id+'.jpg'), media_type='image/jpeg', headers={'Cache-Control':'no-store'})

@app.post('/api/pickup/{operation}')
def pickup_operation(operation: str, body: dict):
    try:
        if operation in ('start', 'approve', 'replan', 'feedback') and skills and skills.active():
            raise ValueError('A skill is running; stop it before using AI pickup')
        if operation == 'start':
            pickup.start(body.get('goal', ''), body.get('model', 'gpt-6-luna'), body.get('backend', 'codex'), body.get('mode', 'supervised'))
        elif operation == 'approve':
            pickup.approve(body.get('id', ''))
        elif operation in ('replan','feedback'):
            feedback = body.get('feedback', '')
            if operation == 'feedback' and (not isinstance(feedback, str) or not feedback.strip()):
                raise ValueError('Type a correction or answer, then click Send feedback & replan')
            pickup.replan(feedback)
        elif operation in ('stop', 'pause'):
            pickup.stop('paused' if operation == 'pause' else 'stopped')
        else:
            raise ValueError('Unknown pickup operation')
    except ValueError as exc:
        raise HTTPException(400, str(exc))
    return pickup_status()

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