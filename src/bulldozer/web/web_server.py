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
pickup = None
codex_ready = False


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
    global bridge, pickup, codex_ready
    rclpy.init()
    bridge = TeleopBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    ros_thread = threading.Thread(target=spin_bridge, args=(executor,), daemon=True)
    ros_thread.start()
    pickup = Controller(vision, bridge, PlannerRouter(), Path(__file__).resolve().parents[3]/"pickup_results")
    codex_ready = codex_configured()
    vision.start()
    try:
        yield
    finally:
        pickup.close()
        vision.close()
        executor.shutdown()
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
        self.tof_limit_mm = 0
        self.tof_sub = self.create_subscription(
            Int32, '/bulldozer/front_dist_mm', self._tof_callback, 10)

    def _tof_callback(self, msg):
        with self.tof_lock:
            self.tof_dist_mm = int(msg.data)
            self.tof_updated_at = time.time()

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
        if pickup and pickup.status()['state'] not in ('idle', 'stopped', 'manual_override'):
            with pickup.lock:
                pickup.log('manual_input', channel=kind, command=command)
                pickup.stop('manual_override')
        if kind == 'drive':
            self.send_drive(command)
        else:
            self.send_arm(command)

    def connected(self):
        # Exclude this node's monitoring subscriptions.
        return all(any(info.node_name != self.get_name()
                       for info in self.get_subscriptions_info_by_topic(topic))
                   for topic in ('/bulldozer/drive_cmd','/bulldozer/arm_cmd'))

    def send_drive(self, cmd: str):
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

@app.get('/api/tof')
def tof_status():
    return bridge.tof_status()

@app.post('/api/tof/limit')
def tof_set_limit(body: dict):
    try:
        limit_mm = int(body.get('limit_mm', 0))
    except (ValueError, TypeError):
        raise HTTPException(400, 'limit_mm must be an integer (0 to 2000)')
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