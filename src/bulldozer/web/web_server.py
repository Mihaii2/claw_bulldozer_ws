import os
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from std_msgs.msg import String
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
    global bridge
    rclpy.init()
    bridge = TeleopBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    ros_thread = threading.Thread(target=spin_bridge, args=(executor,), daemon=True)
    ros_thread.start()
    vision.start()
    try:
        yield
    finally:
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
                         body.get('camera', 'phone'))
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

    def send_drive(self, cmd: str):
        msg = String()
        msg.data = cmd
        self.drive_pub.publish(msg)

    def send_arm(self, cmd: str):
        msg = String()
        msg.data = cmd
        self.arm_pub.publish(msg)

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
    bridge.send_drive(cmd)
    return {"status": "ok", "cmd": cmd}

@app.get('/cmd/arm/{cmd}')
def arm_cmd(cmd: str):
    bridge.send_arm(cmd)
    return {"status": "ok", "cmd": cmd}

@app.get('/')
def serve_index():
    return FileResponse(os.path.join(WEB_DIR, "index.html"))

if __name__ == '__main__':
    uvicorn.run(app, host="0.0.0.0", port=5000, log_level="warning")