"""Shared latest-frame capture and single-owner model worker."""
from dataclasses import asdict
import threading
import time
import urllib.request
import cv2
import numpy as np
from .detector import Config, create_detector, annotate

class Runtime:
    def __init__(self, cameras):
        self.cameras = cameras
        self.frames = {}
        self.outputs = {}
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.request = (0, None, 'claw')
        self.observations = {}
        self.status = {'state': 'off'}
        self.threads = []

    def start(self):
        for name, (url, rotate) in self.cameras.items():
            self.threads.append(threading.Thread(target=self.capture, args=(name, url, rotate), daemon=True))
        self.threads.append(threading.Thread(target=self.infer, daemon=True))
        for thread in self.threads:
            thread.start()

    def configure(self, config, camera):
        if camera not in self.cameras:
            raise ValueError('Unknown camera')
        with self.lock:
            self.request = (self.request[0]+1, config, camera)
            self.outputs.clear()
            self.observations.clear()
            self.status = {'state': 'loading' if config else 'off'}

    def capture(self, name, url, rotate):
        sequence = 0
        while not self.stop.is_set():
            try:
                with urllib.request.urlopen(url, timeout=3) as stream:
                    buffer = b''
                    while not self.stop.is_set():
                        chunk = stream.read(4096)
                        if not chunk:
                            break
                        buffer += chunk
                        if len(buffer) > 8_000_000:
                            raise ValueError('Camera frame too large')
                        while True:
                            start = buffer.find(b'\xff\xd8')
                            end = buffer.find(b'\xff\xd9', max(0, start))
                            if start < 0 or end < 0:
                                break
                            frame = cv2.imdecode(np.frombuffer(buffer[start:end+2], np.uint8), cv2.IMREAD_COLOR)
                            buffer = buffer[end+2:]
                            if frame is None:
                                continue
                            if rotate:
                                frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
                            ok, jpeg = cv2.imencode('.jpg', frame)
                            if ok:
                                sequence += 1
                                with self.lock:
                                    self.frames[name] = (sequence, time.monotonic(), frame, jpeg.tobytes())
            except Exception:
                pass
            self.stop.wait(1)

    def infer(self):
        detector, version, previous = None, -1, None
        try:
            while not self.stop.is_set():
                with self.lock:
                    revision, config, camera = self.request
                    frame = self.frames.get(camera)
                try:
                    if revision != version:
                        if detector:
                            detector.close()
                        detector = None
                        version, previous = revision, None
                        if config:
                            detector = create_detector(config)
                            detector.load()
                    if detector and frame and frame[0] != previous:
                        previous = frame[0]
                        start = time.perf_counter()
                        detector.synchronize()
                        detections = detector.detect(frame[2])
                        detector.synchronize()
                        elapsed = time.perf_counter()-start
                        ok, jpeg = cv2.imencode('.jpg', annotate(frame[2], detections))
                        with self.lock:
                            if version == self.request[0] and ok:
                                self.outputs[camera] = (frame[0], frame[1], jpeg.tobytes())
                                self.observations[camera] = (frame, detections)
                                self.status = {'state': 'running', 'latency_ms': round(elapsed*1000, 1),
                                               'inference_fps': round(1/elapsed, 1), 'objects': len(detections),
                                               'model': config.model, 'camera': camera}
                    else:
                        self.stop.wait(.01)
                except Exception as exc:
                    if detector:
                        detector.close()
                    detector = None
                    with self.lock:
                        if version == self.request[0]:
                            self.status = {'state': 'error', 'error': str(exc)}
        finally:
            if detector:
                detector.close()

    def video(self, camera):
        previous = None
        while not self.stop.is_set():
            with self.lock:
                raw = self.frames.get(camera)
                result = self.outputs.get(camera)
                if result and time.monotonic()-result[1] < 2:
                    key, stamp, jpeg = result
                    key = ('detected', key)
                elif raw:
                    key, stamp, _, jpeg = raw
                    key = ('raw', key)
                else:
                    key = None
            if key is not None and key != previous and time.monotonic()-stamp < 3:
                previous = key
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'+jpeg+b'\r\n'
            else:
                self.stop.wait(.02)

    def current(self):
        """(detector config or None, camera) currently requested."""
        with self.lock:
            return self.request[1], self.request[2]

    def frame_age(self, camera):
        """Seconds since the latest raw frame from this camera, or None if none yet."""
        with self.lock:
            frame = self.frames.get(camera)
        return None if frame is None else round(time.monotonic() - frame[1], 2)

    def state(self):
        with self.lock:
            return dict(self.status)

    def latest(self, camera):
        """Latest detected frame as normalized boxes, or None. Cheap: no image encoding."""
        from ..skills.base import Box, Frame
        with self.lock:
            matched = self.observations.get(camera)
        if not matched:
            return None
        frame, detections = matched
        height, width = frame[2].shape[:2]
        boxes = tuple(Box(d.bbox_xyxy[0]/width, d.bbox_xyxy[1]/height, d.bbox_xyxy[2]/width,
                          d.bbox_xyxy[3]/height, d.label, d.score) for d in detections)
        return Frame(frame[0], frame[1], boxes)

    def snapshot(self, camera='claw'):
        """Return a JPEG and same-frame detections; never attach old boxes to new pixels."""
        with self.lock:
            raw = self.frames.get(camera)
            matched = self.observations.get(camera)
            if raw is None or time.monotonic()-raw[1] > 2:
                raise ValueError(f'No fresh {camera} camera image available')
            frame, detections = matched if matched and time.monotonic()-matched[0][1] < .75 else (raw, [])
        image = frame[2]
        height, width = image.shape[:2]
        scale = min(1, 640/max(height, width))
        resized = cv2.resize(image, (round(width*scale), round(height*scale)))
        ok, jpeg = cv2.imencode('.jpg', resized, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise ValueError('Cannot encode planner image')
        boxes = []
        for detection in detections:
            data = asdict(detection)
            x1,y1,x2,y2 = detection.bbox_xyxy
            data['bbox_xyxy'] = [x1/width,y1/height,x2/width,y2/height]
            boxes.append(data)
        return {'camera':camera, 'sequence':frame[0], 'image_size':[resized.shape[1],resized.shape[0]],
                'frame_age_ms':round((time.monotonic()-frame[1])*1000),
                'detections':boxes, 'box_units':'normalized original-image coordinates'}, jpeg.tobytes(), frame[1]

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(timeout=4)
