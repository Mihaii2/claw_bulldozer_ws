from dataclasses import dataclass
from typing import Protocol
import numpy as np

@dataclass(frozen=True)
class Detection:
    bbox_xyxy: tuple[float, float, float, float]
    label: str
    score: float
    class_id: int | None = None

@dataclass(frozen=True)
class Config:
    backend: str = 'yolo'
    model: str = 'yolo26n.pt'
    device: str = 'cpu'
    precision: str = 'fp32'
    confidence: float = 0.25
    image_size: int = 640
    prompts: tuple[str, ...] = ()

    def __post_init__(self):
        if self.backend not in ('yolo', 'yoloe'):
            raise ValueError('Unknown detector backend')
        if self.backend == 'yolo' and self.prompts:
            raise ValueError('General YOLO does not support text prompts')
        if self.backend == 'yoloe' and (not self.prompts or any(not isinstance(p, str) or not p.strip() for p in self.prompts)):
            raise ValueError('Text mode requires nonempty prompts')
        if not 0 <= self.confidence <= 1 or self.image_size < 32:
            raise ValueError('Invalid confidence or image size')
        if self.precision not in ('fp32', 'fp16'):
            raise ValueError('Precision must be fp32 or fp16')
        if self.device != 'cpu' and not self.device.startswith('cuda:'):
            raise ValueError('Device must be cpu or cuda:N')
        if self.device == 'cpu' and self.precision == 'fp16':
            raise ValueError('CPU requires fp32')

class Detector(Protocol):
    """Input: uint8 HWC BGR. Output: original-image absolute pixel boxes."""
    def load(self): ...
    def detect(self, image: np.ndarray, prompts=None) -> list[Detection]: ...
    def close(self): ...

class Yolo:
    capabilities = frozenset({'fixed_vocabulary'})

    def __init__(self, config):
        self.config = config
        self.model = None

    def load(self):
        import torch
        from ultralytics import YOLO, YOLOE
        if self.config.device.startswith('cuda:') and not torch.cuda.is_available():
            raise RuntimeError('CUDA requested but unavailable')
        self.model = (YOLOE if self.config.backend == 'yoloe' else YOLO)(self.config.model)
        self._cached_prompts = None
        self.model.to(self.config.device)

    def synchronize(self):
        if self.config.device.startswith('cuda:'):
            import torch
            torch.cuda.synchronize(self.config.device)

    def detect(self, image, prompts=None):
        if self.config.backend == 'yolo' and prompts is not None:
            raise ValueError('YOLO does not support text prompts')
        if self.model is None:
            raise RuntimeError('Call load() before detect()')
        if image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3:
            raise ValueError('Expected uint8 HWC BGR image')
        c = self.config
        if c.backend == 'yoloe':
            vocabulary = tuple(prompts if prompts is not None else c.prompts)
            if not vocabulary or any(not isinstance(p, str) or not p.strip() for p in vocabulary):
                raise ValueError('Text mode requires nonempty prompts')
            if vocabulary != self._cached_prompts:
                # Upstream YOLOE ships a TorchScript encoder; this warning has no
                # application-side migration until Ultralytics changes that asset.
                import warnings
                with warnings.catch_warnings():
                    warnings.filterwarnings('ignore', message=r'`torch.jit.load` is deprecated.*', category=FutureWarning)
                    self.model.set_classes(list(vocabulary))
                self._cached_prompts = vocabulary
        result = self.model.predict(image, conf=c.confidence, imgsz=c.image_size,
                                    device=c.device, quantize=16 if c.precision == 'fp16' else 32,
                                    rect=False, verbose=False)[0]
        return [Detection(tuple(map(float, b)), result.names[int(k)], float(s), int(k))
                for b, s, k in zip(result.boxes.xyxy.cpu().tolist(),
                                   result.boxes.conf.cpu().tolist(), result.boxes.cls.cpu().tolist())]

    def close(self):
        self.model = None
        if self.config.device.startswith('cuda:'):
            import torch
            torch.cuda.empty_cache()

class YoloE(Yolo):
    capabilities = frozenset({'text_prompts'})

def create_detector(config):
    return (YoloE if config.backend == 'yoloe' else Yolo)(config)

def annotate(image, detections):
    import cv2
    output = image.copy()
    for d in detections:
        x1, y1, x2, y2 = map(round, d.bbox_xyxy)
        cv2.rectangle(output, (x1, y1), (x2, y2), (70, 220, 90), 2)
        cv2.drawMarker(output, ((x1+x2)//2, (y1+y2)//2), (70, 220, 90), markerSize=10)
        cv2.putText(output, f'{d.label} {d.score:.0%}', (x1, max(16, y1-5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (70, 220, 90), 2)
    return output
