import pytest
from bulldozer.vision.detector import Config, create_detector, Detection, annotate
from bulldozer.vision.__main__ import statistics
import numpy as np

@pytest.mark.parametrize('kwargs', [{'confidence':2}, {'backend':'unknown'}, {'precision':'int8'}, {'device':'cpu','precision':'fp16'}])
def test_invalid_config(kwargs):
    with pytest.raises(ValueError): Config(**kwargs)

def test_prompt_rejected_without_loading():
    with pytest.raises(ValueError, match='prompts'):
        create_detector(Config()).detect(np.zeros((10,10,3), np.uint8), ['bottle'])

def test_annotation_preserves_input():
    image = np.zeros((100,100,3), np.uint8)
    result = annotate(image, [Detection((20,20,80,80), 'box', .9)])
    assert not image.any()
    assert result[20,20].any()

def test_statistics():
    assert statistics([10,20,30])['median_ms'] == 20
    assert statistics([]) == {}

def test_benchmark_serialization_with_mock(tmp_path, monkeypatch):
    import sys
    import json
    import cv2
    from bulldozer.vision import __main__ as cli
    path = tmp_path/'image.png'
    cv2.imwrite(str(path), np.zeros((40,60,3), np.uint8))
    class Mock:
        calls = 0
        closed = False
        def load(self): pass
        def synchronize(self): pass
        def detect(self, image):
            self.calls += 1
            return []
        def close(self): self.closed = True
    detector = Mock()
    monkeypatch.setattr(cli, 'create_detector', lambda c: detector)
    monkeypatch.setattr(cli.importlib.metadata, 'version', lambda n: 'test')
    output = tmp_path/'result'
    monkeypatch.setattr(sys, 'argv', ['vision', 'benchmark', str(path), str(tmp_path/'missing.png'), '--output', str(output)])
    cli.main()
    summary = json.loads((output/'summary.json').read_text())
    assert summary['attempted'] == 2 and summary['succeeded'] == 1
    assert detector.calls == 4 and detector.closed
    assert 'Cannot decode' not in (output/'per_image.csv').read_text()  # missing file is recorded before decode
    assert (output/'config.json').exists()

def test_runtime_reconfiguration_clears_annotations():
    from bulldozer.vision.runtime import Runtime
    runtime = Runtime({'phone': ('http://localhost/unused', False)})
    runtime.outputs['phone'] = (1, 0, b'old')
    runtime.configure(Config(), 'phone')
    assert runtime.outputs == {}
    assert runtime.status['state'] == 'loading'
    runtime.configure(None, 'phone')
    assert runtime.status['state'] == 'off'
    with pytest.raises(ValueError): runtime.configure(None, 'missing')

def test_text_prompt_cache_and_precision():
    from types import SimpleNamespace
    from bulldozer.vision.detector import YoloE
    class Empty:
        def cpu(self): return self
        def tolist(self): return []
    class Model:
        classes = []
        def set_classes(self, names): self.classes.append(names)
        def predict(self, image, **kwargs):
            assert 'half' not in kwargs
            assert kwargs['quantize'] == 32
            return [SimpleNamespace(names={}, boxes=SimpleNamespace(xyxy=Empty(), conf=Empty(), cls=Empty()))]
    detector = create_detector(Config(backend='yoloe', model='yoloe-26n-seg.pt', prompts=('blue water bottle',)))
    assert isinstance(detector, YoloE)
    detector.model = Model()
    detector._cached_prompts = None
    image = np.zeros((40,40,3), np.uint8)
    detector.detect(image)
    detector.detect(image)
    detector.detect(image, ['cup'])
    assert detector.model.classes == [['blue water bottle'], ['cup']]


def test_text_mode_requires_prompts():
    with pytest.raises(ValueError, match='prompts'):
        Config(backend='yoloe')


def test_snapshot_drops_stale_detections():
    import time
    from bulldozer.vision.runtime import Runtime
    runtime = Runtime({'claw': ('unused', False)})
    image = np.zeros((100, 200, 3), np.uint8)
    runtime.frames['claw'] = (2, time.monotonic(), image, b'jpeg')
    runtime.observations['claw'] = ((1, time.monotonic() - 1, image, b'jpeg'), ['obsolete'])
    observation, jpeg, stamp = runtime.snapshot('claw')
    assert observation['sequence'] == 2 and observation['detections'] == []
    assert jpeg.startswith(b'\xff\xd8')
    runtime.frames['claw'] = (3, time.monotonic() - 5, image, b'jpeg')
    with pytest.raises(ValueError, match='fresh'):
        runtime.snapshot('claw')
