# Vision

Capture, inference and drawing run in separate Python modules inside the cockpit
server process. Frames are shared in memory; inference consumes the latest frame.
Only one model runs at a time. Detection boxes refer to original, rotated camera
image pixels. The detector and CLI do not import ROS.

## Setup and cockpit

From the workspace root:

```bash
python3 -m venv --system-site-packages .venv-vision
.venv-vision/bin/pip install -r src/bulldozer/requirements-vision.txt
source /opt/ros/jazzy/setup.bash
.venv-vision/bin/python src/bulldozer/web/web_server.py
```

Open http://localhost:5000. Choose camera, model, CPU/GPU and confidence, then
Apply / Start. First use downloads the selected checkpoint. GPU requests never
silently fall back to CPU. Stop unloads the model after current inference finishes.
run.sh automatically uses .venv-vision when present. Use either run.sh or this server command, not both.
PHONE_STREAM_URL and ESP_CAM_URL environment variables override camera URLs.

## Offline inference and benchmarks

```bash
export PYTHONPATH="$PWD/src/bulldozer"
.venv-vision/bin/python -m bulldozer.vision detect photos/v6_clearance_cutouts.jpg --device cuda:0
.venv-vision/bin/python -m bulldozer.vision benchmark photos --device cuda:0 --warmup 5
.venv-vision/bin/python -m bulldozer.vision compare benchmark_results/*/summary.json --output comparison.csv
python3 -m pytest src/bulldozer/test/test_vision.py -q
```

Explicit image paths select a subset. Benchmark outputs include configuration,
image hashes, JSON summary and per-image CSV. Each call processes one image;
CUDA timing is synchronized and excludes decoding, loading and warmup. Effective
FPS is reciprocal mean detection latency, not camera/display FPS. Torch peak
allocated memory excludes other processes and non-Torch VRAM. Fixed square input
preprocessing is used. Keep the image set, resolution, precision and confidence
identical across runs. Do not run live detection during a benchmark. Pin the
installed environment with `pip freeze` when collecting thesis measurements.

## Extensions and limitations

General detection uses YOLO26n or YOLO11n. Text mode uses YOLOE-26n with cached text embeddings. Choose Text prompts in the cockpit, enter comma-separated targets, and click Apply / Start. Descriptions such as blue water bottle are accepted, but attribute matching is imperfect. Text mode downloads yoloe-26n-seg.pt and mobileclip2_b.ts on first use and requires the Ultralytics CLIP tokenizer. These are now cached in this workspace environment. Add a backend implementing load/detect/close and wire
it into Config/create_detector; optional synchronization belongs to the adapter.
WeDetect, YOLO-World and OV-DEIM are deferred. No accuracy scores are
computed: COCO evaluation needs annotations and an explicit vocabulary/category
mapping. Live confidence is not accuracy. Boxes and centers are 2D, not depth or
grasp poses. Capture-set recording is deferred. Saved benchmark summaries can be refreshed in the cockpit. Raw video resumes when annotated results become stale. Camera
capture timestamps are local receipt timestamps, not sensor exposure timestamps.

Official model/API reference: https://docs.ultralytics.com/models/yolo26/

Validated locally with Ultralytics 8.4.203, PyTorch 2.15.0+cu132, NumPy 1.26.4, and OpenCV 4.11.0. YOLO26n completed a CUDA single-image smoke test. Nine unit tests pass. Live camera streams have not been validated.
