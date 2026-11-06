import argparse
import csv
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import importlib.metadata
import json
from pathlib import Path
import time
import cv2
import numpy as np
from .detector import Config, create_detector, annotate


def statistics(values):
    return dict(mean_ms=float(np.mean(values)), median_ms=float(np.median(values)),
                p95_ms=float(np.percentile(values, 95)), effective_fps=1000/float(np.mean(values))) if values else {}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=['detect', 'benchmark', 'compare'])
    parser.add_argument('inputs', nargs='+')
    parser.add_argument('--model', default='yolo26n.pt')
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--precision', default='fp32')
    parser.add_argument('--image-size', type=int, default=640)
    parser.add_argument('--confidence', type=float, default=.25)
    parser.add_argument('--warmup', type=int, default=3)
    parser.add_argument('--output')
    args = parser.parse_args()
    if args.command == 'compare':
        rows = [json.loads(Path(p).read_text()) for p in args.inputs]
        keys = sorted(set().union(*(r.keys() for r in rows)))
        with open(args.output or 'comparison.csv', 'w') as f:
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader(); writer.writerows(rows)
        return
    if args.warmup < 0:
        parser.error('warmup must be nonnegative')
    config = Config(model=args.model, device=args.device, precision=args.precision,
                    image_size=args.image_size, confidence=args.confidence)
    files = []
    for item in args.inputs:
        path = Path(item)
        files.extend(sorted(p for p in path.iterdir() if p.suffix.lower() in {'.jpg','.jpeg','.png','.bmp'}) if path.is_dir() else [path])
    if not files:
        parser.error('No images found')
    output = Path(args.output or 'benchmark_results/'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    output.mkdir(parents=True, exist_ok=False)
    (output/'config.json').write_text(json.dumps({'detector': asdict(config), 'warmup': args.warmup,
        'batch_size': 1, 'images': [str(p.resolve()) for p in files]}, indent=2))
    detector = create_detector(config)
    rows, warmed = [], False
    start = time.perf_counter()
    try:
        detector.load()
        detector.synchronize()
        load_time = time.perf_counter()-start
        for path in files:
            row = {'image': str(path), 'error': '', 'latency_ms': None}
            try:
                row['sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
                image = cv2.imread(str(path))
                if image is None:
                    raise ValueError('Cannot decode image')
                row.update(width=image.shape[1], height=image.shape[0])
                if not warmed:
                    for _ in range(args.warmup):
                        detector.detect(image)
                    warmed = True
                    if config.device.startswith('cuda:'):
                        import torch
                        torch.cuda.reset_peak_memory_stats(config.device)
                detector.synchronize()
                start = time.perf_counter()
                detections = detector.detect(image)
                detector.synchronize()
                row['latency_ms'] = (time.perf_counter()-start)*1000
                row['objects'] = len(detections)
                if args.command == 'detect':
                    cv2.imwrite(str(output/(path.stem+'_detected.jpg')), annotate(image, detections))
                    (output/(path.stem+'_detections.json')).write_text(json.dumps([asdict(d) for d in detections]))
            except Exception as exc:
                row['error'] = str(exc)
            rows.append(row)
        summary = {'model': config.model, 'backend': config.backend, 'device': config.device,
                   'precision': config.precision, 'input_shape': [1,3,config.image_size,config.image_size],
                   'load_seconds': load_time, 'warmup': args.warmup, 'batch_size': 1,
                   'timestamp': datetime.now(timezone.utc).isoformat(), 'attempted': len(rows),
                   'checkpoint_sha256': hashlib.sha256(Path(config.model).read_bytes()).hexdigest() if Path(config.model).is_file() else None,
                   'succeeded': sum(not r['error'] for r in rows),
                   'versions': {n: importlib.metadata.version(n) for n in ['ultralytics','torch','numpy']}}
        summary.update(statistics([r['latency_ms'] for r in rows if not r['error']]))
        if config.device.startswith('cuda:'):
            import torch
            summary['torch_peak_allocated_bytes'] = torch.cuda.max_memory_allocated(config.device)
            summary['gpu'] = torch.cuda.get_device_name(config.device)
        (output/'summary.json').write_text(json.dumps(summary, indent=2))
        with (output/'per_image.csv').open('w') as f:
            writer = csv.DictWriter(f, fieldnames=sorted(set().union(*(r.keys() for r in rows))))
            writer.writeheader(); writer.writerows(rows)
        print(output)
    finally:
        detector.close()

if __name__ == '__main__':
    main()
