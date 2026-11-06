const field = id => document.getElementById(id);
async function configure(enabled) {
  try {
    const textMode = field('detection-mode').value === 'text';
    const prompts = field('prompts').value.split(',').map(p => p.trim()).filter(Boolean);
    if (enabled && textMode && !prompts.length) throw new Error('Enter an object description first.');
    const response = await fetch('/api/vision', {method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify({enabled, camera: field('camera').value, config: {backend: textMode ? 'yoloe' : 'yolo', prompts: textMode ? prompts : [], model: textMode ? 'yoloe-26n-seg.pt' : field('model').value, device: field('device').value, confidence: Number(field('confidence').value)}})});
    if (!response.ok) throw new Error(JSON.stringify(await response.json()));
  } catch (error) { field('vision-status').textContent = error.message; }
}
field('start-detection').onclick = () => configure(true);
field('stop-detection').onclick = () => configure(false);
async function refresh() {
  try {
    const s = await (await fetch('/api/vision')).json();
    field('vision-status').textContent = s.error || (s.state + (s.latency_ms ? ` · ${s.latency_ms} ms · ${s.inference_fps} inference FPS · ${s.objects} objects` : ''));
  } catch (_) { field('vision-status').textContent = 'Server unavailable'; }
  setTimeout(refresh, 1000);
}
refresh();

field('refresh-benchmarks').onclick = async () => {
  const target = field('benchmark-results');
  try {
    const results = await (await fetch('/api/benchmarks')).json();
    target.replaceChildren();
    for (const result of results) {
      const line = document.createElement('p');
      line.textContent = `${result.model} · ${result.device} · ${result.mean_ms?.toFixed(1) ?? '—'} ms mean · ${result.succeeded}/${result.attempted} images · ${result.timestamp}`;
      target.append(line);
    }
    if (!results.length) target.textContent = 'No saved benchmarks yet. Run the benchmark CLI first.';
  } catch (_) { target.textContent = 'Could not load benchmark results.'; }
};

field('detection-mode').onchange = () => {
  const textMode = field('detection-mode').value === 'text';
  field('prompt-label').hidden = !textMode;
  field('model-label').hidden = textMode;
};
