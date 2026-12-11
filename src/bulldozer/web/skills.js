// Approach skill card + phone-feed overlay (lines, center band, locked target box).
(() => {
  const get = id => document.getElementById(id);
  const canvas = get('phone-overlay');
  const image = document.querySelector('#phone-card .feed-img');
  let running = false;
  let lastStatus = null;
  let pending = null;

  async function post(path, body) {
    const response = await fetch(path, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body || {})});
    const data = await response.json();
    if (!response.ok) throw new Error(data.detail || 'Request failed');
    return data;
  }

  // Optional detector confidence for search/approach; blank = approach.json default.
  function withConfidence(params) {
    const raw = get('skill-confidence').value.trim();
    if (raw === '') return params;
    const value = Number(raw);
    if (!Number.isFinite(value) || value < 0.05 || value > 0.95) throw new Error('Detection confidence must be 0.05 to 0.95');
    return {...params, confidence: Math.round(value * 100) / 100};
  }
  let confidencePrefilled = false;

  async function start() {
    const target = get('approach-target').value.trim();
    if (!target) { get('approach-status').textContent = 'Enter the target object first.'; return; }
    try { render(await post('/api/skills/approach/start', {params: withConfidence({target}), mode: get('approach-mode').value})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  async function startSearch() {
    const target = get('search-target').value.trim() || get('approach-target').value.trim();
    if (!target) { get('approach-status').textContent = 'Enter what to search for.'; return; }
    try { render(await post('/api/skills/search/start', {params: withConfidence({target}), mode: get('approach-mode').value})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  async function startSkill(name, params) {
    try { render(await post(`/api/skills/${name}/start`, {params, mode: get('approach-mode').value})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  async function startPickup() {
    try { render(await post('/api/skills/pickup/start', {params: {}, mode: get('approach-mode').value})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  async function startReplay() {
    const recording = get('replay-name').value;
    if (!recording) { get('approach-status').textContent = 'Record a motion first (Teach card).'; return; }
    try { render(await post('/api/skills/replay/start', {params: {recording}, mode: get('approach-mode').value})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  async function stop() {
    try { render(await post('/api/skills/stop')); } catch (_) { /* polling will show state */ }
  }

  async function pause() {
    try { render(await post('/api/skills/pause')); } catch (_) { /* polling will show state */ }
  }

  async function approve() {
    if (!pending || pending.action == null) return;
    try { render(await post('/api/skills/approve', {seq: pending.seq, action: pending.action})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  async function setMode() {
    if (!running) return;
    try { render(await post('/api/skills/mode', {mode: get('approach-mode').value})); }
    catch (error) { get('approach-status').textContent = error.message; }
  }

  function render(status) {
    lastStatus = status;
    running = status.state === 'running';
    get('approach-start').disabled = running;
    get('replay-start').disabled = running;
    const health = window.cockpitHealth || {};
    if (!confidencePrefilled && health.default_confidence != null) {
      get('skill-confidence').value = health.default_confidence;
      get('skill-confidence-hint').textContent = `used by search and approach (default ${health.default_confidence} from approach.json)`;
      confidencePrefilled = true;
    }
    get('skill-confidence').disabled = running;
    get('search-start').disabled = running || Boolean(health.search_config_error);
    get('clear-view-start').disabled = running;
    get('drive-start').disabled = running;
    get('search-info').textContent = health.search_config_error
      ? `config/search.json: ${health.search_config_error}`
      : 'Spins in steps until the object is seen. Settings: config/search.json.';
    const pickupButton = get('pickup-skill-start');
    pickupButton.disabled = running || !health.pickup_recording || Boolean(health.pickup_error);
    pickupButton.textContent = health.pickup_recording ? `Start pickup (${health.pickup_recording})` : 'Start pickup';
    get('pickup-skill-info').textContent = health.pickup_error
      ? `config/pickup.json: ${health.pickup_error}`
      : 'Replays the taught motion in config/pickup.json. Run after approach.';
    get('approach-pause').disabled = !running;
    if (running && status.mode && document.activeElement !== get('approach-mode')) get('approach-mode').value = status.mode;
    pending = running ? status.pending : null;
    const stepBox = get('approach-step');
    stepBox.hidden = !pending;
    if (pending) {
      const approvable = pending.action != null;
      get('approach-step-text').textContent = approvable ? `Next: ${pending.text}` : pending.text;
      get('approach-approve').hidden = !approvable;
      stepBox.classList.toggle('waiting-only', !approvable);
    }
    const p = status.progress || {};
    const lines = [];
    if (running && status.skill !== 'approach') {
      lines.push(`${status.skill} · ${p.message || ''}`);
      if (p.steps) lines.push(`${p.recording}: step ${Math.min(p.step, p.steps)} of ${p.steps}`);
      if (p.spins) lines.push(`spin ${p.spins_done} of ${p.spins} · seen in ${p.hits}/${p.frames_seen} frames at this stop`);
    } else if (running) {
      lines.push(`${p.state || 'starting'} · ${p.message || ''}`);
      const tof = p.tof_mm == null ? '--' : (p.tof_mm >= 4000 ? 'no return' : `${p.tof_mm} mm`);
      const error = p.center_error == null ? '--' : p.center_error.toFixed(2);
      lines.push(`ToF ${tof}${p.tof_locked ? ' (locked)' : ''} · floor ${p.tof_floor_mm ?? '--'} mm (${p.floor_source || '--'}) · heading error ${error} · ${p.elapsed_s ?? 0} s`);
    } else if (status.result) {
      const r = status.result;
      lines.push(`${status.skill || 'skill'} ${r.status}: ${r.reason}${r.message ? ' · ' + r.message : ''}`);
      const d = r.data || {};
      if (r.status === 'succeeded' && status.skill === 'search') {
        lines.push(`${d.spins_done} spin(s) · ${d.label} ${Math.round((d.score || 0) * 100)}% at x ${d.center_x}`);
      }
      if (r.status === 'succeeded' && status.skill === 'approach') {
        lines.push(`final ToF ${d.final_tof_mm ?? '--'} mm · coast ${d.coast_mm ?? '--'} mm · box bottom ${d.box_bottom ?? '--'} · ${d.elapsed_s} s`);
      }
    } else {
      lines.push('Idle');
    }
    const output = get('approach-status');
    output.replaceChildren();
    lines.forEach((text, index) => { if (index) output.append(document.createElement('br')); output.append(text); });
    draw();
  }

  function draw() {
    const wrapper = canvas.parentElement;
    const width = wrapper.clientWidth, height = wrapper.clientHeight;
    if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height; }
    const ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, width, height);
    // While running: the values the skill started with. Idle: live values from approach.json.
    const p = running && lastStatus ? (lastStatus.progress || {}) : {};
    const o = p.overlay || (window.cockpitHealth && window.cockpitHealth.approach_overlay);
    if (!o || o.camera !== 'phone') return;
    // The feed uses object-fit: contain; map normalized coordinates into the drawn image area.
    // Without a frame yet, use the whole panel so the lines are still visible.
    const hasImage = image.complete && image.naturalWidth > 0;
    const scale = hasImage ? Math.min(width / image.naturalWidth, height / image.naturalHeight) : 1;
    const w = hasImage ? image.naturalWidth * scale : width, h = hasImage ? image.naturalHeight * scale : height;
    const ox = (width - w) / 2, oy = (height - h) / 2;
    const X = v => ox + v * w, Y = v => oy + v * h;
    if (!hasImage) { ctx.fillStyle = '#94a3b8'; ctx.font = '12px sans-serif'; ctx.fillText('no phone image: lines drawn over the whole panel', 8, height - 8); }
    const vline = (x, color, dash) => { ctx.strokeStyle = color; ctx.setLineDash(dash); ctx.beginPath(); ctx.moveTo(X(x), oy); ctx.lineTo(X(x), oy + h); ctx.stroke(); };
    const hline = (y, color, label) => {
      ctx.strokeStyle = color; ctx.setLineDash([8, 6]); ctx.beginPath(); ctx.moveTo(ox, Y(y)); ctx.lineTo(ox + w, Y(y)); ctx.stroke();
      ctx.fillStyle = color; ctx.fillText(label, ox + 4, Y(y) - 4);
    };
    ctx.lineWidth = 1.5; ctx.font = '12px sans-serif';
    vline(o.center_x, '#e2e8f0', []);
    vline(o.center_x - o.aligned, '#22c55e', [4, 4]); vline(o.center_x + o.aligned, '#22c55e', [4, 4]);
    vline(o.center_x - o.start_correcting, '#f59e0b', [4, 4]); vline(o.center_x + o.start_correcting, '#f59e0b', [4, 4]);
    if (o.stop_far != null && o.stop_far !== o.start_correcting) {
      vline(o.center_x - o.stop_far, '#a855f7', [2, 6]); vline(o.center_x + o.stop_far, '#a855f7', [2, 6]);
    }
    hline(o.slow_down_line, '#f59e0b', `slow_down_line ${o.slow_down_line}`);
    hline(o.arrived_line, '#ef4444', `arrived_line ${o.arrived_line}`);
    if (running && p.box) {
      const [x1, y1, x2, y2] = p.box;
      ctx.setLineDash(p.visible ? [] : [3, 3]); ctx.lineWidth = 3; ctx.strokeStyle = '#22d3ee';
      ctx.strokeRect(X(x1), Y(y1), X(x2) - X(x1), Y(y2) - Y(y1));
    }
  }

  get('approach-start').onclick = start;
  get('replay-start').onclick = startReplay;
  get('pickup-skill-start').onclick = startPickup;
  get('search-start').onclick = startSearch;
  get('clear-view-start').onclick = () => startSkill('clear_view', {});
  get('drive-start').onclick = () => startSkill('drive', {
    direction: get('drive-direction').value, speed: get('drive-speed').value,
    duration_ms: parseInt(get('drive-ms').value, 10) || 0});
  get('search-target').addEventListener('keydown', event => { if (event.key === 'Enter') startSearch(); });
  get('approach-stop').onclick = stop;
  get('approach-pause').onclick = pause;
  get('approach-approve').onclick = approve;
  get('approach-mode').addEventListener('change', setMode);
  get('approach-target').addEventListener('keydown', event => { if (event.key === 'Enter') start(); });
  document.addEventListener('keydown', event => {
    if (!running || event.repeat || event.target.closest('input,textarea,select,[contenteditable="true"]')) return;
    if (event.code === 'Escape') { event.preventDefault(); stop(); return; }
    if (event.code === 'Space') {
      event.preventDefault();
      if (document.activeElement && document.activeElement.tagName === 'BUTTON') document.activeElement.blur();  // no extra click
      if (pending && pending.action != null) approve(); else pause();
    }
  });
  window.addEventListener('resize', draw);

  // Lease: the server stops the skill if these stop arriving (tab closed, network lost).
  setInterval(() => { if (running) fetch('/api/skills/heartbeat', {method: 'POST'}).catch(() => {}); }, 250);

  async function poll() {
    try {
      const response = await fetch('/api/skills/status', {cache: 'no-store'});
      if (response.ok) render(await response.json());
    } catch (_) { get('approach-status').textContent = 'Server unavailable'; }
    setTimeout(poll, running ? 150 : 500);
  }
  poll();
})();
