// Status pills, robot telemetry, phone tilt and ToF limit controls (one /api/health poll).
(() => {
  const get = id => document.getElementById(id);
  let joints = null;
  let defaultTilt = null;
  let online = false;

  function pill(id, state, title) {
    const el = get(id);
    el.className = 'pill ' + state;
    el.title = title || '';
  }

  function blank() {
    for (const id of ['tof-dist', 'tilt-value', 'joints-value', 'last-drive', 'tof-limit-status']) get(id).textContent = '--';
    get('phone-tilt-badge').textContent = 'tilt --';
    get('tof-blocked').hidden = true;
  }

  function render(h) {
    window.cockpitHealth = h;  // skills.js draws the approach lines from this when idle
    const tof = h.tof || {};
    const tofOk = !tof.stale && tof.distance_mm != null;
    get('tof-dist').textContent = !tofOk ? 'no data' : (tof.distance_mm >= 4000 ? 'no return' : `${tof.distance_mm} mm`);
    get('tof-blocked').hidden = !tof.blocked;
    get('tof-limit-status').textContent = tof.limit_mm > 0 ? `${tof.limit_mm} mm (creep below ${tof.limit_mm + 100})` : 'off';

    const fresh = h.joints && h.joints_age_s != null && h.joints_age_s < 1.5;
    joints = fresh ? h.joints : null;
    const tiltButtons = document.querySelectorAll('.tilt-step, #tilt-go');
    tiltButtons.forEach(b => { b.disabled = !joints; b.title = joints ? '' : 'Needs firmware that reports /bulldozer/joint_state'; });
    if (joints) {
      const moving = joints.cam_target != null && Math.abs(joints.cam_target - joints.cam) > 0.5;
      get('tilt-value').textContent = `${joints.cam.toFixed(1)}°` + (moving ? ` → ${joints.cam_target.toFixed(1)}°` : '');
      get('phone-tilt-badge').textContent = `tilt ${joints.cam.toFixed(0)}°`;
      get('joints-value').textContent = `${joints.arm.toFixed(0)}% · ${joints.cup.toFixed(0)}° · ${joints.claw.toFixed(0)}°`;
    } else {
      get('tilt-value').textContent = h.joints ? 'stale' : 'not reported';
      get('phone-tilt-badge').textContent = 'tilt --';
      get('joints-value').textContent = '--';
    }
    get('last-drive').textContent = h.last_drive || '--';
    defaultTilt = h.phone_default_deg;
    const configError = get('approach-config-error');
    configError.hidden = !h.approach_config_error;
    configError.textContent = h.approach_config_error ? `approach.json: ${h.approach_config_error}` : '';
    const defaultButton = get('tilt-default');
    defaultButton.textContent = defaultTilt == null ? 'Default --' : `Default ${defaultTilt}°`;
    defaultButton.disabled = !joints || defaultTilt == null || h.skill === 'running';

    pill('pill-server', 'ok');
    pill('pill-robot', h.robot_connected ? 'ok' : 'bad', h.robot_connected ? '' : 'No firmware subscriber on drive/arm topics');
    pill('pill-tof', tofOk ? 'ok' : 'bad');
    pill('pill-joints', fresh ? 'ok' : (h.joints ? 'bad' : 'warn'), h.joints ? '' : 'Firmware does not publish joint_state yet (flash new firmware)');
    const cam = age => age != null && age < 2 ? 'ok' : 'bad';
    pill('pill-phone', cam(h.cameras?.phone));
    pill('pill-claw', cam(h.cameras?.claw));
  }

  async function poll() {
    try {
      const response = await fetch('/api/health', {cache: 'no-store'});
      if (!response.ok) throw new Error('bad status');
      render(await response.json());
      online = true;
    } catch (_) {
      online = false;
      joints = null;
      blank();
      for (const id of ['pill-server', 'pill-robot', 'pill-tof', 'pill-joints', 'pill-phone', 'pill-claw']) pill(id, id === 'pill-server' ? 'bad' : '');
    }
    get('offline-banner').hidden = online;
    setTimeout(poll, 400);
  }

  // Phone tilt: absolute CAM:<deg> through the manual channel (cancels any running skill).
  function tiltTo(deg) {
    const value = Math.max(0, Math.min(180, Math.round(deg)));
    fetch('/cmd/arm/' + encodeURIComponent(`CAM:${value}`)).catch(() => {});
  }
  document.querySelectorAll('.tilt-step').forEach(button => button.addEventListener('click', () => {
    if (!joints) return;
    const base = joints.cam_target ?? joints.cam;
    tiltTo(base + Number(button.dataset.step));
  }));
  get('tilt-go').addEventListener('click', () => {
    const value = Number(get('tilt-input').value);
    if (get('tilt-input').value !== '' && Number.isFinite(value)) tiltTo(value);
  });
  // Default tilt: the phone_tilt skill (waits until the phone is there, reports clamps).
  // Clicking the button is the approval, so it runs in auto mode.
  get('tilt-default').addEventListener('click', async () => {
    if (defaultTilt == null) return;
    try {
      const response = await fetch('/api/skills/phone_tilt/start', {method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({params: {deg: defaultTilt}, mode: 'auto'})});
      if (!response.ok) get('approach-status').textContent = (await response.json()).detail || 'Could not start phone tilt';
    } catch (_) { /* offline banner shows it */ }
  });
  get('tilt-input').addEventListener('keydown', event => { if (event.key === 'Enter') get('tilt-go').click(); });

  // Forward hard-stop (firmware LIMIT).
  async function setLimit(mm) {
    const value = Math.max(0, Math.min(2000, parseInt(mm, 10) || 0));
    get('tof-limit-input').value = value;
    try {
      await fetch('/api/tof/limit', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({limit_mm: value})});
    } catch (_) { /* next poll shows the state */ }
  }
  get('tof-limit-apply').addEventListener('click', () => setLimit(get('tof-limit-input').value));
  get('tof-limit-off').addEventListener('click', () => setLimit(0));
  get('tof-limit-input').addEventListener('keydown', event => { if (event.key === 'Enter') setLimit(get('tof-limit-input').value); });
  document.querySelectorAll('.tof-preset').forEach(button => button.addEventListener('click', () => setLimit(button.dataset.mm)));

  poll();
})();
