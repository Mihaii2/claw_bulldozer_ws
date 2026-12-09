// Teach card: record a manual motion, list saved recordings, fill the replay selector.
(() => {
  const get = id => document.getElementById(id);
  let recording = false;
  let known = '';

  async function call(method, path, body) {
    const response = await fetch(path, {method, headers: {'Content-Type': 'application/json'}, body: body ? JSON.stringify(body) : undefined});
    const data = await response.json();
    if (!response.ok) throw new Error(data.detail || 'Request failed');
    return data;
  }

  function show(message, cls) {
    const out = get('record-status');
    out.textContent = message;
    out.className = cls || '';
  }

  function renderList(items) {
    const key = JSON.stringify(items);
    if (key === known) return;
    known = key;
    const select = get('replay-name');
    const previous = select.value;
    select.replaceChildren();
    if (!items.length) select.append(new Option('(no recordings)', ''));
    for (const item of items) select.append(new Option(`${item.name} · ${item.steps ?? '?'} steps · ${item.duration_s ?? '?'} s`, item.name));
    if (items.some(i => i.name === previous)) select.value = previous;

    const list = get('record-list');
    list.replaceChildren();
    if (!items.length) list.textContent = 'None yet.';
    for (const item of items) {
      const row = document.createElement('div');
      row.className = 'record-item';
      const title = document.createElement('b');
      title.textContent = item.error ? `${item.name} (${item.error})` : `${item.name} · ${item.duration_s} s · ToF limit ${item.limit_mm || 'off'}`;
      const del = document.createElement('button');
      del.type = 'button';
      del.textContent = 'Delete';
      del.onclick = async () => {
        if (!confirm(`Delete recording "${item.name}"?`)) return;
        try { renderList((await call('DELETE', `/api/recordings/${encodeURIComponent(item.name)}`)).recordings); }
        catch (error) { show(error.message); }
      };
      row.append(title, ' ', del);
      if (item.step_text) {
        const steps = document.createElement('ol');
        for (const text of item.step_text) { const li = document.createElement('li'); li.textContent = text; steps.append(li); }
        row.append(steps);
      }
      list.append(row);
    }
  }

  function render(state) {
    recording = state.recording;
    get('record-start').disabled = recording;
    get('record-stop').disabled = !recording;
    get('record-cancel').disabled = !recording;
    get('record-name').disabled = recording;
    if (recording) {
      const warn = state.too_long ? ' · over 5 min, stop soon' : '';
      show(`● Recording "${state.name}" · ${state.elapsed_s} s · ${state.samples ?? 0} joint samples · ${state.drive_commands ?? 0} drive commands${warn}`, 'recording');
    }
    if (state.recordings) renderList(state.recordings);
  }

  get('record-start').onclick = async () => {
    try { render(await call('POST', '/api/recordings/start', {name: get('record-name').value.trim()})); }
    catch (error) { show(error.message); }
  };
  get('record-stop').onclick = async () => {
    try {
      const result = await call('POST', '/api/recordings/stop');
      known = '';
      render(result);
      show(`Saved "${result.saved.name}": ${result.saved.steps} steps, ${result.saved.duration_s} s. Pick it under Skills → Replay.`);
      get('replay-name').value = result.saved.name;
    } catch (error) { show(error.message); }
  };
  get('record-cancel').onclick = async () => {
    try { render(await call('POST', '/api/recordings/cancel')); show('Recording discarded'); }
    catch (error) { show(error.message); }
  };

  async function poll() {
    try { render(await call('GET', '/api/recordings')); } catch (_) { /* offline banner covers this */ }
    setTimeout(poll, recording ? 300 : 2000);
  }
  poll();
})();
