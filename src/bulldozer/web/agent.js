// Agent card: access switches, operator questions, compact live log of agent tool calls.
(() => {
  const get = id => document.getElementById(id);
  let after = 0, sessionId = null, saving = false;

  async function call(method, path, body) {
    const response = await fetch(path, {method, headers: {'Content-Type': 'application/json'}, body: body ? JSON.stringify(body) : undefined});
    const data = await response.json();
    if (!response.ok) throw new Error(data.detail || 'Request failed');
    return data;
  }

  function summary(event) {
    if (event.kind === 'operator_answer') return `you answered: ${event.answer}`;
    if (event.kind === 'settings') return `access ${event.enabled ? 'on' : 'off'}${event.allow_auto ? ', Auto allowed' : ''}`;
    const input = event.input || {};
    let text = event.tool;
    if (event.tool === 'run_skill') text += ` ${input.name} ${JSON.stringify(input.params || {})}`;
    if (event.tool === 'look') text += ` ${input.camera || 'phone'}${input.prompt ? ` "${input.prompt}"` : ''}`;
    if (event.tool === 'ask_operator') text += `: ${input.question}`;
    if (event.error) return `${text} → refused/failed: ${event.error}`;
    const out = event.output || {};
    if (out.result) text += ` → ${out.result.status}: ${out.result.reason}`;
    else if (out.state) text += ` → ${out.state}`;
    else if (out.detections) text += ` → ${out.detections.length} detection(s)`;
    return text;
  }

  function addEvents(events) {
    const log = get('agent-log');
    for (const event of events) {
      const row = document.createElement('div');
      row.className = 'agent-event' + (event.error ? ' agent-error' : '');
      const time = event.time ? event.time.slice(11, 19) : '';
      const timing = event.kind === 'tool_call' ? ` · think ${event.think_s ?? '–'} s · took ${event.duration_s} s` : '';
      row.textContent = `${time} ${summary(event)}${timing}`;
      if (event.input && event.input.reason) {
        const reason = document.createElement('div');
        reason.className = 'agent-reason';
        reason.textContent = `reason: ${event.input.reason}`;
        row.append(reason);
      }
      log.prepend(row);
    }
    while (log.children.length > 40) log.lastChild.remove();
  }

  function render(panel) {
    if (!saving) {
      get('agent-enabled').checked = panel.enabled;
      get('agent-auto').checked = panel.allow_auto;
    }
    get('agent-auto').disabled = !panel.enabled;
    const session = panel.session;
    if ((session && session.id) !== sessionId) {
      sessionId = session && session.id;
      get('agent-log').replaceChildren();
    }
    get('agent-session').textContent = session ? `${session.agent} · session ${session.id}` : 'No agent session yet';
    get('agent-trace-link').href = '/static/trace.html' + (sessionId ? `?session=${encodeURIComponent(sessionId)}&follow=1` : '');
    addEvents(panel.events);
    if (panel.events.length) after = panel.events[panel.events.length - 1].seq;
    const q = panel.question;
    get('agent-question').hidden = !q;
    if (q && get('agent-question').dataset.id !== q.id) {
      get('agent-question').dataset.id = q.id;
      get('agent-question-text').textContent = `${q.agent} asks: ${q.text}`;
      get('agent-answer').value = '';
    }
  }

  async function save() {
    saving = true;
    try { await call('POST', '/api/agent/settings', {enabled: get('agent-enabled').checked, allow_auto: get('agent-auto').checked}); }
    catch (error) { get('agent-session').textContent = error.message; }
    finally { saving = false; }
  }
  get('agent-enabled').addEventListener('change', () => {
    if (!get('agent-enabled').checked) get('agent-auto').checked = false;
    save();
  });
  get('agent-auto').addEventListener('change', save);
  get('agent-answer-send').onclick = async () => {
    try { await call('POST', '/api/agent/answer', {id: get('agent-question').dataset.id, text: get('agent-answer').value}); get('agent-question').hidden = true; }
    catch (error) { get('agent-question-text').textContent = error.message; }
  };

  async function poll() {
    try { render(await call('GET', `/api/agent/panel?after=${after}`)); } catch (_) { /* offline banner */ }
    setTimeout(poll, 700);
  }
  poll();
})();
