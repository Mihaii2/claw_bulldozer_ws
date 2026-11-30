(() => {
  const get = id => document.getElementById(id);
  let proposalId = null;
  let busy = false;
  let activeState = 'idle';
  let activeMode = 'supervised';
  async function command(operation) {
    if (busy && operation !== 'stop' && operation !== 'pause') return;
    busy = true;
    get('pickup-approve').disabled = true;
    try {
      const response = await fetch(`/api/pickup/${operation}`, {
        method: 'POST', headers: {'Content-Type':'application/json'},
        body: JSON.stringify({goal:get('pickup-goal').value, model:get('pickup-model').value, backend:get('pickup-backend').value, mode:get('pickup-mode').value,
          feedback:operation === 'feedback' ? get('pickup-feedback').value : '', id:proposalId})
      });
      const state = await response.json();
      if (!response.ok) throw new Error(state.detail || 'Request failed');
      render(state);
      if (operation === 'feedback') {
        get('pickup-feedback-status').textContent = 'Feedback sent. Planning a new action using your correction.';
        get('pickup-feedback').value = '';
      }
    } catch (error) { get('pickup-status').textContent = error.message; }
    finally { busy = false; }
  }
  function render(state) {
    activeState = state.state;
    activeMode = state.mode || 'supervised';
    proposalId = state.proposal?.id || null;
    get('pickup-status').textContent = `${state.mode || 'supervised'} · ${state.state} · ${state.robot_connected ? 'robot connected' : 'robot not connected'}${get('pickup-backend').value === 'codex' ? (state.codex_configured ? ' · ChatGPT login' : ' · run codex login, then restart server') : (state.api_configured ? ' · API billing' : ' · API key missing')}${state.latency_ms ? ` · ${state.latency_ms} ms planner` : ''}${state.error ? ' · '+state.error : ''}`;
    get('pickup-approve').disabled = !proposalId || state.state !== 'awaiting_approval';
    const descriptions = {
      needs_operator:'Planner has a question. Reply below and click Send feedback & replan.',
      manual_override:'Manual controls cancelled AI. Release movement keys, then Start planning or send feedback to continue.',
      planning:'Choosing the next action from a fresh image…',
      awaiting_approval:'Review the proposal, then Approve once to execute it.',
      paused:'AI paused. Start planning to begin again, or send a correction to continue.',
      action_limit:'Automatic action limit reached. Review progress before starting another run.'
    };
    if (descriptions[state.state]) get('pickup-status').append(document.createElement('br'), descriptions[state.state]);
    if (!state.robot_connected) get('pickup-status').append(document.createElement('br'), 'Robot command connection is missing. Check ESP32 power/Wi-Fi and micro-ROS before approving movement.');

    const panel = get('pickup-proposal');
    panel.replaceChildren();
    const displayedProposal = state.proposal || state.last_proposal;
    if (displayedProposal) {
      const p = displayedProposal;
      if (!state.proposal) {
        const previous = document.createElement('small');
        previous.textContent = 'Previous suggestion — not queued for execution';
        panel.append(previous);
      }
      for (const text of [`Approach: ${p.strategy}`, `Next: ${p.action} ${p.direction} ${p.secondary}`, `Parameters: ${p.duration_ms} ms, duty ${p.duty}, ${p.steps} step(s)`, `Reason: ${p.reason}`, `Expected: ${p.expected}`]) {
        const line = document.createElement('p'); line.textContent = text; panel.append(line);
      }
    }
    const requestInProgress = ['planning','executing'].includes(state.state);
    get('pickup-feedback-send').disabled = requestInProgress;
    get('pickup-replan').disabled = requestInProgress;
    get('pickup-feedback-send').title = requestInProgress ? 'Wait for this decision/action to finish, or press Pause first.' : 'Send your correction with a fresh camera image';
    const feedback = state.operator_feedback || [];
    if (feedback.length) get('pickup-feedback-status').textContent = 'Last sent correction: '+feedback[feedback.length-1];
    const image = get('pickup-observation');
    image.hidden = !proposalId;
    if (proposalId && image.dataset.proposal !== proposalId) {
      image.src = `/api/pickup/observation/${proposalId}`;
      image.dataset.proposal = proposalId;
    }
    const history = get('pickup-history');
    history.replaceChildren();
    for (const action of (state.history || []).slice(-8)) {
      const line = document.createElement('p');
      line.textContent = `${action.action} ${action.direction} ${action.secondary} — ${action.reason} (command sent; outcome unverified)`;
      history.append(line);
    }
  }
  get('pickup-feedback-send').onclick = () => command('feedback');
  for (const action of ['start','pause','stop','approve','replan']) {
    get(`pickup-${action}`).onclick = () => command(action);
  }
  for (const id of ['pickup-goal','pickup-model','pickup-backend','pickup-mode']) {
    get(id).addEventListener(id === 'pickup-goal' ? 'input' : 'change', () => {
      if (!['idle','stopped','paused'].includes(activeState)) {
        proposalId = null; command('pause');
      }
    });
  }
  get('pickup-mode').addEventListener('change', () => {
    get('pickup-start').textContent = get('pickup-mode').value === 'automatic' ? 'Start automatic run' : 'Start planning';
  });
  document.addEventListener('keydown', event => {
    if (event.repeat || event.target.closest('input,textarea,select,[contenteditable="true"]')) return;
    if (event.code === 'Space' && (activeMode === 'automatic' || get('pickup-mode').value === 'automatic')) {
      event.preventDefault(); command('pause'); return;
    }
    if (event.code === 'Escape') { event.preventDefault(); command('stop'); return; }
    if (event.target.closest('button')) return;
    if (event.code === 'Space' && !get('pickup-approve').disabled) {
      event.preventDefault(); command('approve');
    } else if (event.code === 'Escape') { event.preventDefault(); command('stop'); }
  });
  async function poll() {
    try {
      const response = await fetch('/api/pickup');
      if (!response.ok) throw new Error('Unavailable');
      if (!busy) render(await response.json());
    } catch (_) { get('pickup-status').textContent = 'Pickup server unavailable'; get('pickup-approve').disabled = true; }
    setTimeout(poll, 700);
  }
  poll();
})();
