// Pause only global keyboard interpretation while editing cockpit text.
// Heartbeat expires in the teleop process if the page disappears.
(() => {
  let previous = false;
  let sending = false;
  const editing = () => document.hasFocus() && Boolean(document.activeElement?.closest('input,textarea,select,[contenteditable="true"]'));
  async function update() {
    const focused = editing();
    if (sending || (!focused && !previous)) return;
    sending = true;
    try {
      await fetch('/api/manual/text-focus', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({focused})});
      previous = focused;
    } catch (_) { /* The keyboard focus lease expires locally. */ }
    finally { sending = false; }
  }
  document.addEventListener('focusin', update);
  document.addEventListener('focusout', () => setTimeout(update, 0));
  window.addEventListener('blur', update);
  setInterval(update, 400);
})();
