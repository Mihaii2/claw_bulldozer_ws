(() => {
    const distEl = document.getElementById('tof-dist');
    const blockedEl = document.getElementById('tof-blocked');
    const inputEl = document.getElementById('tof-limit-input');
    const applyBtn = document.getElementById('tof-limit-apply');
    const offBtn = document.getElementById('tof-limit-off');
    const statusEl = document.getElementById('tof-limit-status');
    const presets = document.querySelectorAll('.tof-preset');

    function render(data) {
        if (data.distance_mm == null) {
            distEl.textContent = '-- mm';
        } else if (data.distance_mm >= 4000) {
            distEl.textContent = '> 4000 mm';
        } else {
            distEl.textContent = `${data.distance_mm} mm`;
        }
        blockedEl.hidden = !data.blocked;
        statusEl.textContent = data.limit_mm > 0
            ? `Limit: ${data.limit_mm} mm (creep < ${data.limit_mm + 100} mm)`
            : 'Limit: OFF';
    }

    async function setLimit(mm) {
        const val = Math.max(0, Math.min(2000, parseInt(mm, 10) || 0));
        inputEl.value = val;
        try {
            const res = await fetch('/api/tof/limit', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ limit_mm: val }),
            });
            if (res.ok) render(await res.json());
        } catch (err) {
            console.error('Failed to set ToF limit:', err);
        }
    }

    async function poll() {
        try {
            const res = await fetch('/api/tof', { cache: 'no-store' });
            if (res.ok) render(await res.json());
        } catch (_) {
            // ignore transient network glitches
        }
    }

    applyBtn.addEventListener('click', () => setLimit(inputEl.value));
    offBtn.addEventListener('click', () => setLimit(0));
    inputEl.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') setLimit(inputEl.value);
    });
    presets.forEach((btn) => {
        btn.addEventListener('click', () => setLimit(btn.dataset.mm));
    });

    poll();
    setInterval(poll, 300);
})();