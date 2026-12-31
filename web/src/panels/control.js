import { getJson, postJson, startPolling, toast, toLogin } from '../api.js';
import { KEY_CMDS, actionText, keyActions } from '../keys.js';

const POLL_MS = 1000;

/* The functions of the buttons depend on the active screen, see paintKeys() */
/** @type {Record<string, {main: string}>} */
const LABELS = {
  rx: { main: 'Short' },
  scan: { main: 'Double' },
  spec: { main: 'Medium' },
  wifi: { main: 'Long' },
  rx2: { main: 'Short' },
  scan2: { main: 'Double' },
  spec2: { main: 'Medium' },
  wifi2: { main: 'Long' },
  rinex: { main: 'Update RS92 RINEX eph' },
  format: { main: 'Format SD card' },
  reboot: { main: 'Reboot' },
};

const GROUPS = [
  { title: 'Button 1', ids: ['rx', 'scan', 'spec', 'wifi'] },
  { title: 'Button 2', ids: ['rx2', 'scan2', 'spec2', 'wifi2'] },
  { title: 'Maintenance', ids: ['rinex', 'format', 'reboot'] },
];

export function mountControl(root, ctx) {
  const actions = new Set((ctx.meta && ctx.meta.actions) || Object.keys(LABELS));

  root.innerHTML = `
    <div class="card">
      <h1>Remote control</h1>
      <p class="muted">Same actions as the physical buttons on the device.</p>
      <div id="ctl-groups"></div>
      <p id="ctl-status" class="muted"></p>
    </div>
  `;

  const host = root.querySelector('#ctl-groups');
  const status = root.querySelector('#ctl-status');
  /** @type {Record<string, HTMLElement>} second line of the key buttons */
  const subs = {};

  GROUPS.forEach((g) => {
    const ids = g.ids.filter((id) => actions.has(id));
    if (!ids.length) return;
    const wrap = document.createElement('div');
    wrap.className = 'ctl-group';
    const h = document.createElement('h2');
    h.textContent = g.title;
    wrap.appendChild(h);
    ids.forEach((id) => {
      const label = LABELS[id] || { main: id };
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'ctl-btn';
      if (id === 'reboot' || id === 'format') btn.classList.add('danger');
      const main = document.createElement('span');
      main.className = 'ctl-main';
      main.textContent = label.main;
      btn.appendChild(main);
      if (KEY_CMDS.includes(id)) {
        const sub = document.createElement('span');
        sub.className = 'ctl-sub';
        sub.textContent = '\u00a0'; /* keeps the height until the first reply */
        btn.appendChild(sub);
        subs[id] = sub;
      }
      btn.onclick = () => run(id, btn);
      wrap.appendChild(btn);
    });
    host.appendChild(wrap);
  });

  /* Keys without a function stay clickable: any key press also switches the display on. */
  function paintKeys(data) {
    const keys = keyActions(data);
    KEY_CMDS.forEach((id, i) => {
      if (!subs[id]) return;
      const texts = keys ? [actionText(keys[i])] : [];
      if (id === 'spec2' && data.mute) texts.push('Mute LED');
      const text = texts.filter(Boolean).join(' + ');
      subs[id].textContent = text || (keys ? '–' : '\u00a0');
      subs[id].parentNode.classList.toggle('ctl-none', !!keys && !text);
    });
  }

  let lastNow = null;
  const polling = startPolling(async (signal) => {
    try {
      /* "since": only the changed sondes, they are not used here */
      const data = await getJson(lastNow == null ? '/decoder.json' : `/decoder.json?since=${lastNow}`, { signal });
      lastNow = data.now;
      paintKeys(data);
    } catch (e) {
      /* keep the last texts, try again */
    }
    return POLL_MS;
  });

  let stopped = false;
  let pollTimer = null;

  /* After Reboot: poll /update.json (no auth, tiny) until a new boot answers.
   * The firmware reports phase "reboot" until it restarts; a fresh boot reports "idle". */
  function waitForReboot() {
    polling.stop();
    const start = Date.now();
    status.textContent = 'Rebooting…';
    status.className = 'muted';
    async function poll() {
      if (stopped) return;
      let phase = null;
      const ac = new AbortController();
      const t = setTimeout(() => ac.abort(), 2000);
      try {
        const r = await fetch('/update.json', { credentials: 'same-origin', cache: 'no-store', signal: ac.signal });
        phase = (await r.json()).phase || null;
      } catch (e) {
        /* device down or still booting */
      } finally {
        clearTimeout(t);
      }
      if (stopped) return;
      if (phase && phase !== 'reboot') {
        status.textContent = 'Back online';
        status.className = 'ok';
        pollTimer = setTimeout(() => { if (!stopped) location.href = '/'; }, 1000);
        return;
      }
      if (Date.now() - start > 90000) {
        status.textContent = 'Device did not come back. Check power and Wi-Fi.';
        status.className = 'err';
        return;
      }
      pollTimer = setTimeout(poll, 1000);
    }
    pollTimer = setTimeout(poll, 1500);
  }

  async function run(cmd, btn) {
    if (cmd === 'reboot' && !confirm('Reboot the device now?')) return;
    if (cmd === 'format' && !confirm('Format the SD card? This erases all SD data.')) return;
    btn.disabled = true;
    status.textContent = 'Sending…';
    status.className = 'muted';
    try {
      await postJson('/control', { cmd });
      if (cmd === 'reboot') {
        toast('Reboot sent');
        waitForReboot();
        return;
      }
      status.textContent = 'OK';
      status.className = 'ok';
      toast('Command sent');
    } catch (e) {
      if (e.message === 'auth') {
        toLogin();
        return;
      }
      /* Network error on reboot (e.g. older firmware restarting before it answers): wait anyway. */
      if (cmd === 'reboot' && e instanceof TypeError) {
        waitForReboot();
        return;
      }
      status.textContent = e.message;
      status.className = 'err';
      btn.disabled = false;
    } finally {
      if (cmd !== 'reboot') btn.disabled = false;
    }
  }

  return () => {
    stopped = true;
    polling.stop();
    clearTimeout(pollTimer);
  };
}
