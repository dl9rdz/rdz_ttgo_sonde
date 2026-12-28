/** Address of the login page, which returns to the current page (or panel 'hash') after the login. */
export function loginUrl(hash = location.hash) {
  const here = location.pathname + location.search + hash;
  return `login.html?next=${encodeURIComponent(here)}`;
}

/** replace(): the browser's Back button must not lead to the protected page again. */
export function toLogin() {
  location.replace(loginUrl());
}

/** Save bar text when saving needs a login: stay on the page, the edits would be lost. */
export const LOGIN_HINT =
  'Login needed: <a href="login.html" target="_blank">log in</a> in a new tab, then save again.';

/** Throws Error('auth') if a login is needed. */
async function request(url, opts) {
  const res = await fetch(url, { credentials: 'same-origin', ...opts });
  if (res.status === 401) throw new Error('auth');
  if (!res.ok) {
    const text = opts.method ? await res.text().catch(() => '') : '';
    throw new Error(text || `HTTP ${res.status}`);
  }
  return res;
}

/** Loading protected data without a login leads to the login page. */
export async function getJson(url, opts = {}) {
  try {
    return await (await request(url, opts)).json();
  } catch (e) {
    if (e.message === 'auth') toLogin();
    throw e;
  }
}

function sendJson(method, url, body) {
  return request(url, {
    method,
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
}

/* Saving does not leave the page: the caller handles Error('auth'). */
export const putJson = (url, body) => sendJson('PUT', url, body);
export const postJson = (url, body) => sendJson('POST', url, body);
export const postForm = (url, params) =>
  request(url, { method: 'POST', body: new URLSearchParams(params) });

/**
 * Calls fn(signal) now and again 'delay' ms after it finished; fn returns the delay.
 * Pauses while the browser tab is hidden and continues at once when it is visible again.
 * Returns { now, stop }.
 */
export function startPolling(fn) {
  let timer = null;
  let abort = null; /* set while fn is running */
  let stopped = false;

  async function now() {
    if (stopped || abort || document.hidden) return;
    clearTimeout(timer);
    abort = new AbortController();
    const delay = await fn(abort.signal);
    abort = null;
    if (!stopped) timer = setTimeout(now, delay);
  }

  function pause() {
    clearTimeout(timer);
    if (abort) abort.abort();
  }

  function onVisibility() {
    if (document.hidden) pause();
    else now();
  }

  document.addEventListener('visibilitychange', onVisibility);
  now();
  return {
    now,
    stop() {
      stopped = true;
      document.removeEventListener('visibilitychange', onVisibility);
      pause();
    },
  };
}

export function sessionUser() {
  const row = document.cookie.split('; ').find((r) => r.startsWith('SESSION='));
  if (!row) return null;
  const val = row.split('=').slice(1).join('=');
  return val.split(':')[0] || null;
}

export function toast(msg, cls) {
  let el = document.getElementById('toast');
  if (!el) {
    el = document.createElement('div');
    el.id = 'toast';
    el.className = 'toast';
    document.body.appendChild(el);
  }
  el.textContent = msg;
  el.className = 'toast' + (cls ? ' ' + cls : '');
  clearTimeout(toast._t);
  toast._t = setTimeout(() => {
    if (el.parentNode) el.parentNode.removeChild(el);
  }, 2500);
}
