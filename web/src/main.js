import './style.css';
import { getJson, loginUrl, sessionUser, toLogin } from './api.js';
import { applyTheme } from './theme.js';
import { mountHome } from './panels/home.js';
import { mountDecoder } from './panels/decoder.js';
import { mountQrg } from './panels/qrg.js';
import { mountWifi } from './panels/wifi.js';
import { mountControl } from './panels/control.js';
import { mountConfig } from './panels/config.js';

applyTheme();

let saveAction = null;
/* Unsaved changes: the Save button is enabled, or the panel says so (opts.dirty). */
let dirty = false;

const ctx = {
  meta: null,
  onMetaPaint: null,
  /** True if the current user must not change settings. Old firmware sends no level: the
      server then answers 401 where needed. */
  readOnly() {
    return !!ctx.meta && ctx.meta.level < 2;
  },
  onMeta(meta) {
    /* Merge: the meta part of /status.json has no "level". */
    ctx.meta = { ...ctx.meta, ...meta };
    if (typeof ctx.onMetaPaint === 'function') ctx.onMetaPaint();
    paintAuth();
    if (!saveAction) paintVersionBar();
  },
  /** @param {null|{disabled?:boolean,dirty?:boolean,status?:string,statusClass?:string,onSave:Function}} opts */
  setSaveBar(opts) {
    if (!opts) {
      saveAction = null;
      dirty = false;
      paintVersionBar();
      return;
    }
    saveAction = opts.onSave || null;
    dirty = opts.dirty ?? !opts.disabled;
    paintSaveBar(opts);
  },
  /** Login button in place of the Save button. */
  setLoginBar(label = 'Login to edit') {
    saveAction = () => { location.href = loginUrl(); };
    paintSaveBar({ disabled: false, label });
  },
};

const panels = {
  home: document.getElementById('panel-home'),
  decoder: document.getElementById('panel-decoder'),
  map: document.getElementById('panel-map'),
  qrg: document.getElementById('panel-qrg'),
  wifi: document.getElementById('panel-wifi'),
  config: document.getElementById('panel-config'),
  control: document.getElementById('panel-control'),
};

const mounts = {
  home: (el) => mountHome(el, ctx),
  decoder: mountDecoder,
  qrg: (el) => mountQrg(el, ctx),
  wifi: (el) => mountWifi(el, ctx),
  config: (el) => mountConfig(el, ctx),
  control: (el) => mountControl(el, ctx),
};

/* Panels that need admin rights. */
const PROTECTED = ['control', 'wifi', 'config'];

let unmount = null;
let current = null;
const mapFrame = panels.map.querySelector('iframe');

/** Top right: user name and Logout, or Login. Empty if the device needs no login. */
function paintAuth() {
  const el = document.getElementById('nav-auth');
  const user = sessionUser();
  if (user) {
    el.innerHTML = '<span class="nav-user"></span> <a class="nav-item" href="/logout">Logout</a>';
    el.querySelector('.nav-user').textContent = user;
  } else if (ctx.meta && !(ctx.meta.level >= 2)) {
    el.innerHTML = `<a class="nav-item" href="${loginUrl()}">Login</a>`;
  } else {
    el.innerHTML = '';
  }
}

function paintVersionBar() {
  const id = (ctx.meta && ctx.meta.versionId) || '';
  document.getElementById('bar-left').innerHTML = '';
  document.getElementById('bar-right').innerHTML = '<span id="version"></span>';
  document.getElementById('version').textContent = id ? `rdzTTGOsonde ${id}` : 'rdzTTGOsonde';
}

function paintSaveBar({ disabled = true, status = '', statusClass = 'muted', label = 'Save changes' } = {}) {
  const left = document.getElementById('bar-left');
  const right = document.getElementById('bar-right');
  let btn = document.getElementById('bar-save');
  if (!btn) {
    left.innerHTML = '<button type="button" class="primary bar-save" id="bar-save"></button>';
    btn = document.getElementById('bar-save');
    btn.onclick = () => {
      if (typeof saveAction === 'function') saveAction();
    };
  }
  btn.textContent = label;
  btn.disabled = !!disabled;
  right.innerHTML = `<span class="status-msg ${statusClass}">${status || ''}</span>`;
}

function setNav(name) {
  document.querySelectorAll('.nav-item[data-panel]').forEach((el) => {
    const active = el.dataset.panel === name;
    el.classList.toggle('active', active);
    if (active) document.getElementById('nav-title').textContent = el.textContent;
  });
}

function needsLogin(name) {
  return PROTECTED.includes(name) && ctx.readOnly();
}

function show(name) {
  if (!panels[name]) name = 'home';
  if (needsLogin(name)) {
    toLogin();
    return;
  }
  current = name;
  if (unmount) {
    unmount();
    unmount = null;
  }
  saveAction = null;

  Object.entries(panels).forEach(([key, el]) => {
    const on = key === name;
    el.hidden = !on;
    el.classList.toggle('active', on);
  });

  if (name === 'map') {
    if (!mapFrame.getAttribute('src')) mapFrame.setAttribute('src', 'livemap.html');
  }

  if (mounts[name]) {
    unmount = mounts[name](panels[name], ctx) || null;
  }

  /* Form panels that own the save bar already called setSaveBar; others show the version. */
  if (!saveAction) paintVersionBar();
  paintAuth();

  const main = document.querySelector('.main');
  const fixed = name === 'map';
  main.classList.toggle('main-fixed', fixed);

  setNav(name);
  document.getElementById('nav').classList.remove('open');
}

/** Asks before unsaved changes are lost. */
function leaveOk() {
  if (dirty && !confirm('Discard unsaved changes?')) return false;
  dirty = false;
  return true;
}

function routeFromHash() {
  const name = (location.hash || '#home').replace(/^#/, '') || 'home';
  show(name);
}

document.getElementById('nav-toggle').onclick = () => {
  document.getElementById('nav').classList.toggle('open');
};

document.querySelectorAll('.nav-item[data-panel]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.getElementById('nav').classList.remove('open');
    const name = btn.dataset.panel;
    if (name === current || !leaveOk()) return;
    /* Leave the address alone when going to the login page: after Back, browsers may restore
       this page with the changed address, and the next click would not cause a hashchange. */
    if (needsLogin(name)) location.href = loginUrl(`#${name}`);
    else if (location.hash === `#${name}`) show(name);
    else location.hash = name;
  });
});

window.addEventListener('hashchange', () => {
  if (leaveOk()) routeFromHash();
  /* Browser Back: the address has already changed, add the page we stay on again. */
  else history.pushState(null, '', `#${current}`);
});

/* Leaving the web GUI: reload, close, Logout. */
window.addEventListener('beforeunload', (ev) => {
  if (dirty) ev.preventDefault();
});

/* Back button after a login: the browser may restore this page with the old level. */
window.addEventListener('pageshow', (ev) => {
  if (!ev.persisted) return;
  const wasReadOnly = ctx.readOnly();
  getJson('/meta.json')
    .then((data) => {
      ctx.onMeta(data);
      if (wasReadOnly && !ctx.readOnly()) routeFromHash();
    })
    .catch(() => {});
});

paintVersionBar();
getJson('/meta.json')
  .then((data) => ctx.onMeta(data))
  .catch(() =>
    getJson('/status.json')
      .then((data) => {
        if (data.meta) ctx.onMeta(data.meta);
      })
      .catch(() => {}),
  )
  .finally(routeFromHash);
