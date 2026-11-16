// Console logic: scenario launch, commands, live panels. State arrives over Server-Sent Events.
import { createScene } from './scene.js';
import { TimeChart } from './chart.js';

const $ = (s) => document.querySelector(s);
const $$ = (s) => [...document.querySelectorAll(s)];
const fmt = (v, d = 1) => (v == null || !Number.isFinite(v) ? '–' : v.toFixed(d));
const ROLE = { master: 'var(--master)', slave: 'var(--slave)', failed: 'var(--failed)' };

let config, scene, chart;
let selected = 's1';
let simState = 'stopped';
let lastCue = null;
let shownLaunch = null;
const RECORD = new URLSearchParams(location.search).has('record');
let tourView = null;

async function api(path, body) {
  const opts = body === undefined ? {} : {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) };
  const r = await fetch(path, opts);
  return r.json();
}

function toast(msg, kind = '') {
  const el = document.createElement('div');
  el.className = `toast ${kind}`;
  el.textContent = msg;
  $('#toasts').appendChild(el);
  setTimeout(() => el.remove(), kind === 'bad' ? 7000 : 4000);
}

// -- left panel ---------------------------------------------------------------------------------

function buildScenarios() {
  const list = $('#scenarioList');
  for (const [id, s] of Object.entries(config.scenarios)) {
    const el = document.createElement('div');
    el.className = 'scn';
    el.dataset.id = id;
    const chips = Object.entries(s.args).map(([k, v]) => `<span class="chip">${k}:=${v}</span>`).join('');
    el.innerHTML = `<div class="head"><span class="id">${id.toUpperCase()}</span><span class="name">${s.title}</span></div>
      <div class="sum">${s.summary}</div>
      <ul>${(s.watch || []).map((w) => `<li>${w}</li>`).join('')}</ul>
      <div class="chips">${chips}</div>`;
    el.addEventListener('click', () => selectScenario(id));
    list.appendChild(el);
  }
  selectScenario(selected);
}

function selectScenario(id) {
  selected = id;
  $$('.scn').forEach((el) => el.classList.toggle('on', el.dataset.id === id));
  updateLaunchCmd();
}

function launchArgs() {
  const args = { n: Number($('#optN').value), gnss: $('#optGnss').value };
  if ($('#optTarget').value) args.target = $('#optTarget').value;
  const delay = Number($('#optDelay').value);
  if (delay > 0) args.target_delay = delay;
  for (const [k, id] of [['gui', '#optGui'], ['rviz', '#optRviz'], ['qgc', '#optQgc']]) {
    if (!$(id).checked) args[k] = false;
  }
  return args;
}

function updateLaunchCmd() {
  const parts = [`scenario:=${selected}`, ...Object.entries(launchArgs()).map(([k, v]) => `${k}:=${v}`)];
  $('#launchCmd').textContent = `run_sim.sh ${parts.join(' ')}`;
}

function buildOptions() {
  for (const g of config.gnss) $('#optGnss').insertAdjacentHTML('beforeend', `<option>${g}</option>`);
  for (const [name, desc] of Object.entries(config.trajectories)) {
    const opt = `<option value="${name}" title="${desc}">${name}</option>`;
    $('#optTarget').insertAdjacentHTML('beforeend', opt);
    $('#cmdTarget').insertAdjacentHTML('beforeend', opt);
  }
  $$('.left select, .left input').forEach((el) => el.addEventListener('change', updateLaunchCmd));

  $('#launchBtn').addEventListener('click', async () => {
    $('#launchBtn').disabled = true;
    const r = await api('/api/launch', { scenario: selected, args: launchArgs() });
    toast(r.ok ? `Launching ${selected.toUpperCase()}: ${r.message}` : r.message, r.ok ? 'ok' : 'bad');
    if (r.ok) { scene.reset(); chart.clear(); lastCue = null; }
  });
  $('#stopBtn').addEventListener('click', async () => {
    if (!confirm('Stop the simulation (all PX4 instances, Gazebo and the windows)?')) return;
    $('#stopBtn').disabled = true;
    toast('Stopping the simulation…');
    const r = await api('/api/stop', {});
    toast(r.message, r.ok ? 'ok' : 'bad');
  });
  $$('[data-cmd]').forEach((b) => b.addEventListener('click', async () => {
    const r = await api('/api/command', { name: b.dataset.cmd });
    toast(r.message || (r.ok ? 'done' : 'failed'), r.ok ? 'ok' : 'bad');
  }));
  $('#targetBtn').addEventListener('click', async () => {
    const r = await api('/api/target', { trajectory: $('#cmdTarget').value });
    toast(r.message, r.ok ? 'ok' : 'bad');
    if (r.ok) chart.clear();
  });
}

// -- view toolbar and log -----------------------------------------------------------------------

function buildToolbar() {
  $$('#views button').forEach((b) => b.addEventListener('click', () => {
    $$('#views button').forEach((x) => x.classList.toggle('on', x === b));
    scene.setView(b.dataset.view);
  }));
  $$('#layers button').forEach((b) => b.addEventListener('click', () => {
    b.classList.toggle('on');
    scene.setLayer(b.dataset.layer, b.classList.contains('on'));
  }));
  let timer = null;
  $('#logToggle').addEventListener('click', () => {
    const d = $('#logDrawer');
    d.classList.toggle('hidden');
    clearInterval(timer);
    if (!d.classList.contains('hidden')) {
      const poll = async () => {
        const r = await api('/api/log?n=400');
        const pre = $('#log');
        const atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 20;
        pre.textContent = r.log || '(no launch from this console yet)';
        $('#logPath').textContent = r.path || '';
        if (atEnd) pre.scrollTop = pre.scrollHeight;
      };
      poll();
      timer = setInterval(poll, 2000);
    }
  });
}

// -- live state ---------------------------------------------------------------------------------

function mmss(t) {
  if (t == null) return '–';
  const m = Math.floor(t / 60), s = Math.floor(t % 60);
  return `${m}:${String(s).padStart(2, '0')}`;
}

function renderHeader(s) {
  const sim = s.sim || {};
  simState = sim.state || 'stopped';
  const pill = $('#simPill');
  pill.textContent = simState;
  pill.className = `pill ${simState}`;
  let info = '';
  if (sim.owner === 'console' && sim.scenario) {
    const sc = config.scenarios[sim.scenario];
    info = `${sim.scenario.toUpperCase()} · ${sc?.title ?? ''} · up ${mmss(Date.now() / 1000 - sim.started)}`;
  } else if (sim.owner === 'external') info = 'started outside the console (terminal)';
  else if (simState === 'stopped') info = 'pick a scenario and launch';
  $('#simInfo').textContent = info;
  $('#simTime').textContent = s.sim_clock ? `sim ${mmss(s.t)}` : (s.drones.length ? 'live (wall clock)' : 't –');
  const live = simState === 'running' || simState === 'starting';
  $('#launchBtn').disabled = simState !== 'stopped';
  $('#launchBtn').textContent = simState === 'stopped' ? `Launch ${selected.toUpperCase()}` : 'Running…';
  $('#stopBtn').disabled = !(live || sim.owner === 'external');
  $$('[data-cmd], #targetBtn').forEach((b) => { b.disabled = !live && !s.drones.length; });

  if (sim.owner === 'console' && sim.scenario && shownLaunch !== sim.started) {
    shownLaunch = sim.started;   // highlight what is running (once per launch)
    selectScenario(sim.scenario);
  }
  const sc = sim.scenario && config.scenarios[sim.scenario];
  const m = s.mission;
  const cue = (s.status?.match(/cue=(\w+)/) || [])[1];
  const line = m ? `${m.mode} · cue ${cue ?? 'none'} · master drone${m.master}${m.failed.length ? ` · failed ${m.failed.map((i) => `drone${i}`).join(', ')}` : ''}` : '';
  $('#banner').innerHTML = sc
    ? `<div class="t">${sim.scenario.toUpperCase()} · ${sc.title}</div><div class="s">${line || 'starting PX4 instances…'}</div>`
    : (s.drones.length ? `<div class="t">Live</div><div class="s">${line}</div>` : '');
}

function renderMission(s) {
  const m = s.mission;
  $('#mMode').textContent = m?.mode ?? '–';
  $('#mCue').textContent = (s.status?.match(/cue=(\w+)/) || [])[1] ?? '–';
  $('#mMaster').textContent = m ? `drone${m.master}` : '–';
  $('#mFailed').textContent = m?.failed?.length ? m.failed.map((i) => `drone${i}`).join(', ') : 'none';
}

function renderFix(s) {
  const e = s.estimate, mt = s.metrics;
  $('#fR95').textContent = fmt(e?.r95);
  $('#fErr').textContent = fmt(mt?.error_fix);
  $('#fCov').textContent = mt?.coverage_r95 != null ? (100 * mt.coverage_r95).toFixed(0) : '–';
  $('#fSrc').textContent = e ? (e.valid ? (e.source || 'track only') : 'no track') : '–';
  $('#fN').textContent = e?.n_observers ?? '–';
  $('#fTrack').textContent = mt?.error_track != null ? `${fmt(mt.error_track)} m` : '–';
  $('#fUpd').textContent = e ? `${e.updates} / ${e.rejected}` : '–';
}

// Target position for an operator: map ENU, geodetic, course/speed, and range / bearing (from
// north, clockwise) / elevation from the asset and from each defense drone (server: target_coords)
function renderCoords(s) {
  const c = s.coords, el = $('#coords');
  if (!c) { el.innerHTML = '<div class="muted small">no track yet</div>'; return; }
  const pm = (v, sg, d = 1) => `${fmt(v, d)}${sg != null ? `<span class="muted"> ±${fmt(sg, d)}</span>` : ''}`;
  // nearly straight above the observer the bearing is undefined (its sigma grows as 1/horizontal range)
  const brg = (x) => (x.sigma?.[1] > 45 ? '<span class="muted">overhead</span>' : `${pm(x.bearing, x.sigma?.[1])}°`);
  const look = (x) => `<td>${pm(x.range, x.sigma?.[0], 0)} m</td><td>${brg(x)}</td><td>${pm(x.elevation, x.sigma?.[2])}°</td>`;
  const role = (id) => s.mission?.drones?.find((d) => d.id === id)?.role ?? 'slave';
  const [lat, lon, alt] = c.geodetic;
  el.innerHTML = `
    <div class="kv one small">
      <div><span>E / N / U (m)</span><b>${c.enu.map((v, k) => pm(v, c.sigma_enu[k])).join(' / ')}</b></div>
      <div><span>Lat / Lon / Alt</span><b>${lat.toFixed(6)}° / ${lon.toFixed(6)}° / ${fmt(alt, 0)} m</b></div>
      <div><span>Speed / course / climb</span><b>${fmt(c.speed)} m/s / ${fmt(c.course, 0)}° / ${fmt(c.climb)} m/s</b></div>
      <div><span>From</span><b>${c.source}${c.age != null && c.source !== 'track' ? `, ${fmt(c.age, 1)} s old` : ''}</b></div>
    </div>
    <table class="drones coords"><thead><tr><th>Seen from</th><th>Range</th><th>Bearing</th><th>Elev.</th></tr></thead><tbody>
      <tr><td><span class="role"><i style="background:var(--text)"></i>asset</span></td>${look(c.asset)}</tr>
      ${c.drones.map((d) => `<tr><td><span class="role"><i style="background:${ROLE[role(d.id)] ?? ROLE.slave}"></i>drone${d.id}</span></td>${look(d)}</tr>`).join('')}
    </tbody></table>`;
}

function renderCompare(s) {
  const e = s.estimate || {};
  const rows = [
    ['radar only', e.r95_radar, 'var(--radar)'],
    ['bearings only', e.r95_bearing, 'var(--slave)'],
    ['bearings + radar', e.r95_bearing_radar, 'var(--fix)'],
  ];
  const pct = (v) => Math.max(0, Math.min(100, ((Math.log10(Math.max(v, 1)) - 0) / 2) * 100));
  $('#compare').innerHTML = rows.map(([name, v, c]) => `
    <div class="bar"><span>${name}</span>
      <div class="track"><div class="fill" style="width:${v != null ? Math.max(pct(v), 1.5) : 0}%;background:${c}"></div></div>
      <span class="val">${v != null ? `${fmt(v)} m` : '–'}</span></div>`).join('');
}

function renderBudget(s) {
  const b = s.mission?.budget;
  const el = $('#budget');
  if (!b || b.elapsed == null) {
    el.innerHTML = `<div class="muted small">Waits for the first cue.${b?.tta != null ? ` Arrival in ${fmt(b.tta, 0)} s.` : ''}</div>`;
    return;
  }
  const predArr = b.t_m != null ? b.t_m + b.T_rem : null;
  const marks = [
    ['pred', b.t_m, 'var(--muted)', 'meet (pred.)'],
    ['pred', predArr, 'var(--bad)', 'arrival (pred.)'],
    ['', b.first_fix, 'var(--fix)', 'fix r95<10 m'],
    ['', b.on_station, 'var(--ok)', 'on station'],
    ['', b.arrival, 'var(--bad)', 'arrival'],
    ['', b.fail, 'var(--failed)', 'master lost'],
  ];
  const span = Math.max(b.elapsed, predArr ?? 0, ...marks.map((m) => m[1] ?? 0)) * 1.05 + 1;
  const x = (t) => `${(100 * t) / span}%`;
  const tl = marks.filter((m) => m[1] != null)
    .map(([cls, t, c]) => `<div class="mk ${cls}" style="left:${x(t)};${cls ? `border-color:${c}` : `background:${c}`}"></div>`).join('');
  const legend = marks.map(([, t, c, name]) => `<span><i style="background:${c}"></i>${name} <b>${t != null ? `${fmt(t, 0)} s` : '–'}</b></span>`).join('');
  let verdict = '';
  if (b.first_fix != null && (b.arrival == null || b.first_fix < b.arrival)) {
    verdict = `<div class="verdict ok">Fix ${b.arrival != null ? `${fmt(b.arrival - b.first_fix, 0)} s before arrival` : `at ${fmt(b.first_fix, 0)} s after the cue`}</div>`;
  } else if (b.arrival != null) {
    verdict = '<div class="verdict bad">Target reached the asset before a cooperative fix</div>';
  }
  el.innerHTML = `
    <div class="pred">Cue from <b>${b.source}</b> at R<sub>det</sub> <b>${fmt(b.R_det, 0)} m</b>, v<sub>e</sub> <b>${fmt(b.v_e)} m/s</b><br>
      deck d ${fmt(b.d, 0)} m, v<sub>f</sub> ${fmt(b.v_f, 0)} m/s, T<sub>d</sub> ${fmt(b.T_d, 0)} s →
      t<sub>m</sub> <b>${fmt(b.t_m, 0)} s</b>, T<sub>rem</sub> <b>${fmt(b.T_rem, 0)} s</b></div>
    <div class="timeline"><div class="base"></div><div class="elapsed" style="width:${x(b.elapsed)}"></div>${tl}</div>
    <div class="tl-legend">${legend}<span>since cue <b>${fmt(b.elapsed, 0)} s</b></span>
      <span>arrival in <b>${b.tta != null ? `${fmt(b.tta, 0)} s` : '–'}</b></span></div>${verdict}`;
}

function renderDrones(s) {
  const m = s.mission;
  const rows = (m?.drones || s.drones.map((d) => ({ id: d.id, pos: d.pos, role: 'slave' }))).map((d) => {
    const dist = d.station && d.pos ? Math.hypot(...d.station.map((c, i) => c - d.pos[i])) : null;
    return `<tr><td><span class="role"><i style="background:${ROLE[d.role] ?? ROLE.slave}"></i>drone${d.id}</span></td>
      <td>${d.phase ?? '–'}</td><td class="small">${d.armed ? '' : '<span class="muted">disarmed </span>'}${d.nav ?? ''}</td>
      <td>${d.pos ? fmt(d.pos[2], 0) : '–'}</td><td>${dist != null ? `${fmt(dist, 0)} m` : '–'}</td></tr>`;
  });
  $('#droneRows').innerHTML = rows.join('') || '<tr><td colspan="5" class="muted">no vehicles</td></tr>';
}

// ?record: switch the 3D view with the mission (standby → follow the target after the cue →
// the asset once the formation is on station or the target arrived)
function tour(s) {
  const b = s.mission?.budget;
  let v = s.mission?.patrol ? 'master' : 'overview';
  if (b?.elapsed != null) v = b.on_station != null || b.arrival != null ? 'asset' : 'target';
  if (v !== tourView) {
    tourView = v;
    scene.setView(v);
  }
}

function onState(s) {
  renderHeader(s);
  scene.update(s);
  if (RECORD) tour(s);
  renderMission(s);
  renderFix(s);
  renderCoords(s);
  renderCompare(s);
  renderBudget(s);
  renderDrones(s);
  const e = s.estimate;
  if (s.t && (e || s.radar)) {
    chart.push(s.t, {
      radar: e?.r95_radar ?? s.radar?.r95, bearing: e?.r95_bearing,
      fix: e?.source && e.source !== 'radar' ? e.r95 : null, err: s.metrics?.error_fix,
    });
  }
}

// Without the server the buttons cannot work: say so, and keep the last state from looking live.
function setOnline(on) {
  $('#conn').classList.toggle('on', on);
  document.body.classList.toggle('offline', !on);
  if (on) return;
  $('#simPill').textContent = 'offline';
  $('#simPill').className = 'pill';
  $$('#launchBtn, #stopBtn, [data-cmd], #targetBtn').forEach((b) => { b.disabled = true; });
}

function connect() {
  let es = null, lastMsg = 0;
  const open = () => {
    es?.close();
    lastMsg = Date.now();
    es = new EventSource('/api/stream');
    es.onerror = () => setOnline(false);
    es.onmessage = (ev) => {
      lastMsg = Date.now();
      setOnline(true);
      try { onState(JSON.parse(ev.data)); } catch (err) { console.error(err); }
    };
  };
  open();
  // the server sends 10 states per second; a quiet stream means it restarted or the tab slept
  setInterval(() => {
    if (Date.now() - lastMsg > 6000) { setOnline(false); open(); }
  }, 2000);
}

async function main() {
  if (RECORD) document.body.classList.add('record');
  for (;;) {   // the page may load before the server is up (or while it restarts)
    try { config = await api('/api/config'); break; } catch { setOnline(false); }
    await new Promise((r) => setTimeout(r, 2000));
  }
  scene = createScene($('#scene'), config);
  chart = new TimeChart($('#chart'), [
    { key: 'radar', color: '--radar' }, { key: 'bearing', color: '--slave' },
    { key: 'fix', color: '--fix' }, { key: 'err', color: '--text', dots: true },
  ]);
  buildScenarios();
  buildOptions();
  buildToolbar();
  connect();
}

main();
