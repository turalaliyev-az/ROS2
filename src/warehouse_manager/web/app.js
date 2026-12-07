// Warehouse panel: draws what the manager sends over the WebSocket and sends
// its orders back. All logic lives in the C++ manager; this only shows it.
'use strict';

const $ = (id) => document.getElementById(id);
let state = null;
let ws = null;
let lastNotice = 0;

const STACKER_MODES = ['boşdur', 'hərəkətdə', 'götürür', 'qoyur', 'QƏZA'];
const AMR_MODES = ['boşdur', 'hərəkətdə', 'yuva qarşısında gözləyir', 'I/O yuvasında', 'QƏZA'];
const STATIONS = { receiving: 'Qəbul', dispatch: 'Göndəriş', park: 'Park', io: 'I/O yuvası', predock: '' };
const STATES = { queued: 'növbədə', running: 'icra olunur', done: 'bitdi', failed: 'alınmadı', canceled: 'ləğv' };

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => setChip('conn', 'bağlıdır', 'ok');
  ws.onclose = () => {
    setChip('conn', 'bağlantı yoxdur', 'bad');
    setTimeout(connect, 1000);
  };
  ws.onmessage = (ev) => {
    state = JSON.parse(ev.data);
    render();
  };
}

function send(cmd, args = {}) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ cmd, ...args }));
}

function setChip(id, text, cls) {
  const el = $(id);
  el.textContent = text;
  el.className = 'chip' + (cls ? ' ' + cls : '');
}

// ---------------- rack, from the front: x along, z up ----------------

const rackView = { scale: 1, x0: 0, z0: 0, pad: 24, cells: [] };

function drawRack() {
  const cv = $('rack');
  const ctx = cv.getContext('2d');
  const r = state.rack;
  if (!r) return;
  const cw = r.x.length > 1 ? r.x[1] - r.x[0] : 0.5;
  const ch = r.z.length > 1 ? r.z[1] - r.z[0] : 0.35;
  const ioX = state.floor.io_x;
  const xMin = ioX - 0.35, xMax = r.x[r.columns - 1] + cw / 2 + 0.1;
  const zMax = r.z[r.levels - 1] + ch + 0.25;
  const pad = rackView.pad;
  const s = Math.min((cv.width - 2 * pad) / (xMax - xMin), (cv.height - 2 * pad) / zMax);
  const X = (x) => pad + (x - xMin) * s;
  const Z = (z) => cv.height - pad - z * s;
  ctx.clearRect(0, 0, cv.width, cv.height);
  // floor
  ctx.strokeStyle = '#3a4252';
  ctx.beginPath();
  ctx.moveTo(X(xMin), Z(0));
  ctx.lineTo(X(xMax), Z(0));
  ctx.stroke();
  const running = state.running;
  rackView.cells = [];
  ctx.font = `${Math.max(9, Math.round(s * 0.085))}px system-ui`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (let l = 0; l < r.levels; l++) {
    for (let c = 0; c < r.columns; c++) {
      const [occ, item, reserved] = r.cells[l * r.columns + c];
      const x = X(r.x[c] - cw / 2) + 2, y = Z(r.z[l] + ch) + 2;
      const w = cw * s - 4, h = ch * s - 4;
      rackView.cells.push({ c, l, x, y, w, h, occ, item });
      ctx.fillStyle = occ ? '#f08c1a' : '#262c37';
      ctx.fillRect(x, y, w, h);
      if (reserved) {
        ctx.setLineDash([4, 3]);
        ctx.strokeStyle = '#e9c932';
        ctx.lineWidth = 2;
        ctx.strokeRect(x + 1, y + 1, w - 2, h - 2);
        ctx.setLineDash([]);
      }
      if (running && running.column === c && running.level === l) {
        ctx.strokeStyle = '#2ecc71';
        ctx.lineWidth = 3;
        ctx.strokeRect(x - 1, y - 1, w + 2, h + 2);
      }
      if (occ && item) {
        ctx.fillStyle = '#1b1206';
        ctx.fillText(item.replace('KLT-', ''), x + w / 2, y + h / 2);
      }
    }
  }
  // column and level numbers
  ctx.fillStyle = '#8b93a3';
  for (let c = 0; c < r.columns; c++) ctx.fillText(c, X(r.x[c]), Z(0) + 12);
  ctx.textAlign = 'right';
  for (let l = 0; l < r.levels; l++) ctx.fillText(l, X(r.x[0] - cw / 2) - 4, Z(r.z[l] + ch / 2));
  ctx.textAlign = 'center';
  // I/O station and the rover's deck under it
  const io = state.io || {};
  ctx.strokeStyle = '#4aa3ff';
  ctx.lineWidth = 2;
  ctx.strokeRect(X(ioX - 0.25), Z(0.40), 0.5 * s, 0.40 * s);
  ctx.fillStyle = '#8b93a3';
  ctx.fillText('I/O', X(ioX), Z(0.2));
  if (io.box) {
    ctx.fillStyle = '#4aa3ff';
    ctx.fillRect(X(ioX - 0.2), Z(0.40 + 0.22), 0.4 * s, 0.22 * s);
  }
  // the stacker: mast, carriage, the box it carries
  const st = state.stacker;
  if (st) {
    const fault = st.mode === 4;
    ctx.fillStyle = fault ? '#e5484d' : '#f5d33a';
    ctx.globalAlpha = 0.85;
    ctx.fillRect(X(st.x) - 4, Z(zMax - 0.05), 8, (zMax - 0.05) * s);
    ctx.fillRect(X(st.x - 0.2), Z(st.z) - 4, 0.4 * s, 6);
    ctx.globalAlpha = 1;
    if (st.carrying) {
      ctx.fillStyle = '#2ecc71';
      ctx.fillRect(X(st.x - 0.2), Z(st.z + 0.22), 0.4 * s, 0.22 * s);
    }
  }
}

$('rack').addEventListener('click', (ev) => {
  const cv = $('rack');
  const rect = cv.getBoundingClientRect();
  const px = (ev.clientX - rect.left) * (cv.width / rect.width);
  const py = (ev.clientY - rect.top) * (cv.height / rect.height);
  const hit = rackView.cells.find((k) => px >= k.x && px <= k.x + k.w && py >= k.y && py <= k.y + k.h);
  if (hit && hit.occ && hit.item && confirm(`${hit.item} (sütun ${hit.c}, mərtəbə ${hit.l}) çıxarılsın?`)) {
    send('outbound', { item: hit.item });
  }
});

// ---------------- floor, from above: x along, y up ----------------

function drawFloor() {
  const cv = $('floor');
  const ctx = cv.getContext('2d');
  const f = state.floor;
  if (!f) return;
  const xMin = -3.9, xMax = 5.3, yMin = -3.15, yMax = 0.75;
  const s = Math.min(cv.width / (xMax - xMin), cv.height / (yMax - yMin));
  const X = (x) => (x - xMin) * s;
  const Y = (y) => cv.height - (y - yMin) * s;
  ctx.clearRect(0, 0, cv.width, cv.height);
  // rack and its aisle
  const rk = f.rack;
  ctx.fillStyle = '#2b3442';
  ctx.fillRect(X(rk.x0), Y(rk.y0 + rk.depth), rk.width * s, rk.depth * s);
  ctx.strokeStyle = '#3d4a60';
  for (let i = 0; i <= 10; i++) {
    const x = X(rk.x0 + (rk.width * i) / 10);
    ctx.beginPath();
    ctx.moveTo(x, Y(rk.y0));
    ctx.lineTo(x, Y(rk.y0 + rk.depth));
    ctx.stroke();
  }
  ctx.strokeStyle = '#555';
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  ctx.moveTo(X(f.io_x - 0.4), Y(state.rail_y));
  ctx.lineTo(X(rk.x0 + rk.width + 0.3), Y(state.rail_y));
  ctx.stroke();
  ctx.setLineDash([]);
  // lanes and stations
  ctx.strokeStyle = '#4b5567';
  ctx.lineWidth = 3;
  for (const [x0, y0, x1, y1] of f.edges) {
    ctx.beginPath();
    ctx.moveTo(X(x0), Y(y0));
    ctx.lineTo(X(x1), Y(y1));
    ctx.stroke();
  }
  ctx.lineWidth = 1;
  ctx.font = '12px system-ui';
  ctx.textAlign = 'center';
  for (const n of f.nodes) {
    ctx.fillStyle = '#2f6fde';
    ctx.beginPath();
    ctx.arc(X(n.x), Y(n.y), 5, 0, 2 * Math.PI);
    ctx.fill();
    const label = STATIONS[n.name] ?? n.name;
    if (label) {
      ctx.fillStyle = '#c6cbd6';
      ctx.fillText(label, X(n.x), Y(n.y) + 18);
    }
  }
  // the stacker on its rail
  const st = state.stacker;
  if (st) {
    ctx.fillStyle = st.mode === 4 ? '#e5484d' : '#f5d33a';
    ctx.fillRect(X(st.x) - 0.15 * s, Y(state.rail_y) - 0.15 * s, 0.3 * s, 0.3 * s);
  }
  // the rover
  const a = state.amr;
  if (a) {
    ctx.save();
    ctx.translate(X(a.x), Y(a.y));
    ctx.rotate(-a.yaw);
    ctx.fillStyle = a.mode === 2 ? '#d9822b' : '#3a4659';
    ctx.strokeStyle = '#9fb3d1';
    ctx.fillRect(-0.25 * s, -0.225 * s, 0.5 * s, 0.45 * s);
    ctx.strokeRect(-0.25 * s, -0.225 * s, 0.5 * s, 0.45 * s);
    if (a.box) {
      ctx.fillStyle = '#4aa3ff';
      ctx.fillRect(-0.15 * s, -0.2 * s, 0.3 * s, 0.4 * s);
    }
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.moveTo(0.25 * s, 0);
    ctx.lineTo(0.12 * s, -0.08 * s);
    ctx.lineTo(0.12 * s, 0.08 * s);
    ctx.fill();
    ctx.restore();
  }
}

// ---------------- text ----------------

// Names come from people (inbound box names): never as markup.
function esc(s) {
  return String(s ?? '').replace(/[&<>"']/g, (ch) =>
    ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch]));
}

function fmtTime(t) {
  return new Date(t * 1000).toLocaleTimeString('az');
}

function render() {
  const k = state.kpi || {};
  $('kStored').textContent = k.stored ?? '—';
  $('kFree').textContent = k.free ?? '—';
  $('kDone').textContent = k.done_hour ?? '—';
  $('kRate').textContent = k.per_hour ?? '—';
  $('kCycle').textContent = k.cycle_s || '—';
  const st = state.stacker;
  if (st) {
    setChip('stackerChip', 'Rəf robotu: ' + (STACKER_MODES[st.mode] || st.mode) + (st.carrying ? ` (${st.item})` : ''),
      st.mode === 4 ? 'bad' : st.mode === 0 ? '' : 'ok');
    if (st.mode === 4 && st.fault) $('stackerChip').title = st.fault;
  }
  const a = state.amr;
  if (a) {
    const where = STATIONS[a.station] || a.station;
    setChip('amrChip', `Rover: ${AMR_MODES[a.mode] || a.mode}${where ? ' · ' + where : ''}${a.box ? ' · ' + a.item : ''}`,
      a.mode === 4 ? 'bad' : a.mode === 2 ? 'warn' : a.mode === 0 ? '' : 'ok');
  }
  $('step').textContent = state.running
    ? `#${state.running.id} ${state.running.type === 'inbound' ? 'giriş' : 'çıxış'} ${state.running.item}: ${state.running.step}`
    : state.step;
  if (document.activeElement !== $('auto')) $('auto').checked = !!state.auto;
  // The operator's part: the box on the rover at receiving, off it at dispatch.
  const ask = state.confirm || '';
  $('confirmBox').hidden = !ask;
  if (ask) {
    const item = state.running ? state.running.item : '';
    $('confirmText').textContent = ask === 'load'
      ? `Qəbul nöqtəsi: ${item} qutusunu rover-in üstünə qoyun, sonra təsdiqləyin.`
      : `Göndəriş nöqtəsi: ${item} qutusunu rover-in üstündən götürün, sonra təsdiqləyin.`;
    $('confirmBtn').textContent = ask === 'load' ? 'Qutu qoyuldu' : 'Qutu götürüldü';
  }
  renderOrders();
  renderEvents();
  drawRack();
  drawFloor();
  const n = state.notice;
  if (n && n.t && n.t !== lastNotice) {
    lastNotice = n.t;
    const t = $('toast');
    t.textContent = n.text;
    t.className = 'toast' + (n.ok ? '' : ' bad');
    clearTimeout(t._timer);
    t._timer = setTimeout(() => t.classList.add('hidden'), 3500);
  }
}

function renderOrders() {
  const rows = [];
  const add = (o, cls) => {
    const dur = o.finished ? (o.finished - o.started).toFixed(1) + ' s'
      : o.started ? ((state.t - o.started).toFixed(0) + ' s…') : '';
    const cell = o.column >= 0 ? `${o.column},${o.level}` : '';
    const note = o.state === 'running' ? o.step : o.message;
    const cancel = o.state === 'queued' ? `<button class="small" data-cancel="${o.id}">Ləğv</button>` : '';
    rows.push(`<tr class="${cls}"><td>${Number(o.id)}</td><td>${o.type === 'inbound' ? 'giriş' : 'çıxış'}</td>` +
      `<td>${esc(o.item)}</td><td class="state-${esc(o.state)}">${esc(STATES[o.state] || o.state)}</td>` +
      `<td>${cell}</td><td>${dur}</td><td>${esc(note)}</td><td>${cancel}</td></tr>`);
  };
  if (state.running) add(state.running, 'running');
  for (const o of state.queue || []) add(o, '');
  for (const o of state.history || []) add(o, '');
  $('orders').innerHTML = rows.join('') || '<tr><td colspan="8">Sifariş yoxdur</td></tr>';
}

function renderEvents() {
  $('events').innerHTML = (state.events || [])
    .map(([t, text]) => `<li><time>${fmtTime(t)}</time>${esc(text)}</li>`).join('');
}

$('orders').addEventListener('click', (ev) => {
  const id = ev.target.dataset.cancel;
  if (id) send('cancel', { id: Number(id) });
});
$('inBtn').addEventListener('click', () => {
  send('inbound', { item: $('inItem').value.trim() });
  $('inItem').value = '';
});
$('outBtn').addEventListener('click', () => {
  const item = $('outItem').value.trim();
  if (item) send('outbound', { item });
  $('outItem').value = '';
});
$('auto').addEventListener('change', () => send('auto', { on: $('auto').checked }));
$('confirmBtn').addEventListener('click', () => send('confirm'));

connect();
