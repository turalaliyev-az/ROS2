'use strict';

const $ = (id) => document.getElementById(id);

let ws = null;
let state = null;

function load(key, fallback) {
  try {
    const v = localStorage.getItem(key);
    return v === null ? fallback : JSON.parse(v);
  } catch (e) {
    return fallback;
  }
}

function save(key, value) {
  try {
    localStorage.setItem(key, JSON.stringify(value));
  } catch (e) { /* private mode: not remembered, still works */ }
}

// ======================= connection =======================

function connect() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.onopen = () => $('offline').classList.add('hidden');
  ws.onclose = () => {
    $('offline').classList.remove('hidden');
    setTimeout(connect, 1500);
  };
  ws.onerror = () => ws.close();
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.t === 'state') {
      state = msg;
      render();
    } else if (msg.t === 'event') {
      toast(msg.text, msg.level);
    }
  };
}

function send(cmd, args = {}, quiet = false) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ cmd, ...args }));
    return true;
  }
  if (!quiet) toast('Robotla əlaqə yoxdur', 'error');
  return false;
}

function toast(text, level = 'info') {
  const el = document.createElement('div');
  el.className = `toast ${level}`;
  el.textContent = text;
  $('toasts').appendChild(el);
  setTimeout(() => el.remove(), 5000);
}

// ======================= dialogs =======================
// In-page replacements for confirm()/prompt(), which some phone browsers
// (in-app browsers of QR scanner apps) silently answer with "cancel".

let modalResolve = null;

function openModal(text, { okLabel = 'Bəli', danger = false, input = null } = {}) {
  return new Promise((resolve) => {
    if (modalResolve) modalResolve(null);
    modalResolve = resolve;
    $('modalText').textContent = text;
    const inp = $('modalInput');
    inp.classList.toggle('hidden', input === null);
    if (input !== null) {
      inp.value = '';
      inp.placeholder = input;
    }
    const ok = $('modalOk');
    ok.textContent = okLabel;
    ok.className = danger ? 'danger' : 'primary';
    $('modal').classList.remove('hidden');
    if (input !== null) setTimeout(() => inp.focus(), 50);
  });
}

function closeModal(value) {
  $('modal').classList.add('hidden');
  const resolve = modalResolve;
  modalResolve = null;
  if (resolve) resolve(value);
}

$('modalOk').addEventListener('click', () => {
  const inp = $('modalInput');
  closeModal(inp.classList.contains('hidden') ? true : inp.value.trim());
});
$('modalCancel').addEventListener('click', () => closeModal(null));
$('modal').addEventListener('click', (e) => { if (e.target === $('modal')) closeModal(null); });
$('modalInput').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('modalOk').click(); });

const ask = async (text, opts) => (await openModal(text, opts)) === true;
const askText = (text, placeholder) => openModal(text, { okLabel: 'Saxla', input: placeholder });

// ======================= tabs =======================

let addressTimer = null;

function showTab(name) {
  document.querySelectorAll('.tab').forEach((t) => t.classList.toggle('active', t.id === `tab-${name}`));
  document.querySelectorAll('.tabbar button').forEach((b) => b.classList.toggle('on', b.dataset.tab === name));
  if (name === 'map') resizeCanvas();
  clearInterval(addressTimer);
  if (name === 'settings') {
    showAddresses();
    addressTimer = setInterval(showAddresses, 4000);
  }
  camLoop();
}

// The robot's addresses: its IP changes with every Wi-Fi, <hostname>.local
// does not (and the key cookie is kept per address).
async function showAddresses() {
  try {
    const s = await (await fetch('/qr.json', { cache: 'no-store' })).json();
    $('lanUrls').textContent = s.urls.join(' · ') || '—';
    const stableHost = s.stable ? new URL(s.stable).host : null;
    $('stableUrl').textContent = s.stable || 'yoxdur (avahi-daemon işləmir)';
    const here = stableHost && location.host === stableHost;
    $('stableLink').classList.toggle('hidden', !stableHost || here);
    $('stableNote').textContent = here
      ? 'Bu səhifə artıq sabit ünvandadır: əlfəcinə əlavə edin, istənilən Wi-Fi-da açılacaq (telefon robotla eyni Wi-Fi-da olmalıdır).'
      : 'Robot başqa Wi-Fi-a qoşulanda IP ünvanı dəyişir. Sabit ünvan bütün şəbəkələrdə eynidir: düyməni bir dəfə basın və açılan səhifəni əlfəcinə əlavə edin. Telefon robotla eyni Wi-Fi-da olmalıdır.';
    showWifi(s.wifi);
  } catch (e) {
    $('lanUrls').textContent = '—';
  }
}

// The robot's own Wi-Fi (rover-wifi service): one card, refreshed with the
// addresses while the settings tab is open.
let wifiInfo = null;

function wifiNowText(w) {
  if (!w) return 'Wi-Fi idarəsi işləmir: rover-wifi xidməti quraşdırılmayıb və ya dayanıb.';
  let text;
  if (w.link === 'robot') {
    text = `Robotun öz Wi-Fi-ı açıqdır: ${w.ssid} (kanal ${w.channel}), qoşulan telefon: ${w.phones}. Laptopun Wi-Fi interneti yoxdur.`;
  } else if (w.link === 'site') {
    text = `Robot "${w.site}" şəbəkəsinə qoşulub, öz Wi-Fi-ı bağlıdır.`;
    if (w.by_hand) text += ' Rejim "həmişə öz Wi-Fi-ı"dır, amma laptopda bu şəbəkə əl ilə seçilib.';
  } else if (w.link === 'off') {
    text = 'Laptopun Wi-Fi-ı söndürülüb və ya Wi-Fi kartı tapılmadı.';
  } else if (w.starts_in !== null) {
    text = `Tanış Wi-Fi-a qoşulmayıb: robotun öz Wi-Fi-ı ${w.starts_in} saniyəyə açılır.`;
  } else {
    text = 'Wi-Fi bağlantısı qurulur…';
  }
  return w.error ? `${text} Son xəta: ${w.error}` : text;
}

function showWifi(w) {
  wifiInfo = w;
  $('wifiNow').textContent = wifiNowText(w);
  document.querySelectorAll('#wifiModes button').forEach((b) => {
    b.classList.toggle('on', !!w && b.dataset.wifi === w.mode);
    b.disabled = !w;
  });
  $('wifiModeNote').textContent = !w ? ''
    : w.mode === 'robot'
      ? 'Telefon hər yerdə robotun şəbəkəsinə qoşulur: müştəri Wi-Fi-ı telefonları bir-birindən ayıranda da işləyir. Laptopun Wi-Fi interneti olmur.'
      : 'Tanış Wi-Fi varsa ona qoşulur (laptopda internet qalır). 45 saniyədə heç birinə qoşula bilməsə, öz Wi-Fi-ını açır və yenidən axtarmağı əmr edənə qədər onda qalır.';
  $('wifiSsid').textContent = w ? w.ssid : '—';
  $('wifiPass').textContent = w ? w.password : '—';
  const panelHere = w && location.hostname === w.address;
  $('wifiPanel').classList.toggle('hidden', !w || panelHere);
  if (w) $('wifiPanel').href = w.panel;
  $('wifiProbe').classList.toggle('hidden', !w || w.link !== 'robot' || w.mode !== 'auto');
  $('wifiQrBtn').disabled = !w;
  if (!w) $('wifiQr').classList.add('hidden');
}

document.querySelectorAll('#wifiModes button').forEach((b) => {
  b.addEventListener('click', async () => {
    const w = wifiInfo;
    const mode = b.dataset.wifi;
    if (!w || (mode === w.mode && !(mode === 'robot' && w.link !== 'robot'))) return;
    const text = mode === 'robot'
      ? `Robot öz Wi-Fi-ını açacaq: ${w.ssid} (parol: ${w.password}). Laptop indiki şəbəkədən ayrılacaq və bu səhifə əlaqəni itirəcək. Telefonun Wi-Fi ayarlarında ${w.ssid} şəbəkəsini seçin, sonra bu səhifədə "Paneli robotun Wi-Fi-ında aç" düyməsini basın.`
      : 'Robot öz Wi-Fi-ını bağlayıb tanış Wi-Fi axtaracaq, telefon əlaqəni itirəcək. Tapsa, telefonu da həmin şəbəkəyə qoşun və paneli sabit ünvanla açın. 45 saniyədə tapmasa, robotun Wi-Fi-ı yenidən açılacaq.';
    if (await ask(text, { okLabel: 'Keç' })) send('wifi', { mode });
  });
});

$('wifiProbe').addEventListener('click', async () => {
  if (await ask('Robot öz Wi-Fi-ını bağlayıb tanış Wi-Fi axtaracaq, telefon əlaqəni itirəcək. 45 saniyədə tapmasa, robotun Wi-Fi-ı yenidən açılacaq.', { okLabel: 'Axtar' })) {
    send('wifi', { probe: true });
  }
});

$('wifiQrBtn').addEventListener('click', () => {
  const img = $('wifiQr');
  const show = img.classList.contains('hidden');
  if (show) img.src = `/qr.svg?what=wifi&t=${Date.now()}`;
  img.classList.toggle('hidden', !show);
});

document.querySelectorAll('.tabbar button').forEach((b) => {
  b.addEventListener('click', () => showTab(b.dataset.tab));
});

document.querySelectorAll('[data-goto-tab]').forEach((b) => {
  b.addEventListener('click', () => {
    showTab(b.dataset.gotoTab);
    if (b.dataset.tool) setTool(b.dataset.tool);
  });
});

// ======================= status rendering =======================

const MODE_NAMES = { navigation: 'Naviqasiya', mapping: 'Xəritələmə', idle: 'Gözləmə' };
const MODE_STATES = { ready: 'hazır', starting: 'başladılır…', waiting: 'motor və lidar gözlənilir…',
                      localizing: 'mövqe yoxlanılır…', error: 'xəta', idle: '' };

function exploreText(s) {
  if (s.explore_pending) return 'xəritələmə hazır olan kimi başlayacaq…';
  const status = s.explorer.on ? s.explorer.status : '';
  if (!status) return 'dayanıb';
  if (status === 'starting' || status === 'waiting for navigation') return 'başlayır…';
  if (status === 'looking around') return 'ətrafa baxır (yerində dönür)';
  if (status === 'returning home') return 'başlanğıca qayıdır';
  if (status === 'done') return 'bitdi';
  const m = status.match(/exploring \((\d+)/);
  if (m) return `kəşf edir (${m[1]} açıq sərhəd)`;
  if (status === 'exploring') return 'kəşf edir';
  return status;
}

const fmt = (v) => v.toFixed(2);
const deg = (rad) => Math.round((rad * 180) / Math.PI);

let lastTablesJson = '';
let lastMapsJson = '';

function render() {
  const s = state;
  const pill = $('modePill');
  const stateText = MODE_STATES[s.mode_state] || '';
  pill.textContent = `${MODE_NAMES[s.mode] || s.mode}${stateText ? ' · ' + stateText : ''}`;
  pill.className = 'pill ' + ({ ready: 'ok', starting: 'warn', waiting: 'warn', localizing: 'warn',
                                 error: 'bad' }[s.mode_state] || '');

  $('sEsp').classList.toggle('on', s.sensors.esp32);
  $('sLidar').classList.toggle('on', s.sensors.lidar);
  $('sCam').classList.toggle('on', s.sensors.camera);

  renderBattery(s);
  renderStop(s);
  renderGuard(s);
  renderOrientation(s);

  const locBad = s.mode === 'navigation' && s.mode_state === 'ready' &&
    (!s.loc_confirmed || (s.loc && s.loc.std_xy > 0.35));
  $('locWarn').classList.toggle('hidden', !locBad);

  const nav = s.nav;
  $('navBar').classList.toggle('hidden', !nav.active);
  if (nav.active) {
    let detail = '';
    if ((nav.kind === 'goto' || nav.kind === 'home') && nav.remaining != null) {
      detail = ` — ${nav.remaining.toFixed(1)} m qaldı`;
    }
    const way = s.tracks && s.tracks.run;
    if (nav.kind === 'track' && way) detail = ` — ${way.done.toFixed(1)} / ${way.length.toFixed(1)} m`;
    if (nav.kind === 'route') detail = ` — nöqtə ${Math.min(nav.current + 1, nav.total)}/${nav.total}`;
    const tr = s.traverse;
    if (tr && tr.points.length > 1) {
      // The straight legs it follows; drawn again only when an obstacle came onto them.
      detail += ` · travers ${tr.points.length - 1} xətt, ${tr.length.toFixed(1)} m` +
        (tr.redrawn ? ` (maneəyə görə ${tr.redrawn} dəfə yenidən çəkildi)` : '');
    }
    $('navText').textContent = nav.text + detail;
  }
  if (s.recovery) {
    $('navBar').classList.remove('hidden');
    $('navText').textContent = `Təkər ilişdi: geri çəkilir, maneə yan keçiləcək (cəhd ${s.recovery.attempts}/3)`;
  }
  trackGoal(s);
  renderGoalBar(s);
  const changes = s.map_changes;
  $('learnedText').textContent = changes ? String(changes.learned.length) : '—';
  $('bumpsText').textContent = changes ? String(changes.bumps.length) : '—';
  $('homeBtn').classList.toggle('on', nav.active && nav.kind === 'home');

  $('velText').textContent = `${s.velocity[0].toFixed(2)} m/s · ${s.velocity[1].toFixed(2)} rad/s`;
  const near = s.nearest;
  let nearText = 'Ən yaxın maneə: —';
  if (near && near.dist != null) {
    nearText = `Ən yaxın maneə: ${near.dist.toFixed(2)} m · ${near.where} (${near.source === 'camera' ? 'kamera' : 'lidar'})`;
  } else if (near && near.sensors && (near.sensors.lidar || near.sensors.camera)) {
    nearText = 'Ən yaxın maneə: yaxında yoxdur';
  }
  $('nearText').textContent = nearText;
  // Camera and lidar disagree on the same surfaces: the camera's position needs measuring.
  const calib = near && near.calib;
  const off = calib && calib.n >= 200 && Math.max(Math.abs(calib.along), Math.abs(calib.across)) > 0.04;
  $('calibWarn').classList.toggle('hidden', !off);
  if (off) {
    $('calibWarn').textContent = `Kamera ilə lidar eyni səthə fərqli məsafə göstərir `
      + `(irəli ${(calib.along * 100).toFixed(0)} sm, yana ${(calib.across * 100).toFixed(0)} sm): `
      + 'robot profilində kameranın yerini yoxlayın (Ayarlar → Robot).';
  }
  // Damaged data files, a camera that is not where the profile has it.
  $('dataWarn').classList.toggle('hidden', !(s.warnings || []).length);
  $('dataWarn').textContent = (s.warnings || []).join('\n');
  syncSlider('navSpeed', 'navVal', s.speed.nav, s.speed.nav_range, mps);
  syncSlider('manualSpeed', 'manualVal', s.speed.manual, s.speed.manual_range, mps);
  syncSlider('autoHomeLevel', 'autoHomeVal', s.auto_home.level, [10, 60], (v) => `${v}%`);
  if (!sliderBusy.autoHome) $('autoHome').checked = s.auto_home.on;

  const home = s.home;
  $('homeText').textContent = home
    ? `x ${fmt(home.x)}, y ${fmt(home.y)}, ${deg(home.yaw)}°`
    : (s.mode === 'mapping' ? 'xəritələmə zamanı istifadə olunmur' : 'təyin edilməyib');

  // mapping tab
  const mapping = s.mode === 'mapping';
  const mappingReady = mapping && s.mode_state === 'ready';
  $('mapStartCard').classList.toggle('hidden', mapping);
  $('mappingCard').classList.toggle('hidden', !mapping);
  $('mappingState').textContent = stateText || '—';
  $('exploreText').textContent = exploreText(s);
  $('exploreOn').disabled = !mappingReady || s.explorer.on || s.explore_pending;
  $('exploreOff').disabled = !s.explorer.on && !s.explore_pending;
  $('saveMap').disabled = !mappingReady;
  $('mapName').disabled = !mappingReady;
  $('modeText').textContent = MODE_NAMES[s.mode] + (stateText ? ` (${stateText})` : '');

  $('locText').textContent = s.loc
    ? `±${s.loc.std_xy.toFixed(2)} m, ±${s.loc.std_yaw.toFixed(0)}°${s.loc_confirmed ? '' : ' (təsdiqlənməyib)'}`
    : (s.mode === 'navigation' ? 'gözlənilir' : 'naviqasiya rejimində deyil');
  $('activeMapText').textContent = s.active_map || '—';
  $('robotPending').classList.toggle('hidden', !(s.robot && s.robot.pending_restart));
  renderMount(s);
  renderPerception(s);
  renderOrders(s);
  renderTracks(s);
  renderPoints(s);

  const tablesJson = JSON.stringify(s.tables);
  if (tablesJson !== lastTablesJson) {
    lastTablesJson = tablesJson;
    renderTables();
  }
  const mapsJson = JSON.stringify([s.maps, s.active_map]);
  if (mapsJson !== lastMapsJson) {
    lastMapsJson = mapsJson;
    renderMaps();
  }

  if (view.follow && s.pose) {
    view.cx = s.pose.x;
    view.cy = s.pose.y;
  }
  maybeLoadMap();
  requestDraw();
}

function renderBattery(s) {
  const r = s.robot_battery;
  $('robotBatt').classList.toggle('hidden', !r);
  $('robotBatt').classList.toggle('low', !!r && r.low);
  $('robotBatt').textContent = r ? `${r.volts.toFixed(1)} V` : '';
  $('robotBattDetail').textContent = !r ? 'ölçülmür' :
    `${r.volts.toFixed(1)} V${r.low ? ' · azalıb, şarja qoyun' : ''}`;
  const b = s.battery;
  $('battery').classList.toggle('hidden', !b);
  if (!b) {
    $('battDetail').textContent = 'tapılmadı';
    return;
  }
  $('battText').textContent = `${b.percent}%`;
  const fill = $('battFill');
  fill.style.width = `${Math.max(6, Math.min(100, b.percent))}%`;
  let cls = '';
  if (b.plugged) cls = 'chg';
  else if (b.percent <= s.auto_home.level) cls = 'low';
  else if (b.percent <= s.auto_home.level + 15) cls = 'mid';
  fill.className = `batt-fill ${cls}`;
  $('battery').classList.toggle('plugged', b.plugged);
  $('battDetail').textContent = `${b.percent}% · ${b.plugged ? 'şarjdadır' : 'batareyadan işləyir'}`;
}

// ======================= sliders =======================

const sliderBusy = {};

function syncSlider(id, labelId, value, range, label) {
  const el = $(id);
  el.min = range[0];
  el.max = range[1];
  if (!sliderBusy[id]) el.value = value;
  $(labelId).textContent = label(Number(el.value));
}

function bindSlider(id, labelId, onChange, label) {
  const el = $(id);
  el.addEventListener('input', () => {
    sliderBusy[id] = true;
    $(labelId).textContent = label(Number(el.value));
  });
  el.addEventListener('change', () => {
    onChange(Number(el.value));
    setTimeout(() => { sliderBusy[id] = false; }, 800);
  });
}
const mps = (v) => `${v.toFixed(2)} m/s · ${(v * 3.6).toFixed(1)} km/saat`;
bindSlider('navSpeed', 'navVal', (v) => send('speed', { nav: v }), mps);
bindSlider('manualSpeed', 'manualVal', (v) => send('speed', { manual: v }), mps);
bindSlider('autoHomeLevel', 'autoHomeVal', (v) => send('auto_home', { level: v }), (v) => `${v}%`);

// ======================= map canvas =======================

const canvas = $('map');
const ctx = canvas.getContext('2d');
const view = { scale: 50, cx: 0, cy: 0, follow: true };
let cw = 0;
let ch = 0;
let mapImg = null;
let mapMeta = null;
let mapVersion = -1;
let mapLoading = false;
let lastMapLoad = 0;
let drawQueued = false;
let showScan = load('showScan', true);

let tool = 'view';
let routePoints = [];
let dragPreview = null; // {x, y, yaw} while placing with a drag

function resizeCanvas() {
  const r = canvas.getBoundingClientRect();
  if (!r.width) return;
  const dpr = window.devicePixelRatio || 1;
  cw = r.width;
  ch = r.height;
  canvas.width = Math.round(cw * dpr);
  canvas.height = Math.round(ch * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  requestDraw();
}
window.addEventListener('resize', resizeCanvas);
// Banners appearing/disappearing change the map area without a window resize.
new ResizeObserver(resizeCanvas).observe(canvas);

const w2s = (x, y) => [cw / 2 + (x - view.cx) * view.scale, ch / 2 - (y - view.cy) * view.scale];
const s2w = (px, py) => [view.cx + (px - cw / 2) / view.scale, view.cy - (py - ch / 2) / view.scale];

function maybeLoadMap() {
  const m = state && state.map;
  if (!m) {
    mapImg = null;
    mapMeta = null;
    mapVersion = -1;
    return;
  }
  if (m.version === mapVersion || mapLoading) return;
  // SLAM republishes the map every few seconds; no need to refetch faster.
  if (mapImg && Date.now() - lastMapLoad < 2000) return;
  mapLoading = true;
  const img = new Image();
  img.onload = () => {
    const first = !mapImg;
    mapImg = img;
    mapMeta = m;
    mapVersion = m.version;
    mapLoading = false;
    lastMapLoad = Date.now();
    if (first && !(view.follow && state.pose)) fitMap();
    requestDraw();
  };
  img.onerror = () => {
    mapLoading = false;
    lastMapLoad = Date.now();
  };
  img.src = `/api/map.png?v=${m.version}`;
}

function fitMap() {
  if (!mapMeta || !cw) return;
  const wm = mapMeta.width * mapMeta.resolution;
  const hm = mapMeta.height * mapMeta.resolution;
  view.scale = Math.min(cw / wm, ch / hm) * 0.95;
  view.cx = mapMeta.ox + wm / 2;
  view.cy = mapMeta.oy + hm / 2;
}

function requestDraw() {
  if (drawQueued) return;
  drawQueued = true;
  requestAnimationFrame(() => {
    drawQueued = false;
    draw();
  });
}

function drawArrow(x, y, yaw, color, len = 0.35) {
  const [sx, sy] = w2s(x, y);
  const [ex, ey] = w2s(x + Math.cos(yaw) * len, y + Math.sin(yaw) * len);
  ctx.strokeStyle = color;
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(sx, sy);
  ctx.lineTo(ex, ey);
  ctx.stroke();
}

function drawMarker(x, y, color, label, r = 8) {
  const [sx, sy] = w2s(x, y);
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(sx, sy, r, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = '#fff';
  ctx.lineWidth = 2;
  ctx.stroke();
  if (label) {
    ctx.font = 'bold 13px system-ui';
    ctx.lineWidth = 3;
    ctx.strokeStyle = 'rgba(0,0,0,.75)';
    ctx.strokeText(label, sx + 11, sy - 9);
    ctx.fillStyle = '#fff';
    ctx.fillText(label, sx + 11, sy - 9);
  }
}

function drawPoints(flat, color) {
  if (!flat || !flat.length) return;
  ctx.fillStyle = color;
  const size = Math.max(2.5, Math.min(5, view.scale * 0.04));
  for (let i = 0; i < flat.length; i += 2) {
    const [sx, sy] = w2s(flat[i], flat[i + 1]);
    ctx.fillRect(sx - size / 2, sy - size / 2, size, size);
  }
}

// ---------- the goal sent from the map: marker, trail, result ----------
// The marker stays at the tapped spot while the robot drives there and after
// it stops, with how far from it the robot ended (by its own localization:
// check that the red lidar points sit on the map's walls).

let goalTrail = { id: null, points: [] };   // where the robot drove for this goal
let dismissedGoal = null;                   // result hidden with ✕ (until the next goal)
const GOAL_COLORS = { active: '#e11d48', reached: '#16a34a', failed: '#dc2626', canceled: '#6b7280' };

function shownGoal(s) {
  if (s.nav.active && s.nav.goal) return { ...s.nav.goal, status: 'active', remaining: s.nav.remaining };
  if (s.last_goal && s.last_goal.id !== dismissedGoal) return s.last_goal;
  return null;
}

function trackGoal(s) {
  const g = s.nav.goal;
  if (!g) return;
  if (goalTrail.id !== g.id) goalTrail = { id: g.id, points: [] };
  if (!s.nav.active || !s.pose) return;
  const pts = goalTrail.points;
  const last = pts[pts.length - 1];
  if (!last || Math.hypot(s.pose.x - last[0], s.pose.y - last[1]) >= 0.05) {
    pts.push([s.pose.x, s.pose.y]);
    if (pts.length > 4000) pts.shift();
  }
}

function goalName(g) {
  return !g.label || g.label.startsWith('(') ? '' : ` (${g.label})`;   // "(x, y)": a place on the map
}

function goalResultText(g, tol) {
  const cm = (m) => `${Math.round(m * 100)} sm`;
  if (g.status === 'reached') {
    if (g.error_m == null) return `Hədəfə çatdı${goalName(g)}`;
    let t = `Hədəfə çatdı${goalName(g)}: hədəfdən ${cm(g.error_m)}`;
    if (g.error_deg != null) t += `, bucaq fərqi ${Math.round(g.error_deg)}°`;
    if (tol) t += ` (Nav2 dözümü ${cm(tol.xy)}, ${Math.round(tol.yaw_deg)}°)`;
    return t;
  }
  if (g.missed && g.missed.length) {
    return `Marşrut tam keçilmədi${goalName(g)}: çatılmayan nöqtələr ${g.missed.join(', ')}` +
      (g.error_m == null ? '' : `; son nöqtədən ${cm(g.error_m)}`);
  }
  const left = g.error_m == null ? '' : `: hədəfə ${g.error_m.toFixed(2)} m qaldı`;
  return (g.status === 'failed' ? 'Hədəfə çatmadı' : 'Ləğv edildi') + goalName(g) + left;
}

function renderGoalBar(s) {
  const g = !s.nav.active && s.last_goal && s.last_goal.id !== dismissedGoal ? s.last_goal : null;
  $('goalBar').classList.toggle('hidden', !g);
  if (!g) return;
  $('goalBar').dataset.status = g.status;
  $('goalText').textContent = goalResultText(g, s.goal_tolerance);
}

$('goalClear').addEventListener('click', () => {
  if (state && state.last_goal) dismissedGoal = state.last_goal.id;
  if (state) render();
});

function goalLabel(g) {
  if (g.status === 'active') return 'Hədəf' + (g.remaining != null ? ` · ${g.remaining.toFixed(1)} m` : '');
  if (g.status === 'reached') return g.error_m == null ? 'Çatdı' : `Çatdı · ${Math.round(g.error_m * 100)} sm`;
  return g.status === 'failed' ? 'Çatmadı' : 'Ləğv edildi';
}

function drawGoal(g, tol) {
  const color = GOAL_COLORS[g.status] || GOAL_COLORS.active;
  if (goalTrail.id === g.id && goalTrail.points.length > 1) {
    ctx.strokeStyle = 'rgba(37,99,235,.85)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    goalTrail.points.forEach(([x, y], i) => {
      const [sx, sy] = w2s(x, y);
      if (i) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy);
    });
    ctx.stroke();
  }
  if (g.route && g.status === 'active') {
    g.route.forEach(([x, y], i) => drawMarker(x, y, '#8b5cf6', String(i + 1)));
  }
  const [sx, sy] = w2s(g.x, g.y);
  // The ring is Nav2's goal tolerance: "reached" means the robot's centre stopped inside it.
  const ring = Math.max(10, (tol ? tol.xy : 0.15) * view.scale);
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.setLineDash([5, 4]);
  ctx.beginPath();
  ctx.arc(sx, sy, ring, 0, Math.PI * 2);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.beginPath();
  for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
    ctx.moveTo(sx + dx * (ring + 7), sy + dy * (ring + 7));
    ctx.lineTo(sx + dx * (ring - 5), sy + dy * (ring - 5));
  }
  ctx.stroke();
  // The heading it should end facing: long enough to stand out from the cross.
  if (g.yaw != null) drawArrow(g.x, g.y, g.yaw, color, Math.max(0.5, (ring + 22) / view.scale));
  if (g.status !== 'active' && g.pose) {
    // Where the robot's centre stopped, joined to the goal.
    const [px, py] = w2s(g.pose.x, g.pose.y);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(px, py);
    ctx.stroke();
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(px, py, 4, 0, Math.PI * 2);
    ctx.fill();
  }
  drawMarker(g.x, g.y, color, goalLabel(g));
}

// Footprint used until the robot profile arrives with the first state.
const FALLBACK_FOOTPRINT = [[0.225, 0.21], [0.225, -0.21], [-0.225, -0.21], [-0.225, 0.21]];

function drawRobot(p) {
  const [sx, sy] = w2s(p.x, p.y);
  const geo = state && state.robot;
  const fp = geo ? geo.footprint : FALLBACK_FOOTPRINT;
  const k = view.scale;
  ctx.save();
  ctx.translate(sx, sy);
  ctx.rotate(-p.yaw);
  // Robot frame on the canvas: x forward -> +x, y left -> -y.
  if (geo) {
    const r = geo.wheel_radius;
    const hw = geo.wheel_width / 2;
    ctx.fillStyle = '#111827';
    for (const w of geo.wheels) ctx.fillRect((w.x - r) * k, (-w.y - hw) * k, 2 * r * k, 2 * hw * k);
  }
  ctx.beginPath();
  fp.forEach(([x, y], i) => (i ? ctx.lineTo(x * k, -y * k) : ctx.moveTo(x * k, -y * k)));
  ctx.closePath();
  ctx.fillStyle = 'rgba(59,130,246,.45)';
  ctx.strokeStyle = '#1d4ed8';
  ctx.lineWidth = 2;
  ctx.fill();
  ctx.stroke();
  const front = Math.max(...fp.map((q) => q[0])) * k;
  const half = Math.max(...fp.map((q) => q[1])) * k;
  const tip = Math.max(front, 10);
  const len = Math.max(front * 0.6, 8);
  ctx.fillStyle = '#fff';
  ctx.beginPath();
  ctx.moveTo(tip, 0);
  ctx.lineTo(tip - len, -Math.max(half * 0.3, 6));
  ctx.lineTo(tip - len, Math.max(half * 0.3, 6));
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function draw() {
  if (!cw) return;
  ctx.fillStyle = '#cdcdcd';
  ctx.fillRect(0, 0, cw, ch);
  if (mapImg && mapMeta) {
    const res = mapMeta.resolution;
    const [x0, y0] = w2s(mapMeta.ox, mapMeta.oy + mapMeta.height * res);
    ctx.imageSmoothingEnabled = view.scale < 20;
    ctx.drawImage(mapImg, x0, y0, mapMeta.width * res * view.scale, mapMeta.height * res * view.scale);
  } else {
    ctx.fillStyle = '#334155';
    ctx.font = '15px system-ui';
    ctx.fillText('Xəritə yüklənir…', 16, ch / 2);
  }
  if (!state) return;

  if (showScan && state.scan) {
    drawPoints(state.scan.camera, '#0891b2');
    drawPoints(state.scan.lidar, '#dc2626');
  }
  drawTracks();
  drawObjects();
  drawSpots();

  for (const [name, t] of Object.entries(state.tables || {})) {
    drawArrow(t.x, t.y, t.yaw, '#b45309', 0.25);
    drawMarker(t.x, t.y, '#f59e0b', name);
  }

  if (state.home) {
    drawArrow(state.home.x, state.home.y, state.home.yaw, '#15803d', 0.3);
    drawMarker(state.home.x, state.home.y, '#16a34a', 'Ev');
  }

  if (routePoints.length) {
    ctx.strokeStyle = '#7c3aed';
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    routePoints.forEach((p, i) => {
      const [sx, sy] = w2s(p.x, p.y);
      if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
    ctx.setLineDash([]);
    routePoints.forEach((p, i) => {
      if (p.yaw != null) drawArrow(p.x, p.y, p.yaw, '#7c3aed', 0.25);
      drawMarker(p.x, p.y, '#8b5cf6', String(i + 1));
    });
  }

  if (dragPreview) {
    drawMarker(dragPreview.x, dragPreview.y, '#16a34a');
    if (dragPreview.yaw != null) drawArrow(dragPreview.x, dragPreview.y, dragPreview.yaw, '#16a34a', 0.5);
  }

  if (state.traverse) drawTraverse(state.traverse);
  if (state.pose) drawRobot(state.pose);
  // Over the robot, so the spot stays visible once it is standing on it.
  const goal = shownGoal(state);
  if (goal) drawGoal(goal, state.goal_tolerance);
}

// ---------- taught ways ----------

const bandCanvas = document.createElement('canvas');

// The line moved `by` metres to its left (negative: right), corners included.
function shiftedLine(line, by) {
  if (!by) return line;
  const legs = line.slice(1).map(([x, y], i) => {
    const [dx, dy] = [x - line[i][0], y - line[i][1]];
    const n = Math.hypot(dx, dy) || 1;
    return [-dy / n, dx / n];
  });
  return line.map(([x, y], i) => {
    const a = legs[Math.max(i - 1, 0)];
    const b = legs[Math.min(i, legs.length - 1)];
    const k = by / Math.max(1 + a[0] * b[0] + a[1] * b[1], 0.5);
    return [x + (a[0] + b[0]) * k, y + (a[1] + b[1]) * k];
  });
}

// A way's corridor: a light band between its two virtual borders.
function drawBand(line, left, right, fill, border) {
  const pts = shiftedLine(line, (left - right) / 2).map(([x, y]) => w2s(x, y));
  const width = (left + right) * view.scale;
  bandCanvas.width = canvas.width;
  bandCanvas.height = canvas.height;
  const b = bandCanvas.getContext('2d');
  b.setTransform(ctx.getTransform());
  b.lineJoin = b.lineCap = 'round';
  b.beginPath();
  pts.forEach(([sx, sy], i) => { if (i) b.lineTo(sx, sy); else b.moveTo(sx, sy); });
  const stroke = (w, style, op) => {
    b.globalCompositeOperation = op;
    b.lineWidth = w;
    b.strokeStyle = style;
    b.stroke();
  };
  stroke(width + 5, border, 'source-over');
  stroke(width, '#000', 'destination-out');   // only the two edges stay
  stroke(width, fill, 'source-over');
  ctx.save();
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.drawImage(bandCanvas, 0, 0);
  ctx.restore();
}

function drawWay(line, color, dash = []) {
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.setLineDash(dash);
  ctx.beginPath();
  line.forEach(([x, y], i) => {
    const [sx, sy] = w2s(x, y);
    if (i) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy);
  });
  ctx.stroke();
  ctx.setLineDash([]);
}

function drawTracks() {
  const all = state.tracks;
  if (!all) return;
  const run = all.run;
  for (const t of all.tracks) {
    if (run && run.name === t.name && run.corridor) continue;
    drawWay(t.line, 'rgba(15,118,110,.75)', [7, 5]);
    const [sx, sy] = w2s(...t.line[0]);
    ctx.fillStyle = '#0f766e';
    ctx.beginPath();
    ctx.arc(sx, sy, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.font = '600 12px system-ui';
    ctx.fillText(t.name, sx + 7, sy - 6);
  }
  if (run && run.corridor) {
    const c = run.corridor;
    drawBand(c.line, c.left, c.right, 'rgba(20,184,166,.18)', '#0f766e');
    drawWay(c.line, '#0f766e', [7, 5]);
  }
  if (all.recording) drawWay(all.recording.line, '#dc2626');
}

// ---------- points put down by driving ----------

const SPOT_R = 11;

function drawSpots() {
  for (const p of (state.points && state.points.list) || []) {
    drawArrow(p.x, p.y, p.yaw, '#1e293b', 0.3);
    drawMarker(p.x, p.y, '#1e293b', spotName(p), SPOT_R);
    const [sx, sy] = w2s(p.x, p.y);
    ctx.fillStyle = '#fff';
    ctx.font = 'bold 12px system-ui';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(p.id, sx, sy + 0.5);
    ctx.textAlign = 'start';
    ctx.textBaseline = 'alphabetic';
  }
}

// The name given to it; its number alone is in the marker already.
function spotName(p) {
  return p.name === `Nöqtə ${p.id}` ? '' : p.name;
}

// The point under a finger at map (x, y), if any.
function spotAt(x, y) {
  const near = ((state && state.points && state.points.list) || [])
    .map((p) => ({ p, d: Math.hypot(p.x - x, p.y - y) * view.scale }))
    .sort((a, b) => a.d - b.d)[0];
  return near && near.d <= SPOT_R + 8 ? near.p : null;
}

// The traverse: the straight legs Nav2 follows to the goal, with their
// corners. Under the robot, over the trail of where it drove.
function drawTraverse(tr) {
  if (!tr.points || tr.points.length < 2) return;
  const pts = tr.points.map(([x, y]) => w2s(x, y));
  ctx.strokeStyle = 'rgba(255,255,255,.9)';
  ctx.lineWidth = 6;
  ctx.beginPath();
  pts.forEach(([sx, sy], i) => { if (i) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy); });
  ctx.stroke();
  // Fuchsia: orange is people, red the lidar, blue the trail driven.
  ctx.strokeStyle = '#c026d3';
  ctx.lineWidth = 3;
  ctx.stroke();
  ctx.fillStyle = '#c026d3';
  for (const [sx, sy] of pts.slice(1, -1)) {
    ctx.beginPath();
    ctx.arc(sx, sy, 5, 0, Math.PI * 2);
    ctx.fill();
  }
}

// ---------- tools ----------

const HINTS = {
  view: '',
  goto: 'Toxunun: robot ora gedəcək. Barmağı sürüşdürsəniz son istiqaməti də verirsiniz.',
  route: 'Nöqtələrə ardıcıl toxunun, sonra aşağıda "Başlat".',
  table: 'Masanın yerinə toxunun (sürüşdürərək istiqamət verin), sonra ad yazın.',
  home: 'Şarj yerinə toxunun və robotun orada baxmalı olduğu tərəfə sürüşdürün.',
  pose: 'Robotun həqiqi yerinə toxunub baxdığı tərəfə sürüşdürün.',
};

function setTool(name) {
  tool = name;
  document.querySelectorAll('#mapTools button').forEach((b) => b.classList.toggle('on', b.dataset.tool === name));
  $('mapHint').textContent = HINTS[name];
  $('routeBar').classList.toggle('hidden', name !== 'route');
  resizeCanvas();
}
document.querySelectorAll('#mapTools button').forEach((b) => b.addEventListener('click', () => setTool(b.dataset.tool)));

function updateRouteBar() {
  $('routeCount').textContent = `${routePoints.length} nöqtə`;
  $('routeStart').disabled = routePoints.length === 0;
}

$('routeClear').addEventListener('click', () => {
  routePoints = [];
  updateRouteBar();
  requestDraw();
});

$('routeStart').addEventListener('click', () => {
  if (!routePoints.length) return;
  const loops = Math.max(0, parseInt($('routeLoops').value || '0', 10));
  if (send('route', { points: routePoints.map((p) => [p.x, p.y, p.yaw]), loops })) {
    routePoints = [];
    updateRouteBar();
    setTool('view');
  }
});

async function place(x, y, yaw) {
  if (tool === 'goto') {
    const spot = yaw == null && spotAt(x, y);
    if (spot) return goToSpot(spot);
    if (await ask(`Robot (${fmt(x)}, ${fmt(y)}) nöqtəsinə getsin?`, { okLabel: 'Get' })) {
      send('goto', { x, y, yaw });
    }
  } else if (tool === 'route') {
    routePoints.push({ x, y, yaw });
    updateRouteBar();
  } else if (tool === 'table') {
    const name = await askText(`Masa adı (${fmt(x)}, ${fmt(y)}):`, 'məs. 5');
    if (name) {
      const yawDeg = yaw == null ? 0 : (yaw * 180) / Math.PI;
      send('table_set', { name, x, y, yaw_deg: yawDeg });
    }
  } else if (tool === 'home') {
    const heading = yaw != null ? yaw : 0;
    if (await ask(`Ev (şarj yeri) bura təyin edilsin? (${fmt(x)}, ${fmt(y)}, ${deg(heading)}°)`)) {
      send('home_set', { x, y, yaw: heading });
      setTool('view');
    }
  } else if (tool === 'pose') {
    const heading = yaw != null ? yaw : (state && state.pose ? state.pose.yaw : 0);
    if (await ask('Robotun mövqeyi bura təyin edilsin?')) send('set_pose', { x, y, yaw: heading });
  }
}

// ---------- gestures: pan, pinch zoom, tap/drag placing ----------

const pointers = new Map();
let gesture = null;

function pinchState() {
  const [a, b] = [...pointers.values()];
  const mx = (a.x + b.x) / 2;
  const my = (a.y + b.y) / 2;
  return { dist: Math.hypot(a.x - b.x, a.y - b.y) || 1, mx, my };
}

canvas.addEventListener('pointerdown', (e) => {
  canvas.setPointerCapture(e.pointerId);
  pointers.set(e.pointerId, { x: e.offsetX, y: e.offsetY });
  if (pointers.size === 2) {
    const p = pinchState();
    const [wx, wy] = s2w(p.mx, p.my);
    gesture = { type: 'pinch', dist0: p.dist, scale0: view.scale, wx, wy };
    dragPreview = null;
  } else if (pointers.size === 1) {
    gesture = {
      type: tool === 'view' ? 'pan' : 'place',
      x0: e.offsetX, y0: e.offsetY, cx0: view.cx, cy0: view.cy, moved: false,
    };
    if (gesture.type === 'place') {
      const [wx, wy] = s2w(e.offsetX, e.offsetY);
      dragPreview = { x: wx, y: wy, yaw: null };
      requestDraw();
    }
  }
});

canvas.addEventListener('pointermove', (e) => {
  if (!pointers.has(e.pointerId)) return;
  pointers.set(e.pointerId, { x: e.offsetX, y: e.offsetY });
  if (!gesture) return;
  if (gesture.type === 'pinch' && pointers.size === 2) {
    const p = pinchState();
    view.scale = Math.min(400, Math.max(4, gesture.scale0 * (p.dist / gesture.dist0)));
    // keep the world point that was under the fingers under the fingers
    view.cx = gesture.wx - (p.mx - cw / 2) / view.scale;
    view.cy = gesture.wy + (p.my - ch / 2) / view.scale;
    setFollow(false);
    requestDraw();
  } else if (gesture.type === 'pan') {
    const dx = e.offsetX - gesture.x0;
    const dy = e.offsetY - gesture.y0;
    if (Math.hypot(dx, dy) > 4) {
      gesture.moved = true;
      setFollow(false);
    }
    view.cx = gesture.cx0 - dx / view.scale;
    view.cy = gesture.cy0 + dy / view.scale;
    requestDraw();
  } else if (gesture.type === 'place' && dragPreview) {
    const dx = e.offsetX - gesture.x0;
    const dy = e.offsetY - gesture.y0;
    if (Math.hypot(dx, dy) > 14) {
      gesture.moved = true;
      dragPreview.yaw = Math.atan2(-dy, dx);
      requestDraw();
    }
  }
});

function endPointer(e) {
  if (!pointers.has(e.pointerId)) return;
  pointers.delete(e.pointerId);
  if (gesture && gesture.type === 'place' && pointers.size === 0 && dragPreview && e.type === 'pointerup') {
    const p = dragPreview;
    dragPreview = null;
    requestDraw();
    place(p.x, p.y, p.yaw);
  }
  if (pointers.size === 0) {
    gesture = null;
    dragPreview = null;
    requestDraw();
  }
}
canvas.addEventListener('pointerup', endPointer);
canvas.addEventListener('pointercancel', endPointer);

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const [wx, wy] = s2w(e.offsetX, e.offsetY);
  view.scale = Math.min(400, Math.max(4, view.scale * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
  view.cx = wx - (e.offsetX - cw / 2) / view.scale;
  view.cy = wy + (e.offsetY - ch / 2) / view.scale;
  setFollow(false);
  requestDraw();
}, { passive: false });

function setFollow(on) {
  view.follow = on;
  $('followBtn').classList.toggle('on', on);
}
$('followBtn').addEventListener('click', () => {
  setFollow(!view.follow);
  if (view.follow && state && state.pose) {
    view.cx = state.pose.x;
    view.cy = state.pose.y;
  }
  requestDraw();
});

function setShowScan(on) {
  showScan = on;
  save('showScan', on);
  $('scanBtn').classList.toggle('on', on);
  $('legend').classList.toggle('hidden', !on);
  requestDraw();
}
$('scanBtn').addEventListener('click', () => setShowScan(!showScan));
setShowScan(showScan);

$('zoomIn').addEventListener('click', () => { view.scale = Math.min(400, view.scale * 1.3); requestDraw(); });
$('zoomOut').addEventListener('click', () => { view.scale = Math.max(4, view.scale / 1.3); requestDraw(); });

// ======================= camera =======================

let camKind = load('camKind', 'color');
let camRunning = false;

function camActive() {
  return camKind !== 'off' && $('tab-manual').classList.contains('active') && !document.hidden;
}

function camMessage(text) {
  $('camMsg').textContent = text;
  $('camMsg').classList.toggle('hidden', !text);
}

async function camFetch() {
  try {
    const r = await fetch(`/api/camera.jpg?kind=${camKind}&t=${Date.now()}`, { cache: 'no-store' });
    if (r.status !== 200) {
      camMessage(state && !state.sensors.camera ? 'Kamera qoşulmayıb' : 'Görüntü yüklənir…');
      return 500;
    }
    const blob = await r.blob();
    const img = $('camImg');
    const old = img.src;
    img.src = URL.createObjectURL(blob);
    if (old.startsWith('blob:')) URL.revokeObjectURL(old);
    camMessage('');
    return 0;
  } catch (e) {
    camMessage('Robotla əlaqə yoxdur');
    return 1000;
  }
}

async function camLoop() {
  if (camRunning || !camActive()) return;
  camRunning = true;
  while (camActive()) {
    const t0 = performance.now();
    const backoff = await camFetch();
    // ~8 pictures a second at most: plenty for driving, light on Wi-Fi.
    const wait = Math.max(backoff, 125 - (performance.now() - t0), 20);
    await new Promise((resolve) => setTimeout(resolve, wait));
  }
  camRunning = false;
}

function setCam(kind) {
  camKind = kind;
  save('camKind', kind);
  document.querySelectorAll('#camSeg button').forEach((b) => b.classList.toggle('on', b.dataset.cam === kind));
  $('depthScale').classList.toggle('hidden', kind !== 'depth');
  const img = $('camImg');
  if (img.src.startsWith('blob:')) URL.revokeObjectURL(img.src);
  img.removeAttribute('src');
  camMessage(kind === 'off' ? 'Kamera görüntüsü söndürülüb' : 'Görüntü yüklənir…');
  camLoop();
}
document.querySelectorAll('#camSeg button').forEach((b) => b.addEventListener('click', () => setCam(b.dataset.cam)));
document.addEventListener('visibilitychange', camLoop);

// ======================= STOP, motion guard, forward direction =======================

// The panel's STOP holds the robot (server and motion_guard) until "Davam et".
function renderStop(s) {
  const held = !!s.operator_stop;
  $('stopBar').classList.toggle('hidden', !held);
  $('stopBtn').classList.toggle('held', held);
  $('pad').classList.toggle('locked', held);
  if (held && pressed.size) stopDrive();
}

const WAY_NAMES = { forward: 'irəli', backward: 'geri', left: 'sola', right: 'sağa' };
const GUARD_SENSORS = {
  lidar: 'lidar', camera: 'kamera', 'lidar+camera': 'lidar + kamera',
  camera_missing: 'kamera görüntüsü yoxdur',
};

// What rover_depth's motion_guard holds back now, and which sensor saw it.
function renderGuard(s) {
  const g = s.guard;
  const el = $('guardText');
  // The guard reports in the robot's frame, whose forward is the buttons'
  // (the camera's side): no translation.
  const blocked = g ? Object.keys(WAY_NAMES).filter((w) => g.blocked && g.blocked[w]) : [];
  // Red buttons: ways held back by an obstacle or a missing sensor; not the
  // STOP (all the buttons are greyed out for that).
  document.querySelectorAll('#pad .padbtn').forEach((b) => {
    b.classList.toggle('blocked', !!g && !g.hold && blocked.includes(b.dataset.way));
  });
  let text;
  let level = '';
  if (!g) {
    text = 'Qoruyucu (motion_guard) cavab vermir: robot hərəkət etməyəcək';
    level = 'bad';
  } else if (g.hold) {
    text = 'STOP basılıb: hərəkət üçün «Davam et»';
    level = 'bad';
  } else if (s.mount) {
    text = 'Robot proqramda yazılandan başqa cür qurulub: yuxarıda «Düzəlt» basın';
    level = 'bad';
  } else if (!g.lidar) {
    text = 'Lidar məlumatı yoxdur: robot hərəkət etmir';
    level = 'bad';
  } else if (blocked.length) {
    text = 'Saxlanır: ' + blocked.map((w) => {
      const by = g.blocked[w];
      return `${WAY_NAMES[w]} (${GUARD_SENSORS[by] || by})`;
    }).join(', ');
    level = 'warn';
  } else {
    text = 'Qoruyucu: bütün istiqamətlər açıqdır' + (g.camera === null ? ' (kamerasız)' : '');
  }
  if (g && g.touching) text += ' · Nəsə robota toxunur: yalnız ondan uzaqlaşmaq olar';
  if (g && g.refused && !g.hold) {
    const [way, by, trim] = g.refused.why.split(':');
    if (WAY_NAMES[way]) {
      text += ` · Son əmr saxlanıldı: ${WAY_NAMES[way]} (${GUARD_SENSORS[by] || by})`
        + (trim ? ', yalnız dönmə buraxıldı' : '');
    }
  }
  el.textContent = text;
  el.className = 'small guardtext' + (level ? ' ' + level : '');
}

// «İrəli» is always the camera's side; the robot profile says which end of
// the drive that is, and motor_bridge turns the drive round for it.
function renderOrientation(s) {
  const d = s.drive || {};
  let text = 'kameranın baxdığı tərəfə';
  if (d.motors_reversed === true) text += ' (kamera ötürücünün arxasındadır: mühərriklər tərs sürülür)';
  if (d.motors_reversed !== null && d.motors_reversed !== undefined &&
      d.profile_reversed !== undefined && d.motors_reversed !== d.profile_reversed) {
    text += ' · Robot quruluşu dəyişib: tətbiq üçün sistemi yenidən başladın';
  }
  $('orientNote').textContent = text;
}

// ======================= drive buttons =======================

// Held buttons (pointer id -> button): several fingers may hold several, so
// forward + left drives a curve. Sent as the 'joy' command the server knows:
// x = turn (right +), y = forward (+).
const pressed = new Map();
let driveTimer = null;

function driveVector() {
  let x = 0;
  let y = 0;
  pressed.forEach((b) => {
    x += Number(b.dataset.x);
    y += Number(b.dataset.y);
  });
  return { x: Math.max(-1, Math.min(1, x)), y: Math.max(-1, Math.min(1, y)) };
}

function stopDrive() {
  pressed.forEach((b) => b.classList.remove('active'));
  pressed.clear();
  if (driveTimer) {
    clearInterval(driveTimer);
    driveTimer = null;
  }
  send('joy', { x: 0, y: 0 }, true);
}

function release(e) {
  const b = pressed.get(e.pointerId);
  if (!b) return;
  pressed.delete(e.pointerId);
  b.classList.remove('active');
  if (!pressed.size) stopDrive();
  else send('joy', driveVector(), true);
}

document.querySelectorAll('#pad .padbtn').forEach((b) => {
  b.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    if (state && state.operator_stop) {
      toast('STOP basılıb: əvvəl «Davam et» basın', 'warn');
      return;
    }
    try {
      b.setPointerCapture(e.pointerId);   // keeps the release even if the finger slides off
    } catch (err) { /* not capturable: the release still comes to the button */ }
    pressed.set(e.pointerId, b);
    b.classList.add('active');
    send('joy', driveVector(), true);
    // The robot stops by itself if these stop arriving (lost Wi-Fi, closed tab).
    if (!driveTimer) driveTimer = setInterval(() => send('joy', driveVector(), true), 100);
  });
  b.addEventListener('pointerup', release);
  b.addEventListener('pointercancel', release);
  b.addEventListener('lostpointercapture', release);
  b.addEventListener('contextmenu', (e) => e.preventDefault());   // long press: no menu
});
document.addEventListener('visibilitychange', () => { if (document.hidden && pressed.size) stopDrive(); });
window.addEventListener('blur', () => { if (pressed.size) stopDrive(); });

// ======================= tables =======================

let tableSel = [];

function renderTables() {
  const tables = (state && state.tables) || {};
  tableSel = tableSel.filter((n) => n in tables);
  const names = Object.keys(tables).sort((a, b) => a.localeCompare(b, 'az', { numeric: true }));
  const list = $('tableList');
  list.innerHTML = '';
  if (!names.length) {
    list.innerHTML = '<p class="muted">Hələ masa yoxdur.</p>';
    return;
  }
  for (const name of names) {
    const t = tables[name];
    const row = document.createElement('div');
    row.className = 'item';
    const idx = tableSel.indexOf(name);

    const check = document.createElement('input');
    check.type = 'checkbox';
    check.checked = idx >= 0;
    check.addEventListener('change', () => {
      if (check.checked) tableSel.push(name);
      else tableSel = tableSel.filter((n) => n !== name);
      renderTables();
    });

    const order = document.createElement('span');
    order.className = 'order';
    order.textContent = idx >= 0 ? String(idx + 1) : '';
    if (idx < 0) order.style.visibility = 'hidden';

    const label = document.createElement('div');
    label.className = 'name';
    const b = document.createElement('b');
    b.textContent = name;
    const small = document.createElement('small');
    small.className = 'muted';
    small.textContent = `x ${fmt(t.x)}, y ${fmt(t.y)}, ${deg(t.yaw)}°`;
    label.append(b, small);

    const go = document.createElement('button');
    go.className = 'small primary';
    go.textContent = 'Get';
    go.addEventListener('click', () => send('goto_table', { name }));

    const del = document.createElement('button');
    del.className = 'small';
    del.textContent = 'Sil';
    del.addEventListener('click', async () => {
      if (await ask(`"${name}" masası silinsin?`, { okLabel: 'Sil', danger: true })) {
        send('table_delete', { name });
      }
    });

    row.append(check, order, label, go, del);
    list.appendChild(row);
  }
}

$('hereBtn').addEventListener('click', () => {
  const name = $('hereName').value.trim();
  if (!name) return toast('Masa adını yazın', 'warn');
  if (send('table_here', { name })) $('hereName').value = '';
});

$('tAdd').addEventListener('click', () => {
  const name = $('tName').value.trim();
  const x = parseFloat($('tX').value);
  const y = parseFloat($('tY').value);
  if (!name || Number.isNaN(x) || Number.isNaN(y)) return toast('Ad, x və y lazımdır', 'warn');
  const yawDeg = parseFloat($('tYaw').value) || 0;
  if (send('table_set', { name, x, y, yaw_deg: yawDeg })) {
    ['tName', 'tX', 'tY', 'tYaw'].forEach((id) => { $(id).value = ''; });
  }
});

$('tRoute').addEventListener('click', () => {
  if (!tableSel.length) return toast('Əvvəlcə masaları seçin', 'warn');
  const loops = Math.max(0, parseInt($('tLoops').value || '0', 10));
  send('route_tables', { names: tableSel, loops });
});

// ======================= delivery orders =======================

const ORDER_STAGE = {
  to_pickup: (o) => `Yükü götürməyə gedir → ${o.from}`,
  loading: (o) => `Robot "${o.from}" yanındadır: yükü qoyun və təsdiqləyin.`,
  to_dropoff: (o) => `Yükü aparır → ${o.to}`,
  handover: (o) => `Robot "${o.to}" yanındadır: alan şəxs kodu yazmalıdır.`,
  taking: () => 'Kod düzgündür: yükü götürün və təsdiqləyin.',
  returning: (o) => `Yük geri aparılır → ${o.from} (${o.message})`,
  unloading: (o) => `Yük geri gətirilib (${o.message}): götürün və təsdiqləyin.`,
};
const ORDER_WAITS = ['loading', 'handover', 'taking', 'unloading'];
const ORDER_ABOARD = ['to_dropoff', 'handover', 'returning'];
const ORDER_END = { done: 'təhvil verildi', canceled: 'ləğv edildi', failed: 'alınmadı' };
let lastOrdersJson = '';
let lastPlacesJson = '';

function orderRow(o, right, detail, bad = false) {
  const row = document.createElement('div');
  row.className = 'item';
  const label = document.createElement('div');
  label.className = 'name';
  const b = document.createElement('b');
  b.textContent = `#${o.id} ${o.from} → ${o.to}`;
  const small = document.createElement('small');
  small.className = bad ? 'bad' : 'muted';
  small.textContent = [detail, o.recipient, o.note].filter(Boolean).join(' · ');
  label.append(b, small);
  row.append(label, ...right);
  return row;
}

function renderOrders(s) {
  const placesJson = JSON.stringify([Object.keys(s.tables), s.mode]);
  if (placesJson !== lastPlacesJson) {
    lastPlacesJson = placesJson;
    const names = Object.keys(s.tables).sort((a, b) => a.localeCompare(b, 'az', { numeric: true }));
    for (const id of ['orderFrom', 'orderTo']) {
      const was = $(id).value;
      $(id).replaceChildren(...['', ...names].map((n) => new Option(n || 'seçin…', n)));
      if (names.includes(was)) $(id).value = was;
    }
  }
  const all = s.orders;
  const now = all && all.open.length && all.open[0].stage !== 'queued' ? all.open[0] : null;
  const paused = !!(all && all.paused);
  $('orderOff').classList.toggle('hidden', !!all);
  $('orderSend').disabled = !all || s.mode !== 'navigation';
  $('orderPaused').classList.toggle('hidden', !paused);
  $('ordersTab').classList.toggle('busy', !!(all && all.open.length));

  // Someone has to do something: said on every tab.
  const waits = now && ORDER_WAITS.includes(now.stage);
  const bar = paused && all.open.length ? `Sifarişlər dayandırılıb: ${all.paused_why}`
    : waits ? `Sifariş #${now.id}. ${ORDER_STAGE[now.stage](now)}` : '';
  $('orderBar').classList.toggle('hidden', !bar || $('tab-orders').classList.contains('active'));
  $('orderBar').classList.toggle('warn', paused);
  $('orderBarText').textContent = bar;

  $('orderNow').classList.toggle('hidden', !now);
  if (paused) $('orderPausedWhy').textContent = all.paused_why;
  if (now) {
    const left = all.wait_left;
    $('orderNowTitle').textContent = `Sifariş #${now.id}: ${now.from} → ${now.to}`;
    $('orderNowText').textContent = ORDER_STAGE[now.stage](now);
    $('orderNowInfo').textContent = [now.recipient, now.note, now.code && `kod ${now.code}`,
      left != null && `${Math.floor(left / 60)}:${String(left % 60).padStart(2, '0')} qalır`,
      all.locked_for > 0 && `kod ${all.locked_for} saniyə bağlıdır`].filter(Boolean).join(' · ');
    $('orderCodeRow').classList.toggle('hidden', now.stage !== 'handover');
    $('orderLoaded').classList.toggle('hidden', now.stage !== 'loading');
    $('orderTaken').classList.toggle('hidden', !(now.stage === 'taking' || now.stage === 'unloading'
      || (paused && ORDER_ABOARD.includes(now.stage))));
    $('orderPause').classList.toggle('hidden', paused);
    $('orderCancel').classList.toggle('hidden',
      !['to_pickup', 'loading', 'to_dropoff', 'handover'].includes(now.stage));
  }

  const listJson = JSON.stringify(all && [all.open, all.past]);
  if (listJson === lastOrdersJson) return;
  lastOrdersJson = listJson;
  const queued = all ? all.open.filter((o) => o.stage === 'queued') : [];
  $('orderQueue').replaceChildren(...queued.map((o) => {
    const code = document.createElement('span');
    code.className = 'code';
    code.textContent = o.code;
    const drop = document.createElement('button');
    drop.className = 'small';
    drop.textContent = 'Ləğv et';
    drop.addEventListener('click', () => send('order_cancel', { id: o.id }));
    return orderRow(o, [code, drop], '');
  }));
  if (!queued.length) $('orderQueue').innerHTML = '<p class="muted">Gözləyən sifariş yoxdur.</p>';
  const past = all ? all.past : [];
  $('orderPast').replaceChildren(...past.map((o) => {
    const at = new Date(o.finished * 1000);
    const time = `${String(at.getHours()).padStart(2, '0')}:${String(at.getMinutes()).padStart(2, '0')}`;
    const end = ORDER_END[o.stage] || o.stage;
    return orderRow(o, [], `${time} · ${end}${o.message && o.message !== end ? ': ' + o.message : ''}`,
      o.stage === 'failed');
  }));
  if (!past.length) $('orderPast').innerHTML = '<p class="muted">Hələ yoxdur.</p>';
}

const orderNow = () => ({ id: state.orders.open[0].id });

$('orderSend').addEventListener('click', () => {
  const from = $('orderFrom').value;
  const to = $('orderTo').value;
  if (!from || !to) return toast('Haradan və hara: ikisini də seçin', 'warn');
  if (from === to) return toast('Götürmə və təhvil yeri eyni ola bilməz', 'warn');
  if (send('order_new', { from, to, recipient: $('orderRecipient').value, note: $('orderNote').value })) {
    $('orderRecipient').value = $('orderNote').value = '';
  }
});
$('orderLoaded').addEventListener('click', () => send('order_loaded', orderNow()));
$('orderTaken').addEventListener('click', () => send('order_taken', orderNow()));
$('orderCodeBtn').addEventListener('click', () => {
  const code = $('orderCode').value.trim();
  if (!/^\d{4}$/.test(code)) return toast('Kod 4 rəqəmdir', 'warn');
  if (send('order_code', { ...orderNow(), code })) $('orderCode').value = '';
});
$('orderCode').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('orderCodeBtn').click(); });
$('orderPause').addEventListener('click', () => send('order_pause'));
$('orderResume').addEventListener('click', () => send('order_resume'));
$('orderCancel').addEventListener('click', async () => {
  const o = state.orders.open[0];
  const aboard = ORDER_ABOARD.includes(o.stage);
  if (await ask(`Sifariş #${o.id} ləğv edilsin?${aboard ? ` Robot yükü "${o.from}" yanına qaytaracaq.` : ''}`,
    { okLabel: 'Sifarişi ləğv et', danger: true })) send('order_cancel', { id: o.id });
});

// ======================= taught ways =======================

let lastTracksJson = '';
let trackBoxShown = false;
const metres = (m) => `${m.toFixed(1)} m`;

function trackButton(text, cls, onClick) {
  const b = document.createElement('button');
  b.className = `small ${cls}`.trim();
  b.textContent = text;
  b.addEventListener('click', onClick);
  return b;
}

function trackRow(t) {
  const row = document.createElement('div');
  row.className = 'item';
  const label = document.createElement('div');
  label.className = 'name';
  const b = document.createElement('b');
  b.textContent = t.name;
  const small = document.createElement('small');
  small.className = 'muted';
  small.textContent = `${metres(t.length)} · ${t.points} nöqtə · sərhəd: sol ${metres(t.left)}, sağ ${metres(t.right)}`;
  label.append(b, small);
  row.append(label,
    trackButton('Get', 'primary', () => send('track_go', { name: t.name, reverse: false })),
    trackButton('Geri', '', () => send('track_go', { name: t.name, reverse: true })),
    trackButton('Sərhəd', '', async () => {
      const text = await askText(`"${t.name}": sol və sağ sərhəd xəttdən neçə metr olsun? İndi ${t.left} və ${t.right}.`, 'məs. 1 0.8');
      if (!text) return;
      const [left, right] = text.replace(/,/g, '.').split(/[^\d.]+/).filter(Boolean).map(Number);
      if (!(left > 0)) return toast('İki rəqəm yazın, məsələn: 1 0.8', 'warn');
      send('track_sides', { name: t.name, left, right: right > 0 ? right : left });
    }),
    trackButton('✕', '', async () => {
      if (await ask(`"${t.name}" yolu silinsin?`, { okLabel: 'Sil', danger: true })) send('track_delete', { name: t.name });
    }));
  return row;
}

function renderTracks(s) {
  const all = s.tracks;
  const rec = all && all.recording;
  const run = all && all.run;
  const unsaved = rec && !rec.on;
  $('trackOff').classList.toggle('hidden', !!all || s.mode === 'mapping');
  $('trackRecord').classList.toggle('hidden', !!rec);
  $('trackRecord').disabled = !all || s.mode !== 'navigation' || s.mode_state !== 'ready' || s.nav.active;
  $('trackSaveBox').classList.toggle('hidden', !unsaved);
  $('legendTrack').classList.toggle('hidden', !(all && (all.tracks.length || rec)));
  if (unsaved) {
    $('trackSaveText').textContent = `Yazıldı: ${rec.points} nöqtə, ${metres(rec.length)}${rec.ended ? ` (${rec.ended})` : ''}. Ad verin və saxlayın.`;
    if (!trackBoxShown) $('trackLeft').value = $('trackRight').value = all.sides.usual;
  }
  trackBoxShown = !!unsaved;

  // What goes on with a way, on every tab.
  let text = '';
  if (rec && rec.on) text = `● Yol yazılır: ${rec.points} nöqtə · ${metres(rec.length)}`;
  else if (run && run.stage === 'stopped') text = `Yol "${run.name}" dayandırılıb (${run.why}): ${metres(run.done)} / ${metres(run.length)}`;
  else if (run && run.stage === 'opening') text = `Yol "${run.name}": virtual sərhədlər qurulur…`;
  else if (run && run.stage === 'waiting') text = `Yol "${run.name}": ${run.why}, bir azdan yenə cəhd edəcək`;
  else if (unsaved) text = `Yazılmış yol saxlanmayıb: ${metres(rec.length)}`;
  const show = (id, on) => $(id).classList.toggle('hidden', !on);
  const stopped = !!run && run.stage === 'stopped';
  const between = !!run && (run.stage === 'opening' || run.stage === 'waiting');
  const saving = !!unsaved && !run;
  show('trackBar', text && !(saving && $('tab-manual').classList.contains('active')));
  $('trackBar').classList.toggle('warn', stopped);
  $('trackBar').classList.toggle('rec', !!(rec && rec.on));
  $('trackBarText').textContent = text;
  show('trackBarFinish', rec && rec.on);
  show('trackBarOpen', saving);
  show('trackBarResume', stopped && !(rec && rec.on));
  show('trackBarClose', stopped && !(rec && rec.on));
  show('trackBarStop', between);

  const json = JSON.stringify(all && all.tracks);
  if (json === lastTracksJson) return;
  lastTracksJson = json;
  $('trackList').replaceChildren(...(all ? all.tracks : []).map(trackRow));
}

$('trackRecord').addEventListener('click', () => send('track_record'));
$('trackBarFinish').addEventListener('click', () => {
  if (send('track_finish')) showTab('manual');
});
$('trackSave').addEventListener('click', () => {
  const name = $('trackName').value.trim();
  const left = Number($('trackLeft').value);
  const right = Number($('trackRight').value);
  if (!name) return toast('Yola ad verin', 'warn');
  if (!(left > 0 && right > 0)) return toast('Sərhədləri metrlə yazın', 'warn');
  if (send('track_save', { name, left, right })) $('trackName').value = '';
});
$('trackDiscard').addEventListener('click', async () => {
  if (await ask('Yazılmış yol silinsin?', { okLabel: 'Sil', danger: true })) send('track_discard');
});
$('trackBarResume').addEventListener('click', () => send('track_resume'));
$('trackBarClose').addEventListener('click', () => send('track_forget'));
$('trackBarStop').addEventListener('click', () => send('cancel'));

// ======================= points put down by driving =======================

let lastPointsJson = '';
let spotsPlaced = 0;

async function goToSpot(p) {
  if (await ask(`Robot "${p.name}" yerinə getsin?`, { okLabel: 'Get' })) send('point_go', { id: p.id });
}

function spotRow(p) {
  const row = document.createElement('div');
  row.className = 'item';
  const label = document.createElement('div');
  label.className = 'name';
  const b = document.createElement('b');
  b.textContent = spotName(p) ? `${p.id}. ${p.name}` : p.name;
  const small = document.createElement('small');
  small.className = 'muted';
  small.textContent = `x ${fmt(p.x)}, y ${fmt(p.y)}, ${deg(p.yaw)}°`;
  label.append(b, small);
  row.append(label,
    trackButton('Get', 'primary', () => send('point_go', { id: p.id })),
    trackButton('Ad', '', async () => {
      const name = await askText(`"${p.name}" üçün yeni ad:`, 'məs. Anbar');
      if (name) send('point_rename', { id: p.id, name });
    }),
    trackButton('✕', '', async () => {
      if (await ask(`"${p.name}" silinsin?`, { okLabel: 'Sil', danger: true })) send('point_delete', { id: p.id });
    }));
  return row;
}

function renderPoints(s) {
  const all = s.points;
  const list = (all && all.list) || [];
  const on = !!(all && all.on);
  const drawing = s.mode === 'mapping';
  const show = (id, yes) => $(id).classList.toggle('hidden', !yes);

  show('pointBar', on || s.collect_pending);
  show('pointHere', on);
  show('pointUndo', on);
  show('pointFinish', on);
  if (on) {
    const text = all.wait ? `Dayandı: ${all.wait} s sonra nöqtə qoyulacaq`
      : (all.placed ? `${all.placed} nöqtə qoyuldu · növbəti yerə sürün` : 'sürün və lazım olan yerdə dayanın');
    $('pointBarText').textContent = `● Nöqtə yığılır: ${text}`;
    $('pointUndo').disabled = !all.placed;
    // Felt without looking at the phone: the eyes are on the robot.
    if (all.placed > spotsPlaced && navigator.vibrate) navigator.vibrate(120);
  } else if (s.collect_pending) {
    $('pointBarText').textContent = 'Xəritəsiz rejim açılır: hazır olanda nöqtə yığılması özü başlayacaq…';
  }
  spotsPlaced = on ? all.placed : 0;

  show('pointStart', !on && !s.collect_pending);
  $('pointStart').disabled = !all || s.mode_state !== 'ready' || s.nav.active || s.explorer.on;
  show('pointNoMap', !drawing && !on);
  show('legendPoint', list.length > 0);
  $('pointWhere').textContent = drawing
    ? 'Bu yerin xəritəsi hələ yoxdur: robot onu sürdükcə çəkir. Nöqtələr robot bu rejimdə olduqca qalır. '
      + 'Sonra da lazımdırsa, "Xəritələmə" bölməsində xəritəni saxlayın: nöqtələr onunla qalacaq.'
    : (s.mode === 'navigation' && s.active_map ? `Xəritə: ${s.active_map}` : 'Naviqasiya söndürülüb.');
  show('pointAll', list.length > 1 && !on);
  $('pointForward').textContent = `Hamısını gəz: 1 → ${list.length}`;
  $('pointBack').textContent = `Geri: ${list.length} → 1`;

  const json = JSON.stringify(list);
  if (json === lastPointsJson) return;
  lastPointsJson = json;
  $('pointList').replaceChildren(...list.map(spotRow));
}

$('pointStart').addEventListener('click', () => send('point_start'));
$('pointHere').addEventListener('click', () => send('point_here'));
$('pointUndo').addEventListener('click', () => send('point_undo'));
$('pointFinish').addEventListener('click', () => {
  if (send('point_finish')) showTab('manual');
});
$('pointNoMap').addEventListener('click', async () => {
  const ok = await ask('Xəritəsi olmayan yer üçün: naviqasiya dayanacaq, robot durduğu yerdən yeni xəritə çəkməyə '
    + 'başlayacaq (10–20 saniyə). Saxlanmış xəritələr və nöqtələr qalır.', { okLabel: 'Başla' });
  if (ok) send('mode', { mode: 'mapping', collect: true });
});
$('pointForward').addEventListener('click', () => send('point_route'));
$('pointBack').addEventListener('click', () => send('point_route', { reverse: true }));
$('pointClear').addEventListener('click', async () => {
  if (await ask('Bu xəritənin bütün nöqtələri silinsin?', { okLabel: 'Sil', danger: true })) send('point_clear');
});

// ======================= maps / mapping =======================

function renderMaps() {
  const list = $('mapList');
  list.innerHTML = '';
  for (const name of state.maps) {
    const row = document.createElement('div');
    row.className = 'item';
    const label = document.createElement('div');
    label.className = 'name';
    label.textContent = name;
    row.appendChild(label);
    if (name === state.active_map) {
      const badge = document.createElement('span');
      badge.className = 'badge';
      badge.textContent = 'aktiv';
      row.appendChild(badge);
    } else {
      const use = document.createElement('button');
      use.className = 'small';
      use.textContent = 'Aktiv et';
      use.addEventListener('click', async () => {
        if (await ask(`"${name}" aktiv edilsin? Naviqasiya bu xəritə ilə yenidən başlayacaq.`)) {
          send('activate_map', { name });
        }
      });
      row.appendChild(use);
    }
    list.appendChild(row);
  }
}

$('autoMapBtn').addEventListener('click', async () => {
  const ok = await ask('Avtonom xəritələmə başlasın? Naviqasiya dayanacaq və robot özü hərəkət edəcək. ' +
    'Ətrafda insanlara diqqət edin; lazım olsa STOP basın.', { okLabel: 'Başlat' });
  if (ok && send('mode', { mode: 'mapping', explore: true })) showTab('map');
});
$('manualMapBtn').addEventListener('click', async () => {
  const ok = await ask('Manual xəritələmə başlasın? Naviqasiya dayanacaq. Robotu düymələrlə yavaş-yavaş ' +
    'bütün ərazidə gəzdirin, sonra xəritəni saxlayın.', { okLabel: 'Başlat' });
  if (ok && send('mode', { mode: 'mapping' })) showTab('manual');
});
$('startNav').addEventListener('click', async () => {
  if (await ask('Saxlanmamış xəritə və onun nöqtələri itəcək. Naviqasiyaya qayıdılsın?', { okLabel: 'Qayıt', danger: true })) {
    send('mode', { mode: 'navigation' });
  }
});
$('exploreOn').addEventListener('click', () => send('explore', { on: true }));
$('exploreOff').addEventListener('click', () => send('explore', { on: false }));
$('saveMap').addEventListener('click', () => {
  const name = $('mapName').value.trim();
  if (!/^[A-Za-z0-9_-]{1,40}$/.test(name)) return toast('Ad: yalnız latın hərfləri, rəqəm, _ və -', 'warn');
  send('save_map', { name, activate: $('mapActivate').checked });
});

// ======================= home / battery =======================

async function goHome() {
  if (!state) return;
  if (!state.home) {
    toast('Ev nöqtəsi təyin edilməyib: Ayarlar → Ev və şarj', 'warn');
    return;
  }
  if (await ask('Robot evə (şarj yerinə) qayıtsın?', { okLabel: 'Evə qayıt' })) send('home_go');
}
$('homeBtn').addEventListener('click', goHome);
$('homeGo').addEventListener('click', goHome);
$('homeHere').addEventListener('click', async () => {
  if (await ask('Robotun indiki yeri və istiqaməti ev (şarj yeri) kimi saxlanılsın?', { okLabel: 'Saxla' })) {
    send('home_set_here');
  }
});
$('autoHome').addEventListener('change', () => {
  sliderBusy.autoHome = true;
  send('auto_home', { on: $('autoHome').checked });
  setTimeout(() => { sliderBusy.autoHome = false; }, 800);
});

// ======================= misc buttons =======================

$('stopBtn').addEventListener('click', () => send('stop'));
// Ends the mission only; the STOP button also holds the robot until "Davam et".
$('navCancel').addEventListener('click', () => send('cancel'));
$('resumeBtn').addEventListener('click', () => send('resume'));
$('relocBtn').addEventListener('click', async () => {
  if (await ask('Robot əvvəlcə yerində durub lidarla axtaracaq; tapılmasa yerində iki dəfə dönəcək. '
                + 'Ətraf boşdur?', { okLabel: 'Başlat' })) send('relocalize');
});
$('restartBtn').addEventListener('click', async () => {
  if (await ask('Naviqasiya yenidən başladılsın?', { okLabel: 'Yenidən başlat' })) send('restart');
});

// ======================= object recognition =======================

const OBJECT_NAMES = { person: 'insan', chair: 'stul', table: 'masa', sofa: 'divan' };
const OBJECT_COLORS = { person: '#f97316', chair: '#3b82f6', table: '#16a34a', sofa: '#a855f7' };
const PERCEPTION_STATUS = {
  ok: 'işləyir (GPU)', 'ok (CPU)': 'işləyir (CPU, yavaş)', loading: 'model yüklənir…',
  'ok (OpenVINO CPU)': 'işləyir (OpenVINO, CPU)', 'ok (OpenVINO GPU)': 'işləyir (OpenVINO, Intel GPU)',
  'no camera': 'kamera görüntüsü yoxdur', '': 'tanıma node-u işləmir',
};
let lastCandJson = '';

function renderPerception(s) {
  const p = s.perception;
  $('percText').textContent = PERCEPTION_STATUS[p.status] ||
    (p.status.startsWith('error') ? `xəta: ${p.status.slice(7)}` : p.status);
  if (!sliderBusy.peopleGuard) $('peopleGuard').checked = p.people_guard;
  if (!sliderBusy.tableApproach) $('tableApproach').checked = p.table_approach;
  // From 35 cm: the collision monitor stops the robot 30 cm before anything ahead.
  syncSlider('tableGap', 'tableGapVal', Math.round(p.table_gap * 100), [35, 60], (v) => `${v} sm`);

  const bar = $('peopleBar');
  // A safety input is missing (detector, lidar, motor board, drive fault):
  // the robot will not move, and the server refuses goals. Say why, plainly,
  // instead of leaving a robot that just won't move.
  // (Mounted otherwise than told has its own bar, with the button.)
  const blocked = (s.motion_blocked || []).filter((why) => !(s.mount && why.includes('"Düzəlt" basın')));
  const held = blocked.length > 0;
  bar.classList.toggle('hidden', !s.people && !held);
  bar.classList.toggle('alarm', held);
  bar.textContent = held ? `Təhlükəsizlik: robot hərəkət etməyəcək — ${blocked.join('; ')}`
    : s.people === 'wait' ? 'Qarşıda insan var — yol dəyişir'
      : 'İnsanlar yaxındır — yavaş gedir';
  renderVersions(s.versions);

  const candJson = JSON.stringify(s.candidates);
  if (candJson !== lastCandJson) {
    lastCandJson = candJson;
    renderCandidates(s.candidates);
  }
  drawCamOverlay();
}

function renderVersions(v) {
  if (!v) return;
  const env = v.python_env_ok ? '' : ' · Python paketləri kilid faylına uyğun deyil!';
  $('versionText').textContent =
    `proqram ${v.software}, mühərrik platası ${v.firmware ? 'v' + v.firmware : 'məlum deyil'}${env}`;
  $('versionText').classList.toggle('bad', !v.python_env_ok);
  const d = new Date();
  const day = `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, '0')}-${String(d.getDate()).padStart(2, '0')}`;
  $('journalLink').href = `/api/journal?day=${day}`;
}

function renderCandidates(cands) {
  $('candCard').classList.toggle('hidden', !cands.length);
  const list = $('candList');
  list.innerHTML = '';
  for (const c of cands) {
    const row = document.createElement('div');
    row.className = 'item';
    const label = document.createElement('div');
    label.className = 'name';
    const b = document.createElement('b');
    b.textContent = `Masa təklifi #${c.id}`;
    const small = document.createElement('small');
    small.className = 'muted';
    small.textContent = `x ${fmt(c.x)}, y ${fmt(c.y)} · ${c.n} dəfə görülüb`;
    label.append(b, small);
    const keep = document.createElement('button');
    keep.className = 'small primary';
    keep.textContent = 'Saxla';
    keep.addEventListener('click', async () => {
      const name = await askText(`Masa təklifi #${c.id} üçün ad:`, 'məs. 5');
      if (name) send('candidate_accept', { id: c.id, name });
    });
    const drop = document.createElement('button');
    drop.className = 'small';
    drop.textContent = 'Rədd et';
    drop.addEventListener('click', async () => {
      if (await ask(`Təklif #${c.id} rədd edilsin? Bu yerdə bir daha təklif olunmayacaq.`,
        { okLabel: 'Rədd et', danger: true })) send('candidate_dismiss', { id: c.id });
    });
    row.append(label, keep, drop);
    list.appendChild(row);
  }
}

function drawCamOverlay() {
  const cv = $('camOverlay');
  const r = cv.getBoundingClientRect();
  if (!r.width) return;
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * dpr) || cv.height !== Math.round(r.height * dpr)) {
    cv.width = Math.round(r.width * dpr);
    cv.height = Math.round(r.height * dpr);
  }
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, r.width, r.height);
  const img = $('camImg');
  // Boxes are in colour-image coordinates; the depth picture has another field of view.
  if (camKind !== 'color' || !state || !state.objects || !img.naturalWidth || !img.getAttribute('src')) return;
  const scale = Math.min(r.width / img.naturalWidth, r.height / img.naturalHeight);
  const dw = img.naturalWidth * scale;
  const dh = img.naturalHeight * scale;
  const ox = (r.width - dw) / 2;
  const oy = (r.height - dh) / 2;
  g.font = 'bold 12px system-ui';
  g.lineWidth = 2;
  for (const o of state.objects) {
    const [x1, y1, x2, y2] = o.box;
    const color = OBJECT_COLORS[o.cls] || '#fff';
    const x = ox + x1 * dw;
    const y = oy + y1 * dh;
    g.strokeStyle = color;
    g.strokeRect(x, y, (x2 - x1) * dw, (y2 - y1) * dh);
    const text = `${OBJECT_NAMES[o.cls] || o.cls}${o.dist != null ? ` ${o.dist.toFixed(1)} m` : ''}`;
    const tw = g.measureText(text).width + 8;
    g.fillStyle = color;
    g.fillRect(x, Math.max(0, y - 17), tw, 17);
    g.fillStyle = '#fff';
    g.fillText(text, x + 4, Math.max(12, y - 5));
  }
}
$('camImg').addEventListener('load', drawCamOverlay);

function drawMapChanges() {
  const changes = state.map_changes;
  if (!changes) return;
  // Learned static obstacles: purple boxes over the saved map.
  ctx.fillStyle = 'rgba(147, 51, 234, .55)';
  ctx.strokeStyle = '#7e22ce';
  ctx.lineWidth = 1.5;
  for (const o of changes.learned) {
    const [sx, sy] = w2s(o.x, o.y);
    const w = Math.max(4, o.w * view.scale), h = Math.max(4, o.h * view.scale);
    ctx.fillRect(sx - w / 2, sy - h / 2, w, h);
    ctx.strokeRect(sx - w / 2, sy - h / 2, w, h);
  }
  // Where a wheel stalled: red rings with a cross.
  ctx.strokeStyle = '#dc2626';
  ctx.lineWidth = 2;
  for (const b of changes.bumps) {
    const [sx, sy] = w2s(b.x, b.y);
    const r = Math.max(5, 0.12 * view.scale);
    ctx.beginPath();
    ctx.arc(sx, sy, r, 0, Math.PI * 2);
    ctx.moveTo(sx - r * 0.7, sy - r * 0.7); ctx.lineTo(sx + r * 0.7, sy + r * 0.7);
    ctx.moveTo(sx + r * 0.7, sy - r * 0.7); ctx.lineTo(sx - r * 0.7, sy + r * 0.7);
    ctx.stroke();
  }
  // Moving things the lidar follows now (dynamic, never written to the map).
  if (showScan) {
    ctx.fillStyle = 'rgba(6, 182, 212, .8)';
    for (const m of changes.moving) {
      const [sx, sy] = w2s(m.x, m.y);
      ctx.beginPath();
      ctx.arc(sx, sy, 4, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}

function drawObjects() {
  if (!state) return;
  drawMapChanges();
  if (showScan) {
    for (const o of state.objects || []) {
      if (!o.map) continue;
      const [sx, sy] = w2s(o.map[0], o.map[1]);
      const color = OBJECT_COLORS[o.cls] || '#fff';
      ctx.fillStyle = color;
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 2;
      if (o.cls === 'person') {
        ctx.beginPath();
        ctx.arc(sx, sy, Math.max(6, 0.25 * view.scale), 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      } else {
        const half = Math.max(5, (o.cls === 'chair' ? 0.2 : 0.3) * view.scale);
        ctx.fillRect(sx - half, sy - half, 2 * half, 2 * half);
        ctx.strokeRect(sx - half, sy - half, 2 * half, 2 * half);
      }
    }
  }
  for (const c of state.candidates || []) {
    const [sx, sy] = w2s(c.x, c.y);
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(sx, sy, Math.max(8, c.r * view.scale), 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = 'bold 14px system-ui';
    ctx.fillStyle = '#b45309';
    ctx.textAlign = 'center';
    ctx.fillText('?', sx, sy + 5);
    ctx.textAlign = 'left';
  }
}

$('clearLearnedBtn').addEventListener('click', () => {
  if (confirm('Öyrənilmiş maneələr xəritədən silinsin?')) send('map_changes', { clear: 'learned' });
});
$('clearBumpsBtn').addEventListener('click', () => {
  if (confirm('Təkərin ilişdiyi yerlər silinsin?')) send('map_changes', { clear: 'bumps' });
});

$('peopleGuard').addEventListener('change', () => {
  sliderBusy.peopleGuard = true;
  send('perception', { people_guard: $('peopleGuard').checked });
  setTimeout(() => { sliderBusy.peopleGuard = false; }, 800);
});
$('tableApproach').addEventListener('change', () => {
  sliderBusy.tableApproach = true;
  send('perception', { table_approach: $('tableApproach').checked });
  setTimeout(() => { sliderBusy.tableApproach = false; }, 800);
});
bindSlider('tableGap', 'tableGapVal', (v) => send('perception', { table_gap: v / 100 }), (v) => `${v} sm`);

// ======================= robot profile editor =======================
// Dimensions and sensor positions; the server validates them, derives the
// footprint etc., and a saved profile takes effect after a restart.

const DRIVE_LABELS = { skid4: '4 aparıcı təkər (tank dönmə)', diff2: '2 aparıcı təkər + sərbəst təkərlər' };
// [section, key, label, unit, scale (display = value * scale), step, visible(profile)]
const ROBOT_GROUPS = [
  ['Platforma', [
    ['platform', 'length', 'Uzunluq', 'sm', 100, 0.5],
    ['platform', 'width', 'En', 'sm', 100, 0.5],
    ['platform', 'height', 'Hündürlük', 'sm', 100, 0.5],
  ]],
  ['Hərəkət sistemi', [
    ['drive', 'type', 'Növ', '', 0, 0],
    ['drive', 'wheel_diameter', 'Təkər diametri', 'mm', 1000, 0.5],
    ['drive', 'wheel_width', 'Təkər eni', 'mm', 1000, 1],
    ['drive', 'track', 'Sol–sağ təkər mərkəzləri arası', 'sm', 100, 0.1],
    ['drive', 'wheelbase', 'Ön–arxa ox arası', 'sm', 100, 0.1, (p) => p.drive.type === 'skid4'],
    ['drive', 'center_x', 'Təkərlərin mərkəzi, platformanın mərkəzindən ötürücünün irəlisinə +', 'sm', 100, 0.5],
    ['drive', 'ticks_per_rev_left', 'Sol enkoder, impuls / təkər dövrü', '', 1, 1],
    ['drive', 'ticks_per_rev_right', 'Sağ enkoder, impuls / təkər dövrü', '', 1, 1],
    ['drive', 'turn_slip_factor', 'Dönmə sürüşmə əmsalı, 1 = sürüşmə yoxdur', '', 1, 0.05],
    ['drive', 'max_speed', 'Maksimal sürət (manual və avtonom)', 'km/saat', 3.6, 0.1],
  ]],
  ['Lidar', [
    ['lidar', 'x', 'x, ötürücünün irəlisinə +', 'sm', 100, 0.5],
    ['lidar', 'y', 'y, ötürücünün soluna +', 'sm', 100, 0.5],
    ['lidar', 'height', 'Yerdən hündürlük', 'sm', 100, 0.5],
    ['lidar', 'yaw', 'Bucaq, 0 = ötürücünün irəlisinə, 180 = arxasına', '°', 1, 1],
    ['lidar', 'mask', 'Robotun öz hissəsini gizlət', '', 0, 0],
    ['lidar', 'mask_from', 'Gizlədilən sektor: başlanğıc (0 = ötürücünün irəlisi)', '°', 1, 1, (p) => p.lidar.mask],
    ['lidar', 'mask_to', 'Gizlədilən sektor: son', '°', 1, 1, (p) => p.lidar.mask],
  ]],
  ['Kamera', [
    ['camera', 'x', 'x, ötürücünün irəlisinə +', 'sm', 100, 0.5],
    ['camera', 'y', 'y, ötürücünün soluna +', 'sm', 100, 0.5],
    ['camera', 'height', 'Yerdən hündürlük', 'sm', 100, 0.5],
    ['camera', 'yaw', 'Baxdığı tərəf, 0 = ötürücünün irəlisinə, 180 = arxasına (robotun önü budur)', '°', 1, 1],
    ['camera', 'enabled', 'Kamera maneələri görür (xəritə qatları və toqquşma monitoru)', '', 0, 0],
  ]],
  ['Təhlükəsizlik', [
    ['safety', 'padding', 'Kontur ehtiyatı', 'sm', 100, 0.5],
    ['safety', 'extra_inflation', 'Maneədən əlavə uzaq durma', 'sm', 100, 1],
  ]],
  ['Ərazi (dərinlik kamerası)', [
    ['terrain', 'enabled', 'Pilləkən, kənar, eşik qərarları hərəkətə tətbiq olunsun', '', 0, 0],
    ['terrain', 'drops', 'Kənar və aşağı pilləkən də robotu dayandırsın (parıltılı döşəmədə söndürün)', '', 0, 0,
      (p) => p.terrain.enabled],
    ['terrain', 'robot_height', 'Robotun ən hündür nöqtəsi (yük daxil)', 'sm', 100, 1],
    ['terrain', 'max_step', 'Keçə biləcəyi ən hündür eşik', 'sm', 100, 0.5],
    ['terrain', 'min_drop', 'Bundan dərin çökəklik aşağı düşmədir', 'sm', 100, 0.5],
  ]],
];

let robotSaved = null;   // {profile, derived} as last loaded from the server
let robotDraft = null;   // profile being edited
let robotDerived = null;
let robotPreviewTimer = null;

const clone = (o) => JSON.parse(JSON.stringify(o));
const cm = (m) => Math.round(m * 1000) / 10;

function robotSummary(info) {
  const p = info.profile;
  const d = info.derived;
  return `${DRIVE_LABELS[p.drive.type]} · təkər ⌀${Math.round(p.drive.wheel_diameter * 10000) / 10} mm · ` +
    `iz ${cm(p.drive.track)} sm · kontur ${cm(d.size.length)} × ${cm(d.size.width)} sm`;
}

// Which end the driven wheels are at, seen from the camera: what one can check
// by looking at the robot. '' with the axle in the middle.
function wheelsEnd(info) {
  const p = info.profile;
  const x = p.drive.center_x * (info.derived.reverse_drive ? -1 : 1);
  if (Math.abs(x) < 0.02) return '';
  return x > 0 ? 'təkərlər kamera tərəfdədir' : 'təkərlər kameranın əks tərəfindədir';
}

const MOUNT_TEXTS = {
  platform: '<b>Platforma çevrilib</b> — robot saxlanılır: proqramda köhnə quruluş yazılıb.',
  motors: '<b>Mühərriklər əmrin əksinə aparır</b> — robot saxlanılır.',
  axle: '<b>Təkərlər o biri ucdadır</b> — robot saxlanılır: proqramda köhnə quruluş yazılıb.',
};
let mountShown = null;

function renderMount(s) {
  const pending = !!(s.robot && s.robot.pending_restart);
  const key = s.mount ? `${s.mount}/${pending}` : null;
  if (key === mountShown) return;
  mountShown = key;
  $('mountBar').classList.toggle('hidden', !key);
  $('mountFix').classList.toggle('hidden', pending);
  if (key) {
    $('mountText').innerHTML = MOUNT_TEXTS[s.mount]
      + (pending ? ' Düzəliş yadda saxlanılıb: sistem yenidən başlayanda qüvvəyə minəcək.' : '');
  }
}

// The platform turned round under the camera and the lidar (or what the robot
// found by driving): the profile turned accordingly, shown, saved and applied.
async function fixMount(how) {
  try {
    const now = await robotRequest();
    const next = await robotRequest({ remount: how });
    const [was, will] = [wheelsEnd(now), wheelsEnd(next)];
    const seen = was && will && was !== will
      ? ` İndi proqramda: ${was}. Düzəlişdən sonra: ${will}. Robotun özünə baxın: belədirsə, «Düzəlt» basın.`
      : '';
    const ok = await ask(
      (how === 'motors' ? 'Mühərriklərin istiqaməti proqramda çevrilsin?'
        : 'Platforma kameranın altında çevrilib?') + seen
        + ' Robot təxminən 20 saniyəlik yenidən başlayacaq; hərəkətdədirsə dayanacaq.',
      { okLabel: 'Düzəlt' });
    if (!ok) return;
    const info = await robotRequest({ profile: next.profile, save: true, apply: true });
    if (info.errors.length) {
      toast(`Yanlış dəyərlər: ${info.errors.join(', ')}`, 'error');
      return;
    }
    robotSaved = { ...info };
    showSummary();
    openRobotEditor(false);
  } catch (e) {
    toast('Yadda saxlamaq alınmadı', 'error');
  }
}

function showSummary() {
  $('robotSummary').textContent = robotSummary(robotSaved);
  const end = wheelsEnd(robotSaved);
  $('robotEnds').textContent = end ? `Proqramda: ${end}.` : '';
}

function buildRobotForm() {
  const form = $('robotForm');
  form.innerHTML = '';
  for (const [title, fields] of ROBOT_GROUPS) {
    const group = document.createElement('div');
    group.className = 'fgroup';
    const h = document.createElement('h4');
    h.textContent = title;
    const grid = document.createElement('div');
    grid.className = 'fgrid';
    for (const [section, key, label, unit, scale, step, visible] of fields) {
      const field = document.createElement('label');
      field.className = 'field';
      field.dataset.section = section;
      field.dataset.key = key;
      const text = document.createElement('span');
      text.textContent = unit ? `${label} (${unit})` : label;
      let input;
      if (key === 'type') {
        input = document.createElement('select');
        for (const [value, name] of Object.entries(DRIVE_LABELS)) {
          const o = document.createElement('option');
          o.value = value;
          o.textContent = name;
          input.appendChild(o);
        }
        field.classList.add('wide');
      } else if (key === 'mask' || key === 'enabled') {
        input = document.createElement('input');
        input.type = 'checkbox';
        field.classList.add('wide', 'inline');
      } else {
        input = document.createElement('input');
        input.type = 'number';
        input.inputMode = 'decimal';
        input.step = String(step);
        if (label.length > 26) field.classList.add('wide');
      }
      input.addEventListener(input.type === 'checkbox' || key === 'type' ? 'change' : 'input', () => {
        readRobotForm();
        updateRobotVisibility();
        scheduleRobotPreview();
      });
      field._meta = { section, key, scale, visible };
      field.append(text, input);
      grid.appendChild(field);
    }
    group.append(h, grid);
    form.appendChild(group);
  }
}

function robotFields() {
  return [...$('robotForm').querySelectorAll('.field')];
}

function fillRobotForm(profile) {
  for (const field of robotFields()) {
    const { section, key, scale } = field._meta;
    const input = field.querySelector('input, select');
    const value = profile[section][key];
    if (input.type === 'checkbox') input.checked = !!value;
    else if (input.tagName === 'SELECT') input.value = value;
    else input.value = String(Math.round(value * scale * 100) / 100);
  }
  updateRobotVisibility();
}

function readRobotForm() {
  for (const field of robotFields()) {
    const { section, key, scale } = field._meta;
    const input = field.querySelector('input, select');
    if (input.type === 'checkbox') robotDraft[section][key] = input.checked;
    else if (input.tagName === 'SELECT') robotDraft[section][key] = input.value;
    else if (input.value !== '') robotDraft[section][key] = Number(input.value) / scale;
  }
}

function updateRobotVisibility() {
  for (const field of robotFields()) {
    const { visible } = field._meta;
    field.classList.toggle('hidden', !!visible && !visible(robotDraft));
  }
}

async function robotRequest(body) {
  const init = body ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) } : {};
  const r = await fetch('/api/robot', { cache: 'no-store', ...init });
  if (!r.ok) throw new Error(String(r.status));
  return r.json();
}

async function loadRobot() {
  try {
    robotSaved = await robotRequest();
  } catch (e) {
    return;
  }
  showSummary();
  if ($('robotEditor').classList.contains('hidden')) {
    robotDraft = clone(robotSaved.profile);
    robotDerived = robotSaved.derived;
  }
}

function showRobotResult(info) {
  robotDerived = info.derived;
  const d = info.derived;
  $('robotDerived').textContent =
    (d.reverse_drive
      ? 'Robotun önü: kameranın baxdığı tərəf = ötürücünün ARXASI (mühərriklər tərs sürüləcək) · '
      : 'Robotun önü: kameranın baxdığı tərəf = ötürücünün irəlisi · ') +
    `Kontur: ${cm(d.size.length)} × ${cm(d.size.width)} sm · Dönəndə tutduğu dairə: ⌀${cm(2 * d.circumscribed_radius)} sm · ` +
    `Maneədən uzaq durma: ${cm(d.inflation_radius)} sm`;
  const errors = $('robotErrors');
  errors.classList.toggle('hidden', !info.errors.length);
  errors.textContent = info.errors.length ? `Yanlış dəyərlər: ${info.errors.join(', ')}` : '';
  $('robotSave').disabled = info.errors.length > 0;
  drawRobotPreview();
}

function scheduleRobotPreview() {
  clearTimeout(robotPreviewTimer);
  robotPreviewTimer = setTimeout(async () => {
    try {
      showRobotResult(await robotRequest({ profile: robotDraft, save: false }));
    } catch (e) {
      toast('Robotla əlaqə yoxdur', 'error');
    }
  }, 250);
}

function drawRobotPreview() {
  const c = $('robotPreview');
  const r = c.getBoundingClientRect();
  if (!r.width || !robotDerived) return;
  const dpr = window.devicePixelRatio || 1;
  c.width = Math.round(r.width * dpr);
  c.height = Math.round(r.height * dpr);
  const g = c.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, r.width, r.height);

  const p = robotDraft;
  const d = robotDerived;
  // Drawn as entered: in the drive's frame, its forward up, centred on the
  // rotation centre. derive() reports the robot's frame (x = where the camera
  // looks); with the camera on the drive's back that is the drive turned round.
  const turn = d.reverse_drive ? -1 : 1;
  const yawTurn = d.reverse_drive ? 180 : 0;
  const cx = p.drive.center_x;
  const fp = d.footprint.map(([x, y]) => [turn * x, turn * y]);
  const lidar = { x: turn * d.lidar.x, y: turn * d.lidar.y };
  const camera = { x: turn * d.camera.x, y: turn * d.camera.y };
  const pts = [...fp, [lidar.x, lidar.y], [camera.x, camera.y]];
  const ext = Math.max(...pts.map(([x, y]) => Math.max(Math.abs(x), Math.abs(y)))) + 0.16;
  const k = Math.min(r.width, r.height) / (2 * ext);
  const ox = r.width / 2;
  const oy = r.height / 2;
  const S = (x, y) => [ox - y * k, oy - x * k];

  g.strokeStyle = 'rgba(139,154,179,.15)';
  g.lineWidth = 1;
  for (let v = -Math.ceil(ext * 10) / 10; v <= ext; v += 0.1) {
    const [a] = S(0, v);
    const [, b] = S(v, 0);
    g.beginPath(); g.moveTo(a, 0); g.lineTo(a, r.height); g.stroke();
    g.beginPath(); g.moveTo(0, b); g.lineTo(r.width, b); g.stroke();
  }

  // platform (centred on its own centre, cx behind the rotation centre)
  const pl = p.platform;
  const [px, py] = S(pl.length / 2 - cx, pl.width / 2);
  g.fillStyle = '#475569';
  g.fillRect(px, py, pl.width * k, pl.length * k);

  // wheels, with the drive's forward on each
  g.fillStyle = '#0f172a';
  g.strokeStyle = '#94a3b8';
  for (const w of d.wheels) {
    const [wx, wy] = S(w.x + d.wheel_radius, w.y + p.drive.wheel_width / 2);
    g.fillRect(wx, wy, p.drive.wheel_width * k, 2 * d.wheel_radius * k);
    g.strokeRect(wx, wy, p.drive.wheel_width * k, 2 * d.wheel_radius * k);
  }

  // footprint
  g.setLineDash([6, 4]);
  g.strokeStyle = '#ef4444';
  g.lineWidth = 2;
  g.beginPath();
  fp.forEach(([x, y], i) => { const [a, b] = S(x, y); if (i) g.lineTo(a, b); else g.moveTo(a, b); });
  g.closePath();
  g.stroke();
  g.setLineDash([]);

  const deg2rad = Math.PI / 180;
  const wedge = (x, y, yawDeg, fromDeg, toDeg, len, fill) => {
    const [a, b] = S(x, y);
    g.fillStyle = fill;
    g.beginPath();
    g.moveTo(a, b);
    for (let t = fromDeg; t <= toDeg; t += 2) {
      const th = (yawDeg + t) * deg2rad;
      const [ex, ey] = S(x + Math.cos(th) * len, y + Math.sin(th) * len);
      g.lineTo(ex, ey);
    }
    g.closePath();
    g.fill();
  };

  // camera: D435 depth field of view (~87 deg), as entered
  wedge(camera.x, camera.y, p.camera.yaw, -43.5, 43.5, 0.35, 'rgba(34,197,94,.18)');
  {
    const [a, b] = S(camera.x, camera.y);
    g.save();
    g.translate(a, b);
    g.rotate(-p.camera.yaw * deg2rad);
    g.fillStyle = '#22c55e';
    g.fillRect(-0.045 * k, -0.0125 * k, 0.09 * k, 0.025 * k);
    g.restore();
  }

  // lidar, with the hidden sector (both in the drive's frame, as entered)
  if (p.lidar.mask) {
    const to = p.lidar.mask_to >= p.lidar.mask_from ? p.lidar.mask_to : p.lidar.mask_to + 360;
    wedge(lidar.x, lidar.y, 0, p.lidar.mask_from, to, 0.3, 'rgba(239,68,68,.35)');
  }
  {
    const [a, b] = S(lidar.x, lidar.y);
    g.fillStyle = '#3b82f6';
    g.beginPath(); g.arc(a, b, Math.max(0.035 * k, 4), 0, Math.PI * 2); g.fill();
    const th = p.lidar.yaw * deg2rad;
    const [ex, ey] = S(lidar.x + Math.cos(th) * 0.08, lidar.y + Math.sin(th) * 0.08);
    g.strokeStyle = '#fff'; g.lineWidth = 2;
    g.beginPath(); g.moveTo(a, b); g.lineTo(ex, ey); g.stroke();
  }

  // rotation centre
  const [rx, ry] = S(0, 0);
  g.strokeStyle = '#f59e0b'; g.lineWidth = 2;
  g.beginPath(); g.moveTo(rx - 7, ry); g.lineTo(rx + 7, ry); g.moveTo(rx, ry - 7); g.lineTo(rx, ry + 7); g.stroke();

  // The drive's forward (small, at the side) and the robot's front (where
  // the camera looks: up, or down when the camera is on the drive's back).
  g.font = '12px system-ui';
  g.textAlign = 'left';
  g.fillStyle = '#94a3b8';
  g.fillText('↑ ötürücünün irəlisi', 6, 14);
  g.textAlign = 'center';
  g.fillStyle = '#22c55e';
  g.font = 'bold 13px system-ui';
  if (yawTurn) g.fillText('▼ ROBOTUN ÖNÜ (kamera)', ox, r.height - 6);
  else g.fillText('▲ ROBOTUN ÖNÜ (kamera)', ox, 30);
}

// The whole top (camera, lidar) turned round on the drive, or the drive
// under it: every sensor to the opposite end, facing the other way. Only
// the form; "Yadda saxla" applies it.
function turnSensorsRound() {
  readRobotForm();
  const wrap = (deg) => { const a = ((deg + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };
  for (const name of ['lidar', 'camera']) {
    const sensor = robotDraft[name];
    sensor.x = -sensor.x + 0;
    sensor.y = -sensor.y + 0;
    sensor.yaw = wrap(sensor.yaw + 180);
  }
  robotDraft.lidar.mask_from = (robotDraft.lidar.mask_from + 180) % 360;
  robotDraft.lidar.mask_to = (robotDraft.lidar.mask_to + 180) % 360;
  fillRobotForm(robotDraft);
  scheduleRobotPreview();
}

function openRobotEditor(open) {
  $('robotEditor').classList.toggle('hidden', !open);
  $('robotEditBtn').textContent = open ? 'Bağla' : 'Redaktə et';
  if (open && robotSaved) {
    robotDraft = clone(robotSaved.profile);
    fillRobotForm(robotDraft);
    showRobotResult(robotSaved);
  }
}

$('robotEditBtn').addEventListener('click', () => openRobotEditor($('robotEditor').classList.contains('hidden')));
$('robotReset').addEventListener('click', () => openRobotEditor(true));
$('robotTurn').addEventListener('click', turnSensorsRound);
$('platformTurned').addEventListener('click', () => fixMount('platform'));
$('mountFix').addEventListener('click', () => fixMount(((state && state.mount) || 'platform')));
$('robotSave').addEventListener('click', async () => {
  readRobotForm();
  const ok = await ask('Robot quruluşu yadda saxlanılsın və tətbiq olunsun? Robot təxminən 20 saniyəlik ' +
    'yenidən başlayacaq; hərəkətdədirsə dayanacaq.', { okLabel: 'Tətbiq et' });
  if (!ok) return;
  try {
    const info = await robotRequest({ profile: robotDraft, save: true, apply: true });
    if (info.errors.length) {
      showRobotResult(info);
      return;
    }
    robotSaved = { ...info };
    showSummary();
    openRobotEditor(false);
  } catch (e) {
    toast('Yadda saxlamaq alınmadı', 'error');
  }
});
window.addEventListener('resize', drawRobotPreview);
buildRobotForm();
loadRobot();

setTool('view');
updateRouteBar();
setCam(camKind);
const startTab = location.hash.slice(1);
if (document.getElementById(`tab-${startTab}`)) showTab(startTab);
connect();
