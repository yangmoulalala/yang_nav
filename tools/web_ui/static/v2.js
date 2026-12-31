// yang_nav v2 全中文响应式前端 + 实时障碍地图 + 底盘真实偏航渲染 + 地图选择 + terrain.js 桥接

const element = (id) => document.getElementById(id);
let config = { maps: [], terrain: [], terrain_sources: [], terrain_references: { projects: [], models: [] } };
let _noticeTimer = null;
let _pollInFlight = false;

function escapeHtml(value) {
  return String(value ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&#39;');
}

function message(content, isError = false, persistent = false) {
  const box = element('notice');
  if (!box) return;
  box.hidden = false;
  box.textContent = String(content || '');
  box.classList.toggle('bad', !!isError);
  clearTimeout(_noticeTimer);
  if (!persistent) {
    _noticeTimer = setTimeout(() => { box.hidden = true; }, 5500);
  }
}

async function api(route, body) {
  const opts = body === undefined
    ? {}
    : {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', 'X-Nav-Console': '1' },
        body: JSON.stringify(body),
      };
  const r = await fetch(`/api/${route}`, opts);
  const data = await r.json();
  if (!r.ok) throw new Error(data.error || `请求失败（状态码 ${r.status}）`);
  return data;
}

function onSubmit(id, handler) {
  const form = element(id);
  if (!form) return;
  form.addEventListener('submit', (e) => {
    e.preventDefault();
    handler(form);
  });
}

async function loadConfig() {
  return loadTerrainCatalog();
}

// ---- 中文状态翻译字典 ----
const LOC_MODE_ZH = {
  OFFLINE: '未启动',
  WAIT_STARTUP_MATCH: '等待开局匹配',
  PURE_LIO: '纯里程计运行',
  PURE_LIO_WARN: '纯里程计（匹配告警）',
  LOCKED_MATCHED: '低空匹配已锁定',
  LOCKED_SOFT: '后台软拉回锁定',
  LOCKED_MANUAL: '人工初值锁定',
  DEGRADED_LIO: '低空退化保护',
};

const NAV_STATE_ZH = {
  IDLE: '待机',
  NAVIGATING: '导航行驶中',
  HOLDING_GOAL: '已到达（原位保持）',
  AT_GOAL: '已到达目标点',
  WAITING_FOLD: '等待折叠到位',
  FOLD_FAULT: '折叠机构故障（已停车）',
  TUNNEL_RETREAT: '过洞超时·回退换路',
  ESCAPE_STUCK: '脱困激励中',
  EMERGENCY_LOCKED: '操控已锁定',
};

const FOLD_STATE_ZH = {
  0: '已展开',
  1: '折叠中',
  2: '已折叠',
  3: '展开中',
  4: '故障停车',
};

const PASSAGE_MODE_ZH = {
  FREE_CRUISE: '自由巡航',
  SLOPE_ALIGN: '上坡锁向',
  TUNNEL_DUCK: '缩头过洞',
};

const PLAN_STATUS_ZH = {
  OK: '规划正常',
  START_ESCAPE: '起点陷障脱困中',
  GOAL_PROJECTED: '目标被占·代理贴近',
  REROUTED_BLOCKED: '敌车堵路·已自动换路',
  STRAIGHT_BREAKOUT: '直行冲出兜底',
  FALLBACK_STATIC: '仅静态图回退规划',
  IDLE: '无目标',
  '-': '等待规划',
};

const YAW_MODE_ZH = {
  0: '自由小陀螺',
  1: '上坡锁定航向',
  2: '过洞停转并压低',
};

const GRADE_ZH = {
  GREEN: '绿灯（优秀）',
  YELLOW: '黄灯（可用）',
  RED: '红灯（偏差较大）',
};

function zhLocMode(m) { return LOC_MODE_ZH[m] || m || '未知'; }
function zhNavState(s) { return NAV_STATE_ZH[s] || s || '待机'; }
function zhPassage(m) { return PASSAGE_MODE_ZH[m] || m || '自由巡航'; }
function zhPlan(p) { return PLAN_STATUS_ZH[p] || p || '-'; }
function zhYawMode(y) { return YAW_MODE_ZH[y] ?? '自由小陀螺'; }
function zhFoldState(f) { return FOLD_STATE_ZH[f] ?? '未知'; }
function zhGrade(g) { return GRADE_ZH[g] || g || '等待匹配'; }

// ---- 核心状态与地图缓存 ----
let lastState = null;
let priorPoints = [];
let terrainOverlay = { length_m: 8.0, width_m: 12.0, tunnel_pts: [], trigger_pts: [] };
let selectableMaps = [];
let allConfigs = {};
let posePickMode = false;
let poseDrag = null;        // { canvasId, x, y, yaw, moved }
let lastPickedPose = null;  // { x, y, yaw }
let lastSavedMapPcd = '';
let lastSavedMapFullPcd = '';
let lastSavedMapDir = '';
let lastSavedSurfNpz = '';

function isNoPriorMode() {
  if (!lastState) return false;
  if (lastState.switches && lastState.switches.use_prior_terrain_map === false) return true;
  return !!lastState.mapping_mode;
}

async function apiGet(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`请求失败（${r.status}）`);
  return r.json();
}
async function apiPost(url, body = {}) {
  const r = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  const d = await r.json();
  if (!r.ok) throw new Error(d.error || `请求失败（${r.status}）`);
  return d;
}

// ---- 标签页切换 ----
function switchTab(tab) {
  document.querySelectorAll('.tab-btn').forEach(b => b.classList.toggle('active', b.dataset.tab === tab));
  document.querySelectorAll('.tab-panel').forEach(p => p.classList.toggle('active', p.id === 'tab-' + tab));
  if (tab === 'config') loadConfigs();
  if (tab === 'logs') refreshLogsAndReports();
  if (tab === 'map') {
    loadTerrainCatalog();
    refreshMapSessions();
  }
  if (tab === 'terrain') {
    loadTerrainCatalog().then(() => {
      document.dispatchEvent(new CustomEvent('nav-page', { detail: 'terrain' }));
    });
  }
}

document.querySelectorAll('.tab-btn').forEach(btn => {
  btn.addEventListener('click', () => switchTab(btn.dataset.tab));
});

// ---- 地图选择与先验叠加层加载 ----
async function loadMapVisuals() {
  try {
    const [p, ov] = await Promise.all([
      apiGet('/api/v2/prior_preview'),
      apiGet('/api/v2/terrain_overlay'),
    ]);
    priorPoints = p.points || [];
    terrainOverlay = Object.assign({ length_m: 8.0, width_m: 12.0, tunnel_pts: [], trigger_pts: [] }, ov);
    recomputeStaticBounds();
    if (element('st-len') && Number.isFinite(Number(terrainOverlay.length_m))) {
      element('st-len').value = Number(terrainOverlay.length_m).toFixed(1);
    }
    if (element('st-wid') && Number.isFinite(Number(terrainOverlay.width_m))) {
      element('st-wid').value = Number(terrainOverlay.width_m).toFixed(1);
    }
  } catch (e) {}
}

// ---- 极简三步快速启动向导状态 ----
let qlState = {
  env: 'real',       // 'real' | 'gazebo'
  venue: 'custom',   // 'rmul' | 'rmuc' | 'custom'
  intent: 'match',   // 'match' | 'mapping' | 'direct'
  userTouched: false,
};

function renderQuickLaunch() {
  document.querySelectorAll('[data-ql-env]').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.qlEnv === qlState.env);
  });
  document.querySelectorAll('[data-ql-venue]').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.qlVenue === qlState.venue);
  });
  document.querySelectorAll('[data-ql-intent]').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.qlIntent === qlState.intent);
  });
  const pMatch = element('ql-panel-match');
  const pMap = element('ql-panel-mapping');
  const pDirect = element('ql-panel-direct');
  if (pMatch) pMatch.hidden = qlState.intent !== 'match';
  if (pMap) pMap.hidden = qlState.intent !== 'mapping';
  if (pDirect) pDirect.hidden = qlState.intent !== 'direct';

  const launchBtn = element('btn-ql-launch');
  if (launchBtn) {
    const running = !!(lastState && lastState.stack_running);
    const envLabel = qlState.env === 'real' ? '真车' : 'Gazebo 仿真';
    const intentVerb = qlState.intent === 'mapping' ? '开始建图' : (qlState.intent === 'direct' ? '直跑' : '启动');
    launchBtn.textContent = running ? `应用并切换（${envLabel}）` : `${intentVerb}${envLabel}`;
    launchBtn.className = qlState.intent === 'mapping' ? 'ok' : 'primary';
  }
  updateQuickMapHint();
}

function updateQuickMapHint() {
  const hint = element('ql-map-hint');
  const sel = element('active-map-select');
  if (!hint || !sel) return;
  if (!selectableMaps.length) {
    hint.className = 'ql-hint warn';
    hint.textContent = '暂无已保存地图，请先切换到「自己建图」或「不建图直接运行」。';
    return;
  }
  const hasVenueMap = selectableMaps.some((m) => m.venue === qlState.venue);
  if (!hasVenueMap && qlState.venue !== 'custom') {
    const vName = qlState.venue === 'rmul' ? '3V3' : '7V7';
    hint.className = 'ql-hint warn';
    hint.textContent = `本地未检测到官方 ${vName} 地图，可从下拉框任选一幅已有地图，或改用「自己建图 / 不建图直接运行」。`;
  } else {
    const cur = selectableMaps.find((m) => m.map_dir === sel.value);
    hint.className = 'ql-hint';
    hint.textContent = cur && !cur.has_terrain ? '提示：此图尚未生成地形，启动时会自动生成或点「去地形标注」。' : '';
  }
}

function setQlEnv(env) {
  qlState.env = env === 'gazebo' ? 'gazebo' : 'real';
  qlState.userTouched = true;
  renderQuickLaunch();
}

function setQlVenue(venue) {
  if (!['rmul', 'rmuc', 'custom'].includes(venue)) return;
  qlState.venue = venue;
  qlState.userTouched = true;
  const sel = element('active-map-select');
  if (sel && selectableMaps.length) {
    const preferred = selectableMaps.find((m) => m.venue === venue && m.has_terrain)
      || selectableMaps.find((m) => m.venue === venue);
    if (preferred) sel.value = preferred.map_dir;
  }
  const simSel = element('sim-arena-select');
  if (simSel) simSel.value = venue === 'custom' ? 'custom_room' : venue;
  renderQuickLaunch();
}

function setQlIntent(intent) {
  if (!['match', 'mapping', 'direct'].includes(intent)) return;
  qlState.intent = intent;
  qlState.userTouched = true;
  renderQuickLaunch();
}

function onQuickMapSelectChange() {
  const sel = element('active-map-select');
  if (!sel) return;
  const entry = selectableMaps.find((m) => m.map_dir === sel.value);
  if (entry && entry.venue && ['rmul', 'rmuc', 'custom'].includes(entry.venue)) {
    qlState.venue = entry.venue;
    renderQuickLaunch();
  } else {
    updateQuickMapHint();
  }
}

async function launchQuickProfile(startNow = true) {
  const sel = element('active-map-select');
  const mapDir = (qlState.intent === 'match' && sel) ? sel.value : '';
  try {
    const r = await apiPost('/api/v2/quick_launch', {
      env: qlState.env,
      venue: qlState.venue,
      intent: qlState.intent,
      map_dir: mapDir,
      start: !!startNow,
      gui: true,
    });
    await Promise.all([loadMapVisuals(), loadSelectableMaps(true)]);
    const actionText = startNow ? (r.started ? '已启动' : '已实时切换') : '已应用配置';
    message(`${actionText}：${r.summary}`);
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

function openActiveMapInTerrain() {
  const sel = element('active-map-select');
  const entry = sel ? selectableMaps.find((m) => m.map_dir === sel.value) : null;
  const src = (entry && entry.edit_source) || (entry && entry.map_dir) || '';
  if (!src) return message('当前没有可标注的地图，请先建图并保存', true);
  document.dispatchEvent(new CustomEvent('terrain-map-source', { detail: { source: src, autoOpen: true } }));
  switchTab('terrain');
}

async function saveAndAnnotateMap() {
  const mappingPanel = element('ql-panel-mapping');
  const nameInp = (mappingPanel && !mappingPanel.hidden) ? element('ql-map-name') : null;
  const name = nameInp ? nameInp.value.trim() : '';
  const saved = await saveCurrentMap(name, '');
  if (!saved || !saved.map_dir) return;
  message(`建图已保存到 ${saved.map_dir}，正在自动生成初始地形并打开「地形标注」…`, false, true);
  const autoRes = await _runAutoTerrain(saved.map_dir);
  const openSrc = (autoRes && autoRes.surf_npz) || saved.full_pcd_path || saved.pcd_path;
  if (openSrc) {
    document.dispatchEvent(new CustomEvent('terrain-map-source', { detail: { source: openSrc, autoOpen: true } }));
    switchTab('terrain');
  }
}

window.returnToOverviewWithMap = async function returnToOverviewWithMap(mapDir) {
  await Promise.all([loadSelectableMaps(true), loadMapVisuals()]);
  qlState.intent = 'match';
  qlState.userTouched = true;
  const sel = element('active-map-select');
  const entry = selectableMaps.find((m) => m.map_dir === mapDir);
  if (entry && entry.venue) qlState.venue = entry.venue;
  if (sel && selectableMaps.some((m) => m.map_dir === mapDir)) {
    sel.value = mapDir;
  }
  renderQuickLaunch();
  switchTab('overview');
  message(`已将 ${mapDir} 设为当前匹配地图，点击「启动」即可匹配运行！`);
};

async function loadSelectableMaps(syncToCurrent = false) {
  try {
    const res = await apiGet('/api/v2/maps_catalog');
    selectableMaps = res.maps || [];
    const cur = (res.current || {}).prior_map_dir || '';
    const sel = element('active-map-select');
    if (sel) {
      const prev = sel.value;
      sel.replaceChildren(...selectableMaps.map((m) => new Option(m.label, m.map_dir)));
      if (syncToCurrent && cur && selectableMaps.some((m) => m.map_dir === cur)) {
        sel.value = cur;
      } else if (prev && selectableMaps.some((m) => m.map_dir === prev)) {
        sel.value = prev;
      } else if (cur && selectableMaps.some((m) => m.map_dir === cur)) {
        sel.value = cur;
      }
    }
    const tqSel = element('terrain-quick-map-select');
    if (tqSel) {
      const prev = tqSel.value;
      const editable = selectableMaps.filter((m) => m.edit_source);
      tqSel.replaceChildren(...editable.map((m) => new Option(m.label, m.edit_source)));
      if (prev && editable.some((m) => m.edit_source === prev)) {
        tqSel.value = prev;
      } else if (cur) {
        const curItem = editable.find((m) => m.map_dir === cur);
        if (curItem) tqSel.value = curItem.edit_source;
      }
    }
    const autoSel = element('auto-terrain-map-select');
    if (autoSel) {
      const prev = autoSel.value;
      const pcdMaps = selectableMaps.filter((m) => m.has_prior);
      autoSel.replaceChildren(...pcdMaps.map((m) => new Option(m.label, m.map_dir)));
      if (prev && pcdMaps.some((m) => m.map_dir === prev)) {
        autoSel.value = prev;
      } else if (lastSavedMapDir && pcdMaps.some((m) => m.map_dir === lastSavedMapDir)) {
        autoSel.value = lastSavedMapDir;
      }
    }
    updateQuickMapHint();
  } catch (e) {}
}

async function applySelectedMap() {
  const sel = element('active-map-select');
  if (!sel || !sel.value) return;
  const entry = selectableMaps.find((m) => m.map_dir === sel.value) || { map_dir: sel.value, terrain_file: '' };
  try {
    const r = await apiPost('/api/v2/select_map', {
      map_dir: entry.map_dir,
      terrain_file: entry.terrain_file || '',
    });
    await loadMapVisuals();
    const running = lastState && lastState.stack_running;
    message(
      `已切换地图为 ${r.current.prior_map_dir}（${r.current.length_m}×${r.current.width_m} 米）` +
      (running ? '，并已实时热重载到运行中的定位与导航节点' : '')
    );
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

// ---- 地形与地图目录加载 ----
async function loadTerrainCatalog() {
  try {
    const cat = await apiGet('/api/v2/terrain_catalog');
    config = Object.assign({}, config, cat);
    const sources = config.terrain_sources || [];
    const fieldProjectSet = new Set(
      ((config.terrain_references && config.terrain_references.projects) || [])
        .filter((item) => (item.frame || 'field') === 'field')
        .map((item) => item.path)
    );
    const isStep = (path) => /\.st(?:ep|p)$/i.test(path);
    const fieldSources = [...sources.filter(isStep), ...sources.filter((p) => !isStep(p) && !/\.pcd$/i.test(p))];
    const mapSources = [
      ...(config.maps || []),
      ...sources.filter((p) => /\.(pcd|surf\.npz)$/i.test(p) && !fieldProjectSet.has(p)),
    ];
    const previewSources = sources.filter((p) => /\.surf\.npz$/i.test(p));

    const fill = (id, items) => {
      const dl = element(id);
      if (dl) dl.replaceChildren(...[...new Set(items)].map((v) => new Option(v, v)));
    };
    fill('surface-field-options', fieldSources);
    fill('surface-map-options', mapSources);
    fill('opt-map-options', config.maps || []);
    fill('terrain-seed-options', (config.terrain || []).map((d) => `${d}/terrain.json`));
    fill('terrain-preview-options', previewSources);
    document.dispatchEvent(new Event('terrain-sources'));
  } catch (e) {}
}

function setLamp(id, color) {
  const el = element(id);
  if (!el) return;
  el.className = 'dot ' + (color || '');
}

function colorSvgNode(id, color) {
  const rect = document.querySelector(`#${id} rect`);
  if (!rect) return;
  const map = { green: '#22c55e', yellow: '#f59e0b', red: '#ef4444', blue: '#38bdf8' };
  rect.setAttribute('stroke', map[color] || '#38bdf8');
}

// ---- 场地画布坐标映射（自适应 RMUL/RMUC 及任意原点偏移的先验地图与实时位姿） ----
let cachedStaticBounds = null;

function arenaDims() {
  const L = Number(terrainOverlay.length_m || 8.0);
  const W = Number(terrainOverlay.width_m || 12.0);
  return [L > 1 ? L : 8.0, W > 1 ? W : 12.0];
}

function arenaBox() {
  const [L, W] = arenaDims();
  if (Number.isFinite(Number(terrainOverlay.origin_x)) && Number.isFinite(Number(terrainOverlay.origin_y)) &&
      Number(terrainOverlay.span_x) > 1 && Number(terrainOverlay.span_y) > 1) {
    const ox = Number(terrainOverlay.origin_x);
    const oy = Number(terrainOverlay.origin_y);
    return [ox, ox + Number(terrainOverlay.span_x), oy, oy + Number(terrainOverlay.span_y)];
  }
  return [0, L, 0, W];
}

function recomputeStaticBounds() {
  let [minX, maxX, minY, maxY] = arenaBox();
  const includePts = pts => {
    if (!Array.isArray(pts)) return;
    for (let i = 0; i < pts.length; i++) {
      const px = Number(pts[i][0]);
      const py = Number(pts[i][1]);
      if (!Number.isFinite(px) || !Number.isFinite(py)) continue;
      if (Math.abs(px) > 200 || Math.abs(py) > 200) continue;
      if (px < minX) minX = px;
      if (px > maxX) maxX = px;
      if (py < minY) minY = py;
      if (py > maxY) maxY = py;
    }
  };
  includePts(priorPoints);
  includePts(terrainOverlay.tunnel_pts);
  includePts(terrainOverlay.trigger_pts);
  cachedStaticBounds = [minX, maxX, minY, maxY];
}

function mapViewBounds() {
  if (isNoPriorMode()) {
    const nav = (lastState && lastState.navigation) || {};
    const loc = (lastState && lastState.localization) || {};
    const navPos = nav.pos || {};
    const locPose = loc.pose || {};
    const rx = Number.isFinite(Number(navPos.x)) ? Number(navPos.x) : (Number.isFinite(Number(locPose.x)) ? Number(locPose.x) : 0);
    const ry = Number.isFinite(Number(navPos.y)) ? Number(navPos.y) : (Number.isFinite(Number(locPose.y)) ? Number(locPose.y) : 0);
    let minX = rx - 4.5, maxX = rx + 4.5, minY = ry - 4.5, maxY = ry + 4.5;
    const include = (pts) => {
      if (!Array.isArray(pts)) return;
      for (let i = 0; i < pts.length; i++) {
        const px = Number(pts[i][0]), py = Number(pts[i][1]);
        if (!Number.isFinite(px) || !Number.isFinite(py) || Math.abs(px) > 200 || Math.abs(py) > 200) continue;
        if (px < minX) minX = px;
        if (px > maxX) maxX = px;
        if (py < minY) minY = py;
        if (py > maxY) maxY = py;
      }
    };
    include(nav.obs_dyn);
    include(nav.obs_static);
    include(nav.path);
    const goal = nav.goal;
    if (goal && goal.has && Number.isFinite(Number(goal.x)) && Number.isFinite(Number(goal.y))) {
      minX = Math.min(minX, Number(goal.x) - 0.8);
      maxX = Math.max(maxX, Number(goal.x) + 0.8);
      minY = Math.min(minY, Number(goal.y) - 0.8);
      maxY = Math.max(maxY, Number(goal.y) + 0.8);
    }
    return [minX - 0.5, maxX + 0.5, minY - 0.5, maxY + 0.5];
  }
  if (!cachedStaticBounds) recomputeStaticBounds();
  let [minX, maxX, minY, maxY] = cachedStaticBounds;
  const pose = lastState && lastState.localization && lastState.localization.pose;
  if (pose && Number.isFinite(Number(pose.x)) && Number.isFinite(Number(pose.y))) {
    const rx = Number(pose.x), ry = Number(pose.y);
    if (Math.abs(rx) <= 200 && Math.abs(ry) <= 200) {
      if (rx - 0.6 < minX) minX = rx - 0.6;
      if (rx + 0.6 > maxX) maxX = rx + 0.6;
      if (ry - 0.6 < minY) minY = ry - 0.6;
      if (ry + 0.6 > maxY) maxY = ry + 0.6;
    }
  }
  const goal = lastState && lastState.navigation && lastState.navigation.goal;
  if (goal && goal.has && Number.isFinite(Number(goal.x)) && Number.isFinite(Number(goal.y))) {
    const gx = Number(goal.x), gy = Number(goal.y);
    if (Math.abs(gx) <= 200 && Math.abs(gy) <= 200) {
      if (gx - 0.5 < minX) minX = gx - 0.5;
      if (gx + 0.5 > maxX) maxX = gx + 0.5;
      if (gy - 0.5 < minY) minY = gy - 0.5;
      if (gy + 0.5 > maxY) maxY = gy + 0.5;
    }
  }
  const spanX = Math.max(1.0, maxX - minX);
  const spanY = Math.max(1.0, maxY - minY);
  const margin = Math.max(0.35, Math.min(1.5, Math.max(spanX, spanY) * 0.04));
  return [minX - margin, maxX + margin, minY - margin, maxY + margin];
}

function viewTransform(w, h) {
  const [minX, maxX, minY, maxY] = mapViewBounds();
  const spanX = Math.max(1e-3, maxX - minX);
  const spanY = Math.max(1e-3, maxY - minY);
  const pad = 26;
  const s = Math.min((w - 2 * pad) / spanX, (h - 2 * pad) / spanY);
  const ox = (w - spanX * s) / 2 - minX * s;
  const oy = h - ((h - spanY * s) / 2 - minY * s);
  return [ox, oy, s, minX, maxX, minY, maxY];
}

function worldToCanvas(x, y, w, h) {
  const [ox, oy, s] = viewTransform(w, h);
  return [ox + x * s, oy - y * s, s];
}

function canvasToWorld(cx, cy, w, h) {
  const [ox, oy, s] = viewTransform(w, h);
  return [(cx - ox) / s, (oy - cy) / s];
}

function drawArenaBase(ctx, w, h) {
  const [ax0, ax1, ay0, ay1] = arenaBox();
  const [ox, oy, s, minX, maxX, minY, maxY] = viewTransform(w, h);
  ctx.fillStyle = '#0b1017';
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = '#1d2838';
  ctx.lineWidth = 1;
  const spanMax = Math.max(maxX - minX, maxY - minY);
  const step = spanMax > 16 ? 2 : 1;
  const gxStart = Math.floor(minX / step) * step;
  const gxEnd = Math.ceil(maxX / step) * step;
  const gyStart = Math.floor(minY / step) * step;
  const gyEnd = Math.ceil(maxY / step) * step;
  for (let x = gxStart; x <= gxEnd; x += step) {
    const px = ox + x * s;
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke();
  }
  for (let y = gyStart; y <= gyEnd; y += step) {
    const py = oy - y * s;
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke();
  }
  const noPrior = isNoPriorMode();
  if (!noPrior) {
    const x0 = ox + ax0 * s, y0 = oy - ay1 * s;
    const x1 = ox + ax1 * s, y1 = oy - ay0 * s;
    ctx.strokeStyle = '#38bdf888';
    ctx.lineWidth = 2;
    ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);

    // 灰色低空先验场地墙体
    ctx.fillStyle = '#94a3b866';
    for (let i = 0; i < priorPoints.length; i++) {
      const px = ox + priorPoints[i][0] * s;
      const py = oy - priorPoints[i][1] * s;
      ctx.fillRect(px - 1, py - 1, 2.2, 2.2);
    }
  } else {
    ctx.save();
    ctx.fillStyle = '#38bdf8cc';
    ctx.font = 'bold 12px sans-serif';
    ctx.fillText('无先验实时感知视图（已隐藏旧官方地图 · 点击任意处下发目标）', 12, 20);
    ctx.restore();
  }

  // 原点 (0, 0) 与 +X / +Y 坐标轴指示
  const oxp = ox, oyp = oy;
  ctx.save();
  ctx.lineWidth = 2.2;
  ctx.font = 'bold 11px sans-serif';
  // +X 轴（红，向右）
  ctx.strokeStyle = '#ff7979';
  ctx.fillStyle = '#ff7979';
  ctx.beginPath(); ctx.moveTo(oxp, oyp); ctx.lineTo(oxp + 28, oyp); ctx.stroke();
  ctx.fillText('+X', oxp + 31, oyp + 4);
  // +Y 轴（绿，向上）
  ctx.strokeStyle = '#8bff98';
  ctx.fillStyle = '#8bff98';
  ctx.beginPath(); ctx.moveTo(oxp, oyp); ctx.lineTo(oxp, oyp - 28); ctx.stroke();
  ctx.fillText('+Y', oxp + 5, oyp - 26);
  // 原点圆点
  ctx.fillStyle = '#ffffff';
  ctx.beginPath(); ctx.arc(oxp, oyp, 3.5, 0, Math.PI * 2); ctx.fill();
  ctx.fillText('(0,0)', oxp + 6, oyp + 13);
  ctx.restore();
}

function drawRobotBox(ctx, x, y, yawBase, yawGimbal, passageMode, w, h) {
  const [rx, ry, s] = worldToCanvas(x || 0, y || 0, w, h);
  const half = 0.297 * s;

  // 1. 真实下底盘 0.594×0.594m 正方形（按 yaw_base 旋转：巡航高速小陀螺，过洞 90° 平滑对齐！）
  ctx.save();
  ctx.translate(rx, ry);
  ctx.rotate(-(yawBase || 0));
  ctx.fillStyle = passageMode === 'TUNNEL_DUCK' ? '#f59e0b55' : (passageMode === 'SLOPE_ALIGN' ? '#38bdf844' : '#22c55e33');
  ctx.strokeStyle = passageMode === 'TUNNEL_DUCK' ? '#f59e0b' : (passageMode === 'SLOPE_ALIGN' ? '#38bdf8' : '#22c55e');
  ctx.lineWidth = 2.4;
  ctx.fillRect(-half, -half, half * 2, half * 2);
  ctx.strokeRect(-half, -half, half * 2, half * 2);
  // 标注底盘前边（粗线），直观看到底盘朝向是否对齐洞口
  ctx.strokeStyle = '#fef08a';
  ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(half, -half * 0.7); ctx.lineTo(half, half * 0.7); ctx.stroke();
  ctx.restore();

  // 2. 云台/雷达朝向细线（yaw_gimbal）
  ctx.save();
  ctx.translate(rx, ry);
  ctx.rotate(-(yawGimbal || 0));
  ctx.strokeStyle = '#38bdf8';
  ctx.lineWidth = 1.8;
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(half + 10, 0); ctx.stroke();
  ctx.restore();
}

function drawOverviewMap(state) {
  const c = element('map-canvas');
  if (!c) return;
  const ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  drawArenaBase(ctx, w, h);

  const nav = state.navigation || {};
  const loc = state.localization || {};
  const navPos = nav.pos || {};
  const locPose = loc.pose || {};
  const rx = Number.isFinite(Number(navPos.x)) ? Number(navPos.x) : (Number.isFinite(Number(locPose.x)) ? Number(locPose.x) : 0);
  const ry = Number.isFinite(Number(navPos.y)) ? Number(navPos.y) : (Number.isFinite(Number(locPose.y)) ? Number(locPose.y) : 0);
  const yawG = Number.isFinite(Number(navPos.yaw_gimbal)) ? Number(navPos.yaw_gimbal) : (Number.isFinite(Number(locPose.yaw)) ? Number(locPose.yaw) : 0);
  const yawB = Number.isFinite(Number(navPos.yaw_base)) ? Number(navPos.yaw_base) : yawG;

  if (!isNoPriorMode()) {
    // 1. 矮洞提前缩头触发框（淡紫色半透明）
    ctx.fillStyle = '#a855f733';
    for (const pt of (terrainOverlay.trigger_pts || [])) {
      const [px, py, s] = worldToCanvas(pt[0], pt[1], w, h);
      const sz = Math.max(3, 0.12 * s);
      ctx.fillRect(px - sz / 2, py - sz / 2, sz, sz);
    }
    // 2. 250mm 真实矮洞区域（亮橙色）
    ctx.fillStyle = '#f59e0b88';
    for (const pt of (terrainOverlay.tunnel_pts || [])) {
      const [px, py, s] = worldToCanvas(pt[0], pt[1], w, h);
      const sz = Math.max(3.5, 0.10 * s);
      ctx.fillRect(px - sz / 2, py - sz / 2, sz, sz);
    }
  }

  // 3. 实时障碍地图：融合静态/墙体障碍（深红） + 动态实时障碍（亮红）
  const obsStatic = nav.obs_static || [];
  const obsDyn = nav.obs_dyn || [];
  ctx.fillStyle = '#b91c1c99';
  for (const pt of obsStatic) {
    const [px, py, s] = worldToCanvas(pt[0], pt[1], w, h);
    const sz = Math.max(3, 0.10 * s);
    ctx.fillRect(px - sz / 2, py - sz / 2, sz, sz);
  }
  ctx.fillStyle = '#ef4444ee';
  for (const pt of obsDyn) {
    const [px, py, s] = worldToCanvas(pt[0], pt[1], w, h);
    const sz = Math.max(4, 0.12 * s);
    ctx.fillRect(px - sz / 2, py - sz / 2, sz, sz);
  }
  const obsPill = element('obs-pts-pill');
  if (obsPill) obsPill.textContent = `静态障碍 ${obsStatic.length} / 动态障碍 ${obsDyn.length}`;

  // 4. 全局规划路径（蓝色）
  if (Array.isArray(nav.path) && nav.path.length > 1) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.6;
    ctx.beginPath();
    nav.path.forEach((pt, idx) => {
      const [px, py] = worldToCanvas(pt[0], pt[1], w, h);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // 5. MPPI 局部推演轨迹（青绿色）
  if (Array.isArray(nav.mppi_traj) && nav.mppi_traj.length > 1) {
    ctx.strokeStyle = '#4ade80';
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    nav.mppi_traj.forEach((pt, idx) => {
      const [px, py] = worldToCanvas(pt[0], pt[1], w, h);
      if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  // 6. 目标点（兼容 nav.goal = {has, x, y} 结构）
  const goal = nav.goal || {};
  if (goal.has) {
    const [gx, gy] = worldToCanvas(goal.x, goal.y, w, h);
    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 2.6;
    ctx.beginPath(); ctx.arc(gx, gy, 9, 0, Math.PI * 2); ctx.stroke();
    ctx.fillStyle = '#f59e0b';
    ctx.beginPath(); ctx.arc(gx, gy, 3.5, 0, Math.PI * 2); ctx.fill();
  }

  // 7. 真实底盘正方形 + 云台朝向
  drawRobotBox(ctx, rx, ry, yawB, yawG, nav.passage_mode, w, h);

  // 8. 正在拖拽设定初值时的实时瞄准圈与朝向箭头
  if (poseDrag && poseDrag.canvasId === 'map-canvas') {
    drawPoseDragOverlay(ctx, poseDrag, w, h);
  }
}

function drawPoseDragOverlay(ctx, d, w, h) {
  const [px, py] = worldToCanvas(d.x, d.y, w, h);
  const len = 36;
  const ex = px + Math.cos(d.yaw) * len;
  const ey = py - Math.sin(d.yaw) * len;
  ctx.save();
  ctx.strokeStyle = '#facc15';
  ctx.fillStyle = '#facc1533';
  ctx.lineWidth = 2.6;
  ctx.beginPath(); ctx.arc(px, py, 11, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(ex, ey); ctx.stroke();
  // 箭头尖
  const ang = Math.atan2(ey - py, ex - px);
  ctx.fillStyle = '#facc15';
  ctx.beginPath();
  ctx.moveTo(ex, ey);
  ctx.lineTo(ex - 10 * Math.cos(ang - 0.45), ey - 10 * Math.sin(ang - 0.45));
  ctx.lineTo(ex - 10 * Math.cos(ang + 0.45), ey - 10 * Math.sin(ang + 0.45));
  ctx.closePath();
  ctx.fill();
  ctx.font = 'bold 12px sans-serif';
  ctx.fillText(`初值 (${d.x.toFixed(2)}, ${d.y.toFixed(2)}) ${(d.yaw * 57.2958).toFixed(0)}°`, px + 14, py - 10);
  ctx.restore();
}

function drawMatchCanvas(state) {
  const c = element('match-canvas');
  if (!c) return;
  const ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  drawArenaBase(ctx, w, h);

  const loc = state.localization || {};
  const nav = state.navigation || {};
  const m = loc.match || loc.last_match || {};
  const inliers = m.inliers_2d || m.inlier_pts || [];
  const outliers = m.outliers_2d || m.outlier_pts || [];

  ctx.fillStyle = '#22c55e';
  for (const pt of inliers) {
    const [px, py] = worldToCanvas(pt[0], pt[1], w, h);
    ctx.fillRect(px - 2, py - 2, 4, 4);
  }
  ctx.fillStyle = '#ef4444';
  for (const pt of outliers) {
    const [px, py] = worldToCanvas(pt[0], pt[1], w, h);
    ctx.fillRect(px - 2.3, py - 2.3, 4.6, 4.6);
  }
  const navPos = nav.pos || {};
  const pose = loc.pose || {};
  drawRobotBox(
    ctx,
    pose.x || 0, pose.y || 0,
    navPos.yaw_base !== undefined ? navPos.yaw_base : (pose.yaw || 0),
    pose.yaw || 0,
    nav.passage_mode, w, h
  );
  if (poseDrag && poseDrag.canvasId === 'match-canvas') {
    drawPoseDragOverlay(ctx, poseDrag, w, h);
  }

  const pill = element('match-pts-pill');
  if (pill) pill.textContent = `内点 ${inliers.length} / 外点 ${outliers.length}`;
}

function updateBlocker(state) {
  const bar = element('blocker-bar');
  const lamps = state.lamps || {};
  const nav = state.navigation || {};
  const loc = state.localization || {};
  const ch = state.chassis || {};

  if (state.map_sync_mismatch) {
    bar.className = 'blocker-bar bad';
    bar.textContent = '当前阻断诊断：运行中导航节点加载的地图与当前所选地图不一致，请点击「切换此图」或重启系统！';
  } else if (terrainOverlay && terrainOverlay.frame_mismatch) {
    bar.className = 'blocker-bar bad';
    bar.textContent = `当前阻断诊断：${terrainOverlay.frame_mismatch_msg}`;
  } else if (!state.stack_running) {
    bar.className = 'blocker-bar warn';
    bar.textContent = '当前阻断诊断：导航系统未运行。请在上方「快速配置与启动」选好环境、场地与方式后点击启动。';
  } else if (state.control_locked || nav.emergency_locked) {
    bar.className = 'blocker-bar warn';
    bar.textContent = '当前阻断诊断：紧急操控锁已开启，底盘下发已暂停（点击下方黄色「已锁定（点击解锁）」按钮即可恢复）。';
  } else if (lamps.sensor === 'red') {
    bar.className = 'blocker-bar bad';
    bar.textContent = '当前阻断诊断：雷达或惯导超过 1 秒无有效数据，请检查仿真环境或雷达供电与网线连接。';
  } else if (lamps.chassis === 'red') {
    bar.className = 'blocker-bar bad';
    bar.textContent = '当前阻断诊断：底盘通信离线，请检查下位机串口连接或确认已处于仿真模式。';
  } else if (nav.fold_fault_active || ch.fold_state === 4) {
    bar.className = 'blocker-bar bad';
    bar.textContent = '当前阻断诊断：下位机折叠机构报 FAULT（电机离线或二次超时），底盘已强制停车，等待下位机自恢复。';
  } else if (nav.waiting_for_fold) {
    bar.className = 'blocker-bar warn';
    const fsVal = ch.fold_state !== undefined ? ch.fold_state : nav.fold_state;
    bar.textContent = `当前阻断诊断：已请求折叠过洞，正在洞口等待下位机上报已折叠到位（当前：${zhFoldState(fsVal)}）。`;
  } else {
    bar.className = 'blocker-bar ok';
    bar.textContent = `全链路运行正常：定位【${zhLocMode(loc.mode)}】｜通行【${zhPassage(nav.passage_mode)}】｜规划【${zhPlan(nav.plan_status)}】｜底盘收发 ${ch.tx_frames || 0}/${ch.rx_frames || 0}`;
  }
}

async function pollState() {
  if (_pollInFlight) return;
  _pollInFlight = true;
  try {
    const st = await apiGet('/api/v2/state');
    lastState = st;
    const lamps = st.lamps || {};
    setLamp('lamp-sensor', lamps.sensor);
    setLamp('lamp-chassis', lamps.chassis);
    setLamp('lamp-localization', lamps.localization);
    setLamp('lamp-navigation', lamps.navigation);
    setLamp('lamp-bag', st.bag_recording ? 'green' : (st.auto_record ? 'yellow' : ''));
    element('lamp-bag-text').textContent = st.bag_recording ? '录包中（分段）' : (st.auto_record ? '自动录包就绪' : '自动录包已关');

    const arBtn = element('btn-auto-record');
    if (arBtn) {
      arBtn.className = st.auto_record ? 'ok' : '';
      arBtn.textContent = st.auto_record ? '自动日志与录包：开' : '自动日志与录包：关';
    }
    const arSw = element('sw-auto-record');
    if (arSw) arSw.checked = !!st.auto_record;
    const arenaSel = element('sim-arena-select');
    if (arenaSel && st.sim_arena && document.activeElement !== arenaSel) {
      arenaSel.value = st.sim_arena;
    }

    colorSvgNode('node-sensor', lamps.sensor);
    colorSvgNode('node-loc', lamps.localization);
    colorSvgNode('node-nav', lamps.navigation);
    colorSvgNode('node-mcu', lamps.chassis);

    const loc = st.localization || {};
    const nav = st.navigation || {};
    const ch = st.chassis || {};
    const pose = loc.pose || {};
    const navPos = nav.pos || {};

    const lockBtn = element('btn-lock');
    if (lockBtn) {
      const isLocked = !!(st.control_locked || nav.emergency_locked);
      lockBtn.hidden = !isLocked;
      if (isLocked) {
        lockBtn.className = 'warn';
        lockBtn.textContent = '已锁定（点击解锁）';
      }
    }
    const arNow = st.arena || {};
    if (arNow.prior_map_dir && terrainOverlay &&
        (arNow.prior_map_dir !== terrainOverlay.prior_map_dir || arNow.terrain_file !== terrainOverlay.terrain_file)) {
      loadMapVisuals();
      loadSelectableMaps(true);
    }

    const sensorOk = lamps.sensor === 'green';
    element('nav-state-pill').textContent = zhNavState(nav.nav_state);
    element('svg-sensor-sub').textContent = sensorOk ? `延迟 ${Number(loc.sensor_age_s || 0).toFixed(2)} 秒` : '等待数据';
    element('svg-loc-sub').textContent = zhLocMode(loc.mode);
    element('svg-nav-sub').textContent = zhPassage(nav.passage_mode);
    element('svg-mcu-sub').textContent = ch.online
      ? ((ch.transport === 'sim' || ch.transport === 'gazebo') ? '仿真在线' : '串口在线')
      : '离线';
    const fsVal = ch.fold_state !== undefined ? ch.fold_state : nav.fold_state;
    element('svg-passage-sub').textContent = `通行：${zhPassage(nav.passage_mode)} · ${zhFoldState(fsVal)}`;
    element('svg-yaw-sub').textContent = `航向模式：${zhYawMode(nav.yaw_mode)}`;

    const yawBaseDeg = ((navPos.yaw_base !== undefined ? navPos.yaw_base : (pose.yaw || 0)) * 57.2958).toFixed(1);
    const yawGimbalDeg = ((pose.yaw || 0) * 57.2958).toFixed(1);
    element('ov-env').textContent = `${st.sim_mode_label || '未运行'}`;
    element('ov-pose').textContent =
      `X=${Number(pose.x || 0).toFixed(2)} 米, Y=${Number(pose.y || 0).toFixed(2)} 米, 底盘偏航=${yawBaseDeg}°（云台 ${yawGimbalDeg}°）`;

    const cmd = nav.cmd || {};
    const vx = cmd.vx !== undefined ? cmd.vx : (cmd[0] || 0);
    const vy = cmd.vy !== undefined ? cmd.vy : (cmd[1] || 0);
    const wr = cmd.wr !== undefined ? cmd.wr : (cmd[2] || 0);
    element('ov-cmd').textContent =
      `前后=${Number(vx).toFixed(2)} 米/秒, 左右=${Number(vy).toFixed(2)} 米/秒, 底盘旋转=${Number(wr).toFixed(2)} 弧度/秒`;

    const goal = nav.goal || {};
    element('ov-goal').textContent = goal.has
      ? `(${Number(goal.x).toFixed(2)} 米, ${Number(goal.y).toFixed(2)} 米) · 剩余 ${Number(goal.dist || 0).toFixed(2)} 米 · ${zhPlan(nav.plan_status)}`
      : '无目标（请在下方赛场图点击下发）';
    element('ov-perf').textContent = `单步耗时 ${Number(nav.mppi_ms || 0).toFixed(2)} 毫秒 · 最小净空 ${Number(nav.min_clearance_m || 0).toFixed(2)} 米`;

    element('loc-mode').textContent = zhLocMode(loc.mode);
    const lm = loc.match || loc.last_match || {};
    const conf = lm.confidence || lm.grade;
    element('loc-grade-pill').textContent = conf ? zhGrade(conf) : '等待匹配';
    element('loc-grade').textContent = conf
      ? `${zhGrade(conf)} · 内点率 ${(Number(lm.inlier_ratio || 0) * 100).toFixed(0)}% · 均方根误差 ${Number(lm.rmse_m || 0).toFixed(3)} 米`
      : '等待首次低空匹配';
    element('loc-age').textContent = sensorOk ? `${Number(loc.sensor_age_s || 0).toFixed(2)} 秒` : '超时无数据';
    const amText = `低空 ${loc.auto_map_voxels || 0} / 全3D ${loc.auto_map_full_voxels || 0} 体素（已安全落盘 ${loc.auto_map_flushes || 0} 次）`;
    element('loc-automap').textContent = amText;
    if (element('ql-mapping-voxels')) {
      element('ql-mapping-voxels').textContent = `已扫 ${loc.auto_map_full_voxels || 0} 体素（低空 ${loc.auto_map_voxels || 0}）`;
    }
    if (element('map-live-voxels')) element('map-live-voxels').textContent = amText;
    if (element('map-live-path') && loc.auto_map_path) element('map-live-path').textContent = loc.auto_map_path;
    element('match-summary').textContent = conf
      ? `内点率 ${(Number(lm.inlier_ratio || 0) * 100).toFixed(0)}% · 误差 ${Number(lm.rmse_m || 0).toFixed(3)} 米`
      : '等待低空匹配…';

    if (!qlState.userTouched) {
      const lbl = String(st.sim_mode_label || '');
      if (lbl.includes('Gazebo')) qlState.env = 'gazebo';
      else if (lbl.includes('真车')) qlState.env = 'real';
      const ar = st.arena || {};
      const pd = String(ar.prior_map_dir || '').toLowerCase();
      if (pd.includes('/custom/') || pd.startsWith('maps/custom')) qlState.venue = 'custom';
      else if (pd.includes('rmuc') || st.sim_arena === 'rmuc') qlState.venue = 'rmuc';
      else if (pd.includes('rmul') || st.sim_arena === 'rmul') qlState.venue = 'rmul';
      if (st.mapping_mode) qlState.intent = 'mapping';
      else if (st.switches && st.switches.use_prior_terrain_map === false) qlState.intent = 'direct';
      else qlState.intent = 'match';
    }
    renderQuickLaunch();

    const effSw = st.switches || loc.switches;
    if (effSw) {
      element('sw-prior').checked = !!effSw.use_prior_terrain_map;
      element('sw-startup').checked = !!effSw.match_on_startup;
      element('sw-cont').checked = !!effSw.continuous_match_correction;
      const fpcEl = element('sw-free-prior-clear');
      if (fpcEl && effSw.allow_free_prior_ray_clear !== undefined) {
        fpcEl.checked = !!effSw.allow_free_prior_ray_clear;
      }
    }
    const noPriorNow = isNoPriorMode();
    if (element('btn-goal-1')) element('btn-goal-1').textContent = noPriorNow ? '测试目标：前方 +2.0m' : '测试目标：敌方对角';
    if (element('btn-goal-2')) element('btn-goal-2').textContent = noPriorNow ? '测试目标：左侧 +2.0m' : '测试目标：场中 / 洞口';
    if (element('btn-goal-spawn')) element('btn-goal-spawn').textContent = noPriorNow ? '返回原点 (0,0)' : '返回己方出发点';
    const qp = st.quick_params;
    if (qp) {
      const obsVal = Number(qp.obs_z_max_m);
      const matchVal = Number(qp.match_z_max_m);
      const velVal = Number(qp.max_vel_xy_mps);
      if (Number.isFinite(obsVal)) {
        for (const id of ['qp-obs-z', 'cfg-qp-obs-z']) {
          const inp = element(id);
          if (inp && document.activeElement !== inp) inp.value = obsVal.toFixed(2);
        }
      }
      if (Number.isFinite(matchVal)) {
        for (const id of ['qp-match-z', 'cfg-qp-match-z']) {
          const inp = element(id);
          if (inp && document.activeElement !== inp) inp.value = matchVal.toFixed(2);
        }
      }
      if (Number.isFinite(velVal)) {
        for (const id of ['qp-max-vel', 'cfg-qp-max-vel']) {
          const inp = element(id);
          if (inp && document.activeElement !== inp) inp.value = velVal.toFixed(2);
        }
      }
      const qpText = `障碍 ≤ ${Number.isFinite(obsVal) ? obsVal.toFixed(2) : '-'}m · 匹配 ≤ ${Number.isFinite(matchVal) ? matchVal.toFixed(2) : '-'}m · 限速 ${Number.isFinite(velVal) ? velVal.toFixed(1) : '-'}m/s`;
      if (element('qp-status-pill')) element('qp-status-pill').textContent = qpText;
      if (element('cfg-qp-pill')) element('cfg-qp-pill').textContent = qpText;
    }
    const isMapping = !!st.mapping_mode;
    const mmBtn = element('btn-mapping-mode');
    if (mmBtn) {
      mmBtn.className = isMapping ? 'warn' : '';
      mmBtn.textContent = isMapping ? '当前：纯建图模式（点此切回先验导航）' : '一键进入纯建图模式';
    }
    const mmPill = element('map-mode-pill');
    if (mmPill) {
      mmPill.textContent = isMapping ? '纯建图模式（无先验纯里程计建图）' : '先验导航模式（后台同步建图）';
    }

    if (st.optimizer) {
      element('opt-state-pill').textContent = st.optimizer.status || '空闲';
      element('btn-opt-start').disabled = !!st.optimizer.running;
      if (Array.isArray(st.optimizer.log_tail) && st.optimizer.log_tail.length) {
        element('opt-log').textContent = st.optimizer.log_tail.join('\n');
      }
      const annBtn = element('btn-opt-annotate');
      if (annBtn) annBtn.hidden = !(st.optimizer.status === '已完成' && st.optimizer.output);
    }

    if (Array.isArray(st.log_tail) && st.log_tail.length) {
      element('live-log').textContent = st.log_tail.join('\n');
    }

    updateBlocker(st);
    drawOverviewMap(st);
    drawMatchCanvas(st);
  } catch (e) {
  } finally {
    _pollInFlight = false;
  }
}

// ---- 系统控制与自动录包开关 ----
async function setAutoRecordFlag(enabled) {
  try {
    const r = await apiPost('/api/v2/auto_record', { enabled: !!enabled });
    message(r.auto_record ? '已开启：启动定位导航时将自动记录日志与 10 秒分段数据包' : '已关闭启动自动录包（仍保留黑匣子日志）');
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function toggleAutoRecord() {
  const next = !(lastState && lastState.auto_record);
  await setAutoRecordFlag(next);
}

async function setSimArena(arena) {
  const val = String(arena || 'rmul').trim().toLowerCase();
  try {
    const r = await apiPost('/api/v2/sim_arena', { arena: val });
    const labelMap = { rmul: 'RMUL (3v3)', rmuc: 'RMUC (7v7)', custom_room: '陌生房间 (10×8m 自定义)' };
    const label = labelMap[r.sim_arena] || r.sim_arena;
    const running = lastState && lastState.stack_running;
    message(
      `已选择 Gazebo 仿真场地：${label}` +
      (running ? '；请先点击「停止系统」再重新启动仿真以切换场地' : '')
    );
    if (element('tab-config')?.classList.contains('active')) loadConfigs();
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function startStack(mode) {
  try {
    const payload = {
      mode: mode || 'gazebo',
      gui: true,
    };
    if (payload.mode !== 'real') {
      const arenaSel = element('sim-arena-select');
      payload.arena = (arenaSel && arenaSel.value) || 'rmul';
    }
    const r = await apiPost('/api/v2/stack/start', payload);
    const recNote = r.auto_record ? '，已同步开启 10 秒分段防断电录包' : '';
    message(`${r.mode || '导航系统'}已启动${recNote}`);
    return r;
  } catch (e) {
    message(e.message, true);
  }
}

async function stopStack() {
  try {
    const r = await apiPost('/api/v2/stack/stop');
    message(r.message || '系统已停止');
  } catch (e) {
    message(e.message, true);
  }
}

async function locAction(payload) {
  try {
    const r = await apiPost('/api/v2/loc/action', payload);
    if (r && r.ok === false) {
      message(r.error || '定位指令发送失败：ROS 2 桥接未连接', true);
      return false;
    }
    message('定位指令已发送');
    return true;
  } catch (e) {
    message(e.message, true);
    return false;
  }
}

async function triggerMatchNow() {
  const pose = (lastState && lastState.localization && lastState.localization.pose) || {};
  const sp = (lastState && lastState.arena && Array.isArray(lastState.arena.spawn_pose_self) && lastState.arena.spawn_pose_self.length === 3)
    ? lastState.arena.spawn_pose_self
    : [1.25, 1.25, 1.5708];
  const px = Number.isFinite(Number(pose.x)) ? Number(pose.x) : Number(sp[0]);
  const py = Number.isFinite(Number(pose.y)) ? Number(pose.y) : Number(sp[1]);
  const pyaw = Number.isFinite(Number(pose.yaw)) ? Number(pose.yaw) : Number(sp[2]);
  await locAction({ action: 'trigger_match', x: px, y: py, yaw: pyaw, auto_apply: true });
}

async function navAction(payload) {
  try {
    const r = await apiPost('/api/v2/nav/action', payload);
    if (r && r.ok === false) {
      message(r.error || '导航指令发送失败：ROS 2 桥接未连接', true);
      return false;
    }
    return true;
  } catch (e) {
    message(e.message, true);
    return false;
  }
}

async function toggleLock() {
  const next = !(lastState && lastState.control_locked);
  const ok = await navAction({ action: 'set_lock', locked: next });
  if (ok) message(next ? '已开启紧急操控锁（暂停下发速度）' : '已解除操控锁，允许自主行驶');
  pollState();
}

async function sendGoal(x, y) {
  const ok = await navAction({ action: 'set_goal', x: Number(x), y: Number(y) });
  if (ok) message(`已下发目标点：(${Number(x).toFixed(2)} 米, ${Number(y).toFixed(2)} 米)`);
}

async function sendGoalSpawn() {
  if (isNoPriorMode()) {
    return sendGoal(0.0, 0.0);
  }
  const sp = (lastState && lastState.arena && Array.isArray(lastState.arena.spawn_pose_self) && lastState.arena.spawn_pose_self.length >= 2)
    ? lastState.arena.spawn_pose_self
    : [1.25, 1.25];
  await sendGoal(Number(sp[0]), Number(sp[1]));
}

async function sendGoalPreset(kind) {
  if (isNoPriorMode()) {
    const pose = (lastState && lastState.localization && lastState.localization.pose) || {};
    const rx = Number.isFinite(Number(pose.x)) ? Number(pose.x) : 0.0;
    const ry = Number.isFinite(Number(pose.y)) ? Number(pose.y) : 0.0;
    const yaw = Number.isFinite(Number(pose.yaw)) ? Number(pose.yaw) : 0.0;
    if (kind === 'opposite') {
      return sendGoal(rx + 2.0 * Math.cos(yaw), ry + 2.0 * Math.sin(yaw));
    }
    if (kind === 'tunnel_or_center') {
      return sendGoal(rx - 2.0 * Math.sin(yaw), ry + 2.0 * Math.cos(yaw));
    }
  }
  const [ax0, ax1, ay0, ay1] = arenaBox();
  const spanX = ax1 - ax0;
  const spanY = ay1 - ay0;
  const isRmul8x12 = (Math.abs(ax0) <= 0.6 && Math.abs(ay0) <= 0.6 && spanX < 10.5 && spanY > 10.5);
  if (kind === 'opposite') {
    if (isRmul8x12) return sendGoal(6.75, 10.75);
    const margin = Math.min(2.5, Math.min(spanX, spanY) * 0.15);
    return sendGoal(ax1 - margin, ay1 - margin);
  }
  if (kind === 'tunnel_or_center') {
    if (isRmul8x12) return sendGoal(7.45, 10.0);
    return sendGoal(0.5 * (ax0 + ax1), 0.5 * (ay0 + ay1));
  }
}

async function applyPreset(preset) {
  try {
    const sel = element('active-map-select');
    const mapDir = (preset === 'custom_map_test' && sel) ? sel.value : '';
    const r = await apiPost('/api/v2/preset', { preset, map_dir: mapDir });
    await Promise.all([loadMapVisuals(), loadSelectableMaps(true)]);
    qlState.userTouched = false;
    const running = lastState && lastState.stack_running;
    const reloadHint = (running && r.reloaded_live) ? '，已实时热重载地图到运行中的定位与导航节点' : '';
    message(`已应用预设：${r.title}${reloadHint}`);
    if (element('tab-config')?.classList.contains('active')) loadConfigs();
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function applyQuickMaxVel(val) {
  const v = Number(val);
  if (!Number.isFinite(v)) return message('请输入有效的最大平移速度（米/秒）', true);
  try {
    const r = await apiPost('/api/v2/quick_params', { max_vel_xy_mps: v });
    const q = r.quick_params || {};
    const eff = Number(q.max_vel_xy_mps ?? v);
    for (const id of ['qp-max-vel', 'cfg-qp-max-vel']) {
      if (element(id)) element(id).value = eff.toFixed(2);
    }
    message(`已更新最大平移速度上限为 ${eff.toFixed(2)} m/s（实时生效并写入配置）`);
    if (element('tab-config')?.classList.contains('active')) loadConfigs();
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function submitQuickMaxVel(inputId = 'qp-max-vel') {
  const inp = element(inputId);
  if (!inp) return;
  await applyQuickMaxVel(parseFloat(inp.value));
}

async function applyQuickObsHeight(val) {
  const v = Number(val);
  if (!Number.isFinite(v)) return message('请输入有效的障碍物最大高度（米）', true);
  try {
    const r = await apiPost('/api/v2/quick_params', { obs_z_max_m: v });
    const q = r.quick_params || {};
    const eff = Number(q.obs_z_max_m ?? v);
    for (const id of ['qp-obs-z', 'cfg-qp-obs-z']) {
      if (element(id)) element(id).value = eff.toFixed(2);
    }
    message(`已更新障碍物最大高度为 ${eff.toFixed(2)} 米（${Math.round(eff * 100)} cm，常态/缩头统一生效并写入配置）`);
    if (element('tab-config')?.classList.contains('active')) loadConfigs();
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function submitQuickObsHeight(inputId = 'qp-obs-z') {
  const inp = element(inputId);
  if (!inp) return;
  await applyQuickObsHeight(parseFloat(inp.value));
}

async function applyQuickMatchHeight(val) {
  const v = Number(val);
  if (!Number.isFinite(v)) return message('请输入有效的匹配过滤高度（米）', true);
  try {
    const r = await apiPost('/api/v2/quick_params', { match_z_max_m: v });
    const q = r.quick_params || {};
    const eff = Number(q.match_z_max_m ?? v);
    for (const id of ['qp-match-z', 'cfg-qp-match-z']) {
      if (element(id)) element(id).value = eff.toFixed(2);
    }
    message(`已更新匹配过滤高度上限为 ${eff.toFixed(2)} 米（${Math.round(eff * 100)} cm，实时生效并写入配置）`);
    if (element('tab-config')?.classList.contains('active')) loadConfigs();
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function submitQuickMatchHeight(inputId = 'qp-match-z') {
  const inp = element(inputId);
  if (!inp) return;
  await applyQuickMatchHeight(parseFloat(inp.value));
}

async function clearGoal() {
  await navAction({ action: 'clear_goal' });
  message('已清除当前目标点');
}

async function pushSwitches() {
  try {
    const fpcEl = element('sw-free-prior-clear');
    const r = await apiPost('/api/v2/switches', {
      use_prior_terrain_map: element('sw-prior').checked,
      match_on_startup: element('sw-startup').checked,
      continuous_match_correction: element('sw-cont').checked,
      allow_free_prior_ray_clear: fpcEl ? !!fpcEl.checked : false,
    });
    message(r.mapping_mode ? '已切换至纯建图模式并写入配置' : '定位与先验开关已更新并保存');
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function setMappingMode(enabled) {
  try {
    await apiPost('/api/v2/mapping_mode', { enabled: !!enabled });
    qlState.intent = enabled ? 'mapping' : 'match';
    renderQuickLaunch();
    message(enabled
      ? '已进入纯建图模式（关闭先验匹配，后台 5 cm 体素持续建图；完成后可一键保存到 maps/）'
      : '已恢复先验定位导航模式（仍保持后台同步建图）');
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function toggleMappingMode() {
  const next = !(lastState && lastState.mapping_mode);
  await setMappingMode(next);
}

async function clearAutoMap() {
  await locAction({ action: 'clear_auto_map' });
  message('已清空当前建图体素，可重新移动机器人扫描场地');
}

async function refreshMapSessions() {
  try {
    const l = await apiGet('/api/v2/logs');
    const sel = element('save-map-session');
    if (!sel) return;
    const prev = sel.value;
    const opts = [new Option('当前运行会话（立即刷盘最新体素）', '')];
    for (const item of (l.logs || [])) {
      if (item.has_auto_map) {
        opts.push(new Option(`历史会话 ${item.name}（含自动建图 · ${item.size_mb} MB）`, item.name));
      }
    }
    sel.replaceChildren(...opts);
    if ([...sel.options].some(o => o.value === prev)) sel.value = prev;
  } catch (e) {}
}

async function saveCurrentMap(name = '', session = '') {
  try {
    const r = await apiPost('/api/v2/map/save_current', { name, session });
    lastSavedMapPcd = r.pcd_path || '';
    lastSavedMapFullPcd = r.full_pcd_path || '';
    lastSavedMapDir = r.map_dir || '';
    lastSavedSurfNpz = '';
    const fullNote = r.has_full_pcd ? ` + 全3D含地面图 (${r.full_points || 0} 点)` : '';
    const msg = `建图保存成功：${r.map_dir}（低空 ${r.points || 0} 点${fullNote}，${r.size_kb || 0} KB）`;
    message(msg);
    if (element('save-map-result')) element('save-map-result').textContent = msg;
    if (element('save-map-next')) element('save-map-next').hidden = !lastSavedMapDir;
    if (element('btn-apply-saved-custom')) element('btn-apply-saved-custom').hidden = true;
    await Promise.all([loadSelectableMaps(), loadTerrainCatalog(), refreshMapSessions()]);
    return r;
  } catch (e) {
    if (element('save-map-result')) element('save-map-result').textContent = '保存失败：' + e.message;
    message(e.message, true);
  }
}

async function _runAutoTerrain(mapDir) {
  if (!mapDir) return message('请先选择或保存一个地图目录', true);
  try {
    if (element('save-map-result')) element('save-map-result').textContent = `正在为 ${mapDir} 自动识别地面/墙体并生成 terrain.bin…`;
    const r = await apiPost('/api/v2/map/auto_terrain', { map_dir: mapDir });
    lastSavedMapDir = r.map_dir || mapDir;
    lastSavedSurfNpz = r.surf_npz || '';
    const tunnelNote = r.tunnel_cells > 0 ? `，自动识别限高洞 ${r.tunnel_cells} 格` : '';
    const msg = `自动地形生成完成：${r.terrain_file}（平地 ${r.flat_cells} 格 / 障碍 ${r.obstacle_cells} 格${tunnelNote}，地面高度 ${r.z_floor_m}m）`;
    message(msg);
    if (element('save-map-result')) element('save-map-result').textContent = msg;
    if (element('save-map-next')) element('save-map-next').hidden = false;
    if (element('btn-apply-saved-custom')) element('btn-apply-saved-custom').hidden = false;
    await Promise.all([loadSelectableMaps(), loadTerrainCatalog()]);
    return r;
  } catch (e) {
    if (element('save-map-result')) element('save-map-result').textContent = '自动生成地形失败：' + e.message;
    message(e.message, true);
  }
}

async function autoGenerateSavedMapTerrain() {
  await _runAutoTerrain(lastSavedMapDir);
}

async function autoGenerateSelectedMapTerrain() {
  const sel = element('auto-terrain-map-select');
  await _runAutoTerrain(sel ? sel.value : '');
}

async function applySavedCustomMapPreset() {
  if (!lastSavedMapDir) return;
  try {
    const r = await apiPost('/api/v2/preset', { preset: 'custom_map_test', map_dir: lastSavedMapDir });
    await Promise.all([loadMapVisuals(), loadSelectableMaps(true)]);
    qlState.venue = 'custom';
    qlState.intent = 'match';
    renderQuickLaunch();
    const running = lastState && lastState.stack_running;
    message(`已切换到自定义地图 ${lastSavedMapDir} 并应用「${r.title}」` + (running ? '（已热重载到运行中节点）' : ''));
    switchTab('overview');
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

async function quickSaveCurrentMap() {
  const nameInp = element('ql-map-name');
  await saveCurrentMap(nameInp ? nameInp.value.trim() : '', '');
}

onSubmit('save-map-form', async () => {
  await saveCurrentMap(element('save-map-name').value, element('save-map-session').value);
});

function openSavedMapInTerrain() {
  const src = lastSavedSurfNpz || lastSavedMapFullPcd || lastSavedMapPcd;
  if (!src) return;
  document.dispatchEvent(new CustomEvent('terrain-map-source', { detail: { source: src, autoOpen: true } }));
  switchTab('terrain');
}

function fillSavedMapToStitch() {
  if (!lastSavedMapPcd) return;
  element('st-in').value = lastSavedMapPcd;
  element('st-out').value = lastSavedMapPcd.replace(/prior_low\.pcd$/, 'prior_stitched.pcd');
  message(`已将 ${lastSavedMapPcd} 填入 180° 对称拼接输入`);
}

function updatePosePickUi() {
  const btn = element('btn-pick-pose');
  const title = element('map-canvas-title');
  if (btn) {
    btn.className = posePickMode ? 'warn' : '';
    btn.textContent = posePickMode ? '正在地图点选初值（点此取消）' : '地图点选/拖拽设初值';
  }
  if (title) {
    title.textContent = posePickMode
      ? '实时赛场导航与障碍地图（按住拖拽设定定位初值与朝向）'
      : '实时赛场导航与障碍地图（点击下发目标点）';
  }
}

function togglePosePickMode() {
  posePickMode = !posePickMode;
  poseDrag = null;
  updatePosePickUi();
  if (posePickMode) message('请在地图上按住左键选位置、拖拽拉出朝向箭头后松开以设定初值');
}

async function commitPickedPose(x, y, yaw) {
  lastPickedPose = { x, y, yaw };
  const deg = (yaw * 57.2958).toFixed(1);
  if (element('picked-pose-hint')) {
    element('picked-pose-hint').textContent = `上次点选初值：X=${x.toFixed(2)} 米, Y=${y.toFixed(2)} 米, 偏航=${deg}°`;
  }
  const rematch = element('sw-pick-rematch') ? element('sw-pick-rematch').checked : true;
  const isMapping = !!(lastState && lastState.mapping_mode);
  if (rematch && !isMapping) {
    // Only trigger_match (auto_apply=true) so a slightly off click never pollutes pose or cancels retry!
    await locAction({ action: 'trigger_match', x, y, yaw, auto_apply: true });
    message(`已以 (${x.toFixed(2)}, ${y.toFixed(2)}, ${deg}°) 为初值触发低空精匹配（绿灯将自动锁定）`);
  } else {
    await locAction({ action: 'apply_pose', x, y, yaw });
    message(`已直接应用点选位姿：(${x.toFixed(2)}, ${y.toFixed(2)}, ${deg}°)`);
  }
}

// ---- 离线地图优化与 180° 半场拼接 ----
onSubmit('opt-form', async () => {
  try {
    const r = await apiPost('/api/v2/optimizer/start', {
      source: element('opt-in').value,
      output: element('opt-out').value,
      threads: parseInt(element('opt-threads').value || '4', 10),
      mls: element('opt-mls').checked,
      raycasting: element('opt-ray').checked,
      origin_x: parseFloat(element('opt-ox').value || '0'),
      origin_y: parseFloat(element('opt-oy').value || '0'),
      origin_z: parseFloat(element('opt-oz').value || '0'),
    });
    message(`离线地图优化已启动，将输出至 ${r.output}`);
    pollState();
  } catch (e) {
    message(e.message, true);
  }
});

async function stopOptimizer() {
  try {
    const r = await apiPost('/api/v2/optimizer/stop');
    message(r.message || '已取消任务');
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

function openOptimizedInTerrain() {
  const out = lastState && lastState.optimizer && lastState.optimizer.output;
  if (!out) return;
  document.dispatchEvent(new CustomEvent('terrain-map-source', { detail: out }));
  switchTab('terrain');
}

async function runStitch180() {
  element('stitch-out').textContent = '正在执行 180° 对称拼接，请稍候…';
  try {
    const r = await apiPost('/api/v2/map/stitch180', {
      in_pcd: element('st-in').value,
      out_pcd: element('st-out').value,
      length: parseFloat(element('st-len').value),
      width: parseFloat(element('st-wid').value),
    });
    element('stitch-out').textContent = r.output || '拼接完成';
    message('半场 180° 对称拼接完成');
  } catch (e) {
    element('stitch-out').textContent = '拼接失败：' + e.message;
    message(e.message, true);
  }
}

async function runSimSuite() {
  try {
    await apiPost('/api/v2/sim/run_suite');
    message('已启动 6 场景闭环回归测试，完成后请刷新评测报告');
  } catch (e) {
    message(e.message, true);
  }
}

async function loadConfigs() {
  allConfigs = await apiGet('/api/v2/configs');
  selectConfig();
}

function selectConfig() {
  const k = element('cfg-select').value;
  element('cfg-editor').value = allConfigs[k] || '';
}

async function saveCurrentConfig() {
  const k = element('cfg-select').value;
  const content = element('cfg-editor').value;
  try {
    const r = await apiPost('/api/v2/configs/' + k, { content });
    element('cfg-msg').textContent = `保存成功：${r.saved}`;
    allConfigs[k] = content;
    message('参数配置已校验并保存');
  } catch (e) {
    element('cfg-msg').textContent = '保存失败：' + e.message;
    message(e.message, true);
  }
}

async function refreshLogsAndReports() {
  const [l, rb] = await Promise.all([
    apiGet('/api/v2/logs'),
    apiGet('/api/v2/replay_bags').catch(() => ({ bags: [] })),
  ]);
  element('logs-list').innerHTML = (l.logs || []).length
    ? (l.logs || []).map(x => {
        const tags = [];
        if (x.has_blackbox) tags.push('黑匣子日志');
        if (x.has_bag) tags.push(`分段数据包(${Number(x.bag_segments || 0)}片)`);
        if (x.has_auto_map) tags.push('自动建图');
        return `<div>会话 <strong>${escapeHtml(x.name)}</strong> · ${escapeHtml(x.size_mb)} MB${tags.length ? ' · ' + escapeHtml(tags.join(' / ')) : ''}</div>`;
      }).join('')
    : '暂无运行日志记录';

  const replaySel = element('replay-bag-select');
  if (replaySel) {
    const prev = replaySel.value;
    const bags = rb.bags || [];
    if (bags.length) {
      replaySel.replaceChildren(...bags.map(b => new Option(b.label, b.bag_path)));
      if (prev && bags.some(b => b.bag_path === prev)) replaySel.value = prev;
    } else {
      replaySel.replaceChildren(new Option('暂无包含雷达与惯导的可回放录包', ''));
    }
  }

  const r = await apiGet('/api/v2/reports');
  const g = element('reports-gallery');
  g.innerHTML = '';
  const nameZh = {
    phase1_localization: '第一阶段：实车赛场低空定位验证',
    phase2_sim: '第二阶段：六大核心场景闭环仿真评测',
  };
  for (const rep of (r.reports || [])) {
    for (const f of rep.files) {
      if (f.endsWith('.png') || f.endsWith('.gif')) {
        const url = `/reports/${encodeURIComponent(rep.name)}/${encodeURIComponent(f)}?t=${Date.now()}`;
        const title = escapeHtml(`${nameZh[rep.name] || rep.name} / ${f}`);
        g.innerHTML += `<div class="report-card"><div class="muted" style="margin-bottom:6px">${title}</div><a href="${url}" target="_blank"><img src="${url}" alt="${title}"></a></div>`;
      }
    }
  }
  if (!g.innerHTML) g.innerHTML = '<div class="muted">暂无可视化评测报告，请点击「一键运行 6 场景闭环回归」生成。</div>';
}

async function startBagReplay() {
  const sel = element('replay-bag-select');
  const bagPath = sel ? sel.value : '';
  if (!bagPath) return message('没有可回放的 MCAP 录包', true);
  const rate = parseFloat((element('replay-rate-select') && element('replay-rate-select').value) || '1.0');
  const loop = !!(element('replay-loop') && element('replay-loop').checked);
  try {
    const r = await apiPost('/api/v2/stack/replay', { bag_path: bagPath, rate, loop });
    message(`${r.mode || '录包回放'}已启动，正在切换回总览页…`);
    switchTab('overview');
    pollState();
  } catch (e) {
    message(e.message, true);
  }
}

// 赛场图（默认点击发目标点；开启点选初值模式时按下拖拽设初值）+ 三色匹配图（随时按下拖拽设初值）
function eventToWorld(canvas, e) {
  const rect = canvas.getBoundingClientRect();
  if (!(rect.width > 0 && rect.height > 0)) return [0, 0];
  const cx = (e.clientX - rect.left) * (canvas.width / rect.width);
  const cy = (e.clientY - rect.top) * (canvas.height / rect.height);
  return canvasToWorld(cx, cy, canvas.width, canvas.height);
}

function bindPoseDragCanvas(canvas, alwaysPosePick) {
  if (!canvas) return;
  let goalDownOnCanvas = false;

  canvas.addEventListener('mousedown', e => {
    if (e.button !== 0) return;
    if (!alwaysPosePick && !posePickMode) {
      goalDownOnCanvas = true;
      return;
    }
    goalDownOnCanvas = false;
    const [wx, wy] = eventToWorld(canvas, e);
    const [minX, maxX, minY, maxY] = mapViewBounds();
    if (wx < minX - 0.5 || wx > maxX + 0.5 || wy < minY - 0.5 || wy > maxY + 0.5) return;
    const curYaw = Number((lastState && lastState.localization && lastState.localization.pose && lastState.localization.pose.yaw) || 0);
    poseDrag = { canvasId: canvas.id, x: wx, y: wy, yaw: curYaw, moved: false };
    if (lastState) {
      drawOverviewMap(lastState);
      drawMatchCanvas(lastState);
    }
  });

  canvas.addEventListener('mousemove', e => {
    const [wx, wy] = eventToWorld(canvas, e);
    if (canvas.id === 'map-canvas' && element('map-hover')) {
      element('map-hover').textContent = `鼠标坐标：X=${wx.toFixed(2)} 米, Y=${wy.toFixed(2)} 米`;
    }
    if (poseDrag && poseDrag.canvasId === canvas.id) {
      const dx = wx - poseDrag.x;
      const dy = wy - poseDrag.y;
      if (Math.hypot(dx, dy) > 0.12) {
        poseDrag.yaw = Math.atan2(dy, dx);
        poseDrag.moved = true;
      }
      if (lastState) {
        drawOverviewMap(lastState);
        drawMatchCanvas(lastState);
      }
    }
  });

  canvas.addEventListener('mouseup', async e => {
    if (e.button !== 0) return;
    if (poseDrag && poseDrag.canvasId === canvas.id) {
      const d = poseDrag;
      poseDrag = null;
      goalDownOnCanvas = false;
      if (posePickMode && !alwaysPosePick) {
        posePickMode = false;
        updatePosePickUi();
      }
      await commitPickedPose(d.x, d.y, d.yaw);
      if (lastState) {
        drawOverviewMap(lastState);
        drawMatchCanvas(lastState);
      }
      return;
    }
    if (!alwaysPosePick && !posePickMode && goalDownOnCanvas) {
      goalDownOnCanvas = false;
      const [wx, wy] = eventToWorld(canvas, e);
      const [minX, maxX, minY, maxY] = mapViewBounds();
      if (wx >= minX && wx <= maxX && wy >= minY && wy <= maxY) sendGoal(wx, wy);
    }
  });

  window.addEventListener('mouseup', () => {
    goalDownOnCanvas = false;
    if (poseDrag && poseDrag.canvasId === canvas.id) {
      poseDrag = null;
      if (lastState) {
        drawOverviewMap(lastState);
        drawMatchCanvas(lastState);
      }
    }
  });
}

bindPoseDragCanvas(element('map-canvas'), false);
bindPoseDragCanvas(element('match-canvas'), true);

document.addEventListener('terrain-exported', () => {
  loadMapVisuals();
  loadSelectableMaps(true);
});

(async function init() {
  await Promise.all([loadMapVisuals(), loadSelectableMaps(), loadTerrainCatalog(), refreshMapSessions()]);
  const initialTab = location.hash.replace(/^#/, '');
  if (['overview', 'map', 'terrain', 'config', 'logs'].includes(initialTab) && initialTab !== 'overview') {
    switchTab(initialTab);
  }
  pollState();
  setInterval(pollState, 200);
})();
