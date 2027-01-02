(() => {
  const workspace = element('terrain-workspace');
  const statusLine = element('terrain-status');
  const canvas = element('terrain-canvas');
  const context = canvas.getContext('2d');
  const tool = element('surface-tool');
  const landmarks = {home: ['家', '#73efbb'], target: ['目标', '#ffad65'], match: ['匹配参考', '#a7c8ff']};
  const originAxes = [
    {label: '+X', color: '#ff7979', x: 22, y: -9, path: new Path2D('M0 0 H40 M34 -5 L40 0 L34 5')},
    {label: '+Y', color: '#8bff98', x: 8, y: -35, path: new Path2D('M0 0 V-40 M-5 -34 L0 -40 L5 -34')},
  ];
  const documentButtons = [...element('terrain-documents').querySelectorAll('[data-frame]')];
  const referenceInput = element('terrain-reference-source');
  const registerForm = element('terrain-register');
  const guessFields = ['x', 'y', 'z', 'yaw'];
  const selectionLayer = document.createElement('canvas');
  const selectionContext = selectionLayer.getContext('2d');
  let state;
  let image;
  let owners;
  let selection = new Set();
  let details;
  let busy = false;
  let gesture;
  let originDraft = null;
  let pendingMapSource = false;
  let needsFit = false;
  let view = {x: 0, y: 0, scale: 1};
  const toolHints = {
    select: '左键点选 · Ctrl 加选 · Shift 拖动框选 · 点空白或 Esc 取消选中',
    box: '按住左键拖拽框选多个面片 · 按住 Ctrl 加选',
    pan: '按住左键拖动平移画布 · 滚轮缩放',
    brush: '按住左键涂抹区域（可新建面片 / 并入选中 / 恢复分割）',
    rectangle: '按住左键拖拽绘制矩形区域（可从图外边缘起笔）',
    polygon: '按住左键连续拖动圈出闭合区域（套索）',
    line: '按住左键画一条完整穿过面片的直线以分割面片（可从图外边缘起笔）',
    origin: '点击新原点并沿期望 +X 方向拖拽（按住 Shift 吸附 15°）',
  };

  const project = () => state?.project;
  const patchPath = (part) => `terrain/${part}?revision=${encodeURIComponent(state.revision)}`;
  const readNumbers = (form) => Object.fromEntries([...new FormData(form)].filter(([, value]) => value !== '')
    .map(([key, value]) => [key, Number(value)]));

  function setGuess(guess) {
    guessFields.forEach((name, index) => { registerForm.elements[name].value = guess?.[index] ?? 0; });
  }

  function showReferences() {
    const {projects = [], models = []} = config?.terrain_references || {};
    const loaded = project()?.reference;
    const placeholder = new Option('选择标注工程或场地模型', '');
    const archives = [['field', '场地标注工程'], ['map', '建图标注工程']].map(([frame, label]) => {
      const group = document.createElement('optgroup');
      group.label = label;
      group.replaceChildren(...projects.filter((item) => (item.frame || 'field') === frame)
        .map(({path, annotated}) => new Option(`${path} · ${annotated} 个已标注`, path)));
      return group;
    });
    const meshes = document.createElement('optgroup');
    meshes.label = '原始场地模型';
    meshes.replaceChildren(...models.map((path) => new Option(path, path)));
    const selected = referenceInput.value;
    referenceInput.replaceChildren(placeholder, ...[...archives, meshes].filter((group) => group.children.length));
    if (loaded && ![...referenceInput.options].some((option) => option.value === loaded)) {
      referenceInput.add(new Option(loaded, loaded));
    }
    referenceInput.value = selected && [...referenceInput.options].some((option) => option.value === selected)
      ? selected : (loaded || '');
    controls();
  }

  function controls() {
    element('terrain').setAttribute('aria-busy', String(busy));
    element('terrain-reload').disabled = busy;
    for (const id of ['btn-terrain-save-export', 'btn-terrain-save-use', 'btn-terrain-quick-open']) {
      if (element(id)) element(id).disabled = busy;
    }
    for (const button of element('terrain').querySelectorAll('form button')) button.disabled = busy;
    for (const button of documentButtons) button.disabled = busy;
    const selected = selection.size;
    if (element('landmark-remove')) {
      const mapPoint = project()?.frame === 'map' && Object.hasOwn(landmarks, tool.value);
      element('landmark-remove').hidden = !mapPoint;
      element('landmark-remove').disabled = busy || !project()?.landmarks?.[tool.value];
    }
    if (element('match-yaw-field')) {
      element('match-yaw-field').hidden = true;
      if (element('match-yaw-apply')) element('match-yaw-apply').hidden = true;
    }
    element('patch-type').disabled = element('patch-passable').disabled = busy || !selected;
    element('patch-direction').querySelector('button').disabled = busy || !selected;
    if (element('terrain-clear-selection')) element('terrain-clear-selection').disabled = busy || !selected;
    const referenceChanged = referenceInput.value && referenceInput.value !== project()?.reference;
    element('terrain-reference').querySelector('button').disabled = busy || !referenceChanged;
    registerForm.querySelector('[type="submit"]').disabled = busy || !project()?.reference || !!referenceChanged;
    element('terrain-auto-seed').disabled = busy || !project()?.registration_seed;
    for (const button of workspace.querySelectorAll('[data-edit]')) {
      const action = button.dataset.edit;
      button.disabled = busy || (!['undo', 'redo', 'adopt'].includes(action) && !selected) ||
        (action === 'merge' && selected < 2) || (['grow', 'shrink'].includes(action) && selected !== 1) ||
        (action === 'adopt' && (!project()?.can_adopt || !!referenceChanged));
    }
  }

  function sizeCanvas() {
    const bounds = canvas.getBoundingClientRect();
    const ratio = window.devicePixelRatio || 1;
    const width = Math.round(bounds.width * ratio);
    const height = Math.round(bounds.height * ratio);
    if (width && height && (canvas.width !== width || canvas.height !== height)) {
      canvas.width = width;
      canvas.height = height;
    }
    return {width: bounds.width, height: bounds.height, ratio};
  }

  function fit() {
    if (!image) return;
    if (canvas.clientWidth === 0) { needsFit = true; return; }
    needsFit = false;
    const {width, height} = sizeCanvas();
    const scale = Math.max(0.05, Math.min((width - 24) / image.width, (height - 24) / image.height));
    view = {scale, x: (width - image.width * scale) / 2, y: (height - image.height * scale) / 2};
    draw();
  }

  function zoom(factor, x = canvas.clientWidth / 2, y = canvas.clientHeight / 2) {
    if (!image) return;
    const minimum = Math.min(canvas.clientWidth / image.width, canvas.clientHeight / image.height) / 3;
    const scale = Math.min(48, Math.max(minimum, view.scale * factor));
    const change = scale / view.scale;
    view = {scale, x: x - (x - view.x) * change, y: y - (y - view.y) * change};
    draw();
  }

  function mapToCanvas(map, x, y) {
    return [view.x + (x - map.origin[0]) / map.resolution * view.scale,
      view.y + (map.height - (y - map.origin[1]) / map.resolution) * view.scale];
  }

  function drawMapOrigin(map) {
    context.save();
    context.translate(...mapToCanvas(map, 0, 0));
    context.lineCap = context.lineJoin = 'round';
    context.font = 'bold 12px sans-serif';
    for (const {label, color, x, y, path} of originAxes) {
      context.lineWidth = 5;
      context.strokeStyle = '#10161d';
      context.stroke(path);
      context.lineWidth = 2.5;
      context.strokeStyle = color;
      context.stroke(path);
      context.strokeStyle = '#10161d';
      context.fillStyle = color;
      context.strokeText(label, x, y);
      context.fillText(label, x, y);
    }
    context.beginPath();
    context.arc(0, 0, 4, 0, 2 * Math.PI);
    context.stroke();
    context.fillStyle = '#fff';
    context.fill();
    context.strokeText('原点 (0, 0)', 7, 16);
    context.fillText('原点 (0, 0)', 7, 16);
    context.restore();
  }

  function drawOriginDraft(map, draft) {
    if (!draft) return;
    const [cx, cy] = mapToCanvas(map, draft.x, draft.y);
    const rad = (draft.yaw_deg || 0) * Math.PI / 180;
    const drawAxis = (ang, color, label) => {
      const len = 48;
      const ex = cx + Math.cos(ang) * len;
      const ey = cy - Math.sin(ang) * len;
      context.save();
      context.lineCap = context.lineJoin = 'round';
      context.setLineDash([6, 4]);
      context.lineWidth = 4.5;
      context.strokeStyle = '#10161d';
      context.beginPath(); context.moveTo(cx, cy); context.lineTo(ex, ey); context.stroke();
      context.lineWidth = 2.5;
      context.strokeStyle = color;
      context.beginPath(); context.moveTo(cx, cy); context.lineTo(ex, ey); context.stroke();
      context.setLineDash([]);
      const headAng = Math.atan2(ey - cy, ex - cx);
      context.fillStyle = color;
      context.beginPath();
      context.moveTo(ex, ey);
      context.lineTo(ex - 9 * Math.cos(headAng - 0.45), ey - 9 * Math.sin(headAng - 0.45));
      context.lineTo(ex - 9 * Math.cos(headAng + 0.45), ey - 9 * Math.sin(headAng + 0.45));
      context.closePath();
      context.fill();
      context.font = 'bold 12px sans-serif';
      context.strokeStyle = '#10161d';
      context.lineWidth = 3.5;
      context.strokeText(label, ex + 5, ey + 4);
      context.fillText(label, ex + 5, ey + 4);
      context.restore();
    };
    drawAxis(rad, '#fb7185', '新+X');
    drawAxis(rad + Math.PI / 2, '#4ade80', '新+Y');
    context.save();
    context.beginPath();
    context.arc(cx, cy, 6, 0, 2 * Math.PI);
    context.fillStyle = '#facc15';
    context.fill();
    context.lineWidth = 2.5;
    context.strokeStyle = '#10161d';
    context.stroke();
    context.font = 'bold 12px sans-serif';
    const tag = `新原点 (${draft.x.toFixed(2)}, ${draft.y.toFixed(2)}) ${draft.yaw_deg.toFixed(1)}°`;
    context.strokeText(tag, cx + 10, cy + 18);
    context.fillStyle = '#fef08a';
    context.fillText(tag, cx + 10, cy + 18);
    context.restore();
  }

  function canvasToWorld(map, cx, cy) {
    return [
      map.origin[0] + ((cx - view.x) / view.scale) * map.resolution,
      map.origin[1] + (map.height - (cy - view.y) / view.scale) * map.resolution,
    ];
  }

  function syncOriginForm(draft) {
    const form = element('terrain-origin-form');
    if (!form) return;
    if (draft) {
      form.elements.x.value = Number(draft.x).toFixed(3);
      form.elements.y.value = Number(draft.y).toFixed(3);
      form.elements.yaw_deg.value = Number(draft.yaw_deg).toFixed(1);
    }
  }

  function draw() {
    if (!image || !canvas.clientWidth) return;
    const {width, height, ratio} = sizeCanvas();
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, width, height);
    context.imageSmoothingEnabled = false;
    const dimensions = [view.x, view.y, image.width * view.scale, image.height * view.scale];
    context.drawImage(image, ...dimensions);
    if (selection.size) context.drawImage(selectionLayer, ...dimensions);
    const map = project();
    if (map) drawMapOrigin(map);
    if (map && originDraft) drawOriginDraft(map, originDraft);
    for (const [name, [x, y]] of Object.entries(map?.landmarks || {})) {
      const [label, color] = landmarks[name];
      const [left, top] = mapToCanvas(map, x, y);
      context.save();
      context.beginPath(); context.arc(left, top, 5, 0, 2 * Math.PI);
      context.fillStyle = color; context.fill();
      context.lineWidth = 3; context.strokeStyle = '#162026'; context.stroke();
      if (name === 'match' && Number.isFinite(map.match_yaw_deg)) {
        context.save(); context.translate(left, top); context.rotate(-map.match_yaw_deg * Math.PI / 180);
        context.beginPath(); context.moveTo(0, 0); context.lineTo(24, 0); context.lineTo(17, -5);
        context.moveTo(24, 0); context.lineTo(17, 5); context.strokeStyle = color; context.stroke(); context.restore();
      }
      context.font = 'bold 13px sans-serif'; context.strokeText(label, left + 9, top - 4);
      context.fillText(label, left + 9, top - 4); context.restore();
    }
    if (details?.arrows) {
      for (const [x, y, angle] of details.arrows) {
        const [px, py] = mapToCanvas(map, x, y);
        context.save();
        context.translate(px, py);
        context.rotate(-angle * Math.PI / 180);
        context.beginPath();
        context.moveTo(-17, 0);
        context.lineTo(17, 0);
        context.lineTo(8, -6);
        context.moveTo(17, 0);
        context.lineTo(8, 6);
        context.strokeStyle = '#17201f';
        context.lineWidth = 5;
        context.stroke();
        context.strokeStyle = '#fff5bc';
        context.lineWidth = 2;
        context.stroke();
        context.restore();
      }
    }
    if (!gesture || gesture.kind === 'pan' || gesture.kind === 'select' || gesture.kind === 'origin' || Object.hasOwn(landmarks, gesture.kind)) return;
    const {points, kind} = gesture;
    const [first, last] = [points[0], points.at(-1)];
    const point = ([col, row]) => [view.x + (col + 0.5) * view.scale,
      view.y + (image.height - row - 0.5) * view.scale];
    const [left, top] = point(first);
    const [right, bottom] = point(last);
    context.strokeStyle = '#d6fff1';
    context.fillStyle = '#76e8ca30';
    context.lineWidth = kind === 'brush' ? Math.max(2, element('brush-radius').valueAsNumber * 2 * view.scale) : 1.5;
    context.lineCap = context.lineJoin = 'round';
    context.beginPath();
    if (['box', 'rectangle'].includes(kind)) {
      context.rect(left, top, right - left, bottom - top);
      context.fill();
    } else {
      context.moveTo(left, top);
      for (const cell of points.slice(1)) context.lineTo(...point(cell));
      if (kind === 'polygon') { context.closePath(); context.fill(); }
    }
    context.stroke();
  }

  function drawSelection() {
    if (!owners) return;
    selectionLayer.width = image.width;
    selectionLayer.height = image.height;
    if (selection.size) {
      const mask = selectionContext.createImageData(image.width, image.height);
      for (let index = 0; index < owners.length; index++) {
        const id = owners[index];
        if (!selection.has(id)) continue;
        const edge = index % image.width === 0 || owners[index - 1] !== id || owners[index - image.width] !== id;
        const offset = 4 * index;
        mask.data[offset] = 255;
        mask.data[offset + 1] = 229;
        mask.data[offset + 2] = 133;
        mask.data[offset + 3] = edge ? 245 : 78;
      }
      selectionContext.putImageData(mask, 0, 0);
    }
    draw();
  }

  function patchList() {
    const container = element('patch-list');
    const fragment = document.createDocumentFragment();
    const unmarkedOnly = element('patch-unmarked').checked;
    for (const patch of (project()?.patches || []).filter((row) => !unmarkedOnly || row.type === -1)) {
      const item = document.createElement('button');
      const label = document.createElement('span');
      const area = document.createElement('small');
      item.type = 'button';
      item.dataset.patch = patch.id;
      item.setAttribute('aria-pressed', String(selection.has(patch.id)));
      label.textContent = `#${patch.id} · ${state.types[patch.type] || '保留类型'}${patch.passable ? '' : ' · 禁行'}`;
      area.textContent = `${patch.area.toFixed(2)} m²`;
      item.append(label, area);
      fragment.append(item);
    }
    container.replaceChildren(fragment);
  }

  async function select(ids) {
    selection = new Set(ids);
    details = undefined;
    const chosen = project().patches.filter((row) => selection.has(row.id));
    const [first] = chosen;
    const same = (key) => first && chosen.every((row) => row[key] === first[key]) ? String(first[key]) : '';
    element('terrain-selection').textContent = chosen.length ? `已选 ${chosen.length} 个` : '未选择';
    element('patch-type').value = same('type');
    element('patch-passable').value = same('passable');
    element('patch-direction').elements.angle.value = first?.dir ?? '';
    element('patch-info').textContent = chosen.length ? `选中面积 ${chosen.reduce((sum, row) => sum + row.area, 0).toFixed(2)} m²` : '';
    for (const item of element('patch-list').children) {
      item.setAttribute('aria-pressed', String(selection.has(Number(item.dataset.patch))));
    }
    drawSelection();
    controls();
    if (chosen.length !== 1) return;
    const request = selection;
    try {
      const result = await api(`${patchPath('patch')}&id=${first.id}`);
      if (request !== selection) return;
      details = result;
      const {incline, area, length, width, zmin, zmax, clearance} = result.info;
      const meters = (value) => Number.isFinite(value) ? `${value.toFixed(2)} m` : '—';
      const directions = result.arrows.map((arrow) => `${arrow[2].toFixed(1)}°`).join(' / ');
      element('patch-info').textContent = `${area.toFixed(2)} m² · 坡度 ${incline.toFixed(1)}° · 方向 ${directions}\n` +
        `尺寸 ${meters(length)} × ${meters(width)} · 高程 ${meters(zmin)} ～ ${meters(zmax)}\n净空 ${meters(clearance)}`;
      draw();
    } catch (error) {
      if (request === selection) element('patch-info').textContent = error.message;
    }
  }

  async function load(recenter = false, ids = [...selection]) {
    const next = await api('terrain');
    const fresh = !state?.project || state.active !== next.active || state.project.source !== next.project?.source || !image;
    for (const button of documentButtons) {
      const frame = button.dataset.frame;
      const current = next.documents[frame];
      const name = current?.source.split('/').at(-1);
      button.setAttribute('aria-pressed', String(frame === next.active));
      button.querySelector('small').textContent = current ? `${name} · ${current.patches} 个面片${current.dirty ? ' · 未保存' : ''}` : '未打开';
      button.title = current?.source || '';
      element(`terrain-open-${frame}`).hidden = frame !== next.active;
    }
    element('terrain-discard-hint').hidden = !next.documents[next.active]?.dirty;
    if (!next.project) {
      state = next;
      selection = new Set();
      details = undefined;
      image?.close();
      image = owners = undefined;
      workspace.hidden = true;
      statusLine.textContent = next.active === 'field' ? '打开 STEP 或已保存的场地标注工程。' : '打开建图目录、PCD 或已保存的点云标注工程。';
      return;
    }
    if (state?.revision !== next.revision || !image) {
      const read = async (part, method) => {
        const response = await fetch(`/api/terrain/${part}?revision=${encodeURIComponent(next.revision)}`);
        if (!response.ok) throw new Error((await response.json()).error);
        return response[method]();
      };
      const [preview, data] = await Promise.all([read('preview', 'blob'), read('owners', 'arrayBuffer')]);
      const bitmap = await createImageBitmap(preview);
      if (data.byteLength !== bitmap.width * bitmap.height * 4) {
        bitmap.close();
        throw new Error('地图栅格尺寸不一致，请重新读取工程');
      }
      image?.close();
      image = bitmap;
      owners = new Uint32Array(data);
    }
    const referenceChanged = state?.project?.reference !== next.project.reference;
    state = next;
    workspace.hidden = false;
    const map = project();
    const marked = map.patches.filter((row) => row.type >= 0).length;
    if (element('landmark-tools')) element('landmark-tools').disabled = map.frame !== 'map';
    if (Object.hasOwn(landmarks, tool.value)) {
      tool.value = 'select'; tool.dispatchEvent(new Event('change'));
    }
    const summary = element('landmark-summary');
    if (summary) summary.hidden = true;
    statusLine.textContent = `${map.frame === 'map' ? '地图坐标' : '场地坐标'} · ${map.resolution.toFixed(3)} 米/格 · ` +
      `${marked}/${map.patches.length} 个面片已标注${map.reference_filled_cells ? ` · 参考补齐 ${map.reference_filled_cells} 格` : ''}${map.dirty ? ' · 有未保存修改' : ''}`;
    if (element('terrain-origin-current')) {
      const spanX = (map.width * map.resolution).toFixed(2);
      const spanY = (map.height * map.resolution).toFixed(2);
      element('terrain-origin-current').textContent =
        `网格范围 X[${map.origin[0].toFixed(2)}, ${(map.origin[0] + map.width * map.resolution).toFixed(2)}] · Y[${map.origin[1].toFixed(2)}, ${(map.origin[1] + map.height * map.resolution).toFixed(2)}] (${spanX}×${spanY}m)`;
    }
    if (recenter || fresh) {
      originDraft = null;
      const originFormEl = element('terrain-origin-form');
      if (originFormEl) {
        originFormEl.elements.x.value = '0';
        originFormEl.elements.y.value = '0';
        originFormEl.elements.yaw_deg.value = '0';
      }
      if (fresh) {
        const rawSrc = map.archive || map.source || '';
        const parentDir = rawSrc.includes('/') ? rawSrc.slice(0, rawSrc.lastIndexOf('/')) : '';
        const fileName = rawSrc.split('/').at(-1) || '';
        const isCustomBundleFile =
          map.frame === 'map' &&
          parentDir.startsWith('maps/') &&
          !['maps', 'maps/rmul', 'maps/rmuc', 'maps/field_models'].includes(parentDir) &&
          /^(auto_terrain|annotation)\.surf\.npz$|^map_full\.pcd$|^prior_low\.pcd$/i.test(fileName);
        if (isCustomBundleFile) {
          element('terrain-save').elements.output.value = map.archive || `${parentDir}/annotation.surf.npz`;
          element('terrain-export').elements.output.value = parentDir;
        } else {
          const source = map.source.replace(/\.surf\.npz$|\.(pcd|stl|step|stp|npz)$/i, '');
          const base = source.startsWith('maps/') ? source : `maps/${source.split('/').at(-1) || 'terrain'}`;
          element('terrain-save').elements.output.value = map.archive || (map.directory ? `${base}/annotation.surf.npz` : `${base}.surf.npz`);
          element('terrain-export').elements.output.value = map.directory ? base : `${base}_terrain`;
        }
      }
      const wfTitle = element('terrain-wf-target');
      if (wfTitle) {
        wfTitle.textContent = `当前编辑：${element('terrain-export').elements.output.value}`;
      }
      fit();
    }
    if (map.frame === 'map' && (recenter || fresh || referenceChanged)) setGuess(map.registration_seed);
    if (referenceChanged) referenceInput.value = '';
    showReferences();
    element('patch-type').replaceChildren(new Option('批量设置', ''),
      ...Object.entries(state.types).sort(([left], [right]) => (+left === -1 ? 99 : +left) - (+right === -1 ? 99 : +right))
        .map(([id, name]) => new Option(name, id)));
    const segment = element('terrain-segment');
    for (const input of segment.querySelectorAll('input')) input.value = map.params[input.name];
    element('terrain-registration').hidden = map.frame !== 'map';
    const reg = map.registration;
    const reference = map.reference
      ? `参考 ${map.reference.split('/').at(-1)} · ${map.reference_annotated} 个已标注`
      : '请选择标注工程或场地模型，再载入参考。';
    const indicator = element('terrain-registration-result');
    const goodFit = reg && reg.residual_p50 < 0.06 && reg.inlier_ratio_8cm > 0.6;
    indicator.classList.toggle('warn', !!reg && !goodFit);
    const residuals = reg ? `${goodFit ? '配准符合参考指标' : '配准可疑'} · ` +
      `P50 ${reg.residual_p50.toFixed(3)} m / P90 ${reg.residual_p90.toFixed(3)} m · ` +
      `内点 ${(100 * reg.inlier_ratio_8cm).toFixed(0)}% · ` +
      `平移 (${reg.t_world_map.map((value) => value.toFixed(2)).join(', ')}) m · 航向 ${reg.rpy_deg[2].toFixed(1)}°` : '';
    indicator.textContent = [reference, map.can_adopt ? `青色为参考边界 · ${residuals}` : (reg && `上次配准 · ${residuals}`)]
      .filter(Boolean).join(' · ');
    patchList();
    const present = new Set(map.patches.map((row) => row.id));
    await select(fresh ? [] : ids.filter((pid) => present.has(pid)));
  }

  async function run(operation, payload = {}, recenter = false) {
    if (busy) return false;
    busy = true;
    controls();
    if (['open', 'reference'].includes(operation) && /\.st(?:ep|p)$/i.test(payload.source.trim())) {
      message('正在识别 STEP 场地。大型文件首次打开可能需要几分钟。', false, true);
    } else if (operation && operation !== 'switch') {
      message('正在处理地形工程…', false, true);
    }
    try {
      if (!state) state = await api('terrain');
      const result = operation ? await api(`terrain/${operation}`, {selected: [...selection], ...payload,
        revision: state.revision}) : {};
      if (operation === 'connected') await select(result.selected);
      else if (operation === 'seed') setGuess(result.guess);
      else await load(recenter || operation === 'adopt', result.selected ?? (recenter ? [] : [...selection]));
      if (result.message) message(result.message);
      if (result.output || operation === 'save') await loadConfig();
      if (result.output) document.dispatchEvent(new CustomEvent('terrain-exported', {detail: result.output}));
      return true;
    } catch (error) {
      message(error.message, true);
      return false;
    } finally {
      busy = false;
      controls();
    }
  }

  function cellAt(x, y, clamp = false) {
    const col = Math.floor((x - view.x) / view.scale);
    const row = image.height - 1 - Math.floor((y - view.y) / view.scale);
    if (clamp) return [Math.max(0, Math.min(image.width - 1, col)), Math.max(0, Math.min(image.height - 1, row))];
    return col >= 0 && row >= 0 && col < image.width && row < image.height ? [col, row] : null;
  }

  const ownerAt = ([col, row]) => owners[(image.height - 1 - row) * image.width + col];

  function pick(ids, toggle) {
    const result = new Set(toggle ? selection : []);
    for (const id of ids) {
      if (toggle && result.has(id)) result.delete(id);
      else if (id) result.add(id);
    }
    select(result);
  }

  function pointer(event) {
    const bounds = canvas.getBoundingClientRect();
    return [event.clientX - bounds.left, event.clientY - bounds.top];
  }

  canvas.addEventListener('pointerdown', (event) => {
    if (!image || busy || gesture || ![0, 1, 2].includes(event.button)) return;
    const cursor = pointer(event);
    const pan = event.button !== 0 || tool.value === 'pan';
    const kind = pan ? 'pan' : (tool.value === 'select' && event.shiftKey ? 'box' : tool.value);
    if (kind === 'origin') {
      const map = project();
      if (!map) return;
      const [wx, wy] = canvasToWorld(map, ...cursor);
      const form = element('terrain-origin-form');
      const curYaw = form ? (Number(form.elements.yaw_deg.value) || 0) : 0;
      event.preventDefault();
      canvas.setPointerCapture(event.pointerId);
      originDraft = {x: wx, y: wy, yaw_deg: curYaw};
      syncOriginForm(originDraft);
      gesture = {id: event.pointerId, kind: 'origin', x: wx, y: wy, yaw_deg: curYaw, startCursor: cursor, moved: false};
      draw();
      return;
    }
    const clampStart = ['box', 'line', 'rectangle', 'polygon', 'brush'].includes(kind);
    const cell = cellAt(...cursor, clampStart);
    if (!pan && !cell) {
      if (kind === 'select' && !event.ctrlKey && !event.metaKey && selection.size) select([]);
      return;
    }
    event.preventDefault();
    try { canvas.setPointerCapture(event.pointerId); } catch {}
    gesture = {id: event.pointerId, kind, points: [cell], cursor, toggle: event.ctrlKey || event.metaKey};
    draw();
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!image) return;
    const cursor = pointer(event);
    const hovered = cellAt(...cursor);
    const map = project();
    element('terrain-cursor').textContent = hovered ? `${map.frame} · ` +
      `X ${(map.origin[0] + (hovered[0] + 0.5) * map.resolution).toFixed(2)} m · ` +
      `Y ${(map.origin[1] + (hovered[1] + 0.5) * map.resolution).toFixed(2)} m` : '滚轮缩放 · 中键或右键拖动平移';
    if (gesture?.id !== event.pointerId) return;
    if (gesture.kind === 'pan') {
      view.x += cursor[0] - gesture.cursor[0];
      view.y += cursor[1] - gesture.cursor[1];
      gesture.cursor = cursor;
    } else if (gesture.kind === 'origin') {
      const dxPx = cursor[0] - gesture.startCursor[0];
      const dyPx = cursor[1] - gesture.startCursor[1];
      if (Math.hypot(dxPx, dyPx) > 8) {
        const [wx, wy] = canvasToWorld(map, ...cursor);
        let deg = Math.atan2(wy - gesture.y, wx - gesture.x) * 180 / Math.PI;
        if (event.shiftKey) deg = Math.round(deg / 15) * 15;
        gesture.yaw_deg = deg;
        gesture.moved = true;
        originDraft = {x: gesture.x, y: gesture.y, yaw_deg: deg};
        syncOriginForm(originDraft);
      }
    } else if (gesture.kind !== 'select' && !Object.hasOwn(landmarks, gesture.kind)) {
      const point = cellAt(...cursor, true);
      if (['box', 'rectangle', 'line'].includes(gesture.kind)) gesture.points[1] = point;
      else if (gesture.points.length < 3999 && point.some((value, axis) => value !== gesture.points.at(-1)[axis])) gesture.points.push(point);
    }
    draw();
  });
  canvas.addEventListener('pointerup', (event) => {
    if (gesture?.id !== event.pointerId) return;
    const {kind, points, toggle} = gesture;
    const gSnap = gesture;
    gesture = undefined;
    draw();
    if (kind === 'pan') return;
    if (kind === 'origin') {
      originDraft = {x: gSnap.x, y: gSnap.y, yaw_deg: gSnap.yaw_deg};
      syncOriginForm(originDraft);
      draw();
      message(`已标出新原点预览 (${gSnap.x.toFixed(2)}, ${gSnap.y.toFixed(2)})，+X 方向 ${gSnap.yaw_deg.toFixed(1)}°；点击「应用新地图原点与方向」生效`);
      return;
    }
    if (Object.hasOwn(landmarks, kind)) {
      const cell = cellAt(...pointer(event));
      if (cell) run('landmark', {name: kind, cell});
      return;
    }
    const end = cellAt(...pointer(event), true);
    if (kind === 'select') return pick([ownerAt(end)], toggle);
    if (kind === 'box') {
      const [[startCol, startRow], [endCol, endRow]] = [points[0], end];
      const ids = new Set();
      for (let row = Math.min(startRow, endRow); row <= Math.max(startRow, endRow); row++) {
        for (let col = Math.min(startCol, endCol); col <= Math.max(startCol, endCol); col++) ids.add(ownerAt([col, row]));
      }
      return pick(ids, toggle);
    }
    if (['rectangle', 'line'].includes(kind)) points[1] = end;
    else if (end.some((value, axis) => value !== points.at(-1)[axis])) points.push(end);
    if (kind === 'line' && points[0][0] === points[1][0] && points[0][1] === points[1][1]) {
      return message('请按住左键拖拽画一条完整穿过面片的切割线', true);
    }
    if (kind === 'polygon' && points.length < 3) {
      return message('多边形套索请按住左键连续拖出闭合区域（至少 3 个格子）', true);
    }
    const rawRadius = element('brush-radius').valueAsNumber;
    run('region', {tool: kind, points, mode: element('region-mode').value,
      radius: Number.isFinite(rawRadius) ? rawRadius : 3, clip: element('clip-selection').checked});
  });
  canvas.addEventListener('lostpointercapture', () => { gesture = undefined; draw(); });
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    zoom(event.deltaY < 0 ? 1.18 : 1 / 1.18, ...pointer(event));
  }, {passive: false});
  new ResizeObserver(() => {
    if (needsFit && canvas.clientWidth > 0) fit();
    else draw();
  }).observe(canvas);
  element('terrain-clear-selection')?.addEventListener('click', () => { if (!busy && selection.size) select([]); });
  document.addEventListener('keydown', (event) => {
    if (event.key !== 'Escape' || !element('tab-terrain')?.classList.contains('active')) return;
    if (gesture) { gesture = undefined; draw(); return; }
    if (originDraft) { originDraft = null; draw(); return; }
    if (!busy && selection.size) select([]);
  });
  element('terrain-fit').addEventListener('click', fit);
  element('terrain-zoom-in').addEventListener('click', () => zoom(1.35));
  element('terrain-zoom-out').addEventListener('click', () => zoom(1 / 1.35));
  tool.addEventListener('change', () => {
    element('region-mode-field').hidden = !['brush', 'rectangle', 'polygon'].includes(tool.value);
    element('clip-field').hidden = !['brush', 'rectangle', 'polygon', 'line'].includes(tool.value);
    element('brush-radius-field').hidden = tool.value !== 'brush';
    canvas.dataset.tool = tool.value;
    if (element('terrain-tool-hint')) {
      element('terrain-tool-hint').textContent = toolHints[tool.value] || toolHints.select;
    }
    const pickBtn = element('terrain-origin-pick');
    if (pickBtn) {
      const active = tool.value === 'origin';
      pickBtn.classList.toggle('warn', active);
      pickBtn.classList.toggle('primary', !active);
      pickBtn.textContent = active ? '正在标原点（图上按下拖拽拉出 +X，点此退出）' : '图上拖拽标原点与 +X 方向';
    }
    controls();
  });
  element('terrain-origin-pick')?.addEventListener('click', () => {
    tool.value = tool.value === 'origin' ? 'select' : 'origin';
    tool.dispatchEvent(new Event('change'));
    if (tool.value === 'origin') {
      message('请在左侧地形图上点击新原点位置，并沿期望的 +X 方向拖拽松开（按住 Shift 吸附 15°）');
    }
  });
  element('terrain-origin-clear')?.addEventListener('click', () => {
    originDraft = null;
    const form = element('terrain-origin-form');
    if (form) { form.elements.x.value = '0'; form.elements.y.value = '0'; form.elements.yaw_deg.value = '0'; }
    draw();
  });
  const originForm = element('terrain-origin-form');
  if (originForm) {
    const updateDraftFromForm = () => {
      const x = parseFloat(originForm.elements.x.value);
      const y = parseFloat(originForm.elements.y.value);
      const yaw = parseFloat(originForm.elements.yaw_deg.value);
      if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(yaw)) {
        originDraft = {x, y, yaw_deg: yaw};
        draw();
      }
    };
    originForm.addEventListener('input', updateDraftFromForm);
    for (const btn of originForm.querySelectorAll('[data-origin-yaw]')) {
      btn.addEventListener('click', () => {
        originForm.elements.yaw_deg.value = btn.dataset.originYaw;
        updateDraftFromForm();
      });
    }
    for (const btn of originForm.querySelectorAll('[data-origin-preset]')) {
      btn.addEventListener('click', () => {
        const map = project();
        if (!map) return;
        const x0 = map.origin[0];
        const y0 = map.origin[1];
        const x1 = x0 + map.width * map.resolution;
        const y1 = y0 + map.height * map.resolution;
        const kind = btn.dataset.originPreset;
        if (kind === 'bottom-left') {
          originDraft = {x: x0, y: y0, yaw_deg: 0};
        } else if (kind === 'bottom-right') {
          originDraft = {x: x1, y: y0, yaw_deg: 0};
        } else if (kind === 'top-left-rmul') {
          originDraft = {x: 0.0, y: Math.round(y1 - 0.3), yaw_deg: -90};
        } else if (kind === 'rot-ccw90') {
          originDraft = {x: 0.0, y: 0.0, yaw_deg: -90};
        } else if (kind === 'rot-cw90') {
          originDraft = {x: 0.0, y: 0.0, yaw_deg: 90};
        }
        syncOriginForm(originDraft);
        draw();
      });
    }
    onSubmit('terrain-origin-form', (form) => {
      const x = parseFloat(form.elements.x.value);
      const y = parseFloat(form.elements.y.value);
      const yaw_deg = parseFloat(form.elements.yaw_deg.value);
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yaw_deg)) {
        return message('请输入有效的原点坐标与 +X 方向角度', true);
      }
      originDraft = null;
      if (tool.value === 'origin') {
        tool.value = 'select';
        tool.dispatchEvent(new Event('change'));
      }
      run('set_origin', {x, y, yaw_deg}, true);
    });
  }
  element('landmark-remove')?.addEventListener('click', () => run('landmark', {name: tool.value, cell: null}));
  element('match-yaw-apply')?.addEventListener('click', () => {
    const input = element('match-yaw');
    if (input && input.reportValidity()) run('match-yaw', {degrees: input.value === '' ? null : input.valueAsNumber});
  });
  element('patch-list').addEventListener('click', (event) => {
    const item = event.target.closest('[data-patch]');
    if (item && !busy) pick([Number(item.dataset.patch)], event.ctrlKey || event.metaKey);
  });
  element('patch-list').addEventListener('dblclick', (event) => {
    const id = Number(event.target.closest('[data-patch]')?.dataset.patch);
    const row = project()?.patches.find((patch) => patch.id === id);
    if (!row || busy) return;
    const map = project();
    view.x = canvas.clientWidth / 2 - (row.x - map.origin[0]) / map.resolution * view.scale;
    view.y = canvas.clientHeight / 2 - (map.height - (row.y - map.origin[1]) / map.resolution) * view.scale;
    draw();
  });
  element('patch-unmarked').addEventListener('change', patchList);
  element('patch-type').addEventListener('change', (event) => {
    if (event.target.value === '') return;
    const t = Number(event.target.value);
    if (t === 1 || t === 9) {
      run('annotate', {type: t, passable: false});
    } else if (t === 0 || t === 2 || t === 7) {
      run('annotate', {type: t, passable: true});
    } else {
      run('annotate', {type: t});
    }
  });
  element('patch-passable').addEventListener('change', (event) => {
    if (event.target.value !== '') run('annotate', {passable: event.target.value === 'true'});
  });
  workspace.addEventListener('click', (event) => {
    const command = event.target.closest('[data-edit]')?.dataset.edit;
    if (!command) return;
    run(command);
  });
  function onSubmit(form, handler) {
    element(form).addEventListener('submit', (event) => { event.preventDefault(); handler(event.target); });
  }
  const previewDialog = element('terrain-preview-dialog');
  const previewStatus = element('terrain-preview-status');
  const previewResult = element('terrain-preview-result');
  const previewView = element('terrain-preview-view');
  const previewImage = element('terrain-preview-image');
  const previewOrigin = element('terrain-preview-origin');
  const previewPoint = element('terrain-preview-point');
  const previewCoordinates = element('terrain-preview-coordinates');
  let previewRequest;
  let previewGrid;
  let previewZoom = 1;

  function showPreviewOptions() {
    const paths = new Set((config?.terrain_sources || []).filter((path) => /\.surf\.npz$/i.test(path)));
    if (project()?.archive) paths.add(project().archive);
    element('terrain-preview-options').replaceChildren(...[...paths].sort().map((path) => new Option(path, path)));
  }

  function sizePreview() {
    if (previewResult.hidden || !previewView.clientWidth) return;
    const padding = getComputedStyle(previewView);
    const width = previewView.clientWidth - parseFloat(padding.paddingLeft) - parseFloat(padding.paddingRight);
    const height = previewView.clientHeight - parseFloat(padding.paddingTop) - parseFloat(padding.paddingBottom);
    const scale = Math.min(width / previewImage.width, height / previewImage.height);
    previewImage.style.width = `${Math.max(1, Math.floor(previewImage.width * scale * previewZoom))}px`;
    element('terrain-preview-out').disabled = previewZoom <= 1;
    element('terrain-preview-in').disabled = previewZoom >= 8;
  }

  function placePreviewMarker(marker, horizontal, vertical) {
    marker.style.left = `${100 * horizontal}%`;
    marker.style.top = `${100 * vertical}%`;
  }

  function formatMeters(value) {
    const meters = value.toFixed(3);
    return meters === '-0.000' ? '0.000' : meters;
  }

  function resetPreviewPoint() {
    previewGrid = undefined;
    previewPoint.hidden = true;
    previewCoordinates.textContent = '';
    previewImage.removeAttribute('data-map');
  }

  previewImage.addEventListener('click', (event) => {
    if (!previewGrid || previewResult.hidden) return;
    const bounds = previewImage.getBoundingClientRect();
    if (!bounds.width || !bounds.height) return;
    const horizontal = (event.clientX - bounds.left) / bounds.width;
    const vertical = (event.clientY - bounds.top) / bounds.height;
    if (horizontal < 0 || horizontal >= 1 || vertical < 0 || vertical >= 1) return;
    const {origin, resolution} = previewGrid;
    const mapX = origin[0] + horizontal * previewImage.width * resolution;
    const mapY = origin[1] + (1 - vertical) * previewImage.height * resolution;
    placePreviewMarker(previewPoint, horizontal, vertical);
    previewPoint.hidden = false;
    previewCoordinates.textContent = `map：X ${formatMeters(mapX)} m · Y ${formatMeters(mapY)} m`;
  });

  element('terrain-preview-open').addEventListener('click', () => {
    showPreviewOptions();
    const input = element('terrain-preview-form').elements.source;
    const prior = config?.terrain_references?.projects?.find((item) => item.matches_prior);
    if (!input.value) input.value = prior?.path || project()?.archive || '';
    previewStatus.classList.remove('warn');
    previewStatus.textContent = '选择现有工程，或输入服务器工作区内的 .surf.npz 路径。';
    previewDialog.showModal();
  });
  document.addEventListener('terrain-sources', showPreviewOptions);
  previewDialog.addEventListener('close', () => {
    previewRequest?.abort();
    previewResult.hidden = true;
    resetPreviewPoint();
    previewImage.width = previewImage.height = 1;
  });
  window.addEventListener('resize', sizePreview);
  for (const [action, factor] of [['out', 1 / 1.5], ['in', 1.5], ['fit', 0]]) {
    element(`terrain-preview-${action}`).addEventListener('click', () => {
      previewZoom = Math.min(8, Math.max(1, previewZoom * factor));
      sizePreview();
    });
  }
  onSubmit('terrain-preview-form', async (form) => {
    const source = form.elements.source.value.trim();
    previewRequest?.abort();
    const request = new AbortController();
    previewRequest = request;
    previewResult.hidden = true;
    resetPreviewPoint();
    previewStatus.classList.remove('warn');
    previewStatus.textContent = '正在读取已保存的工程…';
    try {
      const response = await fetch(`/api/terrain/project-preview?${new URLSearchParams({source})}`, {signal: request.signal});
      if (!response.ok) throw new Error((await response.json()).error);
      const {frame, resolution, origin, matches_prior, patches, annotated, legend} =
        JSON.parse(response.headers.get('X-Terrain-Preview'));
      const image = await createImageBitmap(await response.blob());
      try {
        if (request.signal.aborted) return;
        previewImage.width = image.width;
        previewImage.height = image.height;
        previewImage.getContext('2d').drawImage(image, 0, 0);
      } finally {
        image.close();
      }
      element('terrain-preview-legend').replaceChildren(...legend.map(([label, color]) => {
        const item = document.createElement('span');
        const swatch = document.createElement('i');
        swatch.style.backgroundColor = `rgb(${color.join(',')})`;
        item.append(swatch, label);
        return item;
      }));
      const x = -origin[0] / resolution;
      const y = previewImage.height + origin[1] / resolution;
      const visible = frame === 'map' && x >= 0 && x <= previewImage.width && y >= 0 && y <= previewImage.height;
      previewOrigin.toggleAttribute('hidden', !visible);
      previewView.toggleAttribute('data-origin', visible);
      if (visible) placePreviewMarker(previewOrigin, x / previewImage.width, y / previewImage.height);
      if (frame === 'map') previewGrid = {origin, resolution};
      previewImage.toggleAttribute('data-map', !!previewGrid);
      previewCoordinates.textContent = previewGrid ? '点击图中任意一点，查看地图坐标。' : '场地工程不提供地图坐标。';
      const frameLabel = frame === 'map'
        ? (matches_prior ? '与匹配模式的先验地图一致' : '工程地图坐标，未核实与匹配模式的先验地图一致')
        : '场地坐标，不显示地图原点';
      const originLabel = frame !== 'map' ? '' : (visible ? ' · +X 向右，+Y 向上' : ' · 原点 (0, 0) 不在预览范围内');
      previewStatus.textContent = `${source} · ${frameLabel}${originLabel} · ` +
        `${resolution.toFixed(3)} m/格 · ${annotated}/${patches} 个面片已标注`;
      previewZoom = 1;
      previewResult.hidden = false;
      sizePreview();
      previewView.scrollTo(0, 0);
    } catch (error) {
      if (request.signal.aborted) return;
      previewStatus.classList.add('warn');
      previewStatus.textContent = error.message;
    }
  });
  async function confirmDiscardIfDirty(frame = 'map') {
    if (!state) {
      try { state = await api('terrain'); } catch { return { proceed: true, discard: false }; }
    }
    if (state?.documents?.[frame]?.dirty === true) {
      const ok = window.confirm('当前地形工程有未保存修改，确定放弃并打开新地图吗？');
      return { proceed: ok, discard: ok };
    }
    return { proceed: true, discard: false };
  }

  for (const button of documentButtons) {
    const frame = button.dataset.frame;
    button.addEventListener('click', () => { if (state?.active !== frame) run('switch', {frame}, true); });
    onSubmit(`terrain-open-${frame}`, async (form) => {
      const {source, offset_x, offset_y, offset_z, ...params} = Object.fromEntries(new FormData(form));
      let offset;
      if (frame === 'field' && /\.st(?:ep|p)$/i.test(source.trim())) {
        const coordinates = [offset_x, offset_y, offset_z];
        if (coordinates.some((value) => value !== '')) {
          if (coordinates.includes('')) return message('请填写 STEP 原点的全部三个分量，或全部留空。', true);
          offset = coordinates.map(Number);
        }
      }
      const { proceed, discard } = await confirmDiscardIfDirty(frame);
      if (!proceed) return;
      run('open', {source, target: frame, discard, offset,
        params: Object.fromEntries(Object.entries(params).filter(([, value]) => value !== '').map(([key, value]) => [key, Number(value)]))}, true);
    });
  }
  onSubmit('terrain-save', (form) => {
    const output = form.elements.output.value;
    run('save', {output});
  });
  onSubmit('terrain-export', (form) => {
    const {output, ...options} = Object.fromEntries(new FormData(form));
    run('export', {output, ...Object.fromEntries(Object.entries(options).map(([key, value]) => [key, Number(value)]))});
  });
  onSubmit('terrain-segment', (form) => run('segment', {params: readNumbers(form)}));
  referenceInput.addEventListener('change', controls);
  document.addEventListener('terrain-sources', showReferences);
  onSubmit('terrain-reference', (form) => {
    const source = form.elements.source.value;
    if (!source || source === project()?.reference) return;
    const discard = state?.documents.field?.dirty === true;
    run('reference', {source, discard});
  });
  onSubmit('terrain-seed', (form) => run('seed', {source: form.elements.source.value}));
  element('terrain-auto-seed').addEventListener('click', () => setGuess(project().registration_seed));
  onSubmit('terrain-register', (form) => run('register', {guess: guessFields.map((name) => form.elements[name].valueAsNumber)}));
  onSubmit('patch-direction', (form) => run('annotate', {dir: form.elements.angle.valueAsNumber}));
  element('terrain-reload').addEventListener('click', () => run());
  let pendingAutoOpen = false;
  let lastExportedMapDir = '';

  async function saveAndExportCurrent(autoReturnOverview = false) {
    if (busy) return;
    const expForm = element('terrain-export');
    const saveForm = element('terrain-save');
    if (!expForm || !saveForm) return;
    const output = expForm.elements.output.value.trim();
    const save_output = saveForm.elements.output.value.trim();
    if (!output) return message('导出目录为空，请先打开一张地图', true);
    const opts = Object.fromEntries(
      [...new FormData(expForm)]
        .filter(([k, v]) => k !== 'output' && v !== '')
        .map(([k, v]) => [k, Number(v)])
    );
    const ok = await run('save_and_export', { output, save_output, auto_select: true, ...opts });
    if (!ok) return;
    lastExportedMapDir = output;
    if (autoReturnOverview && typeof window.returnToOverviewWithMap === 'function') {
      await window.returnToOverviewWithMap(output);
    }
  }

  element('btn-terrain-save-export')?.addEventListener('click', () => saveAndExportCurrent(false));
  element('btn-terrain-save-use')?.addEventListener('click', () => saveAndExportCurrent(true));

  element('btn-terrain-quick-open')?.addEventListener('click', async () => {
    if (busy) return;
    const sel = element('terrain-quick-map-select');
    const src = sel ? sel.value.trim() : '';
    if (!src) return message('请先在下拉框中选择一幅地图', true);
    const { proceed, discard } = await confirmDiscardIfDirty('map');
    if (!proceed) return;
    const mapForm = element('terrain-open-map');
    if (mapForm) mapForm.elements.source.value = src;
    run('open', { source: src, discard, params: {} }, true);
  });

  document.addEventListener('terrain-map-source', (event) => {
    const detail = event.detail;
    const src = typeof detail === 'string' ? detail : (detail && detail.source) || '';
    const autoOpen = typeof detail === 'object' && detail !== null ? !!detail.autoOpen : true;
    if (src && element('terrain-open-map')) {
      element('terrain-open-map').elements.source.value = src;
      pendingMapSource = true;
      pendingAutoOpen = autoOpen;
    }
  });
  document.addEventListener('nav-page', async (event) => {
    if (event.detail !== 'terrain') return;
    if (pendingMapSource) {
      const src = element('terrain-open-map')?.elements.source.value.trim() || '';
      const doOpen = pendingAutoOpen && !!src;
      pendingMapSource = false;
      pendingAutoOpen = false;
      if (doOpen) {
        const { proceed, discard } = await confirmDiscardIfDirty('map');
        if (!proceed) { await run(); return; }
        await run('open', { source: src, discard, params: {} }, true);
      } else {
        await run('switch', {frame: 'map'}, true);
      }
    } else {
      await run();
    }
  });
  if (location.hash === '#terrain') run();
})();
