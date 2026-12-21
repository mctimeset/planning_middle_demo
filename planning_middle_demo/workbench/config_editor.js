(() => {
  const dialog = $('#editor-dialog');
  const source = $('#editor-source');
  const note = $('#editor-source-note');
  const error = $('#editor-error');
  const submit = $('#editor-submit');
  const tasks = $('#editor-tasks');
  const units = $('#editor-units');
  const targets = $('#editor-targets');
  const observationLibrary = $('#editor-observation-library');
  const addObservation = $('#editor-add-observation');
  const targetLibrary = $('#editor-target-library');
  const librarySlot = $('#editor-library-slot');
  const addLibraryTarget = $('#editor-add-library-target');
  const addTask = $('#editor-add-task');
  const newType = $('#editor-new-type');
  const addUnit = $('#editor-add-unit');
  const newUnitClass = $('#editor-new-unit-class');
  const addTarget = $('#editor-add-target');
  const targetTask = $('#editor-target-task');
  const targetSlot = $('#editor-target-slot');
  const preset = $('#editor-preset');
  const scenarioSelect = $('#config-scenario');
  const objectiveInput=document.querySelector('[name=objective]');
  const objectiveLabel=objectiveInput.closest('label'),objectiveHome=objectiveLabel.parentNode;
  const objectiveCaption=objectiveLabel.firstChild.textContent;
  const taskObjectiveValue=value=>({makespan:'timeliness',task_auto:'timeliness',auto:'timeliness',
    dispersion:'exposure',risk:'exposure',balanced:'timeliness'}[value]||value||'timeliness');
  const taskObjectiveOptions=Object.fromEntries([...objectiveInput.options]
    .map(option=>[taskObjectiveValue(option.value),option.textContent])
    .filter(([value])=>['timeliness','energy','exposure'].includes(value)));
  const objectiveAnchor=document.createComment('objective-control');objectiveHome.insertBefore(objectiveAnchor,objectiveLabel);
  objectiveInput.addEventListener('change',()=>{
    if(config)config.objective=objectiveInput.value;
  });
  dialog.addEventListener('close',()=>{objectiveInput.disabled=false;objectiveLabel.firstChild.textContent=objectiveCaption;
    objectiveHome.insertBefore(objectiveLabel,objectiveAnchor.nextSibling);});
  const retiredScenes = new Set(['interop_relay','interop_neutral','interop_patrol_sdf50','asl_city','assault_city']);
  const legacyOptions = [...scenarioSelect.options].map(option => ({value:option.value, text:option.text}));
  const liveSetting = document.createElement('label');
  liveSetting.className = 'checkbox-field live-setting';
  const liveCheckbox = document.createElement('input');
  liveCheckbox.type = 'checkbox';
  liveCheckbox.name = 'live';
  liveCheckbox.checked = false;
  const liveLabel = document.createElement('span');
  liveSetting.append(liveCheckbox, liveLabel);
  scenarioSelect.closest('label').after(liveSetting);
  const modeHelp=document.createElement('p');modeHelp.id='live-mode-help';modeHelp.className='form-note';liveSetting.after(modeHelp);
  liveCheckbox.addEventListener('change',updateLiveSetting);
  function updateLiveSetting() {
    const template = state.templates?.[scenarioSelect.value];
    liveSetting.hidden = false; liveCheckbox.disabled = false;
    liveLabel.textContent = '实时运行（可暂停查看）';
    document.getElementById('live-mode-help').textContent = liveCheckbox.checked ? '边计算边显示：地图上的“暂停实时运行”会暂停计算，可查看或编辑当前状态。' : '先完成整轮计算，再播放结果；播放时暂停只影响回放。';
  }
  function syncTemplates() {
    const selected = scenarioSelect.value;
    const editorSelected = preset.value;
    const supported = id => !retiredScenes.has(id) && (window.BrowserIntegration?.scenarioSupported(id) ?? true);
    const options = Object.entries(state.templates || {}).filter(([id]) => supported(id));
    scenarioSelect.replaceChildren(...options.map(([id, t]) => new Option(t.label, id)),
      ...legacyOptions.filter(option => supported(option.value) && !state.templates?.[option.value]).map(option => new Option(option.text,option.value)));
    preset.replaceChildren(...options.map(([id, t]) => new Option(t.label, id)));
    const fallback = state.catalog?.default_preset || options[0]?.[0];
    scenarioSelect.value = [...scenarioSelect.options].some(option => option.value === selected)
      ? selected : fallback;
    preset.value = state.templates?.[editorSelected] ? editorSelected : scenarioSelect.value;
    updateConfig();
    updateLiveSetting();
  }
  window.addEventListener('workbench-templates', syncTemplates);
  scenarioSelect.addEventListener('change', updateLiveSetting);
  if (state.templates) syncTemplates();
  else updateLiveSetting();
  const statuses = {READY: '可用', OFFLINE: '停用', LOST: '失联', BUSY: '占用', DAMAGED: '受损'};
  const classNames = {UGV: '无人履带战车（UGV）', TANK: '重型主战坦克（MBT / TANK）', PLANE: '固定翼无人机（FWUAV / PLANE）', QUAV: '四旋翼无人机（QUAV）'};
  const classRanges = {UGV: [1, 20], TANK: [21, 30], PLANE: [31, 40], QUAV: [41, 50]};
  for (const [value, name] of Object.entries(classNames)) newUnitClass.add(new Option(name, value));
  const platformGroups = new Map();
  let unitRows = [];
  const geometryNames = {
    point: '单点', key_point: '关键点', target_list: '点列表',
    route: '路线', area: '区域', defense_area: '防守区域',
    sector: '扇区', patrol_area: '巡逻区域'
  };
  const pointKeys = new Set(['point', 'start', 'goal', 'staging_center', 'assessment_post',
    'withdraw_point', 'reserve_point', 'intercept_post', 'assembly_point', 'relay_point',
    'attack_window', 'direction']);
  const boolKeys = new Set(['authorized', 'compliance', 'track_until_stop', 'move_after_contact', 'allowed', 'swap_requires_arrival',
    'positive_id_required', 'patrol_enabled', 'follow_boundary', 'enabled', 'required']);
  const pointListKeys = new Set(['route', 'checkpoints', 'support_points', 'entry_points',
    'defense_positions', 'handover_points']);
  const numberKeys = new Set(['speed_mps', 'move_after_s', 'track_outside_s', 't_start_s',
    'count', 'ratio', 'interval_s', 'handover_tol_m', 'relief_cycles', 'enemy_ratio',
    'arrive_within_s', 'deadline_s', 'width', 'facing_deg', 'min_units', 'bearing_deg',
    'width_deg', 't_s', 'max_range_m', 'required_level', 'required_duration',
    'required_control_s', 'payload_required', 'assessment_delay', 'confirmation_deadline',
    'execute_deadline', 'withdraw_ring', 'withdraw_deadline', 'observe_radius',
    'observe_angle', 'objective_radius', 'staging_radius', 'arrive_tol', 'sync_tol',
    'confirm_radius', 'waves', 'ammo_per_platform', 'required_control_s']);
  let config;
  let loadToken = 0;
  let submitting = false;
  let liveId = null;
  let pausedId = null;
  let liveRevision = null;
  let liveTimer;
  let replayTime = 0;
  let rowSeq = 0;
  const pendingPreviews = new Set();
  function cancelPreviewWaits() {
    for (const pending of pendingPreviews) {
      pending.message = '已取消等待；后台试算可能仍在计算，可继续编辑。';
      pending.controller.abort();
    }
  }

  const clone = value => JSON.parse(JSON.stringify(value ?? null));
  const isLiveSource = () => source.value === 'live' || source.value === 'run';
  const supportsReconPlacement = () => Boolean(state.catalog?.features?.recon_start_placement ||
    state.catalog?.version?.includes('recon-start-placement'));
  const isNumber = value => typeof value === 'number' && Number.isFinite(value);
  const labelOf = key => config?.param_labels?.[key] || key;

  function numberValue(input, label) {
    if (input.value.trim() === '' || !Number.isFinite(Number(input.value))) {
      throw Error(label + '需要填写数字');
    }
    return Number(input.value);
  }

  function button(text, className = 'text-button param-add') {
    const node = document.createElement('button');
    node.type = 'button';
    node.className = className;
    node.textContent = text;
    return node;
  }

  function chip(text, title) {
    const node = button(text, 'param-chip');
    if (title) node.title = title;
    return node;
  }

  function textRow(label, value, kind = 'text') {
    const wrapper = document.createElement('label');
    wrapper.className = 'param-field';
    const name = document.createElement('span');
    name.textContent = label;
    const input = document.createElement(kind === 'long' ? 'textarea' : 'input');
    if (kind === 'long') input.rows = 2;
    else input.type = 'text';
    input.value = value ?? '';
    wrapper.append(name, input);
    return {el: wrapper, input, get: () => input.value};
  }

  function numberRow(label, value) {
    const wrapper = document.createElement('label');
    wrapper.className = 'param-field';
    const name = document.createElement('span');
    name.textContent = label;
    const input = document.createElement('input');
    input.type = 'number';
    input.step = 'any';
    const visible=value==null?'':displayNumber(value);
    input.value = visible;
    wrapper.append(name, input);
    return {el: wrapper, input, get: () => input.value===String(visible) && typeof value==='number'
      ? value : numberValue(input, label)};
  }

  function displayNumber(value) {
    const n=Number(value);
    return Number.isFinite(n) ? String(Math.sign(n)*Math.round((Math.abs(n)+Number.EPSILON)*100)/100) : String(value);
  }

  function selectRow(label, value, options) {
    const wrapper = document.createElement('label');
    wrapper.className = 'param-field';
    const name = document.createElement('span');
    name.textContent = label;
    const select = document.createElement('select');
    for (const [key, text] of Object.entries(options)) select.add(new Option(text, key));
    select.value = value ?? '';
    wrapper.append(name, select);
    return {el: wrapper, input: select, get: () => select.value};
  }

  function inferKind(value) {
    if (isNumber(value)) return 'number';
    if (typeof value === 'boolean') return 'bool';
    if (typeof value === 'string') return 'text';
    if (Array.isArray(value)) {
      if (value.length === 2 && value.every(isNumber)) return 'point';
      if (!value.length) return 'empty_list';
      if (value.every(item => Array.isArray(item) && item.length === 2 && item.every(isNumber))) {
        return 'point_list';
      }
      if (value.every(item => typeof item === 'string')) return 'string_list';
      if (value.every(item => isNumber(item))) return 'number_list';
      if (value.every(item => item && typeof item === 'object' && !Array.isArray(item))) {
        return 'object_list';
      }
      return 'json';
    }
    if (value && typeof value === 'object') return 'object';
    return 'text';
  }

  function defaultForKey(key, valueKind) {
    if (valueKind === 'point' || pointKeys.has(key)) return [0, 0];
    if (boolKeys.has(key)) return false;
    if (pointListKeys.has(key)) return [];
    if (numberKeys.has(key)) return 0;
    return '';
  }

  function objectControl(value, valueKind, labels = {}) {
    const body = document.createElement('div');
    const fields = document.createElement('div');
    fields.className = 'param-fields';
    const children = new Map();
    function addChild(key, childValue) {
      if (children.has(key)) return;
      const row = paramRow(key, childValue, labels[key] ? {label: labels[key]} : {});
      children.set(key, row);
      fields.append(row.el);
    }
    for (const [key, childValue] of Object.entries(value || {})) addChild(key, childValue);
    body.append(fields);
    const actions = document.createElement('div');
    actions.className = 'param-actions';
    const add = chip('＋ 添加项');
    add.title = '为这个对象新增一个键（例如平台编号、角色名）';
    add.onclick = () => {
      const key = window.prompt('新增项键名（例如平台编号 U1、角色名 boundary）', '');
      if (!key || children.has(key)) return;
      addChild(key, defaultForKey(key, valueKind));
    };
    actions.append(add);
    body.append(actions);
    return {
      el: body,
      get: () => Object.fromEntries([...children].map(([key, row]) => [key, row.get()]))
    };
  }

  function objectListControl(value, spec) {
    const body = document.createElement('div');
    const list = document.createElement('div');
    list.className = 'param-list';
    let items = (Array.isArray(value) ? value : []).map(item => clone(item));
    let nodes = [];
    const title = (item, index) => {
      if (item && typeof item === 'object') {
        const name = item.id || item.target_id || item.gate_id;
        if (name) return String(name);
      }
      return '第 ' + (index + 1) + ' 项';
    };
    function capture() {
      nodes.forEach((node, index) => {
        try { items[index] = node.get(); } catch { /* keep previous value */ }
      });
    }
    function render() {
      list.replaceChildren();
      nodes = items.map((item, index) => {
        const card = document.createElement('div');
        card.className = 'param-item';
        const head = document.createElement('div');
        head.className = 'param-item-head';
        const name = document.createElement('b');
        name.textContent = title(item, index);
        const remove = button('删除');
        remove.onclick = () => {
          capture();
          items.splice(index, 1);
          render();
        };
        head.append(name, remove);
        const data = item && typeof item === 'object' && !Array.isArray(item) ? item : {};
        const inner = objectControl(spec.key === 'enemy_events' ? {target_type:'', ...data} : data);
        card.append(head, inner.el);
        return {el: card, get: () => {
          const result = inner.get();
          if (spec.key === 'enemy_events' && !result.target_type && !('target_type' in data)) delete result.target_type;
          return result;
        }};
      });
      list.append(...nodes.map(node => node.el));
    }
    render();
    body.append(list);
    const actions = document.createElement('div');
    actions.className = 'param-actions';
    const add = chip('＋ 添加一项');
    add.onclick = () => {
      capture();
      const template = spec?.item ?? {};
      items.push(clone(template));
      render();
    };
    actions.append(add);
    body.append(actions);
    return {el: body, get: () => nodes.map(node => node.get())};
  }

  function pointListControl(value) {
    const body = document.createElement('div');
    const list = document.createElement('div');
    list.className = 'param-list';
    let points = (Array.isArray(value) ? value : []).map(point => clone(point));
    let rows = [];
    function capture() {
      rows.forEach((row, index) => {
        try { points[index] = row.get(); } catch { /* keep previous value */ }
      });
    }
    function render() {
      list.replaceChildren();
      rows = points.map((point, index) => {
        const card = document.createElement('div');
        card.className = 'param-item';
        const head = document.createElement('div');
        head.className = 'param-item-head';
        const name = document.createElement('b');
        name.textContent = '点 ' + (index + 1);
        const remove = button('删除');
        remove.onclick = () => {
          capture();
          points.splice(index, 1);
          render();
        };
        head.append(name, remove);
        const row = pointControl(point, '坐标');
        card.append(head, row.el);
        return {el: card, get: row.get};
      });
      list.append(...rows.map(row => row.el));
    }
    render();
    body.append(list);
    const actions = document.createElement('div');
    actions.className = 'param-actions';
    const add = chip('＋ 添加点');
    add.onclick = () => {
      capture();
      points.push([0, 0]);
      render();
    };
    actions.append(add);
    body.append(actions);
    return {el: body, get: () => rows.map(row => row.get())};
  }

  function pointControl(value, axesLabel, axes) {
    const body = document.createElement('div');
    body.className = 'param-point';
    const values = Array.isArray(value) ? value : [0, 0];
    const names = axes || ['X', 'Y'];
    const inputs = names.map((name, index) => {
      const wrapper = document.createElement('label');
      wrapper.textContent = name;
      const input = document.createElement('input');
      input.type = 'number';
      input.step = 'any';
      input.value = values[index] ?? '';
      wrapper.append(input);
      body.append(wrapper);
      return {input, name: axesLabel + ' ' + name};
    });
    return {
      el: body,
      get: () => inputs.map(item => numberValue(item.input, item.name))
    };
  }

  const attackTypes = {'': '未指定', UGV: '无人车 · UGV', TANK: '坦克 · TANK',
    PLANE: '固定翼 · PLANE', QUAV: '四旋翼 · QUAV', building: '建筑', point: '固定点'};

  function policySection(title, description) {
    const el = document.createElement('section');
    el.className = 'policy-section';
    const head = document.createElement('div');
    head.className = 'policy-section-head';
    const heading = document.createElement('strong');
    heading.textContent = title;
    const help = document.createElement('span');
    help.textContent = description;
    head.append(heading, help);
    const body = document.createElement('div');
    body.className = 'policy-section-body';
    el.append(head, body);
    return {el, body};
  }

  function policyToggle(label, description, checked) {
    const el = document.createElement('label');
    el.className = 'policy-toggle';
    const input = document.createElement('input');
    input.type = 'checkbox';
    input.checked = Boolean(checked);
    const copy = document.createElement('span');
    const title = document.createElement('strong');
    title.textContent = label;
    const help = document.createElement('small');
    help.textContent = description;
    copy.append(title, help);
    el.append(input, copy);
    return {
      el, input,
      get: () => input.checked,
      set: value => { input.checked = Boolean(value); }
    };
  }

  // Ordered selections retain runtime priority, including after reopening a draft.
  function attackChoices(key, label, initial, choices, emptyText) {
    const values = [...(Array.isArray(initial) ? initial : [])];
    const el = document.createElement('div');
    el.className = 'policy-choices';
    const add = selectRow(label, '', {});
    add.input.dataset.policy = key;
    add.input.setAttribute('aria-label', '选择要添加的' + label);
    const addButton = button('＋ 添加' + label, 'button small policy-add-button');
    addButton.disabled = true;
    addButton.title = '将所选' + label + '加入策略，并追加到末尾';
    addButton.setAttribute('aria-label', '添加' + label);
    const addRow = document.createElement('div');
    addRow.className = 'policy-add-row';
    addRow.append(add.el, addButton);
    const list = document.createElement('div');
    list.className = 'policy-order-list';
    list.setAttribute('role', 'list');
    el.append(addRow, list);
    const changed = () => {
      refresh();
      el.dispatchEvent(new Event('change', {bubbles:true}));
    };
    function refreshOptions() {
      const options = choices();
      const previous = add.input.value;
      const entries = Object.entries(options).filter(([id]) => !values.includes(id));
      add.input.replaceChildren(new Option('请选择要添加的' + label + '…', ''),
        ...entries.map(([id, text]) => new Option(text, id)));
      add.input.value = entries.some(([id]) => id === previous) ? previous : '';
      addButton.disabled = !add.input.value;
    }
    function refreshList() {
      const options = choices();
      if (!values.length) {
        const empty = document.createElement('div');
        empty.className = 'policy-empty';
        empty.textContent = emptyText;
        list.replaceChildren(empty);
        return;
      }
      list.replaceChildren(...values.map((id, index) => {
        const item = document.createElement('div');
        item.className = 'policy-order-item';
        item.setAttribute('role', 'listitem');
        item.dataset.policyValue = id;
        const rank = document.createElement('span');
        rank.className = 'policy-rank';
        rank.textContent = String(index + 1);
        const copy = document.createElement('span');
        copy.className = 'policy-order-copy';
        const name = document.createElement('strong');
        const available = Object.prototype.hasOwnProperty.call(options, id);
        let text = options[id] || id;
        if (!available) text += ' · 当前不可用';
        name.textContent = text;
        copy.append(name);
        if (id === '@task') {
          const hint = document.createElement('small');
          hint.textContent = '展开后的目标顺序沿用原任务定义';
          copy.append(hint);
        }
        const actions = document.createElement('span');
        actions.className = 'policy-order-actions';
        const up = button('↑', 'policy-order-button');
        up.disabled = index === 0;
        up.title = '上移 ' + text;
        up.setAttribute('aria-label', '上移 ' + text);
        up.onclick = () => {
          if (index === 0) return;
          [values[index - 1], values[index]] = [values[index], values[index - 1]];
          changed();
        };
        const down = button('↓', 'policy-order-button');
        down.disabled = index === values.length - 1;
        down.title = '下移 ' + text;
        down.setAttribute('aria-label', '下移 ' + text);
        down.onclick = () => {
          if (index === values.length - 1) return;
          [values[index], values[index + 1]] = [values[index + 1], values[index]];
          changed();
        };
        const remove = button('移除', 'policy-order-remove');
        remove.title = '移除 ' + text;
        remove.setAttribute('aria-label', '移除 ' + text);
        remove.onclick = () => {
          values.splice(index, 1);
          changed();
        };
        actions.append(up, down, remove);
        item.append(rank, copy, actions);
        return item;
      }));
    }
    function refresh() {
      refreshOptions();
      refreshList();
    }
    add.input.onchange = event => {
      event?.stopPropagation();
      addButton.disabled = !add.input.value;
    };
    addButton.onclick = () => {
      const value = add.input.value;
      if (!value) return;
      if (key === 'target_ids') {
        const dynamic = ['@task', '@external'];
        if (dynamic.includes(value)) values.length = 0;
        else for (let index = values.length - 1; index >= 0; index--) {
          if (dynamic.includes(values[index])) values.splice(index, 1);
        }
      }
      values.push(value);
      changed();
    };
    refresh();
    return {
      el, refresh,
      get: () => [...values],
      set: next => {
        values.splice(0, values.length, ...(Array.isArray(next) ? next : []));
        refresh();
      }
    };
  }

  function taskAttackEditor(row, task, template, mixControls, fields) {
    const spec = template.params.find(p => p.key === 'attack_policy');
    const previous = task.params.attack_policy;
    const policy = {...spec.template, ...previous};
    const recommended = {
      enabled:true, auto:true, manual:false,
      target_ids:[task.task_type === 'T-ASL' ? '@external' : '@task'],
      weapons:[], members:[], max_actions:0, ammo_budget:0,
      delay_s:0, deadline_s:0, damage_per_hit:0, damage_threshold:0,
      target_priority:'listed', weapon_selection:'efficient',
      engagement_order:'target_first', stop_on_target_destroyed:false,
      stop_on_ammo_exhausted:true, stop_when_task_effect_achieved:true
    };
    const el = document.createElement('section');
    el.className = 'task-attack-editor wide';
    const mode = selectRow('任务攻击模式', !policy.enabled ? 'off' : policy.auto ?
      (policy.manual ? 'both' : 'auto') : 'manual',
      {off:'关闭',auto:'自动攻击（推荐默认）',manual:'仅手动（实时运行）',both:'自动 + 手动'});
    mode.input.dataset.policy = 'mode';
    const body = document.createElement('div');
    body.className = 'policy-body';
    const details = document.createElement('details');
    details.className = 'policy-details';
    details.open = false;
    const summary = document.createElement('summary');
    details.append(summary, body);
    const intro = document.createElement('div');
    intro.className = 'policy-intro';
    const introCopy = document.createElement('div');
    const introTitle = document.createElement('strong');
    introTitle.textContent = '默认自动攻击：不另限次数，按真实弹药库存持续补射';
    const introText = document.createElement('span');
    introText.textContent = '各可用武装成员独立响应；发现后靠近，进入射程后按各自冷却与库存继续尝试。';
    introCopy.append(introTitle, introText);
    const reset = button('恢复推荐默认', 'button small policy-reset');
    reset.title = '恢复不限动作次数、按实际库存、自动选武器、立即启动且无固定截止';
    reset.setAttribute('aria-label', '恢复推荐默认攻击策略');
    intro.append(introCopy);
    body.append(intro);
    const equipment = template.attack_equipment || {};
    const linked = () => [...targets.children].filter(item => !item.pendingDelete &&
      item.targetRef === row.ref && item.targetId?.value.trim());
    const types = () => task.task_type === 'T-HLD'
      ? [...fields.querySelectorAll('.policy-enemies select[data-target-type]')]
      : linked().map(item => item.targetType).filter(Boolean);
    const classes = () => Object.keys(equipment).filter(kind => !mixControls.size ||
      Number(mixControls.get(kind)?.input.value) > 0);
    const members = () => unitRows.filter(unit => unit.included.checked && !unit.pendingDelete && unit.statusNode.value === 'READY' &&
      classes().includes(unit.platformClass.value) && equipment[unit.platformClass.value]?.length);
    const weapons = () => {
      const options = {};
      for (const kind of classes()) for (const key of equipment[kind]) {
        if (key.startsWith('smoke_')) continue;
        const label = window.WorkbenchAttack?.weapons[key] || key;
        options[key] = (options[key] || label + ' · ') + (options[key] ? ' / ' : '') + kind;
      }
      return options;
    };
    const ids = attackChoices('target_ids', '目标', policy.target_ids, () => ({
      '@task':'本任务全部合规目标',
      '@external':'仅外部随机来袭目标',
      ...Object.fromEntries(linked().filter(item => !item.authorized?.checked).map(item => {
        const id = item.targetId.value.trim();
        return [id, id];
      }))
    }), '尚未指定目标；请添加“本任务全部合规目标”或具体目标。');
    const targetPriority = selectRow('目标优先级', policy.target_priority || 'listed', {
      listed:'按目标列表顺序',
      closest:'当前执行平台最近的目标优先',
      weakest:'剩余耐久最低的目标优先'
    });
    targetPriority.input.dataset.policy = 'target_priority';
    const targetHelp = document.createElement('p');
    targetHelp.className = 'policy-hint';
    targetHelp.textContent = '“最近”会随平台位置变化；“最低耐久”会随命中实时变化。“本任务全部合规目标”展开后的组内顺序仍沿用原任务定义。';
    const orderSection = policySection(
      '1 · 目标与优先级',
      '先排除不符合原任务规则、不可见、未入场或已经处理完成的目标，再按这里决定先打谁。');
    orderSection.el.classList.add('policy-section-wide');
    const fill = selectRow('批量补齐缺少类型的原目标', '', attackTypes);
    fill.input.dataset.policy = 'type';
    orderSection.body.append(ids.el, fill.el, targetHelp);

    const weaponMode = selectRow('自动选武器策略', policy.weapon_selection || 'efficient', {
      efficient:'自动高效（命中率 / 弹药消耗）',
      reliable:'自动可靠（命中率优先）',
      economical:'自动节省（单次消耗优先）'
    });
    weaponMode.input.dataset.policy = 'weapon_selection';
    const arms = attackChoices('weapons', '装备', policy.weapons, weapons,
      '留空使用上面的自动策略；添加后改为严格按此先后顺序尝试。');
    const crew = attackChoices('members', '执行平台', policy.members,
      () => Object.fromEntries(members().map(unit => [unit.unitId.value, unit.displayId.value])),
      '留空使用当前任务中已分配且可用的实际成员；添加后用 ↑ / ↓ 决定平台优先级。');
    const engagement = selectRow('目标、武器与平台的组合顺序', policy.engagement_order || 'target_first', {
      target_first:'目标优先 → 武器 → 平台',
      weapon_first:'武器优先 → 目标 → 平台',
      member_first:'平台优先 → 目标 → 武器'
    });
    engagement.input.dataset.policy = 'engagement_order';
    const sequenceHelp = document.createElement('p');
    sequenceHelp.className = 'policy-hint';
    sequenceHelp.textContent = '处理外来目标时，每个调度周期各可用成员分别选择一个合法组合；冷却、射程、视线或弹药不足时跳过。次数与弹药预算按整个策略累计。';
    const weaponSection = policySection(
      '2 · 武器、平台与尝试顺序',
      '显式武器或平台列表决定优先级；留空时自动从实际已分配成员和已携带的非烟雾装备中选择。');
    weaponSection.el.classList.add('policy-section-wide');
    weaponSection.body.append(weaponMode.el, arms.el, crew.el, engagement.el, sequenceHelp);

    const limit = numberRow('最多攻击动作数（0 = 不另限）', policy.max_actions ?? 0);
    limit.input.dataset.policy = 'max_actions';
    limit.input.setAttribute('list','policy-counts');
    limit.input.min = 0;
    limit.input.max = 10000;
    limit.input.step = 1;
    const limitQuick = document.createElement('div');
    limitQuick.className = 'policy-quick-actions';
    const limitHelp = document.createElement('p');
    limitHelp.className = 'policy-hint';
    limitHelp.textContent = '0 为推荐默认：不按动作次数截停，未命中后仍可继续补射。若填写正整数，未命中也计 1 次；这是全策略合计，不是每个目标各一次。真正硬边界始终包括平台实际弹药库存。';
    const limitButtons = [[0, '不限（推荐）'], [1, '1 次'], [2, '2 次'], [4, '4 次'], [8, '8 次']].map(([value, text]) => {
      const presetButton = button(text, 'policy-quick-button');
      presetButton.onclick = () => {
        limit.input.value = String(value);
        el.dispatchEvent(new Event('change', {bubbles:true}));
      };
      limitQuick.append(presetButton);
      return {value, node: presetButton};
    });
    const ammoBudget = numberRow('弹药配额（0 = 按实际库存）', policy.ammo_budget ?? 0);
    ammoBudget.input.dataset.policy = 'ammo_budget';
    ammoBudget.input.min = 0;
    ammoBudget.input.max = 1000000;
    ammoBudget.input.step = 1;
    const ammoHelp = document.createElement('p');
    ammoHelp.className = 'policy-hint';
    ammoHelp.textContent = '按裁决后的实际 consumed 计数，不按按钮次数：若一次武器动作消耗 2 发，则计 2 发。0 表示只受各平台真实库存限制；有限配额用完后会明确停止。';
    const limitSection = policySection(
      '3 · 动作次数与弹药预算', '默认不限制补射次数，但不会凭空补弹。只有有合法武器、库存、冷却和发射条件时才动作。');
    limitSection.body.append(limit.el, limitQuick, limitHelp, ammoBudget.el, ammoHelp);

    const damagePerHit = numberRow('单次命中伤害（0 = 按目标默认）', policy.damage_per_hit ?? 0);
    damagePerHit.input.dataset.policy = 'damage_per_hit';
    damagePerHit.input.min = 0;
    damagePerHit.input.step = 1;
    const damageThreshold = numberRow('完成阈值：剩余耐久不高于（0 = 必须损毁）', policy.damage_threshold ?? 0);
    damageThreshold.input.dataset.policy = 'damage_threshold';
    damageThreshold.input.min = 0;
    damageThreshold.input.step = 1;
    const damageHelp = document.createElement('p');
    damageHelp.className = 'policy-hint';
    damageHelp.textContent = '只按命中的动作扣耐久，未命中不扣。平台与建筑都适用；普通平台默认耐久 100，建筑默认读取场景配置。阈值是绝对剩余耐久，不是百分比；0 表示降为 0 才完成，若目标初始耐久已不高于阈值则不会重复攻击。';
    const damageSection = policySection(
      '4 · 命中伤害与完成条件',
      '把“命中一次”与“任务完成”分开：武器先受原概率裁决，只有真实命中才结算伤害。');
    damageSection.body.append(damagePerHit.el, damageThreshold.el, damageHelp);

    const delay = numberRow('启动延迟（秒）', policy.delay_s ?? 0);
    delay.input.dataset.policy = 'delay_s';
    delay.input.min = 0;
    delay.input.step = 0.1;
    const deadline = numberRow('总截止时间（秒，0 = 无截止）', policy.deadline_s ?? 0);
    deadline.input.dataset.policy = 'deadline_s';
    deadline.input.min = 0;
    deadline.input.step = 0.1;
    const timeHelp = document.createElement('p');
    timeHelp.className = 'policy-hint';
    timeHelp.textContent = '两项都从策略开始运行时计时：先等待“启动延迟”，超过“总截止”后停止。总截止填 0 表示不增加固定截止时间，但仍会在弹药耗尽、目标处理完成或原任务结束时停止；填写正数时必须大于启动延迟。';
    const timeSection = policySection(
      '5 · 时间窗口', '控制何时开始攻击，以及最晚允许继续到什么时候。');
    timeSection.body.append(delay.el, deadline.el, timeHelp);

    const stopDestroyed = policyToggle(
      '任一目标损毁后停止整个策略',
      '推荐关闭：继续处理其余目标，并等待后续新入场的随机目标；已经损毁的目标不会重复攻击。',
      policy.stop_on_target_destroyed ?? false);
    const stopAmmo = policyToggle(
      '弹药用尽后停止策略',
      '关闭后保持等待，便于后续补给或状态变化后继续。',
      policy.stop_on_ammo_exhausted ?? true);
    const stopEffect = policyToggle(
      '原任务效果完成后停止继续攻击',
      '避免任务已经完成时继续消耗弹药。',
      policy.stop_when_task_effect_achieved ?? true);
    const stopSection = policySection(
      '6 · 自动停止条件', '命中、损毁、任务窗口和原任务规则仍由运行引擎判定；这里只设置策略是否继续。');
    stopSection.body.append(stopDestroyed.el, stopAmmo.el, stopEffect.el);
    const note = document.createElement('p');
    note.className = 'policy-status';
    body.append(orderSection.el, weaponSection.el, limitSection.el,
      damageSection.el, timeSection.el, stopSection.el);
    const common = document.createElement('div');
    common.className = 'policy-common';
    const commonHint = document.createElement('p');
    commonHint.className = 'muted';
    commonHint.textContent = '默认由各可用武装成员自动响应，按实际库存补射。目标、装备、预算等可在高级设置中调整。';
    common.append(targetPriority.el, commonHint, reset);
    el.append(mode.el, common, note, details);
    const currentNumber = control => {
      const raw = control.input.value.trim();
      const value = Number(raw);
      return raw !== '' && Number.isFinite(value) ? value : null;
    };
    const timingSummary = (delayValue, deadlineValue) => {
      const start = delayValue > 0 ? delayValue + ' 秒后启动' : '立即启动';
      return deadlineValue > 0
        ? start + '，总截止 ' + deadlineValue + ' 秒'
        : start + '，不设截止';
    };
    function refresh() {
      const enabled = mode.get() !== 'off';
      details.hidden = !enabled;
      common.hidden = !enabled;
      note.hidden = !enabled;
      body.hidden = !enabled;
      if (!enabled) return;
      for (const control of [ids, arms, crew]) control.refresh();
      const missing = types().filter(input => !input.value);
      fill.el.hidden = !missing.length;
      const messages = [];
      const noArmedMessage = '当前编成没有携带可用攻击装备；自动攻击保留，目标仍会先被感知和跟踪';
      if (missing.length) messages.push(missing.length + ' 个目标未指定类型，可在上方补齐或到红方目标逐项选择');
      if (!members().length) messages.push(noArmedMessage);
      else if (arms.get().some(key => !weapons()[key])) messages.push('存在当前编成未配备的装备');
      if (!ids.get().length) messages.push('请选择目标');
      if (linked().some(item=>item.authorized?.checked && ids.get().includes(item.targetId.value.trim())))
        messages.push('所选目标中有已授权目标，封控不会攻击该目标');
      const configuredActions = currentNumber(limit);
      const actionCount = configuredActions ?? 0;
      if (configuredActions === null || !Number.isInteger(actionCount) ||
          actionCount < 0 || actionCount > 10000)
        messages.push('最多攻击动作数须为 0–10000 的整数');
      const configuredAmmo = currentNumber(ammoBudget);
      const ammoLimit = configuredAmmo ?? 0;
      if (configuredAmmo === null || !Number.isInteger(ammoLimit) ||
          ammoLimit < 0 || ammoLimit > 1000000)
        messages.push('弹药配额须为 0–1000000 的整数');
      const configuredDelay = currentNumber(delay);
      const configuredDeadline = currentNumber(deadline);
      const delayValue = configuredDelay ?? 0;
      const deadlineValue = configuredDeadline ?? 0;
      if (configuredDelay === null) messages.push('启动延迟须填写有限数字');
      else if (delayValue < 0) messages.push('启动延迟不能小于 0');
      if (configuredDeadline === null) messages.push('总截止时间须填写有限数字');
      else if (deadlineValue < 0) messages.push('总截止时间不能小于 0');
      if (deadlineValue > 0 && deadlineValue <= delayValue)
        messages.push('总截止时间必须大于启动延迟');
      const configuredDamage = currentNumber(damagePerHit);
      if (configuredDamage === null) messages.push('单次命中伤害须填写有限数字');
      else if (configuredDamage < 0) messages.push('单次命中伤害不能小于 0');
      const configuredThreshold = currentNumber(damageThreshold);
      if (configuredThreshold === null) messages.push('完成阈值须填写有限数字');
      else if (configuredThreshold < 0) messages.push('完成阈值不能小于 0');
      for (const item of limitButtons) item.node.setAttribute(
        'aria-pressed', configuredActions === item.value ? 'true' : 'false');
      const blocking = messages.some(message => message !== noArmedMessage);
      note.className = blocking ? 'policy-status attack-error' : 'policy-status';
      note.textContent = messages.join('。') || (task.task_type === 'T-SEC' ?
        '只处置符合封控规则的未授权目标。警告后撤离与命中分开记录。' :
        '策略受任务规则、实际分配、库存、射程和可见性限制；默认配置不会绕过这些限制。');
      const targetSummary = ids.get().includes('@task')
        ? '本任务合规目标'
        : ids.get().includes('@external')
          ? '外部随机来袭目标'
        : (ids.get().length ? ids.get().length + ' 个指定目标' : '未指定目标');
      const targetPriorityName = {
        listed:'列表顺序', closest:'最近优先', weakest:'低耐久优先'
      }[targetPriority.get()] || '列表顺序';
      const armSummary = arms.get().length
        ? arms.get().length + ' 项指定装备'
        : '自动' + ({
          efficient:'高效', reliable:'可靠', economical:'节省'
        }[weaponMode.get()] || '高效') + '选弹';
      const crewSummary = crew.get().length
        ? crew.get().length + ' 台指定平台'
        : '实际任务成员';
      const sequenceName = {
        target_first:'目标优先', weapon_first:'武器优先', member_first:'平台优先'
      }[engagement.get()] || '目标优先';
      const modeName = mode.get() === 'auto' ? '自动攻击' :
        mode.get() === 'both' ? '自动 + 手动' : '仅手动';
      const actionSummary = actionCount > 0 ? '最多 ' + actionCount + ' 次' : '动作不限';
      const ammoSummary = ammoLimit > 0 ? '弹药配额 ' + ammoLimit : '按实际库存';
      const damageSummary = configuredDamage > 0
        ? '单次伤害 ' + configuredDamage : '默认伤害';
      const thresholdSummary = configuredThreshold > 0
        ? '剩余耐久 ≤ ' + configuredThreshold : '损毁完成';
      const base = modeName + ' · ' + targetSummary + '/' + targetPriorityName +
        ' · ' + armSummary + '/' + crewSummary + '/' + sequenceName +
        ' · ' + actionSummary + ' · ' + ammoSummary +
        ' · ' + damageSummary + '/' + thresholdSummary +
        ' · ' + timingSummary(delayValue, deadlineValue);
      summary.textContent = blocking
        ? '高级攻击设置 · 需处理：' + messages[0]
        : '高级攻击设置 · ' + targetSummary + ' · ' + actionSummary + ' · ' + ammoSummary;
      details.title = base;
    }
    fill.input.onchange = () => {
      const value = fill.get();
      if (!value) return;
      for (const input of types()) if (!input.value && !input.disabled) {
        input.value = value;
        input.dispatchEvent(new Event('change', {bubbles:true}));
      }
      fill.input.value = '';
    };
    reset.onclick = () => {
      mode.input.value = 'auto';
      ids.set(recommended.target_ids);
      arms.set([]);
      crew.set([]);
      limit.input.value = String(recommended.max_actions);
      ammoBudget.input.value = String(recommended.ammo_budget);
      delay.input.value = '0';
      deadline.input.value = '0';
      damagePerHit.input.value = '0';
      damageThreshold.input.value = '0';
      targetPriority.input.value = recommended.target_priority;
      weaponMode.input.value = recommended.weapon_selection;
      engagement.input.value = recommended.engagement_order;
      stopDestroyed.set(recommended.stop_on_target_destroyed);
      stopAmmo.set(true);
      stopEffect.set(true);
      details.open = false;
      el.dispatchEvent(new Event('change', {bubbles:true}));
    };
    el.addEventListener('change', refresh);
    el.addEventListener('input', refresh);
    row.refreshPolicy = refresh;
    refresh();
    return {el, get() {
      const enabled = mode.get() !== 'off';
      if (!enabled && !previous) return undefined;
      if (enabled && !ids.get().length) throw Error('请在任务攻击中选择目标');
      if (enabled && ids.get().includes('@task') && types().some(input=>!input.value))
        throw Error('请先补齐攻击目标类型');
      const delayValue = delay.get();
      const deadlineValue = deadline.get();
      if (delayValue < 0) throw Error('启动延迟不能小于 0');
      if (deadlineValue < 0) throw Error('总截止时间不能小于 0');
      if (deadlineValue > 0 && deadlineValue <= delayValue)
        throw Error('总截止时间必须大于启动延迟');
      const actionCount = limit.get();
      if (!Number.isInteger(actionCount) || actionCount < 0 || actionCount > 10000)
        throw Error('最多攻击动作数须为 0–10000 的整数');
      const ammoLimit = ammoBudget.get();
      if (!Number.isInteger(ammoLimit) || ammoLimit < 0 || ammoLimit > 1000000)
        throw Error('弹药配额须为 0–1000000 的整数');
      const damageValue = damagePerHit.get();
      if (damageValue < 0) throw Error('单次命中伤害不能小于 0');
      const thresholdValue = damageThreshold.get();
      if (thresholdValue < 0) throw Error('完成阈值不能小于 0');
      return {...policy, enabled, auto:enabled ? mode.get() !== 'manual' : policy.auto,
        manual:enabled ? mode.get() !== 'auto' : policy.manual, target_ids:ids.get(),
        weapons:arms.get(), members:crew.get(), max_actions:actionCount,
        ammo_budget:ammoLimit,
        delay_s:delayValue, deadline_s:deadlineValue,
        damage_per_hit:damageValue, damage_threshold:thresholdValue,
        target_priority:targetPriority.get(),
        weapon_selection:weaponMode.get(),
        engagement_order:engagement.get(),
        stop_on_target_destroyed:stopDestroyed.get(),
        stop_on_ammo_exhausted:stopAmmo.get(),
        stop_when_task_effect_achieved:stopEffect.get()};
    }};
  }

  function taskExternalEventsEditor(row, task, template) {
    const spec = template.params.find(p => p.key === 'random_external_events');
    if (!spec) return;
    const previous = task.params.random_external_events;
    const config = {...spec.template, ...previous};
    const el = document.createElement('section');
    el.className = 'task-attack-editor external-events-editor wide';
    const mode = selectRow('随机外来事件', config.enabled ? 'on' : 'off',
      {off:'关闭（沿用任务内固定目标）',on:'启用：任务区外随机进入'});
    mode.input.dataset.externalEvents = 'mode';
    const body = document.createElement('div');
    body.className = 'policy-body';
    const details = document.createElement('details');
    details.className = 'policy-details';
    const summary = document.createElement('summary');
    details.append(summary, body);
    const seed = numberRow('随机种子（相同种子回放一致）', config.seed);
    seed.input.min = 0;
    seed.input.step = 1;
    const randomSeed = () => {
      const values = new Uint32Array(1);
      crypto.getRandomValues(values);
      return String((values[0] % 2147483647) + 1);
    };
    const reroll = button('换一批随机路径', 'button small');
    reroll.type = 'button';
    reroll.onclick = () => {
      seed.input.value = randomSeed();
      el.dispatchEvent(new Event('change', {bubbles:true}));
    };
    if (config.enabled && Number(seed.input.value) === 0) seed.input.value = randomSeed();
    seed.el.append(reroll);
    const count = numberRow('外来目标数（1–12）', config.count);
    count.input.min = 1;
    count.input.max = 12;
    count.input.step = 1;
    const directionMode = selectRow('来袭方向', config.direction_mode || 'multiple',
      {multiple:'多方向进入',single:'单方向进入'});
    directionMode.input.dataset.externalEvents = 'direction-mode';
    const singleDirection = selectRow('进入方位', config.single_direction || 'W',
      {N:'北侧',E:'东侧',S:'南侧',W:'西侧'});
    singleDirection.input.dataset.externalEvents = 'single-direction';
    const delay = numberRow('任务开始后延迟（秒）', config.start_delay_s);
    const interval = numberRow('多个目标的间隔（秒）', config.interval_s);
    const speed = numberRow('进入速度（米/秒）', config.speed_mps);
    speed.input.title = '建议 1.5 米/秒（5.4 千米/小时）；较高速度会缩短感知后的响应时间。';
    const standoff = numberRow('任务区外起点距离（米）', config.standoff_m);
    const penetration = numberRow('进入任务区深度（米）', config.penetration_m);
    const duration = numberRow('进入后跟踪/观测时长（秒）', config.track_duration_s);
    const targetType = selectRow('外来目标类型', config.target_type, {
      UGV:'履带无人车 · UGV',TANK:'主战坦克 · TANK',
      PLANE:'固定翼 · PLANE',QUAV:'四旋翼 · QUAV'});
    const kind = selectRow('事件性质', config.kind, {
      probe:'试探/侦察',assault:'成规模进攻',intruder:'闯入目标'});
    const authorized = selectRow('是否授权进入', config.authorized ? 'yes' : 'no',
      {no:'否 · 未授权',yes:'是 · 授权目标'});
    const compliance = selectRow('警告后的行为', config.compliance ? 'yes' : 'no',
      {no:'不服从警告',yes:'警告后撤离'});
    for (const control of [delay,interval,speed,penetration,duration]) {
      control.input.min = control === delay || control === interval ? 0 : 0.01;
      control.input.step = 'any';
    }
    for (const control of [count,speed,standoff,penetration,duration]) {
      control.input.min = control === count ? 1 : 0.01;
      control.input.step = control === count ? 1 : 'any';
    }
    standoff.input.min = 0.01;
    standoff.input.step = 'any';
    const note = document.createElement('p');
    note.className = 'muted';
    const advanced = document.createElement('details');
    advanced.append(Object.assign(document.createElement('summary'), {
      textContent:'进入路径与处置规则'}));
    advanced.append(standoff.el, penetration.el, duration.el, targetType.el,
      kind.el, authorized.el, compliance.el);
    body.append(seed.el, delay.el, interval.el, speed.el,
      advanced, note);
    el.append(mode.el, count.el, directionMode.el, singleDirection.el, reroll, details);
    function refresh() {
      const enabled = mode.get() === 'on';
      details.hidden = !enabled;
      body.hidden = !enabled;
      count.el.hidden = !enabled;
      directionMode.el.hidden = !enabled;
      singleDirection.el.hidden = !enabled || directionMode.get() !== 'single';
      reroll.hidden = !enabled;
      summary.textContent = '高级来袭设置 · 来向、时序与处置规则';
      note.textContent = task.task_type === 'T-SEC'
        ? '目标只在平台有效感知范围内被发现，之后沿用未授权进入、警告、授权和拦阻规则。'
        : task.task_type === 'T-HLD'
          ? '目标从任务区外进入；平台先感知，再触发防守、反制或任务攻击策略。'
          : task.task_type === 'T-ASL'
            ? '外部目标被发现后可供任务攻击策略处置；原建筑突击与效果成功判据不变。'
            : '目标从任务区外随机进入，平台按实际感知范围发现后执行原任务反应。';
    }
    directionMode.input.onchange = refresh;
    let randomizeOnEnable = !config.enabled;
    mode.input.onchange = () => {
      if (mode.get() === 'on' && randomizeOnEnable &&
          Number(seed.input.value) === 0) {
        seed.input.value = randomSeed();
      }
      randomizeOnEnable = false;
      refresh();
    };
    row.refreshPolicy = row.refreshPolicy || refresh;
    const previousRefresh = row.refreshPolicy;
    row.refreshPolicy = () => { previousRefresh(); refresh(); };
    refresh();
    return {el, get() {
      const enabled = mode.get() === 'on';
      if (!enabled && !previous) return undefined;
      return {
        enabled,
        seed:seed.get(),
        count:count.get(),
        direction_mode:directionMode.get(),
        single_direction:singleDirection.get(),
        start_delay_s:delay.get(),
        interval_s:interval.get(),
        speed_mps:speed.get(),
        standoff_m:standoff.get(),
        penetration_m:penetration.get(),
        track_duration_s:duration.get(),
        target_type:targetType.get(),
        authorized:authorized.get() === 'yes',
        compliance:compliance.get() === 'yes',
        kind:kind.get()
      };
    }};
  }

  function refreshPolicies() {
    for (const row of tasks.children) row.refreshPolicy?.();
  }
  dialog.addEventListener('change', refreshPolicies);
  dialog.addEventListener('click', event => {
    if (event.target.closest('button')) queueMicrotask(refreshPolicies);
  });

  function paramRow(key, value, spec = {}, onRemove) {
    if (key === 'target_type') spec = {...spec, options:attackTypes, label:'攻击目标类型'};
    const kind = spec.kind || inferKind(value);
    const label = spec.label || labelOf(key);
    const wide = ['object', 'object_list', 'point_list', 'json', 'empty_list', 'number_list']
      .includes(kind) || (kind === 'string_list');
    const frame = document.createElement('div');
    frame.className = 'param-frame' + (wide ? ' wide' : '') +
      (kind === 'object' ? ' param-group' : '');
    const head = document.createElement('div');
    head.className = 'param-field-head';
    const name = document.createElement('span');
    name.textContent = label;
    name.title = key;
    head.append(name);
    if (onRemove) {
      const remove = button('移除', 'text-button param-add');
      remove.title = '从任务参数中移除';
      remove.onclick = onRemove;
      head.append(remove);
    }
    frame.append(head);
    const body = document.createElement('div');
    frame.append(body);
    let get;
    if (spec.options) {
      const options = {...spec.options};
      if (value && !(value in options)) options[value] = String(value);
      const control = selectRow(label, value ?? Object.keys(options)[0], options);
      if (key === 'target_type') control.input.dataset.targetType = '1';
      control.input.setAttribute('aria-label', label);
      body.append(control.input);
      get = control.get;
    } else if (kind === 'number') {
      const input = document.createElement('input');
      input.type = 'number';
      input.step = 'any';
      input.value = value ?? '';
      body.append(input);
      get = () => numberValue(input, label);
    } else if (kind === 'bool') {
      const input = document.createElement('input');
      input.type = 'checkbox';
      input.checked = Boolean(value);
      body.append(input);
      get = () => input.checked;
    } else if (kind === 'text' || kind === 'json') {
      const long = kind === 'json' || String(value ?? '').length > 40;
      const input = document.createElement(long ? 'textarea' : 'input');
      if (long) input.rows = kind === 'json' ? 3 : 2;
      else input.type = 'text';
      input.value = kind === 'json' ? JSON.stringify(value, null, 2) : (value ?? '');
      body.append(input);
      get = () => {
        if (kind !== 'json') return value === null && input.value === '' ? null : input.value;
        try {
          return JSON.parse(input.value);
        } catch {
          throw Error(label + '的格式无效');
        }
      };
    } else if (kind === 'point') {
      const control = pointControl(value, label, spec.axes);
      body.append(control.el);
      get = control.get;
    } else if (kind === 'string_list' || kind === 'empty_list') {
      const input = document.createElement('input');
      input.type = 'text';
      input.placeholder = '用逗号分隔多个值';
      input.value = (Array.isArray(value) ? value : []).join(', ');
      body.append(input);
      get = () => input.value.split(/[,，]/).map(item => item.trim()).filter(Boolean);
    } else if (kind === 'number_list') {
      const input = document.createElement('input');
      input.type = 'text';
      input.placeholder = '用逗号分隔多个数字';
      input.value = (Array.isArray(value) ? value : []).join(', ');
      body.append(input);
      get = () => input.value.split(/[,，]/).map(item => item.trim()).filter(Boolean)
        .map(item => {
          if (!Number.isFinite(Number(item))) throw Error(label + '中有无效数字');
          return Number(item);
        });
    } else if (kind === 'point_list') {
      const control = pointListControl(value);
      body.append(control.el);
      get = control.get;
    } else if (kind === 'object_list') {
      const control = objectListControl(value, {...spec, key});
      if (key === 'enemy_events') frame.classList.add('policy-enemies');
      body.append(control.el);
      get = control.get;
    } else if (kind === 'object') {
      const control = objectControl(value, spec.value_kind, spec.labels);
      body.append(control.el);
      get = control.get;
    } else {
      const control = objectControl(value, spec.value_kind);
      body.append(control.el);
      get = control.get;
    }
    return {el: frame, get, key, kind};
  }

  function card(parent, title, included) {
    const row = document.createElement('div');
    row.className = 'editor-row';
    const toggle = document.createElement('label');
    const enabled = document.createElement('input');
    enabled.type = 'checkbox';
    enabled.checked = included;
    toggle.append(enabled, ' 纳入本轮');
    const details = document.createElement('details');
    const summary = document.createElement('summary');
    summary.textContent = title;
    const fields = document.createElement('div');
    fields.className = 'editor-fields';
    details.append(summary, fields);
    row.append(toggle, details);
    parent.append(row);
    return {row, enabled, fields, details};
  }

  function plainCard(parent, title) {
    const row = document.createElement('div');
    row.className = 'editor-row';
    const details = document.createElement('details');
    const summary = document.createElement('summary');
    summary.textContent = title;
    const fields = document.createElement('div');
    fields.className = 'editor-fields';
    details.append(summary, fields);
    row.append(details);
    parent.append(row);
    return {row, fields, details};
  }

  function taskRowByRef(ref) {
    return [...tasks.children].find(row => row.ref === ref);
  }

  function allTaskRows() {
    return [...tasks.children].filter(row => row.taskId);
  }

  function findTaskRow(taskId) {
    return [...tasks.children].find(row => row.originalTaskId === taskId) ||
      [...tasks.children].find(row => row.taskId?.value.trim() === taskId);
  }

  function slotSpec(slot) {
    return config?.target_slots?.[slot];
  }

  function slotAllowed(slot, taskType) {
    const spec = slotSpec(slot);
    return Boolean(spec && spec.task_types.includes(taskType));
  }

  function refreshTargetTools() {
    if (!config) return;
    const rows = allTaskRows().filter(row => !row.pendingDelete &&
      !(isLiveSource() && row.completed));
    const previous = targetTask.value;
    targetTask.replaceChildren(...rows.map(row =>
      new Option((row.taskId.value.trim() || '未命名任务') + ' · ' + (config.task_types[row.typeNode.get()]?.label || row.typeNode.get()), row.ref)));
    if (rows.some(row => row.ref === previous)) targetTask.value = previous;
    updateTargetSlots();
    refreshObservationLinks();
  }

  function updateTargetSlots() {
    const row = taskRowByRef(targetTask.value);
    if (!row) {
      targetSlot.replaceChildren();
      addTarget.disabled = true;
      return;
    }
    const type = row.typeNode.get();
    const used = new Set([...targets.children].map(item => item.slot + '|' + item.taskRef));
    const options = Object.entries(config.target_slots || {}).filter(([name, spec]) =>
      name !== 'hold' && spec.task_types.includes(type) &&
      (spec.multi || !used.has(name + '|' + row.ref)));
    targetSlot.replaceChildren(...options.map(([name, spec]) => new Option(spec.label, name)));
    addTarget.disabled = !config.editable || options.length === 0;
  }

  function observationRows() {
    return [...observationLibrary.children];
  }

  const librarySlotByTask = {'T-PTL': 'observation', 'T-RCN': 'tracking',
    'T-SEC': 'intruder', 'T-ASL': 'assault'};
  const targetRows = () => [...observationLibrary.children, ...targetLibrary.children];
  const associationLocked = row => !config.editable || row.relayTracking || (isLiveSource() && row.completed);
  const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

  function reconGridPoints(polygon, count) {
    if (!polygon?.length || !Number.isInteger(count) || count < 1) return [];
    const xs = polygon.map(p => p[0]), ys = polygon.map(p => p[1]);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    const columns = Math.max(1, Math.min(count, Math.ceil(Math.sqrt(
      count * Math.max(x1-x0, 1e-6) / Math.max(y1-y0, 1e-6)))));
    const rows = Math.ceil(count/columns);
    for (const factor of [1, 2, 4, 8]) {
      const points = [];
      for (let row=0; row<rows*factor; row++) for (let col=0; col<columns*factor; col++) {
        const point = [Number((x0+(x1-x0)*(col+.5)/(columns*factor)).toFixed(6)),
          Number((y0+(y1-y0)*(row+.5)/(rows*factor)).toFixed(6))];
        if (inside(point, polygon)) points.push(point);
      }
      if (points.length >= count) return Array.from({length: count},
        (_, index) => points[Math.floor(index*points.length/count)]);
    }
    throw Error('区域内无法生成足够起点，请调整区域形状');
  }

  function pointSegmentDistance(p, a, b) {
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const length2 = dx * dx + dy * dy;
    const t = length2 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2)) : 0;
    return distance(p, [a[0] + t * dx, a[1] + t * dy]);
  }

  function inside(point, polygon) {
    let result = false;
    for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
      const [ax, ay] = polygon[i], [bx, by] = polygon[j];
      const [x, y] = point;
      if ((ay > y) !== (by > y) && x < (bx - ax) * (y - ay) / (by - ay) + ax) result = !result;
    }
    return result;
  }

  function pathDistance(start, goal, points, closed) {
    if (closed && (inside(start, points) || inside(goal, points))) return 0;
    if (!points.length) return Infinity;
    if (points.length === 1) return pointSegmentDistance(points[0], start, goal);
    const orientation = (a, b, p) => (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    let best = Infinity;
    for (let i = 0; i < points.length - (closed ? 0 : 1); i++) {
      const a = points[i], b = points[(i + 1) % points.length];
      if (orientation(start, goal, a) * orientation(start, goal, b) < 0 &&
          orientation(a, b, start) * orientation(a, b, goal) < 0) return 0;
      best = Math.min(best, pointSegmentDistance(a, start, goal), pointSegmentDistance(b, start, goal),
        pointSegmentDistance(start, a, b), pointSegmentDistance(goal, a, b));
    }
    return best;
  }

  function targetMatch(task, spec, slot) {
    const shape = task.associationShape();
    if (!shape?.points.length) return Infinity;
    const {points, kind} = shape;
    const closed = ['area', 'sector', 'patrol_area', 'defense_area'].includes(kind);
    const aim = task.aimPoint();
    if (slot === 'hold' || slot === 'assault') return distance(spec.point, aim);
    if (slot === 'tracking') {
      if (kind !== 'area' || !(task.paramsNode.has('search_points') || task.paramsNode.has('search_starts'))
          || !inside(spec.start, points) || inside(spec.goal, points)) return Infinity;
      return distance(spec.start, aim);
    }
    if (slot === 'intruder') {
      return closed && pathDistance(spec.start, spec.goal, points, closed) < 1e-6
        ? pointSegmentDistance(aim, spec.start, spec.goal) : Infinity;
    }
    const window = task.associationWindow();
    const anchor = spec.start_task_id && findTaskRow(spec.start_task_id);
    const release = (anchor ? anchor.associationWindow().start : 0) + spec.start_s;
    if (release >= window.end) return Infinity;
    const scale = config.formation.meta?.cell_size_m || 1;
    const duration = distance(spec.start, spec.goal) * scale / spec.speed_mps;
    const at = t => {
      const progress = duration > 0 ? Math.max(0, Math.min(1, (t - release) / duration)) : 0;
      return spec.start.map((coordinate, index) => coordinate + progress * (spec.goal[index] - coordinate));
    };
    const separation = pathDistance(at(window.start), at(window.end), points, closed);
    return separation * scale <= task.associationRadius() ? separation : Infinity;
  }

  function updateAutomaticLinks(rows, definitions) {
    const occupied = new Set();
    const pending = rows.filter(row => !associationLocked(row) && row.targetLinkMode.get() === 'auto');
    for (const row of rows) {
      if (!pending.includes(row)) for (const key of row.targetKeys) occupied.add(key);
    }
    const matches = [];
    for (const row of pending) {
      if (!row.included.checked) continue;
      for (const target of definitions) {
        const slot = target.librarySlot;
        if (slot !== row.targetSlot || (slot !== 'observation' && occupied.has(target.libraryKey))) continue;
        try {
          const score = targetMatch(row, target.getConfig(), slot);
          if (Number.isFinite(score)) matches.push({row, target, score});
        } catch {
          // Incomplete form values are checked when previewing or saving.
        }
      }
    }
    const before = new Map(pending.map(row => [row, row.targetKeys]));
    for (const row of pending) row.targetKeys = new Set();
    matches.sort((a, b) => a.score - b.score);
    for (const {row, target} of matches) {
      const slot = target.librarySlot;
      if (slot !== 'observation' && occupied.has(target.libraryKey)) continue;
      if (!['observation', 'intruder'].includes(slot) && row.targetKeys.size) continue;
      row.targetKeys.add(target.libraryKey);
      if (slot !== 'observation') occupied.add(target.libraryKey);
    }
    for (const row of pending) {
      const previous = before.get(row);
      if (row.targetKeys.size !== previous.size || [...row.targetKeys].some(key => !previous.has(key))) row.markDirty();
    }
  }

  function refreshObservationLinks() {
    if (!config) return;
    const rows = allTaskRows().filter(row => !row.pendingDelete && row.targetBox);
    const definitions = targetRows();
    updateAutomaticLinks(rows, definitions);
    for (const row of rows) {
      const options = definitions.filter(target => target.librarySlot === row.targetSlot);
      const inputs = options.map(target => {
        const label = document.createElement('label');
        const input = document.createElement('input');
        input.type = 'checkbox';
        input.checked = row.targetKeys.has(target.libraryKey);
        const owner = ['tracking', 'intruder'].includes(row.targetSlot)
          && rows.find(task => task !== row && task.targetKeys.has(target.libraryKey));
        input.disabled = associationLocked(row) || Boolean(owner);
        if (owner) label.title = '当前由 ' + owner.taskId.value.trim() + ' 驱动';
        input.addEventListener('change', () => {
          row.targetLinkMode.input.value = 'manual';
          if (input.checked) {
            if (!['observation', 'intruder'].includes(row.targetSlot)) row.targetKeys.clear();
            row.targetKeys.add(target.libraryKey);
          } else row.targetKeys.delete(target.libraryKey);
          row.markDirty();
          refreshObservationLinks();
        });
        label.append(input, ' ' + target.displayName() + (owner ? '（' + owner.taskId.value.trim() + '）' : ''));
        return label;
      });
      row.targetBox.replaceChildren(...inputs);
      if (row.relayTracking) row.targetBox.textContent = '本任务的跟踪目标已由接力演示配置。';
      else if (!inputs.length) row.targetBox.textContent = '可在红方目标配置中先添加此用途的目标。';
    }
    for (const target of definitions) target.refresh(rows);
    addObservation.disabled = !config.editable || observationRows().length >= 100;
    addLibraryTarget.disabled = !config.editable || targetLibrary.children.length >= 100;
  }

  function observationCard(spec, open = false) {
    const {row, fields, details} = plainCard(observationLibrary, spec.target_id);
    row.classList.add('editor-target-row');
    row.libraryKey = 'observation-' + (++rowSeq);
    row.librarySlot = 'observation';
    const id = textRow('目标编号', spec.target_id);
    id.input.readOnly = !open;
    const start = paramRow('start', spec.start, {kind: 'point', label: '起点坐标'});
    const goal = paramRow('goal', spec.goal, {kind: 'point', label: '终点坐标'});
    const speed = numberRow('移动速度（米/秒）', spec.speed_mps);
    const release = numberRow('出场时间或延时（秒）', spec.start_s ?? 0);
    const clock = selectRow('出场计时', '', {'': '从仿真开始计时'});
    const summary = details.querySelector('summary');
    const usedBy = document.createElement('p');
    usedBy.className = 'editor-target-note';
    const remove = button('删除观察目标', 'text-button');
    let initialAnchor = spec.start_task_id;
    fields.append(id.el, start.el, goal.el, speed.el, clock.el, release.el, usedBy, remove);
    row.displayName = () => id.get().trim() || '未命名目标';
    row.refresh = rows => {
      const patrols = rows.filter(task => task.targetSlot === 'observation');
      const linked = patrols.filter(task => task.targetKeys.has(row.libraryKey));
      const names = linked.map(task => task.taskId.value.trim()).filter(Boolean);
      const previous = clock.input.value;
      const previousLabel = clock.input.selectedOptions[0]?.textContent;
      const anchor = patrols.find(task => initialAnchor && task.taskId.value.trim() === initialAnchor);
      clock.input.replaceChildren(new Option('从仿真开始计时', ''),
        ...patrols.map(task => new Option(task.taskId.value.trim() + ' 开始执行后', task.ref)));
      if (previous && !patrols.some(task => task.ref === previous)) {
        clock.input.add(new Option(previousLabel?.replace(/（不可用）$/, '') + '（不可用）', previous));
      }
      clock.input.value = anchor?.ref || previous;
      if (anchor) initialAnchor = undefined;
      summary.textContent = row.displayName() + ' · ' + (names.length ? names.join('、') : '未关联任务');
      usedBy.textContent = names.length
        ? '改动会应用到关联任务 ' + names.join('、') + '。解除全部关联后可删除。'
        : '该目标可随本轮演示保存，之后再关联到巡逻任务。';
      remove.disabled = !config.editable || linked.length > 0;
    };
    fields.addEventListener('change', refreshObservationLinks);
    remove.onclick = () => {
      if (remove.disabled) return;
      row.remove();
      refreshObservationLinks();
    };
    row.getConfig = () => {
      const target = {target_id: id.get().trim(), start: start.get(), goal: goal.get(),
        speed_mps: speed.get(), start_s: release.get()};
      const anchor = taskRowByRef(clock.get()) || (initialAnchor && findTaskRow(initialAnchor));
      if (clock.get() && (!anchor || anchor.pendingDelete || anchor.typeNode.get() !== 'T-PTL')) {
        throw Error(row.displayName() + ' 的出场触发任务已不可用，请重新选择出场计时。');
      }
      if (anchor) target.start_task_id = anchor.taskId.value.trim();
      return target;
    };
    if (!config.editable) {
      for (const input of fields.querySelectorAll('input, select, button')) input.disabled = true;
    }
    details.open = open;
    return row;
  }

  function libraryTargetCard(entry, open = false) {
    const {row, fields, details} = plainCard(targetLibrary, entry.target_id);
    const spec = slotSpec(entry.slot);
    row.classList.add('editor-target-row');
    row.libraryKey = 'target-' + (++rowSeq);
    row.librarySlot = entry.slot;
    const nodes = new Map(spec.fields.map(field => [field.key,
      paramRow(field.key, entry[field.key] ?? spec.defaults[field.key], {kind: field.kind, label: field.label})]));
    const id = nodes.get('target_id');
    id.el.querySelector('input').readOnly = !open;
    row.displayName = () => id.get().trim() || '未命名目标';
    const note = document.createElement('p');
    note.className = 'editor-target-note';
    const remove = button('删除目标', 'text-button');
    const summary = details.querySelector('summary');
    fields.append(...[...nodes.values()].map(node => node.el), note, remove);
    row.getConfig = () => ({...entry, ...Object.fromEntries([...nodes].map(([key, node]) => [key, node.get()])),
      target_id: id.get().trim()});
    row.refresh = rows => {
      const linked = rows.filter(task => task.targetKeys.has(row.libraryKey));
      const names = linked.map(task => task.taskId.value.trim()).join('、');
      summary.textContent = row.displayName() + ' · ' + spec.label + ' · ' + (names || '未关联任务');
      note.textContent = names ? '关联任务 ' + names + '。解除关联后可删除。' : spec.help;
      remove.disabled = !config.editable || linked.length > 0;
    };
    remove.onclick = () => {
      row.remove();
      refreshObservationLinks();
    };
    fields.addEventListener('change', refreshObservationLinks);
    if (!config.editable) for (const input of fields.querySelectorAll('input, select, button')) input.disabled = true;
    details.open = open;
    return row;
  }

  function loadTaskTargets(data) {
    // Keep task-local targets in their established execution fields.
    // Opening a form must not migrate them into an unsupported global library.
    for (const raw of data.message.tasks) taskCard(raw, data.completed.includes(raw.task_id));
    for (const target of data.targets || []) targetCard(target, findTaskRow(target.task_id));
  }

  function nextTargetId(slot, index) {
    const base = {tracking: 'RCN-TGT', observation: 'PTL-TGT', relay: 'RELAY-TGT',
      intruder: 'IN', assault: 'ASL-TGT', hold: 'HLD-PT'}[slot] || 'TGT';
    let n = index + 1;
    const ids = new Set([...targetRows().map(row => row.displayName()),
      ...[...targets.children].map(row => row.targetId?.value.trim())]);
    while (ids.has(base + '-' + n)) n++;
    return base + '-' + n;
  }

  function targetCard(entry, taskRow) {
    const spec = slotSpec(entry.slot);
    if (!spec) return null;
    const locked = !config.editable || (isLiveSource() && taskRow?.completed);
    const titleId = entry.target_id || '新目标';
    const {row, fields, details} = plainCard(targets,
      titleId + ' · ' + spec.label + ' · ' + (entry.task_id || taskRow?.taskId.value.trim() || ''));
    row.className += ' editor-target-row';
    row.targetRef = taskRow?.ref || entry.taskRef;
    row.slot = entry.slot;
    const nodes = new Map();
    const values = {...(spec.defaults || {}), ...entry};
    for (const field of spec.fields) {
      const value = values[field.key] ?? spec.defaults?.[field.key];
      const node = paramRow(field.key, value, {kind: field.kind, label: field.label});
      if (field.kind === 'point' && !Array.isArray(value)) {
        // Fall back to the task's aim point so a new target starts near its task.
        const base = taskRow?.aimPoint?.() || [0, 0];
        node.get = () => [Number(node.el.querySelectorAll('input')[0]?.value || base[0]),
          Number(node.el.querySelectorAll('input')[1]?.value || base[1])];
      }
      nodes.set(field.key, node);
      fields.append(node.el);
    }
    const inputOf = node => node?.el.querySelector('input, textarea');
    row.targetId = inputOf(nodes.get('target_id'));
    row.targetType = nodes.get('target_type')?.el.querySelector('select');
    row.authorized = inputOf(nodes.get('authorized'));
    const kind = entry.kind;
    const summary = details.querySelector('summary');
    const updateTitle = () => {
      const id = inputOf(nodes.get('target_id'))?.value.trim();
      summary.textContent = (id || '新目标') + ' · ' + spec.label + ' · ' +
        (taskRow?.taskId.value.trim() || entry.task_id || '');
      row.targetId = inputOf(nodes.get('target_id'));
    };
    fields.addEventListener('input', updateTitle);
    row.applyMapPoints = moved => {
      for (const key of ['point', 'start', 'goal']) {
        if (!Array.isArray(moved[key]) || !nodes.has(key)) continue;
        const inputs = nodes.get(key).el.querySelectorAll('input');
        moved[key].forEach((value, index) => { inputs[index].value = value; });
      }
    };
    if (locked) {
      for (const input of fields.querySelectorAll('input, select, textarea')) input.disabled = true;
      fields.append(Object.assign(document.createElement('p'), {
        className: 'editor-target-note',
        textContent: '已完成任务的目标保持锁定，红方目标只影响后续任务。'
      }));
    } else if (spec.deletable) {
      const actions = document.createElement('div');
      actions.className = 'editor-task-actions';
      const remove = button('删除目标', 'text-button');
      remove.onclick = () => {
        row.pendingDelete = !row.pendingDelete;
        row.classList.toggle('editor-task-deleted', row.pendingDelete);
        fields.hidden = row.pendingDelete;
        remove.textContent = row.pendingDelete ? '撤销删除' : '删除目标';
        if (row.pendingDelete) {
          details.open = false;
          summary.textContent = (row.targetId?.value.trim() || '新目标') + ' · 待删除';
        } else {
          updateTitle();
        }
        updateTargetSlots();
      };
      actions.append(remove);
      row.append(actions);
    } else {
      fields.append(Object.assign(document.createElement('p'), {
        className: 'editor-target-note',
        textContent: '突击目标点由任务本身派生，不能删除；坐标改动写回任务的 target。'
      }));
    }
    row.getConfig = () => {
      if (row.pendingDelete) return null;
      const value = {slot: entry.slot, taskRef: row.targetRef};
      if (entry.slot === 'assault') value.kind = kind || 'point';
      for (const [key, node] of nodes) {
        try {
          value[key] = node.get();
        } catch (err) {
          details.open = true;
          throw Error(summary.textContent + ' · ' + err.message);
        }
      }
      return value;
    };
    return row;
  }

  function addTargetFor(taskRow) {
    const slot = targetSlot.value;
    const spec = slotSpec(slot);
    if (!spec || !taskRow) return;
    const base = taskRow.aimPoint();
    const entry = {slot, task_id: taskRow.taskId.value.trim(), ...clone(spec.defaults || {})};
    for (const field of spec.fields) {
      if (field.kind === 'point') {
        entry[field.key] = field.key === 'goal' ? [base[0] + 20, base[1]] : base;
      }
    }
    entry.target_id = nextTargetId(slot, targets.children.length);
    if (slot === 'assault') {
      entry.kind = taskRow.geometryKind();
      entry.point = base;
    }
    const row = targetCard(entry, taskRow);
    if (row) {
      row.open = true;
      row.scrollIntoView({block: 'nearest'});
    }
    updateTargetSlots();
  }

  function syncTargets() {
    for (const row of [...targets.children]) {
      const taskRow = taskRowByRef(row.targetRef);
      if (!taskRow || taskRow.pendingDelete || !slotAllowed(row.slot, taskRow.typeNode.get())) {
        row.remove();
      }
    }
    for (const taskRow of allTaskRows()) {
      if (taskRow.typeNode.get() !== 'T-ASL' || taskRow.pendingDelete) continue;
      if (![...targets.children].some(row => row.slot === 'assault' && row.targetRef === taskRow.ref)) {
        const base = taskRow.aimPoint();
        targetCard({slot: 'assault', task_id: taskRow.taskId.value.trim(), kind: taskRow.geometryKind(),
          target_id: '', object_label: '', point: base}, taskRow);
      }
    }
    refreshTargetTools();
  }

  function sensorRadius(value, initialMode) {
    const group = document.createElement('div');
    group.className = 'param-group wide';
    group.dataset.sensorRadius = '';
    const head = document.createElement('div');
    head.className = 'param-field-head';
    const title = document.createElement('span');
    title.textContent = '本任务有效感知半径（米）';
    const mode = document.createElement('select');
    mode.dataset.sensorMode = '';
    mode.add(new Option('继承各设备的平台能力上限', 'inherit'));
    mode.add(new Option('手动覆盖（不超过平台上限）', 'override'));
    mode.value = initialMode;
    head.append(title, mode);
    const fields = document.createElement('div');
    fields.className = 'param-fields';
    const controls = Object.entries(classNames).map(([kind, label]) => {
      const node = numberRow(label, value[kind]);
      node.input.min = '0';
      node.input.dataset.sensorClass = kind;
      node.input.disabled = initialMode === 'inherit';
      fields.append(node.el);
      return [kind, node];
    });
    group.append(head, fields);
    group.append(Object.assign(document.createElement('p'), {className: 'editor-hint',
      textContent: '新任务默认半径：UGV 120、TANK 180、固定翼 400、四旋翼 260 米，可按类别调整，不能超过该类别任一纳入设备的上限。选择继承时各设备使用自身上限；编辑图仅示意同类最小值，运行按每台设备实际值画圈。未覆盖类别继续继承。突击任务仅用于显示。'}));
    const ceilings = () => {
      const result = {};
      for (const row of unitRows) {
        const unit = row.getConfig(false);
        if (!unit) continue;
        const radius = typeof unit.sensor === 'object' ? unit.sensor.range_m : classProfiles[unit.platform_class]?.sensor?.range_m;
        if (Number.isFinite(radius) && radius > 0)
          result[unit.platform_class] = Math.min(result[unit.platform_class] ?? Infinity, radius);
      }
      return result;
    };
    const sync = () => {
      const limits = ceilings();
      for (const [kind, node] of controls) {
        node.input.disabled = mode.value === 'inherit';
        if (mode.value === 'inherit') node.input.value = limits[kind] ?? '';
        node.input.placeholder = '继承平台上限';
        node.input.title = limits[kind] ? '纳入设备最小上限：' + limits[kind] + ' 米' : '该类未纳入设备';
      }
      return limits;
    };
    mode.addEventListener('change', sync);
    return {el: group, mode: () => mode.value, effective() {
      return mode.value === 'inherit' ? sync() : this.get();
    }, get() {
      const limits = sync();
      if (mode.value === 'inherit') return {};
      const values = {};
      for (const [key, node] of controls) {
        if (!node.input.value.trim()) continue;
        const radius = node.get();
        if (!(radius > 0 && Number.isFinite(radius))) throw Error('任务感知半径必须为大于0的有限数值');
        if (limits[key] !== undefined && radius > limits[key])
          throw Error(key + '任务感知半径超过纳入设备上限 ' + limits[key] + ' 米');
        values[key] = radius;
      }
      if (!Object.keys(values).length) throw Error('请填写至少一个覆盖值，或选择继承平台上限');
      return values;
    }};
  }

  function taskDependencies(row, initial, disabled) {
    const selection = new Set(initial);
    const fields = document.createElement('fieldset');
    fields.className = 'param-group patrol-dependencies';
    const label = document.createElement('legend');
    label.textContent = '前置任务';
    fields.append(label);
    const list = document.createElement('div');
    fields.append(list);
    return {el: fields, get: () => [...selection], refresh() {
      const options = new Map(allTaskRows().filter(other => other !== row && !other.pendingDelete)
        .map(other => [other.taskId.value.trim(), other.taskId.value.trim() + ' · ' +
          config.task_types[other.typeNode.get()]?.label]));
      for (const id of selection) {
        if (!options.has(id)) options.set(id, id + '（当前不可选）');
      }
      fields.hidden = !options.size;
      list.replaceChildren(...[...options].map(([id, text]) => {
        const item = document.createElement('label');
        const input = document.createElement('input');
        input.type = 'checkbox';
        input.checked = selection.has(id);
        input.disabled = disabled;
        input.addEventListener('change', () => {
          if (input.checked) selection.add(id);
          else selection.delete(id);
        });
        item.append(input, text);
        return item;
      }));
    }};
  }

  const taskCameras=new WeakMap();
  function taskMap(canvas, row, slots) {
    if (!config || !row.isConnected) return;
    const context = canvas.getContext('2d');
    const width = canvas.width, height = canvas.height;
    const formation = config.formation;
    const editorMap = window.ThreatEditor?.geometry();
    const areas = new Set(['area', 'patrol_area', 'defense_area', 'sector']);
    const obstacles = (formation.constraints || []).filter(zone => zone.type === 'no_go')
      .map(zone => zone.area?.polygon || zone.area).filter(points => points?.length);
    const shapes = allTaskRows().filter(other => other === row ||
      (other.included.checked && !other.pendingDelete && !other.completed))
      .map(other => ({...other.mapShape?.(), current: other === row}))
      .filter(shape => shape.points?.length);
    const poses = unitRows.flatMap(unitRow => {
      try {
        const unit = unitRow.getConfig(false);
        return unit?.status === 'READY' ? [[unit.position.x, unit.position.y]] : [];
      } catch { return []; }
    });
    const points = shapes.flatMap(shape => shape.points).concat(poses);
    if (!points.length) return;
    const xs = points.map(([x]) => x), ys = points.map(([, y]) => y);
    const extent = editorMap?.bounds || formation.meta?.map_scene_bounds || formation.meta?.scene_bounds ||
      [Math.min(...xs) - 12, Math.min(...ys) - 12, Math.max(...xs) + 12, Math.max(...ys) + 12];
    let camera=taskCameras.get(canvas);
    if(!camera){
      camera={bounds:extent.slice(),getBounds(){return this.bounds;},setBounds(bounds){this.bounds=bounds.slice();camera.repaint?.();}};
      taskCameras.set(canvas,camera);window.SceneNavigation?.bind(canvas,camera);
    }
    camera.repaint=()=>taskMap(canvas,row,slots);
    const bounds=camera.getBounds(),rect=canvas.getBoundingClientRect();
    if(!(rect.width>0&&rect.height>0))return;
    const viewport=window.SceneNavigation.project(canvas,bounds);
    const sx=width/rect.width,sy=height/rect.height,scale=viewport.scale*sx;
    const project=point=>{const q=viewport.point(point);return [q[0]*sx,q[1]*sy];};
    canvas.dataset.viewBounds=JSON.stringify(bounds);
    function draw(points, closed, color, fill) {
      context.beginPath();
      points.forEach((point, index) => {
        const [x, y] = project(point);
        if (points.length === 1) context.arc(x, y, 4, 0, Math.PI * 2);
        else if (!index) context.moveTo(x, y);
        else context.lineTo(x, y);
      });
      if (closed) context.closePath();
      if (fill) {
        context.fillStyle = fill;
        context.fill();
      }
      context.strokeStyle = color;
      context.stroke();
    }
    context.clearRect(0, 0, width, height);
    context.lineWidth = 1;
    if (!window.ThreatEditor?.drawMap(context, project)) {
      for (const obstacle of obstacles) draw(obstacle, true, '#b8c2be', '#e1e8e4');
    }
    // Radius samples share the map scale; their centre is illustrative, not an assigned platform.
    try {
      const anchor = shapes.find(shape => shape.current)?.points[0];
      const radii = row.sensorRadii?.();
      if (canvas.dataset.showSensorRange === 'true' && anchor && radii) {
        const [x, y] = project(anchor);
        for (const [group, radius] of Object.entries(radii)) {
          if (!(radius > 0 && Number.isFinite(radius))) continue;
          const color = {UGV: '#288875', TANK: '#b7791f', PLANE: '#7c3aed', QUAV: '#2563eb'}[group] || '#288875';
          context.beginPath();
          context.arc(x, y, radius * scale, 0, Math.PI * 2);
          context.fillStyle = color + '0d'; context.fill();
          context.strokeStyle = color + '99'; context.stroke();
        }
        const text = '半径示意 · ' + Object.entries(radii).map(([group, radius]) =>
          group + ' ' + displayNumber(radius) + ' m').join(' / ');
        context.font = '12px sans-serif';
        context.fillStyle = '#ffffffed';
        context.fillRect(6, height - 25, context.measureText(text).width + 12, 21);
        context.fillStyle = '#245b53'; context.fillText(text, 12, height - 10);
      }
    } catch { /* Incomplete radii are validated when previewing or saving. */ }
    try{for(const zone of window.ThreatEditor?.get()||[])draw(zone.area?.polygon||zone.area,true,'#b43b50','#b43b5024');}catch{}
    for (const pose of poses) draw([pose], false, '#527bb0', '#dbe9fd');
    for (const target of targetRows().filter(item => row.targetKeys?.has(item.libraryKey))) {
      try {
        const spec = target.getConfig();
        if (spec.start) draw([spec.start, spec.goal], false, '#a8442f', null);
        draw([spec.start || spec.point], false, '#a8442f', '#fff');
      } catch {
        // The editor validates partially entered coordinates on preview/save.
      }
    }
    for (const shape of [...shapes.filter(shape => !shape.current), ...shapes.filter(shape => shape.current)]) {
      context.lineWidth = shape.current ? 2.5 : 1.5;
      const closed = areas.has(shape.kind);
      const color = shape.current ? '#08785c' : '#ad773f';
      draw(shape.points, closed, color, closed ? color + '24' : null);
      context.fillStyle = color;
      context.font = '13px sans-serif';
      const [x, y] = project(shape.points[0]);
      context.fillText(shape.id, x + 5, y - 5);
    }
    context.lineWidth = 1;
    let displayedSlots=slots;
    if(!slots.length)try{displayedSlots=(row.reconStarts?.()||[]).map(point=>({point}));}catch{}
    displayedSlots.forEach((slot, index) => {
      if (!slot.point) return;
      draw([slot.point], false, '#08785c', '#ffffff');
      const [x, y] = project(slot.point);
      context.fillStyle = '#08785c';
      context.fillText(String(index + 1), x + 5, y + 12);
    });
    return event => {
      const box=canvas.getBoundingClientRect(),v=window.SceneNavigation.project(canvas,camera.getBounds());
      return [v.cx+(event.clientX-box.left-box.width/2)/v.scale,
              v.cy-(event.clientY-box.top-box.height/2)/v.scale];
    };
  }

  function taskTools(row, pins, applyPlacement, fresh, template) {
    const box = document.createElement('div');
    box.className = 'patrol-editor';
    const canvas = document.createElement('canvas');
    canvas.width = 600;
    canvas.height = 280;
    canvas.setAttribute('aria-label', '任务地图，绿色为当前任务，棕色为已有任务，灰色为障碍');
    const hint = document.createElement('p');
    hint.className = 'editor-hint';
    hint.textContent = (fresh ? '已载入' + template.label + '演示模板。' : '') +
      '滚轮缩放、拖动平移；绿色为当前任务，棕色为已有任务，灰色为障碍，蓝点为可纳入的平台。感知圈以任务首个点为中心示意半径，编辑数值后同步更新；运行时圆心跟随平台。';
    const actions = document.createElement('div');
    actions.className = 'patrol-actions';
    const layers = document.createElement('details');
    layers.className = 'map-options editor-map-layers';
    layers.append(Object.assign(document.createElement('summary'), {textContent:'图层设置'}));
    const sensorLabel = document.createElement('label');
    const sensorLayer = document.createElement('input');
    sensorLayer.type = 'checkbox';
    sensorLayer.dataset.editorSensorLayer = '';
    sensorLabel.append(sensorLayer, '感知范围（半径示意）');
    layers.append(sensorLabel);
    sensorLayer.onchange = () => {
      canvas.dataset.showSensorRange = String(sensorLayer.checked);
      repaint();
    };
    const recommend = button('推荐任务位置', 'button');
    const place = button('在地图上移动', 'button');
    const trial = button('试算平台', 'button');
    const repairStarts = button('修正侦察起点', 'button');
    repairStarts.hidden = row.typeNode.get() !== 'T-RCN';
    repairStarts.disabled = !supportsReconPlacement();
    if (repairStarts.disabled) repairStarts.title = '请打开更新后的工作台服务以使用侦察起点校正';
    const reset = button('还原席位默认分配', 'button');
    const cancel = button('取消等待', 'button');
    cancel.hidden = true;
    actions.append(recommend, place, trial, repairStarts, reset, cancel);
    const status = document.createElement('p');
    status.className = 'patrol-status';
    status.setAttribute('role', 'status');
    const slots = document.createElement('div');
    slots.className = 'patrol-slots';
    box.append(hint, layers, canvas, actions, status, slots);

    let requestId = 0;
    let pendingPreview = null;
    function stopPreview(message) {
      if (!pendingPreview) return;
      pendingPreview.message = message;
      pendingPreview.controller.abort();
    }
    cancel.onclick = () => stopPreview('已取消等待；后台试算可能仍在计算，可继续编辑。');
    let projectClick;
    let latestSlots = [];
    function renderSlots() {
      slots.replaceChildren();
      reset.hidden = !Object.keys(pins).length;
      const ready = new Map(unitRows.flatMap(unitRow => {
        try {
          const unit = unitRow.getConfig(false);
          return unit?.status === 'READY'
            ? [[unit.unit_id, {kind: unit.platform_class,
                label: window.WorkbenchPlatforms.label(unit) + ' · ' + (classNames[unit.platform_class] || unit.platform_class)}]]
            : [];
        } catch { return []; }
      }));
      for (const [index, slot] of latestSlots.entries()) {
        const options = Object.create(null);
        const assigned = ready.get(slot.unit_id);
        options[''] = !slot.pinned_unit && !slot.pinned_class && assigned
          ? '自动 · ' + assigned.label : '自动分配';
        const eligible = slot.eligible.filter(id => ready.has(id) &&
          !latestSlots.some(other => other !== slot && other.pinned_unit === id));
        const kinds = new Set(eligible.map(id => ready.get(id).kind));
        for (const kind of kinds) {
          const selected = slot.pinned_class === kind && assigned ? ' · ' + assigned.label : '';
          options['class:' + kind] = classNames[kind] + ' · 自动选台' + selected;
        }
        for (const id of eligible) options['unit:' + id] = ready.get(id).label;
        const value = slot.pinned_class ? 'class:' + slot.pinned_class :
          slot.pinned_unit ? 'unit:' + slot.pinned_unit : '';
        if (value && !(value in options)) {
          options[value] = (classNames[slot.pinned_class] || slot.pinned_unit) + '（当前不可用）';
        }
        const [role, name] = (slot.role || '').split(':');
        const roleName = {search:'侦察起点', patrol:'起巡位', boundary:'边界段', gate:'门哨',
          intercept:'机动拦截', reserve:'预备队', post:'阵位', support:'支援', relay:'中继',
          air:'空中观察', scout:'侦察席', assault:'突击席', assessor:'评估席'}[role] || '席位';
        const field = selectRow(roleName + ' ' + (name && name !== 'standby' && name !== 'watch' ? name : index + 1),
          value, options);
        field.input.onchange = () => {
          const selection = field.get();
          pins[slot.key] = selection.startsWith('class:')
            ? {platform_class: selection.slice(6)} : selection.slice(5) || null;
          row.markDirty();
          show('配置已修改，需要时点击试算平台。');
        };
        slots.append(field.el);
      }
    }
    function show(message, error = false) {
      status.textContent = message;
      status.toggleAttribute('data-error', Boolean(error));
    }
    function repaint() { projectClick = taskMap(canvas, row, latestSlots); }
    async function preview(choosePlace, center, repairReconStarts = false) {
      const id = ++requestId;
      stopPreview('已改为等待新的试算请求。');
      const pending = {controller: new AbortController(), message: ''};
      pendingPreview = pending;
      pendingPreviews.add(pending);
      recommend.disabled = trial.disabled = repairStarts.disabled = true;
      cancel.hidden = false;
      const timeout = setTimeout(() => {
        pending.message = '等待试算超过30秒，已结束本次等待，结果尚未确认。后台可能仍在计算，可继续编辑。';
        pending.controller.abort();
      }, 30000);
      show('正在试算，可继续编辑或取消等待；全图试算可能耗时较长。');
      try {
        const {selectedTasks, selectedUnits, selectedTargets, observationTargets, libraryTargets} = collectDraft();
        const selectedIds = new Set(allTaskRows().filter(item => item.included.checked || item.completed)
          .filter(item => !item.pendingDelete).map(item => item.taskId.value.trim()));
        const taskId = row.taskId.value.trim();
        const included = selectedTasks.filter(task => selectedIds.has(task.task_id));
        for (const task of config.message.tasks) {
          if (config.completed.includes(task.task_id) && !included.some(item => item.task_id === task.task_id)) {
            included.push(task);
          }
        }
        const occupied = (config.occupied || []).filter(item => item.task_id !== taskId &&
          selectedIds.has(item.task_id) && selectedUnits.some(unit => unit.unit_id === item.unit_id));
        const result = await api('/api/editor/task-preview', {
          method: 'POST', headers: {'Content-Type': 'application/json'}, signal: pending.controller.signal,
          body: JSON.stringify({task_id: taskId, now: isLiveSource() ? config.sim_s + 1 : 0,
            recommend: choosePlace, center, completed: config.completed, occupied, objective: config.objective,
            ...(supportsReconPlacement() ? {
              map_id: config.request?.map_id || window.BrowserIntegration.mapId(),
              repair_recon_starts: repairReconStarts} : {}),
            max_ticks: Number($('#editor-ticks').value) || config.max_ticks,
            message: {...config.message, tasks: included},
            formation: {...config.formation, constraints:currentConstraints(), formation: {...config.formation.formation, units: selectedUnits}},
            targets: selectedTargets.filter(target => selectedIds.has(target.task_id))})
        });
        if (id !== requestId || !row.isConnected) return;
        if ((choosePlace || center || result.geometry_params?.search_points || result.geometry_params?.search_starts) && result.target) applyPlacement(result);
        latestSlots = result.slots || [];
        repaint();
        renderSlots();
        const starts = latestSlots.filter(slot => slot.start_s != null).map(slot => slot.start_s);
        const summary = starts.length ? '已试算 ' + starts.length + ' / ' + latestSlots.length +
          ' 个席位，首个席位预计 ' + Math.round(Math.min(...starts)) + ' 秒到位。' : '';
        const overlap = result.overlap.length ? '与 ' + result.overlap.join('、') + ' 的时段和区域有重叠。' : '';
        const timing = result.timing;
        const estimate = timing ? '末个席位预计 ' + Math.ceil(timing.ready_s) +
          ' 秒到位，作业预计 ' + Math.ceil(timing.finish_s) + ' 秒结束，' +
          '返航按直线粗估至 ' + Math.ceil(timing.home_s) + ' 秒；绕障或等待会增加用时。' : '';
        const corrected = result.start_adjustments?.length
          ? '已修正 ' + result.start_adjustments.length + ' 个侦察起点，任务区域和平台配额保留。' : '';
        show([result.error, corrected, result.validation_note, summary, estimate, overlap, ...(timing?.warnings || [])]
          .filter(Boolean).join(' '), result.error);
      } catch (err) {
        if (id === requestId) show(pending.controller.signal.aborted ? pending.message : err.message, true);
      } finally {
        clearTimeout(timeout);
        pendingPreviews.delete(pending);
        if (pendingPreview === pending) {
          pendingPreview = null;
          recommend.disabled = trial.disabled = false;
          repairStarts.disabled = !supportsReconPlacement();
          cancel.hidden = true;
        }
      }
    }
    recommend.onclick = () => preview(true);
    trial.onclick = () => preview(false);
    repairStarts.onclick = () => preview(false, undefined, true);
    reset.onclick = () => {
      for (const key of Object.keys(pins)) delete pins[key];
      row.markDirty();
      preview(false);
    };
    place.onclick = () => {
      const placing = canvas.toggleAttribute('data-placing');
      place.setAttribute('aria-pressed', String(placing));
      if (placing) show('点击地图设置任务点，或移动任务区域的中心。');
    };
    canvas.onclick = event => {
      if (!projectClick || !canvas.hasAttribute('data-placing')) return;
      canvas.removeAttribute('data-placing');
      place.setAttribute('aria-pressed', 'false');
      preview(false, projectClick(event));
    };
    return {box, repaint, preview, renderSlots, invalidate() {
      requestId++;
      stopPreview('配置已修改，本次试算结果已作废。');
      latestSlots = [];
      show('配置已修改，可重新试算。');
    }};
  }

  function taskCard(task, completed = false, fresh = false) {
    const types = Object.fromEntries(Object.entries(config.task_types)
      .map(([key, template]) => [key, template.label]));
    const template = config.task_types[task.task_type] || {};
    const patrol = task.task_type === 'T-PTL';
    const pins = clone(task.params._slot_units || {});
    const isLive = isLiveSource();
    const included = isLive ? !(config.excluded || []).includes(task.task_id) : !completed;
    const {row, enabled, fields, details} = card(tasks, '', included);
    row.ref = 'task-' + (++rowSeq);
    row.completed = completed;
    row.included = enabled;
    if (isLive) enabled.parentElement.title = '取消勾选会停止本轮安排，任务配置仍保留';
    if (!types[task.task_type]) {
      const display = document.createElement('pre');
      display.textContent = JSON.stringify(task, null, 2);
      fields.append(display);
      enabled.disabled = true;
      row.getConfig = () => null;
      return details;
    }
    const id = textRow('任务编号', task.task_id);
    row.taskId = id.input;
    row.originalTaskId = fresh ? null : task.task_id;
    const type = selectRow('类型', task.task_type, types);
    row.typeNode = type;
    const taskObjective=selectRow('优化目标',taskObjectiveValue(task.params.objective??config.objective),taskObjectiveOptions);
    taskObjective.input.dataset.taskObjective='1';
    row.objectiveNode=taskObjective.input;
    const priority = numberRow('优先级（1–5）', task.priority);
    const hasHoldDuration = ['T-SEC', 'T-HLD'].includes(task.task_type);
    const durationKey = hasHoldDuration && (task.params.hold_duration_s !== undefined ||
      task.params.duration_s === undefined) ? 'hold_duration_s' : 'duration_s';
    const duration = numberRow('作业时长（秒）', task.params[durationKey] ?? 120);
    const start = numberRow('时间窗开始（秒）', task.window.start_s);
    const end = numberRow('时间窗结束（秒）', task.window.end_s);
    row.associationWindow = () => ({start: start.get(), end: end.get()});
    const min = numberRow('最少平台', task.min_units);
    const max = numberRow('最多平台（可留空）', task.max_units);
    const mixControls=new Map();
    if(task.params.platform_mix?.mode==='quota'){
      const group=document.createElement('fieldset');group.className='editor-fields';
      const title=document.createElement('legend');title.textContent='本任务平台数量';group.append(title);
      const mix=task.params.platform_mix;
      for(const cls of Object.keys(classNames)){
        const value=mix.counts?.[cls] ?? (mix.classes?.includes(cls)?mix.min_each||0:0);
        const control=numberRow(classNames[cls],value);control.input.min=0;control.input.step=1;
        control.input.disabled=!config.editable||completed;mixControls.set(cls,control);group.append(control.el);
        const syncCount=()=>{
          const sum=[...mixControls.values()].reduce((n,c)=>n+Number(c.input.value||0),0);
          if(min.input.value===String(sum)&&max.input.value===String(sum))return;
          min.input.value=max.input.value=String(sum);
          min.input.dispatchEvent(new Event('change',{bubbles:true}));
        };
        control.input.addEventListener('input',syncCount);
        control.input.addEventListener('change',syncCount);
      }
      fields.append(group);
    }
    const initialDeps = task.depends_on ?? task.prerequisites ?? [];
    const deps = taskDependencies(row, initialDeps, !config.editable || (isLive && completed));
    const advanced = document.createElement('details');
    advanced.className = 'patrol-advanced';
    const advancedSummary = document.createElement('summary');
    advancedSummary.textContent = '高级设置';
    const advancedFields = document.createElement('div');
    advancedFields.className = 'editor-fields';
    advanced.append(advancedSummary, advancedFields);
    fields.append(id.el, type.el, taskObjective.el);
    const basic = [priority.el, duration.el, start.el, end.el, min.el, max.el, deps.el];
    advancedFields.append(...basic);
    advanced.addEventListener('toggle', () => {
      if (advanced.open) deps.refresh();
    });

    const initialKind = Object.keys(geometryNames).find(key => Object.hasOwn(task.target, key)) || 'point';
    const geometryType = selectRow('目标形状', initialKind, patrol
      ? {...{patrol_area: '沿区域巡逻', route: '按航线巡逻'}, [initialKind]: initialKind === 'route'
        ? '按航线巡逻' : initialKind === 'patrol_area' ? '沿区域巡逻' : geometryNames[initialKind]}
      : geometryNames);
    const geometryBox = document.createElement('div');
    geometryBox.className = 'param-frame wide';
    const geometryHead = document.createElement('div');
    geometryHead.className = 'param-field-head';
    geometryHead.append(Object.assign(document.createElement('span'), {textContent: '目标坐标'}));
    const geometryNote = document.createElement('small');
    geometryNote.className = 'editor-hint';
    geometryBox.append(geometryHead, geometryNote);
    let geometryControl;
    function buildGeometry(kind, value) {
      const place = document.createElement('div');
      const control = ['point', 'key_point'].includes(kind)
        ? pointControl(value ?? [0, 0], '坐标') : pointListControl(value?.polygon ?? value ?? []);
      place.append(control.el);
      geometryControl = control;
      return place;
    }
    function syncGeometryNote() {
      const area = ['area', 'defense_area', 'sector', 'patrol_area'].includes(geometryType.get());
      geometryNote.textContent = area
        ? '区域顶点按边界顺序填写，修改单个顶点会改变区域形状。'
        : geometryType.get() === 'route' ? '按航点顺序填写。' : '';
      geometryNote.hidden = !geometryNote.textContent;
    }
    let geometryPlace = buildGeometry(geometryType.get(), task.target[geometryType.get()]);
    geometryBox.append(geometryPlace);
    function setGeometry(kind, points) {
      geometryType.input.value = kind;
      geometryPlace.remove();
      geometryPlace = buildGeometry(kind, points);
      geometryBox.append(geometryPlace);
      syncGeometryNote();
      dirty = true;
    }
    geometryType.input.addEventListener('change', () => {
      const kind = geometryType.get();
      let previous;
      if (patrol) {
        try { previous = geometryControl.get(); } catch { /* invalid coordinates can be replaced */ }
      }
      setGeometry(kind, patrol && Array.isArray(previous?.[0]) ? previous : undefined);
      if (patrol && kind === 'route') {
        for (const key of ['checkpoints', 'follow_boundary']) {
          rendered.get(key)?.el.remove();
          rendered.delete(key);
        }
        renderOptional();
      }
    });
    syncGeometryNote();
    const isAssault = () => type.get() === 'T-ASL';
    if (isAssault()) {
      geometryType.el.hidden = true;
      geometryBox.hidden = true;
      fields.append(Object.assign(document.createElement('p'), {
        className: 'editor-target-note wide',
        textContent: '突击目标点在“红方目标配置”中设定；任务仍按该点规划与执行。'
      }));
    } else {
      fields.append(geometryType.el);
      advancedFields.append(geometryBox);
    }
    fields.append(advanced);

    const excluded = new Set(['sensor_radius_m', 'tracking_target', 'observation_target', 'observation_target_ids', 'target_library_ids', 'relay_target',
      'intruders', 'duration_s', 'hold_duration_s','objective_weights','objective','attack_policy',
      'random_external_events']);
    const inheritedPins = ['start_units', 'air_unit', 'scout_unit', 'assessor_unit'];
    const isExcluded = key => excluded.has(key) || key.startsWith('_') || inheritedPins.includes(key) ||
      (patrol && geometryType.get() === 'route' && ['follow_boundary', 'checkpoints'].includes(key)) ||
      (type.get() === 'T-ASL' && (key === 'target_id' || key === 'object_label'));
    const catalog = template.params || [];
    const catalogByKey = new Map(catalog.map(spec => [spec.key, spec]));
    const rendered = new Map();
    const optional = document.createElement('details');
    optional.className = 'param-optional';
    const optionalSummary = document.createElement('summary');
    const optionalActions = document.createElement('div');
    optionalActions.className = 'param-actions';
    optional.append(optionalSummary, optionalActions);
    const paramParent = advancedFields;
    paramParent.append(optional);
    function renderOptional() {
      const missing = catalog.filter(spec => !isExcluded(spec.key) && !rendered.has(spec.key));
      optional.hidden = !missing.length;
      optionalSummary.textContent = '添加该类型的可选参数（' + missing.length + '）';
      optionalActions.replaceChildren(...missing.map(spec => {
        const chipNode = chip('＋ ' + spec.label);
        chipNode.title = spec.key + (spec.hint ? ' · ' + spec.hint : '');
        chipNode.onclick = () => {
          const seed = template.demo?.params[spec.key] ?? spec.template;
          addParam(spec.key, clone(seed), spec);
          dirty = true;
          tools?.invalidate();
        };
        return chipNode;
      }));
    }
    function addParam(key, value, spec) {
      if (rendered.has(key)) return;
      const remove = () => {
        node.el.remove();
        rendered.delete(key);
        renderOptional();
        dirty = true;
        tools?.invalidate();
      };
      const isRadius = key === 'sensor_radius_by_class_m';
      const primary = isRadius || ['coverage_target', 'hold_criteria', 'control_level', 'target_start_mode', 'identification_wait_s'].includes(key) ||
        (key === 'effect' && isAssault());
      const node = isRadius ? sensorRadius(value, task.params.sensor_radius_mode || 'override')
        : paramRow(key, value, spec || {}, remove);
      if (key === 'identification_wait_s') {
        const input = node.el.querySelector('input');
        input.min = 0;
        input.setAttribute('list','identification-waits');
      }
      node.spec = spec;
      rendered.set(key, node);
      if (primary) fields.insertBefore(node.el, advanced);
      else paramParent.insertBefore(node.el, optional);
      renderOptional();
    }
    row.sensorRadii = () => {
      return rendered.get('sensor_radius_by_class_m')?.effective();
    };
    const legacyRadius = task.params.sensor_radius_m ??
      template.demo?.params.sensor_radius_m ?? (task.task_type === 'T-RCN' ? {ground: 9, air: 13} : 35);
    const classRadii = Object.fromEntries(Object.keys(classNames).map(kind => [kind,
      task.params.sensor_radius_by_class_m?.[kind] ?? (task.params.sensor_radius_mode === 'override' ? '' : typeof legacyRadius === 'number'
        ? legacyRadius : legacyRadius[['PLANE', 'QUAV'].includes(kind) ? 'air' : 'ground'] ?? 35)]));
    const attackEditor = catalogByKey.has('attack_policy')
      ? taskAttackEditor(row, task, template, mixControls, fields) : null;
    if (attackEditor) fields.insertBefore(attackEditor.el, advanced);
    const externalEditor = catalogByKey.has('random_external_events')
      ? taskExternalEventsEditor(row, task, template) : undefined;
    if (externalEditor) fields.insertBefore(externalEditor.el, advanced);
    if (task.task_type === 'T-SEC') addParam('identification_wait_s',
      task.params.identification_wait_s ?? 0, catalogByKey.get('identification_wait_s'));
    addParam('sensor_radius_by_class_m', classRadii, catalogByKey.get('sensor_radius_by_class_m'));
    for (const [key, value] of Object.entries(task.params || {})) {
      if (isExcluded(key) || key === 'sensor_radius_mode') continue;
      addParam(key, value, catalogByKey.get(key));
    }
    renderOptional();
    const originalStarts = task.params?.search_points;
    let automaticSearchPoints = false;
    let manualSearchPoints = task.params._manual_search_points === true ||
      (Array.isArray(task.params._auto_search_points) &&
       JSON.stringify(task.params._auto_search_points) !== JSON.stringify(originalStarts));
    let searchPointAdjustments = task.params?._recon_start_adjustments;
    if (task.task_type === 'T-RCN' && geometryType.get() === 'area' && Array.isArray(originalStarts)) {
      const generated = reconGridPoints(geometryControl.get(), originalStarts.length);
      automaticSearchPoints = !manualSearchPoints && (fresh ||
        JSON.stringify(task.params._auto_search_points) === JSON.stringify(originalStarts) ||
        (generated.length === originalStarts.length &&
        generated.every((point, index) => distance(point, originalStarts[index]) < 1e-4)));
    }
    function syncSearchPoints(force = false) {
      if (task.task_type !== 'T-RCN' || !rendered.has('search_points') || geometryType.get() !== 'area') return;
      const count = min.get();
      if (!Number.isInteger(count) || count < 1 || count > 50) return;
      if (!automaticSearchPoints) {
        // Saved generated runs can predate the auto marker. Resize their
        // untouched stations when the crew changes; explicit manual edits win.
        if (manualSearchPoints || rendered.get('search_points').get().length === count) return;
        automaticSearchPoints = true;
      }
      if (!force && rendered.get('search_points').get().length === count) return;
      const points = reconGridPoints(geometryControl.get(), count);
      const node = rendered.get('search_points');
      node.el.remove();
      rendered.delete('search_points');
      addParam('search_points', points, catalogByKey.get('search_points'));
    }
    if (!isLive && automaticSearchPoints && originalStarts.length !== min.get()) syncSearchPoints();
    row.paramsNode = {has: key => rendered.has(key) || key in (task.params || {})};
    row.reconStarts = () => task.task_type === 'T-RCN' ? rendered.get('search_points')?.get() : [];
    row.aimPoint = () => {
      const kind = geometryType.get();
      const value = geometryControl.get();
      if (['point', 'key_point'].includes(kind)) return value;
      if (kind === 'target_list' || (kind === 'route' && !patrol)) return value[0] || [0, 0];
      if (!value.length) return [0, 0];
      return [value.reduce((sum, point) => sum + point[0], 0) / value.length,
        value.reduce((sum, point) => sum + point[1], 0) / value.length];
    };
    row.geometryKind = () => geometryType.get();
    row.associationShape = () => {
      const kind = geometryType.get();
      const value = geometryControl.get();
      return {kind, points: ['point', 'key_point'].includes(kind) ? [value] : value};
    };
    row.associationRadius = () => {
      return Math.max(...Object.values(row.sensorRadii() || {}), 0);
    };
    row.mapShape = () => {
      try {
        if (['assault', 'hold'].includes(row.targetSlot)) {
          const linked = targetRows().find(target => row.targetKeys.has(target.libraryKey));
          if (linked) return {id: id.get(), kind: 'point', points: [linked.getConfig().point]};
        }
        const kind = geometryType.get();
        if (isAssault()) {
          const targetRow = [...targets.children].find(item => item.targetRef === row.ref && item.slot === 'assault');
          const point = targetRow?.getConfig()?.point;
          if (point) return {id: id.get(), kind: 'point', points: [point]};
        }
        const value = geometryControl.get();
        return {id: id.get(), kind, points: ['point', 'key_point'].includes(kind) ? [value] : value};
      } catch { return null; }
    };

    function updateTitle() {
      const mode = attackEditor?.el?.querySelector('[data-policy="mode"]');
      details.querySelector('summary').textContent = id.get().trim() + ' · ' +
        (types[type.get()] || type.get()) + (completed ? ' · 已完成' : '') +
        (mode ? ' · ' + (mode.value==='off' ? '任务攻击关闭' : mode.selectedOptions[0].text) : '');
    }
    attackEditor?.el?.querySelector('[data-policy="mode"]').addEventListener('change',updateTitle);
    id.input.addEventListener('input', () => {
      updateTitle();
      refreshObservationLinks();
    });
    updateTitle();
    type.input.addEventListener('change', () => {
      const nextCard = createTaskDraft(id.get(), type.get(), deps.get(),taskObjective.get());
      const nextRow = nextCard.parentElement;
      nextRow.originalTaskId = row.originalTaskId;
      nextRow.included.checked = enabled.checked;
      row.replaceWith(nextRow);
      syncTargets();
      nextCard.open = true;
    });
    if (isLive && config.message.tasks.some(t => t.task_id === task.task_id)) id.input.readOnly = true;
    if (!config.editable || (isLive && completed)) {
      for (const input of fields.querySelectorAll('input, select, textarea')) input.disabled = true;
      enabled.disabled = true;
    }
    if (config.editable && !(isLive && completed)) {
      const actions = document.createElement('div');
      actions.className = 'editor-task-actions';
      const remove = button('删除任务');
      remove.onclick = () => {
        row.pendingDelete = !row.pendingDelete;
        row.classList.toggle('editor-task-deleted', row.pendingDelete);
        fields.hidden = row.pendingDelete;
        enabled.disabled = row.pendingDelete;
        remove.textContent = row.pendingDelete ? '撤销删除' : '删除任务';
        if (row.pendingDelete) {
          details.open = false;
          details.querySelector('summary').textContent = id.get().trim() + ' · 待删除';
        } else {
          updateTitle();
        }
        syncTargets();
      };
      actions.append(remove);
      row.append(actions);
    }
    let dirty = false;
    row.markDirty = () => { dirty = true; };
    let tools;
    if (config.editable && !completed) {
      tools = taskTools(row, pins, result => {
        const [kind, points] = Object.entries(result.target).find(([key]) => key in geometryNames);
        if (!(['hold', 'assault'].includes(row.targetSlot) && row.targetKeys.size)) setGeometry(kind, points);
        for (const [key, value] of Object.entries(result.geometry_params)) {
          const node = rendered.get(key);
          if (!node) continue;
          node.el.remove();
          rendered.delete(key);
          addParam(key, value, catalogByKey.get(key));
        }
        if (result.geometry_params._auto_search_points) {
          automaticSearchPoints = true;
          manualSearchPoints = false;
          searchPointAdjustments = result.geometry_params._recon_start_adjustments;
          dirty = true;
        }
        if (result.geometry_params._auto_search_starts) {
          task.params._auto_search_starts = clone(result.geometry_params._auto_search_starts);
          task.params._recon_start_adjustments = clone(result.geometry_params._recon_start_adjustments || []);
          dirty = true;
        }
        for (const moved of result.targets) {
          const targetRow = [...targets.children].find(item => item.targetRef === row.ref &&
            item.slot === moved.slot && item.targetId?.value.trim() === moved.target_id);
          targetRow?.applyMapPoints(moved);
        }
        refreshObservationLinks();
      }, fresh, template);
      fields.insertBefore(tools.box, advanced);
      row.refreshPlatformPreview = () => {
        tools.invalidate();
        if (details.open) {
          tools.repaint();
          tools.renderSlots();
        }
      };
      row.repaintMap = () => { if (details.open) tools.repaint(); };
      details.addEventListener('toggle', () => {
        if (!details.open) return;
        tools.repaint();
        tools.renderSlots();
      });
      tools.invalidate();
    }
    for (const event of ['input', 'change']) fields.addEventListener(event, e => {
      if (rendered.get('search_points')?.el.contains(e.target)) {
        automaticSearchPoints = false;
        manualSearchPoints = true;
      }
      if (event === 'change' && (e.target === min.input || geometryControl.el?.contains(e.target))) {
        try { syncSearchPoints(e.target !== min.input); } catch (err) { showError(err.message); }
      }
      dirty = true;
      tools?.invalidate();
      if (e.target === min.input) tools?.renderSlots();
      tools?.repaint();
      if (event === 'change' && !e.target.closest('.editor-observation-links')) refreshObservationLinks();
    });
    row.getConfig = () => {
      if (row.pendingDelete || (!isLive && !enabled.checked)) return null;
      if (isLive && !dirty) return task;
      try {
        syncSearchPoints();
        const redKeys = ['tracking_target', 'observation_target', 'relay_target', 'intruders'];
        const params = Object.fromEntries(Object.entries(task.params)
          .filter(([key]) => redKeys.includes(key) ||
            ['sensor_radius_m', 'enforce_platform_profiles', 'enforce_flight_envelope','wait_for_all_arrivals','air_search_orbit_radius_m','air_search_speed_mps'].includes(key) ||
            (key.startsWith('_') && key !== '_slot_units')));
        for (const [key, node] of rendered) params[key] = node.get();
        const policy = attackEditor && attackEditor.get();
        if (policy) params.attack_policy = policy;
        const external = externalEditor?.get();
        if (external) params.random_external_events = external;
        if (!params.identification_wait_s && !('identification_wait_s' in task.params)) delete params.identification_wait_s;
        params.sensor_radius_mode = rendered.get('sensor_radius_by_class_m').mode();
        if (params.sensor_radius_mode === 'inherit') {
          delete params.sensor_radius_by_class_m;
          delete params.sensor_radius_m;
        }

        if (type.get() === 'T-RCN' && Array.isArray(params.search_points)) {
          if (automaticSearchPoints) {
            params._auto_search_points = clone(params.search_points);
            delete params._manual_search_points;
            if (searchPointAdjustments) params._recon_start_adjustments = clone(searchPointAdjustments);
          } else {
            delete params._auto_search_points;
            if (manualSearchPoints) params._manual_search_points = true;
            else delete params._manual_search_points;
            delete params._recon_start_adjustments;
          }
        }
        params.objective=taskObjective.get();
        if(mixControls.size){
          const values=[...mixControls].map(([k,c])=>[k,c.get()]);
          if(values.some(([,n])=>!Number.isInteger(n)||n<0))throw Error('各类平台数量须为非负整数');
          const counts=Object.fromEntries(values.filter(([,n])=>n>0));
          params.platform_mix={mode:'quota',classes:Object.keys(counts),counts};
          if(JSON.stringify(params.platform_mix)!==JSON.stringify(task.params.platform_mix)){
            const air=(counts.PLANE||0)+(counts.QUAV||0),ground=(counts.UGV||0)+(counts.TANK||0);
            if(type.get()==='T-HLD'&&params.roles){
              const post=Math.min(Number(params.roles.post||1),ground);
              params.roles={...params.roles,post,air,reserve:Math.max(0,ground-post-(params.roles.support||0)-(params.roles.relay||0))};
            }
            if(type.get()==='T-SEC'&&params.roles){
              const intercept=Math.min(Number(params.roles.intercept||1),ground);
              const gate=Math.min(Number(params.roles.gate||0),ground-intercept);
              params.roles={...params.roles,intercept,gate,air,reserve:0,boundary:Math.max(0,ground-intercept-gate)};
            }
          }
        }
        params[durationKey] = duration.get();
        if (hasHoldDuration && 'duration_s' in task.params && 'hold_duration_s' in task.params) {
          params.duration_s = params.hold_duration_s;
        }
        for (const key of inheritedPins) {
          if (Object.hasOwn(task.params, key)) params[key] = clone(task.params[key]);
        }
        if (fresh || dirty || task.params._workbench_task) params._workbench_task = true;
        if (task.params._workbench_patrol) params._workbench_patrol = true;
        if (Object.keys(pins).length) params._slot_units = {...pins};
        const count = min.get();
        if (!Number.isInteger(count) || count < 1 || count > 50) throw Error('最少平台须为 1–50 的整数');
        const kind = geometryType.get();
        const geometry = geometryControl.get();
        const sourceGeometry = task.target[kind];
        const target = {[kind]: sourceGeometry?.polygon ? {...sourceGeometry, polygon: geometry} : geometry};
        const {prerequisites, ...original} = task;
        return {...original, task_id: id.get().trim(), task_type: type.get(),
          priority: priority.get(), min_units: count,
          max_units: max.input.value === '' ? null : max.get(),
          window: {start_s: start.get(), end_s: end.get()},
          target, params,
          depends_on: deps.get()};
      } catch (err) {
        details.open = true;
        throw Error(updateErrorPrefix() + err.message);
      }
    };
    function updateErrorPrefix() {
      return id.input.value.trim() + ' · ';
    }
    return details;
  }

  const sensorNames = {eo: '光电（EO）', ir: '红外（IR）', sar: '合成孔径雷达（SAR）', lidar: '点云'};
  let classProfiles = {};
  const classDescriptions = {
    UGV: '地面机动，转弯半径较小',
    TANK: '地面平台，载荷最高',
    PLANE: '固定翼，需持续前飞并满足转弯和高度限制',
    QUAV: '四旋翼，可悬停与原地换向，使用41至50号平台',
  };

  function loadPlatformGroups(platforms) {
    window.WorkbenchPlatforms.register(platforms,config.formation.formation.team_id||1);
    classProfiles=config.platform_profiles || state.catalog?.platform_profiles || classProfiles;
    if (!classProfiles.UGV) throw Error('缺少统一平台参数，请重新启动工作台服务');
    const groups = [];
    unitRows = [];
    platformGroups.clear();
    for (const [cls, name] of Object.entries(classNames)) {
      const details = document.createElement('details');
      details.className = 'editor-platform-group';
      details.dataset.platformClass = cls;
      const summary = document.createElement('summary');
      const title = document.createElement('strong');
      title.textContent = name;
      const count = document.createElement('span');
      count.className = 'editor-platform-count';
      const {motion, payload_kg, sensor} = classProfiles[cls];
      const profile = document.createElement('span');
      profile.className = 'editor-platform-profile';
      profile.textContent = classDescriptions[cls] + '。具体速度、载荷模型值、传感器和续航以各平台配置为准。';
      summary.append(title, count, profile);

      const body = document.createElement('div');
      body.className = 'editor-platform-body';
      const controls = document.createElement('div');
      controls.className = 'editor-platform-controls';
      const enable = button('全部可用', 'button');
      const disable = button('全部停用', 'button');
      enable.onclick = () => setPlatformGroupStatus(cls, 'READY');
      disable.onclick = () => setPlatformGroupStatus(cls, 'OFFLINE');
      controls.append(enable, disable);
      controls.hidden = !config.editable;
      const rows = document.createElement('div');
      const empty = document.createElement('p');
      empty.className = 'editor-hint';
      empty.textContent = '此类别暂无平台。';
      body.append(controls, empty, rows);
      const reference=document.createElement('details');
      const heading=document.createElement('summary');
      const names={UGV:'无人履带战车',TANK:'重型主战坦克',PLANE:'中小型固定翼无人机',QUAV:'小型四旋翼无人机'};
      heading.textContent=names[cls]+'：基准参数与运动配置';
      const table=document.createElement('table');table.className='editor-physical-parameters';
      const head=document.createElement('tr');
      for(const name of ['参数','数值','单位']){const cell=document.createElement('th');cell.textContent=name;head.append(cell);}
      table.append(head);
      const entries=classProfiles[cls].parameters||[];
      const linked=new Map();
      config.formation.meta||={};config.formation.meta.platform_parameter_overrides||={};
      const overrides=config.formation.meta.platform_parameter_overrides;
      let parameterGroup='';
      for(const entry of entries){
        if(entry.group&&entry.group!==parameterGroup){const row=document.createElement('tr'),cell=document.createElement('th');cell.colSpan=3;cell.textContent=entry.group;row.append(cell);table.append(row);parameterGroup=entry.group;}
        const tr=document.createElement('tr'),label=document.createElement('td'),value=document.createElement('td'),unit=document.createElement('td');
        label.textContent=entry.name;unit.textContent=entry.unit||'—';
        const boolean=typeof entry.value==='boolean'||entry.value_type==='boolean';
        const numeric=typeof entry.value==='number'||entry.value_type==='number'||(entry.value==null&&entry.unit&&entry.unit!=='—');
        const input=document.createElement(boolean?'select':'input');
        if(boolean){if(entry.value==null)input.add(new Option('待配置',''));input.add(new Option('是','true'));input.add(new Option('否','false'));input.value=entry.value==null?'':String(entry.value);}
        else{input.type=numeric?'number':'text';if(numeric){input.step=entry.edit_key.endsWith('_count')?'1':'any';if(!entry.edit_key.endsWith('upper_min_pitch_deg'))input.min='0';}input.value=entry.value==null?'':typeof entry.value==='number'?displayNumber(entry.value):String(entry.value);input.placeholder=entry.status==='not_applicable'?'不适用':'待配置';}
        input.setAttribute('aria-label',names[cls]+' '+entry.name);input.dataset.profileKey=entry.edit_key;
        input.disabled=!config.editable||entry.status==='not_applicable'||entry.edit_key==='envelope.footprint_radius_m';
        if(!linked.has(entry.edit_key))linked.set(entry.edit_key,[]);linked.get(entry.edit_key).push(input);
        const remember=()=>{
          const edited=boolean?(input.value===''?null:input.value==='true'):input.value.trim()===''?null:numeric?Number(input.value):input.value;
          overrides[cls]||={};overrides[cls][entry.edit_key]=edited;
          for(const other of linked.get(entry.edit_key)||[])if(other!==input)other.value=input.value;
          // Edits stay in the draft; route checks run only on preview/save/run.
          const read=key=>Number((linked.get('envelope.'+key)||[])[0]?.value);
          const radius=Math.hypot(read('length_m'),read('width_m'))/2+read('horizontal_margin_m');
          for(const out of linked.get('envelope.footprint_radius_m')||[])if(Number.isFinite(radius))out.value=displayNumber(radius);
        };
        input.addEventListener('input',remember);input.addEventListener('change',remember);
        value.append(input);tr.append(label,value,unit);table.append(tr);
      }
      const explanation=document.createElement('p');explanation.className='editor-hint';
      explanation.textContent='保存或开始运行时统一应用。碰撞使用长宽高；续航按里程累计，多旋翼悬停扣减等效里程。';
      reference.append(heading,table,explanation);body.prepend(reference);
      details.append(summary, body);
      groups.push(details);
      platformGroups.set(cls, {details, rows, count, empty, enable, disable});
    }
    // Populate detached groups, preserving the original submission order.
    for (const unit of platforms) unitCard(unit, false, true);
    for (const {rows} of platformGroups.values()) {
      const sorted = [...rows.children].sort((a,b) =>
        Number(a.robotNode.value || Infinity) - Number(b.robotNode.value || Infinity));
      rows.replaceChildren(...sorted);
    }
    units.replaceChildren(...groups);
    for (const cls of platformGroups.keys()) updatePlatformGroup(cls);
  }

  function updatePlatformGroup(cls) {
    const {details, rows, count, empty, enable, disable} = platformGroups.get(cls);
    const active = [...rows.children].filter(row => !row.pendingDelete);
    const editable = active.filter(row => !row.statusNode.disabled);
    const ready = active.filter(row => row.statusNode.value === 'READY').length;
    count.textContent = ready + ' / ' + active.length + ' 台可用';
    empty.hidden = Boolean(rows.children.length);
    enable.disabled = !editable.some(row => row.statusNode.value !== 'READY');
    disable.disabled = !editable.some(row => row.statusNode.value !== 'OFFLINE');
  }

  function setPlatformGroupStatus(cls, status) {
    for (const row of platformGroups.get(cls).rows.children) {
      if (!row.pendingDelete && !row.statusNode.disabled && row.statusNode.value !== status) {
        row.statusNode.value = status;
        row.updateStatus();
      }
    }
    updatePlatformGroup(cls);
    refreshPlatformPreviews();
  }

  function refreshPlatformPreviews() {
    for (const row of allTaskRows()) row.refreshPlatformPreview?.();
  }
  window.addEventListener('workbench-editor-map', () => {
    for (const row of allTaskRows()) row.repaintMap?.();
  });

  function placeUnitInGroup(row, cls) {
    const group = platformGroups.get(cls);
    const number = row => row.robotNode.value === '' ? Infinity : Number(row.robotNode.value);
    const next = [...group.rows.children].find(other => other !== row && number(other) > number(row));
    if (row.parentElement !== group.rows || row.nextElementSibling !== (next ?? null)) {
      group.rows.insertBefore(row, next ?? null);
    }
    return group;
  }

  function unitCard(unit, fresh = false, batch = false) {
    const isLive = isLiveSource();
    const cls = unit.platform_class;
    const {row, enabled, fields, details} = card(platformGroups.get(cls).rows, '', true);
    const availability = document.createElement('label');
    availability.className = 'editor-platform-availability';
    const ready = document.createElement('input');
    ready.type = 'checkbox';
    availability.append(ready, '可用');
    row.prepend(availability);
    const profile = classProfiles[unit.platform_class] || classProfiles.UGV;
    const sensorValue = typeof unit.sensor === 'object' && unit.sensor
      ? unit.sensor
      : typeof unit.sensor === 'string' && unit.sensor
        ? {...profile.sensor, type: unit.sensor}
        : profile.sensor;
    const motionValue = unit.motion || profile.motion;
    const id = textRow('平台关联标识', unit.unit_id);
    id.el.hidden = true;
    const robot = numberRow('机器人编号', unit.robot_id);
    const displayId = textRow('平台编号', window.WorkbenchPlatforms.label(unit));
    displayId.input.readOnly = true;
    const ue5Id = numberRow('UE5 CarID', unit._ue5_car_id ?? null);
    Object.assign(ue5Id.input, {min:'1', max:'2147483647', step:'1',
      placeholder:'沿用 UE5 发布映射', title:'仅用于 UE5。此处填写的编号优先，清空后恢复发布映射。'});
    fields.append(displayId.el, ue5Id.el);
    const platform = selectRow('平台类别', unit.platform_class, classNames);
    const type = textRow('平台类型字段（platform_type）', unit.platform_type ?? '');
    const status = selectRow('可用状态', unit.status || 'READY', statuses);
    const x = numberRow('位置 X（米）', unit.position?.x ?? unit.position?.[0] ?? 0);
    const y = numberRow('位置 Y（米）', unit.position?.y ?? unit.position?.[1] ?? 0);
    const z = numberRow('高度（米）', unit.altitude_m ?? 0);
    const yaw = numberRow('朝向（度）', Number(((unit.heading_rad??0)*180/Math.PI).toFixed(6)));
    yaw.input.title='沿 X 正向为 0°，逆时针为正';
    const originalYaw=yaw.input.value;
    const speed = numberRow('速度（米/秒）', unit.speed_mps ?? profile.motion.max_speed_mps);
    const endurance = numberRow('续航（秒）', unit.endurance_s ?? profile.endurance_s);
    const payloadKg = numberRow('载荷（模型值）', unit.payload ?? {UGV:6,TANK:8,PLANE:2,QUAV:0}[unit.platform_class]);
    const sensorType = selectRow('传感器类别', sensorValue.type || 'eo', sensorNames);
    const sensorRange = numberRow('平台感知能力上限（米）', sensorValue.range_m ?? profile.sensor.range_m);
    sensorRange.input.min = '0';
    sensorRange.input.title = '跟随设备保存；任务默认继承此值，手动覆盖不能超过此上限。';
    const sensorFov = numberRow('视场（度）', sensorValue.fov_deg ?? profile.sensor.fov_deg);
    sensorType.input.addEventListener('change',()=>{const channels=classProfiles[platform.get()].sensor.channels||{};const mode=sensorType.get();const limit=mode==='sar'?channels.radar_range_m:mode==='lidar'?channels.point_cloud_range_m:classProfiles[platform.get()].sensor.range_m;if(limit!=null)sensorRange.input.value=displayNumber(limit);});
    const sensorResolution = numberRow('分辨率（米）', sensorValue.resolution_m ?? profile.sensor.resolution_m);
    const maxSpeed = numberRow('最大速度（米/秒）', motionValue.max_speed_mps ?? profile.motion.max_speed_mps);
    const maxAccel = numberRow('最大加速度（米/秒²）', motionValue.max_accel_mps2 ?? profile.motion.max_accel_mps2);
    const maxYaw = numberRow('最大角速度（弧度/秒）', motionValue.max_yaw_rate_rad_s ?? profile.motion.max_yaw_rate_rad_s);
    const turnRadius = numberRow('最小转弯半径（米）', motionValue.min_turn_radius_m ?? profile.motion.min_turn_radius_m);
    const climbRate = numberRow('最大爬升率（米/秒）', motionValue.max_climb_rate_mps ?? profile.motion.max_climb_rate_mps);
    const ceiling = numberRow('最大高度（米）', motionValue.max_altitude_m ?? profile.motion.max_altitude_m);
    const extras = new Map();
    for (const key of ['battery', 'work_rate', 'move_cost', 'work_cost', 'vertical_speed_mps']) {
      if (key in unit) extras.set(key, paramRow(key, unit[key]));
    }
    fields.append(id.el, robot.el, platform.el, type.el, status.el, x.el, y.el, z.el,
      yaw.el, speed.el, endurance.el, payloadKg.el, sensorType.el, sensorRange.el,
      sensorFov.el, sensorResolution.el, maxSpeed.el, maxAccel.el, maxYaw.el,
      turnRadius.el, climbRate.el, ceiling.el, ...[...extras.values()].map(node => node.el));
    for(const control of [endurance,sensorFov,sensorResolution,maxSpeed,maxAccel,maxYaw,turnRadius,climbRate,ceiling]) control.el.hidden=true;
    fields.append(Object.assign(document.createElement('p'), {className: 'editor-hint wide',
      textContent: '平台感知能力上限同时用于能力筛选及任务默认感知范围；任务可设置不超过此上限的有效半径。'}));
    row.unitId = id.input;
    row.displayId = displayId.input;
    row.platformClass = platform.input;
    row.robotNode = robot.input;
    row.statusNode = status.input;
    row.included = enabled;
    row.originalRobotId = fresh ? null : unit.robot_id;
    row.carId = unit.car_id ?? ((unit.team_id ?? config?.formation?.formation?.team_id ?? 1)*100+Number(unit.robot_id));
    const feedbackDirty = new Set();
    for(const control of [x,y,z,yaw,status])control.input.addEventListener('input',()=>feedbackDirty.add(control));
    row.applyFeedback = feedback => {
      if(row.pendingDelete || Number(row.robotNode.value)!==Number(unit.robot_id))return;
      const set=(control,value)=>{if(value!=null&&!feedbackDirty.has(control)&&document.activeElement!==control.input)control.input.value=displayNumber(value);};
      set(x,feedback.position?.x);set(y,feedback.position?.y);set(z,feedback.altitude_m);set(yaw,feedback.heading_rad==null?null:feedback.heading_rad*180/Math.PI);
      if(feedback.status&&!feedbackDirty.has(status)&&document.activeElement!==status.input)status.input.value=feedback.status;
      updateTitle();
    };

    unitRows.push(row);
    let groupClass = cls;
    let dirty = false;
    const updateTitle = () => {
      const unitId = window.WorkbenchPlatforms.label({unit_id: id.input.value.trim(),
        robot_id: robot.input.value, platform_class: platform.get(),team_id:unit.team_id??config.formation.formation.team_id??1});
      displayId.input.value = unitId;
      details.querySelector('summary').textContent =
        unitId + ' · ' + (row.pendingDelete ? '待删除' : statuses[status.get()]);
      ready.checked = status.get() === 'READY';
      ready.indeterminate = !['READY', 'OFFLINE'].includes(status.get());
      ready.disabled = status.input.disabled || Boolean(row.pendingDelete);
      ready.setAttribute('aria-label', unitId + ' 可用');
    };
    id.input.addEventListener('input', updateTitle);
    row.updateStatus = () => {
      dirty = true;
      updateTitle();
    };
    status.input.addEventListener('change', () => {
      row.updateStatus();
      updatePlatformGroup(groupClass);
    });
    ready.addEventListener('change', () => {
      status.input.value = ready.checked ? 'READY' : 'OFFLINE';
      status.input.dispatchEvent(new Event('change', {bubbles: true}));
    });
    const numberHint = document.createElement('p');
    numberHint.className = 'editor-hint editor-platform-number-hint';
    fields.prepend(numberHint);
    function updateNumberHint() {
      const [low, high] = classRanges[groupClass];
      numberHint.hidden = robot.input.value !== '';
      numberHint.textContent = '需要一个可用的机器人编号（' + low + '–' + high +
        '）。腾出名额后填写空闲编号。';
    }
    robot.input.addEventListener('change', () => {
      updateTitle();
      placeUnitInGroup(row, groupClass);
      updateNumberHint();
    });
    platform.input.addEventListener('change', () => {
      const previous = groupClass;
      groupClass = platform.get();
      robot.input.value = nextRobotId(groupClass, row) ?? '';
      updateTitle();
      placeUnitInGroup(row, groupClass).details.open = true;
      platform.input.focus();
      updatePlatformGroup(previous);
      updatePlatformGroup(groupClass);
      updateNumberHint();
      if (!fresh) return;
      const next = classProfiles[platform.get()] || classProfiles.UGV;
      payloadKg.input.value = {UGV:6,TANK:8,PLANE:2,QUAV:0}[platform.get()];
      sensorType.input.value = next.sensor.type;
      sensorRange.input.value = next.sensor.range_m;
      sensorFov.input.value = next.sensor.fov_deg;
      sensorResolution.input.value = next.sensor.resolution_m;
      endurance.input.value = next.endurance_s;
      speed.input.value = displayNumber(next.speed_mps);
      z.input.value = next.motion.min_altitude_agl_m ?? 0;
      maxSpeed.input.value = next.motion.max_speed_mps;
      maxAccel.input.value = next.motion.max_accel_mps2;
      maxYaw.input.value = next.motion.max_yaw_rate_rad_s;
      turnRadius.input.value = next.motion.min_turn_radius_m;
      climbRate.input.value = next.motion.max_climb_rate_mps;
      ceiling.input.value = next.motion.max_altitude_m;
    });
    if (!batch) placeUnitInGroup(row, groupClass);
    updateNumberHint();
    if (isLive) {
      enabled.parentElement.hidden = true;
      if (!fresh) {
        robot.input.readOnly = id.input.readOnly = true;
        platform.input.disabled = true;
        if (unit.status === 'LOST') status.input.disabled = true;
      }
    }
    if (!config.editable) {
      for (const input of fields.querySelectorAll('input, select, textarea')) input.disabled = true;
      enabled.disabled = true;
    }
    updateTitle();
    if (config.editable) {
      const actions = document.createElement('div');
      actions.className = 'editor-task-actions';
      const remove = button('删除平台');
      remove.onclick = () => {
        row.pendingDelete = !row.pendingDelete;
        row.classList.toggle('editor-task-deleted', row.pendingDelete);
        fields.hidden = row.pendingDelete;
        enabled.disabled = row.pendingDelete;
        remove.textContent = row.pendingDelete ? '撤销删除' : '删除平台';
        updateTitle();
        updatePlatformGroup(groupClass);
        refreshPlatformPreviews();
      };
      actions.append(remove);
      details.append(actions);
    }
    fields.addEventListener('input', () => {dirty = true;});
    fields.addEventListener('change', () => {
      dirty = true;
      refreshPlatformPreviews();
    });
    enabled.addEventListener('change', refreshPlatformPreviews);
    row.getConfig = (revealError = true) => {
      if (row.pendingDelete || !enabled.checked) return null;
      if (isLive && !dirty) return unit;
      try {
        const payload = payloadKg.get();
        const range = sensorRange.get();
        if (range <= 0) throw Error('平台探测距离必须大于 0');
        const value = {...unit, unit_id: id.get().trim(), robot_id: robot.get(),
          platform_class: platform.get(), status: status.get(),
          position: {x: x.get(), y: y.get()}, altitude_m: z.get(),
          heading_rad: yaw.input.value===originalYaw ? unit.heading_rad??0 : yaw.get()*Math.PI/180, speed_mps: speed.get(),
          endurance_s: endurance.get(),
          payload: payload,
          sensor: {...sensorValue, type: sensorType.get(), range_m: range,
            fov_deg: sensorFov.get(), resolution_m: sensorResolution.get()},
          motion: {...profile.motion, max_speed_mps: maxSpeed.get(),
            max_accel_mps2: maxAccel.get(),
            max_yaw_rate_rad_s: maxYaw.get(), min_turn_radius_m: turnRadius.get(),
            max_climb_rate_mps: climbRate.get(), max_altitude_m: ceiling.get()}};
        delete value.motion; delete value.payload_kg;
        if (ue5Id.input.validity.badInput || !ue5Id.input.validity.valid)
          throw Error('UE5 CarID 须为 1 至 2147483647 的整数');
        if (ue5Id.input.value === '') delete value._ue5_car_id;
        else value._ue5_car_id = Number(ue5Id.input.value);
        if (type.input.value.trim()) value.platform_type = type.input.value.trim();
        else delete value.platform_type;
        for (const [key, node] of extras) value[key] = node.get();
        if (platform.get() !== unit.platform_class) delete value.capabilities;
        return value;
      } catch (err) {
        if (revealError) {
          platformGroups.get(groupClass).details.open = details.open = true;
        }
        throw Error(id.input.value.trim() + ' · ' + err.message);
      }
    };
    return details;
  }

  function nextRobotId(cls, currentRow = null) {
    const [low, high] = classRanges[cls];
    const used = new Set();
    for (const row of unitRows) {
      if (isLiveSource() && row.originalRobotId !== null) used.add(row.originalRobotId);
      if (row !== currentRow && !row.pendingDelete && row.included.checked) {
        used.add(Number(row.robotNode.value));
      }
    }
    for (let value = low; value <= high; value++) if (!used.has(value)) return value;
    return null;
  }

  function nextUnitNo() {
    const ids = new Set(unitRows.map(row => row.unitId.value.trim()));
    let n = 1;
    while (ids.has('UNIT-' + n)) n++;
    return n;
  }

  function showError(message) {
    error.textContent = message;
    error.hidden = !message;
  }

  function setNewTaskTypes() {
    const previous = newType.value;
    newType.replaceChildren(...Object.entries(config.task_types)
      .map(([key, template]) => new Option(template.label, key)));
    newType.value = config.task_types[previous] ? previous
      : (config.preset === 'interop_patrol' ? 'T-PTL' : 'T-RCN');
    newType.disabled = !config.editable;
  }

  async function loadConfig() {
    const token = ++loadToken;
    const id = ['run','initial'].includes(source.value) ? state.run?.id : null;
    config = null;
    cancelPreviewWaits();
    tasks.replaceChildren();
    units.replaceChildren();
    platformGroups.clear();
    unitRows = [];
    targets.replaceChildren();
    observationLibrary.replaceChildren();
    targetLibrary.replaceChildren();
    submit.disabled = addTask.disabled = addUnit.disabled = newUnitClass.disabled =
      addTarget.disabled = addObservation.disabled = addLibraryTarget.disabled = newType.disabled = true;
    note.textContent = '正在读取配置…';
    $('#editor-preset-field').hidden = source.value !== 'preset';
    showError('');
    try {
      if (source.value === 'run' && !id) throw Error('请先选择一条运行记录');
      const data = await api(id ? '/api/editor/' + encodeURIComponent(id) + (source.value === 'run' ? '?at_s=' + replayTime : '')
        : '/api/editor?preset=' + encodeURIComponent(preset.value) + '&map_id=' + encodeURIComponent(window.BrowserIntegration.mapId()));
      if (token !== loadToken) return;
      config = data;
      syncObjectiveFromConfig();
      if(source.value==='initial')window.BrowserIntegration?.groundRoadMode(config.request?.ground_road_mode||'free');
      window.ThreatEditor?.load(data,data.editable);
      setNewTaskTypes();
      note.textContent = !data.editable ? '已显示该模板或运行保存的配置。' : id
        ? (source.value === 'run' ? '已恢复暂停时刻的运行状态；完成项锁定，修改后从此处续算。' : '已读取初始配置，保存后另建完整运行。')
        : '已读取所选模板的任务、平台和红方目标。展开条目即可修改。';
      loadTaskTargets(data);
      loadPlatformGroups(data.formation.formation.units);
      refreshPolicies();
      refreshTargetTools();
      submit.disabled = addTask.disabled = addUnit.disabled = newUnitClass.disabled = !data.editable;
      const defaultTicks = {interop_asl: 900, interop_containment: 1200, interop_hold: 900};
      $('#editor-ticks').value = data.max_ticks || defaultTicks[data.preset] || 600;
      $('#editor-ticks').closest('label').hidden = source.value === 'run';
      submit.textContent = source.value === 'run' ? '应用修改并续算当前运行' : '保存并生成新回放';
      $('#editor-timing').textContent = id
        ? (source.value === 'run' ? '沿用暂停时刻和运行编号；更新前完整版本自动备份。' : '初始配置重新计算，另建运行编号。')
        : '时间窗以新一轮起点计时。保存会生成独立演示。';
    } catch (err) {
      if (token !== loadToken) return;
      note.textContent = '';
      showError(err.message);
    }
  }

  const open = $('#edit-config');
  async function openEditor(fresh=false) {
    objectiveLabel.firstChild.textContent='新增任务默认优化目标';
    tasks.before(objectiveLabel);
    if (state.busy && !liveId && !fresh) return toast('可通过新建运行中的编辑配置准备下一轮');
    setPlaying(false);
    replayTime = Math.floor(state.t);
    if (state.run && !state.run.live) setTime(replayTime);
    source.disabled = false;
    $('#editor-ticks').closest('label').hidden = false;
    $('#editor-timing').textContent = '时间窗以新一轮起点计时。勾选本轮要规划的任务和平台。';
    submit.textContent = '保存并生成回放';
    preset.value = scenarioSelect.value;
    source.value = 'preset';
    if(fresh){dialog.showModal();await loadConfig();return;}
    if (liveId && state.busy) {
      if (open.disabled) return;
      open.disabled = true;
      try {
        const current = await liveCommand(liveId, {action: 'pause'});
        pausedId = current.config.run_id;
        liveRevision = current.revision;
        config = current.config;
        source.value = 'live';
        syncObjectiveFromConfig();
        window.ThreatEditor?.load(config,config.editable);
        setNewTaskTypes();
        source.disabled = true;
        $('#editor-preset-field').hidden = true;
        $('#editor-ticks').closest('label').hidden = true;
        $('#editor-timing').textContent = config.editable
          ? '沿用当前仿真时间。修改过的在途任务会撤销旧指令并重新执行。'
          : '可查看当前任务及平台状态，点击继续演示恢复仿真。';
        note.textContent = '已暂停在 ' + config.sim_s + ' 秒。' +
          (config.editable ? '已完成任务保持锁定。' : '此场景的配置为只读。');
        submit.textContent = config.editable ? '应用并继续规划' : '继续演示';
        showError('');
        tasks.replaceChildren();
        targets.replaceChildren();
        loadTaskTargets(config);
        loadPlatformGroups(config.formation.formation.units);
        refreshPolicies();
        refreshTargetTools();
        submit.disabled = false;
        addTask.disabled = addUnit.disabled = newUnitClass.disabled = !config.editable;
        dialog.showModal();
      } catch (err) {
        toast(err.message);
      } finally {
        open.disabled = false;
      }
      return;
    }
    if (state.run?.scenario?._meta?.interop?.message && state.run.id === $('#run-select').value) {
      source.value = 'run';
    }
    dialog.showModal();
    loadConfig();
  }
  open.onclick = () => openEditor();
  window.addEventListener('workbench-edit-attacks', async () => {
    if (state.run?.live || state.busy) return openEditor();
    setPlaying(false);
    source.disabled = false;
    source.value = 'initial';
    $('#editor-ticks').closest('label').hidden = false;
    submit.textContent = '保存并生成回放';
    dialog.showModal();
    await loadConfig();
    const task = findTaskRow(state.taskWindow?.jobId || state.selectedTaskId) || tasks.firstElementChild;
    if (!task) return;
    task.querySelector('details').open = true;
    task.querySelector('[data-policy="mode"]')?.focus();
  });
  source.onchange = loadConfig;
  preset.onchange = loadConfig;
  const editPreset = document.createElement('button');
  editPreset.type = 'button';
  editPreset.className = 'button';
  editPreset.id='edit-before-run';
  editPreset.textContent = '编辑配置后运行';
  editPreset.onclick = () => {
    $('#config-dialog').close();
    openEditor(true);
  };
  $('#config-dialog .dialog-footer').prepend(editPreset);
  $('#editor-close').onclick = () => { if (!submitting) dialog.close(); };
  dialog.addEventListener('cancel', event => { if (submitting) event.preventDefault(); });
  dialog.addEventListener('close', () => {
    cancelPreviewWaits();
    if (!pausedId) return;
    const id = pausedId;
    pausedId = null;
    liveCommand(id, {action: 'resume'}).catch(err => toast(err.message));
  });
  function createTaskDraft(taskId, type, dependsOn = [], objective = taskObjectiveValue(config.objective)) {
    const template = config.task_types[type];
    const isLive = isLiveSource();
    const start = isLive ? config.sim_s + 1 : 0;
    const draft = clone(template.demo);
    const horizon = isLive ? (config.max_ticks || Math.max(start + 60,
      ...config.message.tasks.map(task => task.window.end_s))) : Number($('#editor-ticks').value);
    const end = Math.max(start + 1, horizon);
    draft.task_id = taskId;
    draft.depends_on = dependsOn;
    draft.params._workbench_task = true;
    draft.params.objective = objective;
    delete draft.params.objective_weights;
    if (type === 'T-PTL') {
      draft.params._workbench_patrol = true;
      delete draft.params.observation_target;
    }
    draft.window = {start_s: start, end_s: end};
    const card = taskCard(draft, false, true);
    for (const target of template.demo_targets) {
      if (target.slot === 'observation') continue;
      targetCard({...clone(target), task_id: taskId,
        target_id: nextTargetId(target.slot, target.index || 0)}, card.parentElement);
    }
    return card;
  }

  addTask.onclick = () => {
    const ids = [...(config.deleted_task_ids || []),
      ...[...tasks.children].map(row => row.taskId?.value.trim())];
    let next = 1n;
    for (const id of ids) {
      const match = id?.match(/^T([0-9]+)$/);
      if (!match) continue;
      const number = BigInt(match[1]);
      if (number >= next) next = number + 1n;
    }
    const card = createTaskDraft('T' + next, newType.value);
    card.open = true;
    syncTargets();
  };
  addUnit.onclick = () => {
    const cls = newUnitClass.value;
    const unit = {unit_id: 'UNIT-' + nextUnitNo(), robot_id: nextRobotId(cls),
      platform_class: cls, position: {x: 0, y: 0}, heading_rad: 0,
      speed_mps: classProfiles[cls].speed_mps, endurance_s: classProfiles[cls].endurance_s,
      altitude_m: classProfiles[cls].motion.min_altitude_agl_m ?? 0,
      status: 'READY', capabilities: {}};
    unitCard(unit, true).open = true;
    platformGroups.get(cls).details.open = true;
    updatePlatformGroup(cls);
    refreshPlatformPreviews();
  };
  targetTask.addEventListener('change', updateTargetSlots);
  addTarget.onclick = () => addTargetFor(taskRowByRef(targetTask.value));
  addObservation.onclick = () => {
    const ids = [...targetRows().map(row => row.displayName()),
      ...[...targets.children].map(row => row.targetId?.value.trim())];
    let index = 1n;
    for (const id of ids) {
      const match = id?.match(/^OBS-([0-9]+)$/);
      if (!match) continue;
      const number = BigInt(match[1]);
      if (number >= index) index = number + 1n;
    }
    const patrol = allTaskRows().find(row => row.targetSlot === 'observation' &&
      !row.completed && !row.pendingDelete && row.included.checked);
    const base = config.message.tasks.find(task => task.task_type === 'T-PTL')?.target.patrol_area;
    const points = base?.polygon || base;
    const start = patrol?.aimPoint() || (points?.length ? [0, 1].map(axis =>
      points.reduce((sum, point) => sum + point[axis], 0) / points.length) : [0, 0]);
    const goal = [start[0] + 20, start[1]];
    observationCard({target_id: 'OBS-' + index, start, goal, speed_mps: 2,
      start_s: isLiveSource() ? config.sim_s + 1 : 0}, true);
    refreshObservationLinks();
  };
  addLibraryTarget.onclick = () => {
    const slot = librarySlot.value;
    const spec = slotSpec(slot);
    const task = allTaskRows().find(row => row.targetSlot === slot &&
      !row.completed && !row.pendingDelete && row.included.checked);
    const template = config.task_types[spec.task_types[0]];
    const example = template.demo_targets.find(target => target.slot === slot);
    const entry = {slot, ...clone(spec.defaults), target_id: nextTargetId(slot, 0)};
    for (const field of spec.fields) {
      if (field.key !== 'target_id' && example?.[field.key] != null) entry[field.key] = clone(example[field.key]);
    }
    const raw = Object.values(template.demo.target)[0];
    const sample = raw?.polygon || (Array.isArray(raw?.[0]) ? raw : [raw]);
    const shape = task?.associationShape()?.points || sample;
    const base = task?.aimPoint() || shape[0];
    if (slot === 'hold' || slot === 'assault') {
      entry.point = task ? base : entry.point || base;
    } else if (task || !entry.start || !entry.goal) {
      const outerX = Math.max(base[0], ...shape.map(point => point[0])) + 15;
      const outer = [outerX, base[1]];
      entry.start = slot === 'tracking' ? base : outer;
      entry.goal = slot === 'tracking' ? outer : base;
    }
    libraryTargetCard(entry, true);
    refreshObservationLinks();
  };
  function currentConstraints(){return [...(config.formation.constraints||[]).filter(zone=>zone.type!=='threat'),...window.ThreatEditor.get()];}
  function collectDraft() {
    const rows = [...tasks.children];
    const definitions = observationRows();
    const observationTargets = definitions.map(row => row.getConfig());
    const libraryRows = [...targetLibrary.children];
    const libraryTargets = libraryRows.map(row => row.getConfig());
    const idsByKey = new Map([...definitions, ...libraryRows].map(row => [row.libraryKey, row.displayName()]));
    const configs = rows.map(row => {
      let task = row.getConfig();
      if (task && row.targetKeys) {
        const params = {...task.params};
        const field = row.targetSlot === 'observation' ? 'observation_target_ids' : 'target_library_ids';
        delete params[field];
        if (row.targetKeys.size) params[field] = [...row.targetKeys].map(key => idsByKey.get(key));
        if (row.targetKeys.size || row.targetLinkMode.get() === 'manual' || '_target_link_mode' in params) {
          params._target_link_mode = row.targetLinkMode.get();
        }
        task = {...task, params};
      }
      return {row, task};
    }).filter(item => item.task);
    const selectedTasks = configs.map(item => item.task);
    const idByRef = new Map(configs.map(({row, task}) => [row.ref, task.task_id]));
    const selectedTargets = [...targets.children]
      .map(row => row.getConfig()).filter(Boolean)
      .map(target => ({...target, task_id: idByRef.get(target.taskRef) ?? target.taskRef}))
      .filter(target => selectedTasks.some(task => task.task_id === target.task_id))
      .map(({taskRef, ...target}) => target);
    const selectedUnits = unitRows.map(row => row.getConfig()).filter(Boolean);
    const assignedIds = new Map();
    for (const unit of selectedUnits) {
      const id = unit._ue5_car_id;
      if (id == null) continue;
      if (assignedIds.has(id)) throw Error('UE5 CarID ' + id + ' 重复，请检查平台 ' +
        assignedIds.get(id) + ' 和 ' + window.WorkbenchPlatforms.label(unit));
      assignedIds.set(id, window.WorkbenchPlatforms.label(unit));
    }
    return {rows, configs, selectedTasks, selectedTargets, selectedUnits, observationTargets, libraryTargets};
  }
  function syncObjectiveFromConfig(){
    if(source.value!=='preset'){
      const raw=config.request?.objective||config.objective||'makespan';
      const value=({timeliness:'makespan',task_auto:'makespan',auto:'makespan',dispersion:'exposure'}[raw]||raw);
      if(value==='balanced'&&!Array.from(objectiveInput.options).some(o=>o.value===value)){
        const option=new Option('均衡（旧配置）',value);option.dataset.legacy='1';objectiveInput.add(option);
      }
      objectiveInput.value=value;
    }
    config.objective=objectiveInput.value||'makespan';
    objectiveInput.disabled=false;
    objectiveInput.title='作为新增任务的默认选项；已有任务保留各自的优化目标';
  }
  const compareButton=Object.assign(document.createElement('button'),{type:'button',className:'button',textContent:'对比当前配置的三种方向'});
  const compareResult=Object.assign(document.createElement('div'),{className:'table-scroll',hidden:true});
  submit.before(compareButton);$('#editor-form .dialog-footer').before(compareResult);
  compareButton.onclick=async()=>{
    compareButton.disabled=true;showError('');compareResult.hidden=false;compareResult.textContent='正在对当前配置分别规划…';
    try{
      const draft=collectDraft();
      const request={...(config.request||{}),scenario:config.preset,objective:objectiveInput.value||'makespan',
        map_id:config.request?.map_id||window.BrowserIntegration.mapId(),randomize_tasks:false,reseed_on_run:false};
      const desktopInput={request,message:{...config.message,tasks:draft.selectedTasks},
        formation:{...config.formation,constraints:currentConstraints(),formation:{...config.formation.formation,units:draft.selectedUnits}},targets:draft.selectedTargets};
      const result=await api('/api/compare',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({scenario:config.preset,map_id:request.map_id,desktop_input:desktopInput})});
      compareResult.innerHTML='<table><thead><tr><th>方向</th><th>分配</th><th>目标得分 J</th><th>完成时间 / 秒</th><th>能耗</th><th>暴露</th><th>耗时 / 毫秒</th></tr></thead><tbody>'+result.results.map(r=>
        '<tr><td>'+esc(r.label)+'</td><td>'+r.assigned+'/'+r.total+'</td><td>'+objectiveScore(r.scenario_score)+(r.eligible?'':'（指标或分配未达标）')+'</td><td>'+num(r.makespan_s)+'</td><td>'+num(r.total_energy)+'</td><td>'+num(r.total_exposure)+'</td><td>'+num(r.runtime_ms)+'</td></tr>').join('')+'</tbody></table>';
    }catch(err){compareResult.textContent='';showError(err.message);}finally{compareButton.disabled=false;}
  };
  $('#editor-form').onsubmit = async event => {
    event.preventDefault();
    if(pausedId&&!config?.editable){dialog.close();return;}
    if (!config?.editable || submitting || (state.busy && !pausedId)) return;
    submitting = submit.disabled = true;
    showError('');
    try {
      cancelPreviewWaits();
      const {rows, configs, selectedTasks, selectedTargets, selectedUnits} = collectDraft();
      if (!supportsReconPlacement() && selectedTasks.some(task => task.task_type === 'T-RCN' &&
          (task.params.search_points || task.params.search_starts))) {
        throw Error('当前服务尚未加载侦察起点避障修复，请打开更新后的工作台服务再保存运行。');
      }
      const changes={platform_parameter_overrides:config.formation.meta?.platform_parameter_overrides||{},tasks:selectedTasks, units:selectedUnits, targets:selectedTargets,threats:window.ThreatEditor.get(),
        exclude_tasks:configs.filter(item=>!item.row.included.checked).map(item=>item.task.task_id),
        delete_tasks:rows.filter(row=>row.pendingDelete&&row.originalTaskId).map(row=>row.originalTaskId)};
      if(pausedId){
        await liveCommand(pausedId,{action:'apply',revision:liveRevision,sim_s:config.sim_s,...changes});
        pausedId=null;dialog.close();toast('修改已应用，继续当前运行');return;
      }
      let payload;
      if(source.value==='run'){
        payload={replay_edit:{source_run:config.run_id,sim_s:config.sim_s,snapshot_token:config.snapshot_token,...changes}};
      } else {
        const request=window.BrowserIntegration.request({scenario:config.preset,planner:'interop',mode:'normal',
          ...(source.value==='initial'?{map_id:config.request.map_id}:{}),
          objective:$('#config-objective').value||config.objective||'makespan',
          max_ticks:Number($('#editor-ticks').value),motion:'real',avoid:true,behavior:true});
        payload={...request,randomize_tasks:false,reseed_on_run:false,
          edit:{platform_parameter_overrides:config.formation.meta?.platform_parameter_overrides||{},source_run:source.value==='initial'?config.run_id:null,message:config.message,formation:config.formation,tasks:selectedTasks,units:selectedUnits,targets:selectedTargets,threats:window.ThreatEditor.get()}};
      }
      const response=await api('/api/runs',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
      dialog.close();watchProcess(response.id);
      toast(source.value==='run'?'正在从暂停时刻续算，完成后更新当前运行':'正在生成新的完整运行');
    } catch(err){showError(err.message);}
    finally{submitting=submit.disabled=false;}
  };

  function liveCommand(id, data) {
    return api('/api/live/' + encodeURIComponent(id), {
      method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(data)
    });
  }

  let pollToken = 0;
  window.addEventListener('workbench-process', event => {
    const id = event.detail;
    const token = ++pollToken;
    liveId = null;
    clearTimeout(liveTimer);
    if (!id) return;
    let cursor = '';
    let failures = 0;
    async function poll() {
      try {
        const data = await api('/api/live/' + encodeURIComponent(id) +
          '/view?cursor=' + encodeURIComponent(cursor));
        if (token !== pollToken || data.process.state !== 'running') return;
        liveId = id;
        failures = 0;
        if (data.view) {
          const keepView = state.run?.id === id;
          if (!keepView) {
            state.loadToken++;
            setPage('overview');
          }
          displayRun(data.view, {keepView});
          cursor = data.version;
        }
      } catch (err) {
        if (token !== pollToken || !liveId) return;
        if (++failures === 3) toast('正在恢复实时地图连接 · ' + err.message);
      }
      if (token === pollToken) liveTimer = setTimeout(poll, 700);
    }
    poll();
  });

setInterval(async()=>{
  if(!document.getElementById('editor-dialog')?.open||!config||config.snapshot_token||config.request?.scenario!=='zkk_task')return;
  try{const result=await api('/api/interfaces/status');if(result.map_id!==config.request.map_id||(config.message?.console?.battle_id&&config.message.console.battle_id!==result.battle_id))return;for(const row of unitRows){const value=result.feedback?.platforms?.[String(row.carId)];if(value)row.applyFeedback?.(value);}}catch(error){/* Keep the editable snapshot when feedback is unavailable. */}
},1000);

})();

for(const id of ['editor-observation-library','editor-target-library','editor-add-observation','editor-add-library-target','editor-library-slot']) { const node=document.getElementById(id); if(node)node.hidden=true; }
document.getElementById('editor-library-slot')?.closest('.editor-target-tools')?.setAttribute('hidden','');
