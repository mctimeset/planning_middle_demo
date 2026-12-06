/* Display identities only. Never rename saved unit IDs or task bindings. */
(() => {
  const names = {UGV: '履带无人车', TANK: '主战坦克', PLANE: '固定翼', QUAV: '四旋翼'};
  function label(unit) {
    if (!unit) return '未分配';
    const raw = typeof unit === 'string' ? unit : unit.unit_id || unit.pid || unit.platform_id || '';
    const match = String(raw).match(/(?:rover_|robot_)(\d+)$/);
    const value = typeof unit === 'object' ? unit.robot_id ?? unit.robot_no ?? unit.no ?? match?.[1] : match?.[1];
    const number = value == null || value === '' ? NaN : Number(value);
    const kind = (typeof unit === 'object' && (unit.platform_class || unit.kind)) ||
      (number >= 1 && number <= 20 ? 'UGV' : number <= 30 ? 'TANK' : number <= 40 ? 'PLANE' : number <= 60 ? 'QUAV' : '');
    return kind && Number.isInteger(number) && number > 0
      ? kind + '-' + String(number).padStart(2, '0') : String(raw || '未记录编号');
  }
  function role(value) {
    const [kind, suffix] = String(value || '').split(':');
    const title = {search:'侦察搜索', patrol:'巡逻', boundary:'边界控制', gate:'门哨',
      intercept:'机动拦截', reserve:'预备队', post:'坚守阵位', support:'支援',
      relay:'中继', air:'空中观察', scout:'前出侦察', assault:'突击', assessor:'效果评估'}[kind] || value || '任务席位';
    return title + (suffix && !['standby', 'watch'].includes(suffix) ? ' ' + suffix : '');
  }
  window.WorkbenchPlatforms = {label, role, names};
})();
