"""Shared threat replacement for initial, live and replay configurations."""
from copy import deepcopy


def replace_threats(formation, threats):
    if not isinstance(threats,list) or len(threats)>30 or any(
            not isinstance(zone,dict) or zone.get('type')!='threat' for zone in threats):
        raise ValueError('威胁区最多30个，且只允许threat类型')
    fixed=[zone for zone in formation.get('constraints',[]) if zone.get('type')!='threat']
    ids=[zone.get('constraint_id') for zone in fixed+threats]
    if any(not isinstance(key,str) or not key.strip() for key in ids) or len(ids)!=len(set(ids)):
        raise ValueError('威胁区编号不能为空或与现有约束重复')
    result=deepcopy(formation)
    result['constraints']=deepcopy(fixed+threats)
    return result


def invalidate_return_routes(fleet):
    """Rebuild active recovery routes once after an edited constraint revision."""
    for pid,state in list(fleet.return_state.items()):
        if state.get('status')=='returning':fleet.return_state.pop(pid)
    for state in fleet.platforms.values():
        state.pop('_return_nav',None)
        state.pop('_formation_recovery_path',None)
    for crew in getattr(getattr(fleet,'formation_returns',None),'crews',()):
        if crew['finished']:continue
        for agent in crew.get('agents',{}).values():
            loop=getattr(agent,'_waiting_loop',None)
            if loop:loop.finish(agent)
        crew.update(plan=None,agents={},started=None)
        crew.pop('assembled_event',None)
