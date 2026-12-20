"""Bounded, isolated action scenarios for the workbench verification page."""
from attack_simulation import AttackSimulation, defaults, finite


def initial_scene():
    config = defaults()
    entities = []
    for eid, kind, team, pos in (
        ('TANK-01', 'TANK', 'blue', [0, 0, 2]),
        ('UGV-01', 'UGV', 'blue', [0, 12, 1]),
        ('PLANE-01', 'PLANE', 'blue', [0, 0, 60]),
        ('RED-01', 'UGV', 'red', [30, 0, 1]),
        ('QUAV-01', 'QUAV', 'red', [30, 0, 20]),
    ):
        entities.append(dict(id=eid, kind=kind, team=team, position=pos,
                             inventory={k: w['initial_count'] for k, w in config['platforms'][kind]['weapons'].items()}))
    entities.append(dict(id='BUILDING-01', category='building', team='red',
                         position=[40, 20, 5], durability=100))
    return dict(seed=18, entities=entities, config=config, obstacles=[], steps=[], time=0,
                view='global', team='blue', observer='TANK-01')


def evaluate(data):
    if not isinstance(data, dict):
        raise ValueError('场景须为对象')
    entities, obstacles, steps = data['entities'], data.get('obstacles', []), data.get('steps', [])
    if not isinstance(entities, list) or not 1 <= len(entities) <= 100:
        raise ValueError('实体数量须为1至100')
    if not isinstance(obstacles, list) or len(obstacles) > 100 or not isinstance(steps, list) or len(steps) > 1000:
        raise ValueError('场景步骤或遮挡体数量超限')
    sim = AttackSimulation(entities, obstacles, data.get('config'), data.get('seed', 0))
    previous = 0.
    for step in steps:
        t = finite(step['time'], '步骤时间')
        if t < previous:
            raise ValueError('步骤须按时间排序')
        # Resolve preceding effects once before this batch of same-time requests.
        if t != previous:
            sim.advance(t)
        previous = t
        if 'move' in step:
            sim.set_position(step['move']['id'], step['move']['position'])
        if 'request' in step:
            sim.submit(step['request'])
    sim.advance(data.get('time', previous))
    snapshot = sim.snapshot()
    snapshot['view_entities'] = sim.view(data.get('view', 'global'), data.get('team'), data.get('observer'))
    return snapshot
