"""Fixed 120 s common-station fixture; trajectories are recorded in metres."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from behavior_runtime import BehaviorRunner
from behaviors import Behavior
from city_nav import NavMap


class CommonStation(Behavior):
    def step(self, poses, t, dt):
        return dict(targets={pid: self.site for pid in self.pids},
                    phase='station', done=False)


def fixture():
    nav = NavMap((-100, -100, 100, 100), [])
    behavior = CommonStation(dict(job_id='spacing', pos=[0, 0]), nav, ['a', 'b'],
                              params=dict(enforce_platform_profiles=True))
    return BehaviorRunner(nav, behavior, {'a': (-40, 0), 'b': (40, 0)},
                          speeds=dict(a=4, b=4),
                          caps={pid: dict(kind='QUAV', can_climb=True, start_z=30+index)
                                for index, pid in enumerate(('a', 'b'))})


def measure():
    start = time.perf_counter()
    runner = fixture()
    planning_ms = 1000 * (time.perf_counter() - start)
    rows = []
    minimum = (math.inf, 0, 0)
    violations = 0
    episodes = 0
    was_violating = False
    start = time.perf_counter()
    for _ in range(120):
        runner.step()
        for row in runner.samples[len(rows):]:
            first, last = row['agents']['a'], row['agents']['b']
            horizontal = math.dist(first[:2], last[:2])
            vertical = abs(first[3] - last[3])
            minimum = min(minimum, (horizontal, vertical, math.hypot(horizontal, vertical)))
            violations += horizontal < 12 - 1e-6
            violating = horizontal < 12 - 1e-6
            episodes += violating and not was_violating
            was_violating = violating
            rows.append(row)
    elapsed = time.perf_counter() - start
    return dict(duration_s=120, initial_distance_m=80, min_horizontal_m=minimum[0],
                corresponding_vertical_m=minimum[1], min_3d_at_horizontal_m=minimum[2],
                violation_samples=violations, violation_episodes=episodes,
                violation_duration_s=violations*.1,
                settled=all(math.dist((a.x, a.y), a.target[:2]) < 1 for a in runner.agents.values()),
                planning_ms=planning_ms, step_ms=1000*elapsed/120,
                wait_s={pid: getattr(a, '_traffic_wait', 0) for pid, a in runner.agents.items()},
                targets={pid: a.target for pid, a in runner.agents.items()}, samples=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    result = measure()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf8')
    print(json.dumps({key: value for key, value in result.items() if key != 'samples'}))
