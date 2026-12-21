"""Local scene scheduling. One active motion owner for each shared participant."""
import math

from behaviors import Behavior, make_behavior
from planner_v2 import Assignment
from sensor_ranges import task_radius

from .scene_activity import AREA_TASKS, Activity, layout, duration
from .scene_rules import GROUND_CONTACT_M, TRACKABLE
from .scene_reserves import Reserves

CONTINUOUS = ('T-PTL', 'T-RCN')

MANAGED = (*CONTINUOUS, *AREA_TASKS, 'T-ASL')
TERMINAL = ('succeeded', 'failed', 'excluded')


def managed_ids(meta):
    return {jid for jid, link in ((meta.get('dual_team') or {}).get('bindings') or {}).items()
            if link.get('members')}


class SceneSchedule:
    def __init__(self, scene, bindings, tasks):
        self.scene = scene
        self.core, self.fleet = scene.core, scene.fleet
        self.bindings = bindings
        self.links = {j: link for j, link in bindings.items() if link['members'] and tasks[j].task_type in MANAGED}
        self.tasks = tasks
        self.pids = {cid: m['pid'] for cid, m in scene.models.items()}
        self.ids = {p: c for c, p in self.pids.items()}
        self.groups = {}
        self.tracks = {}
        self.tracking_subtasks = []
        self.active_tracks = {}
        self.elapsed = dict.fromkeys(self.links, 0)
        self.revisions = dict.fromkeys(self.links, 0)
        self.wait = {}
        self.scripted = {e['target_car_id'] for e in scene.pending if e['effect'] == 'discover'}
        self.layouts = {}
        self.activities = {}
        self.radius = {}
        for jid, link in self.links.items():
            task = tasks[jid]
            if task.task_type in AREA_TASKS:
                kinds = [scene.models[c]['kind'] for c in link['members']]
                self.layouts[jid] = layout(task,kinds,None)
            candidates = list(link['members'])
            if task.params.get('platform_replacement'):
                candidates.extend(c for c in scene.reserve_ids
                                  if scene.models[c]['team_id'] == link.get('team_id', 1))
            if scene.interactions and task.task_type=='T-ASL':
                candidates = [c for c in scene.models if scene.can_damage(c, link['targets'][0])]
            for cid in candidates:
                m = scene.models[cid]
                if task.task_type in CONTINUOUS or scene.interactions:
                    self.radius[jid,cid] = task_radius(task.params, m['kind'], m['sensor_range_m'],
                        can_climb=m['kind'] in ('QUAV','PLANE'), default=35)
        self.reserves = Reserves(self)
        self.order = sorted(self.links, key=lambda j: tasks[j].priority)

    def position(self, cid):
        return self.fleet.platforms[self.pids[cid]]['pos']

    def _notify(self, kind, jid, now, **data):
        self.scene._emit('virtual_' + kind, now, dict(job_id=jid), **data)

    def _sense(self, jid, members, now):
        for target in self.links[jid]['targets']:
            if (target in self.scene.discovered or target in self.scripted
                    or not self.scene._available(target)):
                continue
            pos = self.position(target)
            for cid in members:
                if math.dist(self.position(cid), pos) <= self.radius[jid,cid]:
                    self.scene.discovered.add(target)
                    self._notify('discovered', jid, now, source_car_id=cid, target_car_id=target,
                                 effect='discover', automatic=True)
                    break

    def _release(self, jid, now, success=False):
        # Atomic handover at a whole tick. Motion and range stay with the platform.
        self.fleet.jobs.pop(jid, None)
        job = self.core.jobs[jid]
        commands = self.core._job_active_cmds(jid)
        if commands and not success:
            job.status = 'cancelling'
            job._configuration_cancel = True
        for cmd in commands:
            self.fleet.platforms[cmd.worker_id]['active'] = False
            event = self.fleet._event(self.fleet.commands[cmd.command_id], now,
                'succeeded' if success else 'cancelled', job.work if success else job.progress,
                phase='目标失效' if success else '编组调整')
            self.core.receive(event,now)
        if job.status not in TERMINAL:
            job.status = 'pending'

    def _finish(self, jid, now, success, reason):
        self._release(jid, now, success)
        job = self.core.jobs[jid]
        if job.status == 'succeeded':
            self.core.pending.append(('member_change', jid))
            return
        job.status = 'succeeded' if success else 'failed'
        if success:
            job.progress = job.work
            self.core.succeeded_at[jid] = now
        self.core.record('job_' + job.status, job_id=jid, cause=reason)
        self.core.pending.append(('member_change', jid))

    def _eligible(self, jid, now):
        job = self.core.jobs[jid]
        if job.status in TERMINAL:
            return False
        task = self.tasks[jid]
        states = [self.core.jobs[d].status for d in task.depends_on]
        if any(s in ('failed','excluded') for s in states):
            self._finish(jid, now, False, 'dependency_failed')
            return False
        if task.task_type == 'T-ASL':
            target = self.links[jid]['targets'][0]
            if not self.scene._available(target):
                success = self.scene.health[target] == 0 and bool(self.groups.get(jid))
                self._finish(jid, now, success, 'target_disabled' if success else 'target_unavailable')
                return False
        if now >= job.window[1]:
            self._finish(jid, now, False, 'deadline_expired')
            return False
        return now >= job.window[0] and all(s == 'succeeded' for s in states)

    def update(self, now):
        self.core.advance(now)
        for jid, members in self.groups.items():
            if members:
                self.elapsed[jid] += 1
        busy = {self.ids[cmd.worker_id] for cmd in self.core.active.values()
                if cmd.job_id not in self.links}
        groups, tracks = {}, {}
        ready = [j for j in self.order if self._eligible(j, now)]
        # A matching assignment can take over a capable observer. Keep the
        # observer in its original group while the receiving task lacks quorum.
        transfers = {}
        for jid in ready:
            if self.tasks[jid].task_type != 'T-ASL':
                continue
            target = self.links[jid]['targets'][0]
            for src, pairs in self.tracks.items():
                for cid, old in pairs.items():
                    if old == target and self.scene.can_damage(cid, target):
                        transfers.setdefault(cid, jid)
            for cid in self.groups.get(jid, ()):
                if cid not in self.reserves.members.get(jid, self.links[jid]['members']):
                    transfers.setdefault(cid, jid)
        for jid in ready:
            link = self.links[jid]
            slots = self.reserves.update(jid, busy, now)
            members = [c for c in slots if self.scene._available(c) and c not in busy]
            quorum = (len(link['members'])+1)//2
            if self.tasks[jid].task_type == 'T-ASL':
                members.extend(c for c,j in transfers.items() if j == jid and c not in busy
                               and c not in members and self.scene._available(c))
            else:
                spare = max(0, len(members)-quorum)
                for c in list(members):
                    if spare and c in transfers:
                        members.remove(c)
                        spare -= 1
            requires_ground = (self.tasks[jid].task_type=='T-HLD' and not any(
                self.scene.models[c]['kind'] in ('UGV','TANK') for c in members))
            if len(members) < quorum or requires_ground:
                if self.wait.get(jid) != len(members):
                    self._notify('waiting', jid, now, available=len(members), required=quorum)
                self.wait[jid] = len(members)
                continue
            self.wait.pop(jid, None)
            groups[jid] = members
            busy.update(members)
        for c, jid in transfers.items():
            if jid not in groups and c not in busy and self.scene._available(c):
                for j in groups:
                    if c in self.reserves.members.get(j, self.links[j]['members']):
                        groups[j].append(c)
                        busy.add(c)
                        break
        active_targets = {self.links[j]['targets'][0] for j in groups
                          if self.tasks[j].task_type == 'T-ASL'}
        taken = set()
        for jid, members in groups.items():
            if self.tasks[jid].task_type not in CONTINUOUS:
                continue
            if not self.scene.interactions:
                self._sense(jid, members, now)
            pairs = tracks[jid] = {}
            previous = dict(self.tracks.get(jid, {}))
            for cid in members:
                old = self.reserves.predecessor.get(cid)
                if old in previous:
                    previous[cid] = previous[old]
            capacity = len(members) - (len(self.links[jid]['members'])+1)//2
            for target in sorted(self.links[jid]['targets'], key=lambda c: c not in previous.values()):
                if (len(pairs) >= capacity or target not in self.scene.discovered
                        or target in taken or not self.scene._available(target)
                        or self.scene.models[target]['kind'] not in TRACKABLE):
                    continue
                candidates = [c for c in members if c not in pairs and
                              (target not in active_targets or not self.scene.can_damage(c, target))]
                if target in active_targets:
                    candidates = [c for c in candidates if previous.get(c) == target]
                if not candidates:
                    continue
                cid = min(candidates, key=lambda c: previous.get(c) != target)
                pairs[cid] = target
                taken.add(target)
        for jid in self.links:
            old, new = self.groups.get(jid, []), groups.get(jid, [])
            before, after = self.tracks.get(jid, {}), tracks.get(jid, {})
            if old == new and before == after:
                continue
            for c,t in before.items():
                if after.get(c) != t:
                    record = self.active_tracks.pop((jid, c))
                    destination = transfers.get(c)
                    if destination and c in groups.get(destination, ()):
                        reason = 'transferred'
                        record['next_job_id'] = destination
                    elif not self.scene._available(t):
                        reason = 'target_unavailable'
                    elif self.core.jobs[jid].status in TERMINAL:
                        reason = 'task_finished'
                    else:
                        reason = 'regroup'
                    record.update(end_s=now, reason=reason)
                    self._notify('track_end', jid, now, source_car_id=c, target_car_id=t,
                                 subtask_id=record['subtask_id'], reason=reason)
                    if self.scene.interactions:
                        self._notify('interaction_end', jid, now, source_car_id=c, target_car_id=t, reason=reason)
                        if c in new and c not in after:
                            self._notify('resume', jid, now, source_car_id=c, phase='恢复作业')
            for c,t in after.items():
                if before.get(c) != t:
                    subtask_id = f'{jid}-track-{c}-{t}-{now}'
                    record = dict(subtask_id=subtask_id, job_id=jid, source_car_id=c,
                                  target_car_id=t, start_s=now, end_s=None)
                    self.active_tracks[jid, c] = record
                    self.tracking_subtasks.append(record)
                    if self.scene.interactions:
                        self._notify('interaction_start', jid, now, source_car_id=c, target_car_id=t)
                    self._notify('tracking', jid, now, source_car_id=c, target_car_id=t,
                                 subtask_id=subtask_id)
            if old != new:
                activity = self.activities.pop(jid,None)
                if activity and self.tasks[jid].params.get('platform_replacement'):
                    self.reserves.keep_slots(jid, activity)
                self._release(jid, now)
                self.core.pending.append(('member_change', jid))
            elif jid in self.fleet.jobs:
                runner = self.fleet.jobs[jid].get('bh_runner')
                if runner:
                    runner.behavior.reset_primary(after)
            if new:
                self.revisions[jid] += 1
                self._notify('regroup', jid, now, members=list(new),
                             tracking=dict(after), revision=self.revisions[jid])
        self.groups, self.tracks = groups, tracks
        if self.scene.interactions:
            self.scene.interactions.release(now)

    def merge(self, assignments, now, plan, platforms):
        from dataclasses import replace
        from .model import Assignment as Slot
        slots = []
        ids = {100+p.robot_id:p for p in platforms}
        ids.update(self.scene.red_members)
        used = {self.pids[c] for group in self.groups.values() for c in group}
        assignments[:] = [a for a in assignments if not used.intersection(a.pids)]
        for jid, group in self.groups.items():
            job = self.core.jobs[jid]
            if job.status != 'pending':
                continue
            job.crew = len(group)
            end = job.window[1]
            if self.tasks[jid].task_type != 'T-ASL':
                end = min(end, now+math.ceil(duration(self.tasks[jid]))-self.elapsed[jid])
            else:
                job.pos = tuple(self.position(self.links[jid]['targets'][0]))
            task = self.tasks[jid]
            for cid in group:
                p = ids[cid]
                target = self.tracks.get(jid, {}).get(cid)
                if task.task_type == 'T-ASL':
                    target = self.links[jid]['targets'][0]
                geometry = dict(point=list(self.position(target))) if target else task.target
                slots.append(Slot(p.unit_id, f'{jid}-C{cid}', jid, task.task_type, geometry,
                    now, end, job.window[0], job.window[1], list(task.depends_on), [],
                    robot_id=self.core.platforms[self.pids[cid]].robot_no, role=f'scene:{cid}', altitude_m=p.altitude_m,
                    topic=self.core.platforms[self.pids[cid]].topic))
            assignments.append(Assignment(jid, [self.pids[c] for c in group], now, end,
                                          dur=end-now, seq=now, coord='scene'))

        return replace(plan, assignments=[*plan.assignments, *slots])

    def report(self):
        return {j:dict(status=self.core.jobs[j].status, active_s=self.elapsed[j],
                       members=self.groups.get(j, []), tracking=self.tracks.get(j, {}),
                       revisions=self.revisions[j]) for j in self.links}


class SceneBehavior(Behavior):
    """Delegate the main activity to the ordinary template, overlay local roles."""
    continuous = True
    kind = 'scene'
    label = '双边演示'

    def __init__(self, job, nav, pids, schedule, origin):
        params = dict(job.get('_behavior') or {})
        super().__init__(job, nav, pids, params)
        self.job = job
        self.schedule = schedule
        self.task = schedule.tasks[self.job_id]
        # Local assault events use task radii directly. Carry the same
        # display settings into the replay structure for each participant.
        for key in ('sensor_radius_mode', 'sensor_radius_by_class_m'):
            if key in self.task.params:
                self.params[key] = self.task.params[key]
        self.duration = duration(self.task)
        self.turning = set()
        self.activity = Activity(self) if self.task.task_type in AREA_TASKS else None
        if self.activity:
            self.params.pop('area',None)
            self.params.pop('defense_area',None)
        self.primary = None
        self.start = schedule.elapsed[self.job_id]
        self.origin = origin
        self.reset_primary(schedule.tracks.get(self.job_id, {}))

    def reset_primary(self, tracks):
        self.pairs = {self.schedule.pids[c]:t for c,t in tracks.items()}
        self.tracking_pids = frozenset(self.pairs)
        self.primary = None

    def scene_structure(self):
        targets = self.schedule.links[self.job_id]['targets']
        info = dict(type=self.job['type'], area=self.params.get('area'), scene_targets=targets,
                    air_pids=[p for p in self.pids if self.platform_caps[p]['can_climb']])
        if self.activity:
            info.update(self.activity.structure())
        if self.task.task_type == 'T-ASL':
            info['site'] = list(self.schedule.position(targets[0]))
        elif self.task.task_type == 'T-PTL' and self.params.get('waypoints'):
            info['loop'] = self.params['waypoints']
        for key in ('coverage_target', 'cell_size_m'):
            if key in self.params:
                info[key] = self.params[key]
        return info

    def debug(self):
        return self.primary.debug() if self.primary else {}

    def progress_frac(self):
        if self.done:
            return 1.
        if self.task.task_type == 'T-ASL':
            target = self.schedule.links[self.job_id]['targets'][0]
            return 1 - self.schedule.scene.health[target]/2
        return min(.999, (self.start+self.t)/self.duration)

    def _main(self, poses, t, dt):
        members = [p for p in self.pids if p not in self.pairs]
        if self.primary is None:
            params = dict(self.params)
            for key in ('tracking_target','observation_target','relay_target'):
                params.pop(key, None)
            if self.task.task_type == 'T-RCN' and params.get('area'):
                starts = list((params.get('search_points_by_role') or {}).values())
                params['search_starts'] = {p:starts[i] if i < len(starts) else poses[p][:2]
                                           for i,p in enumerate(members)}
            job = dict(self.job, _behavior=params)
            self.primary = make_behavior(job, self.nav, members)
            self.primary.speeds = {p:self.speeds[p] for p in members}
            self.primary.set_platform_caps({p:self.platform_caps[p] for p in members})
            self.epoch = t
        b = self.primary
        b.current_altitudes = self.current_altitudes
        b.current_speeds = self.current_speeds
        b.station_holds = self.station_holds
        b._effective_targets = self._effective_targets
        out = b.step({p:poses[p] for p in members}, t-self.epoch, dt)
        self._events.extend(e for e in b.drain() if e['kind'] not in
                            ('behavior_complete','behavior_result','report_sent'))
        if out.get('done'):
            self.primary = None
        return out

    def step(self, poses, t, dt):
        self.t = t+dt
        if self.activity:
            out = self.activity.step(poses,t,dt)
            self.phase = out['phase']
            if self.start+self.t >= self.duration-1e-6:
                self._finish('duration_elapsed')
            out.update(done=self.done)
            return out
        if self.task.task_type == 'T-ASL':
            target = self.schedule.links[self.job_id]['targets'][0]
            point = self.schedule.position(target)
            self.phase = '接近对方平台'
            targets = {}
            for pid in self.pids:
                pos = poses[pid][:2]
                # Ground members keep their own pose on contact. Aircraft retain
                # continuous motion through the existing flight controller.
                if not self.platform_caps[pid]['can_climb'] and math.dist(pos, point) <= GROUND_CONTACT_M:
                    targets[pid] = pos
                else:
                    targets[pid] = point
            actions = self.schedule.scene.interactions
            if actions and any(self.schedule.ids[p] in actions.current for p in self.pids):
                self.phase = '独立交互'
            return dict(targets=targets, phase=self.phase, done=self.done)
        else:
            followers = self.pairs
            out = self._main(poses, t, dt)
            self.phase = '持续巡逻' if self.task.task_type == 'T-PTL' else '持续侦察'
            if followers:
                self.phase += ' · 跟踪 ' + '、'.join(map(str, followers.values()))
            if self.start+self.t >= self.duration-1e-6:
                self._finish('duration_elapsed')
        for pid, cid in followers.items():
            model = self.schedule.scene.models[cid]
            x,y = self.schedule.position(cid)
            air = self.platform_caps[pid]['can_climb']
            # Animated relative offsets use only the local scene clock.
            phase = (self.origin+t)*.5 + self.pids.index(pid)*2
            if air:
                offset = (12*math.cos(phase),12*math.sin(phase))
            else:
                offset = (10*math.sin(phase*.5), 10*(abs(phase%4-2)-1))
            out['targets'][pid] = (x+offset[0],y+offset[1])
            key = 'air_speed_scale' if air else 'speed_scale'
            out.setdefault(key,{})[pid] = min(1., max(.6, 1.05*model['speed_mps']/self.speeds[pid]))
        out.update(phase=self.phase, done=self.done)
        return out
