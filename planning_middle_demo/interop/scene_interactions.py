"""Deterministic scene-only animation events. No device or command outputs."""
import math

from .scene_activity import AREA_TASKS
from .scene_rules import GROUND_CONTACT_M


class Interactions:
    def __init__(self, scene):
        self.scene = scene
        self.current = {}
        self.excursions = {}
        self.cooldown = {}
        self.hidden = {}
        self.deferred = {}
        self.sequence = 0

    def _effect(self, jid, now, source, target, effect, impacts=None):
        self.sequence += 1
        event = dict(event_id=f'A{self.sequence}',source_car_id=source,target_car_id=target,
                     effect=effect,job_id=jid,automatic=True)
        row = self.scene.task_events.setdefault(jid,dict(configured=0,triggered=0))
        if self.scene._settle(event,now,impacts):
            row['triggered'] += 1
            if not self.scene._available(target):
                self.hidden[target] = now + 1

    def _end(self, cid, now, reason):
        item = self.current.pop(cid)
        self.excursions.pop(cid,None)
        self.cooldown[cid] = now + 4
        if reason in ('offset_limit', 'scene_timeout'):
            self.deferred[item['job_id'],item['target']] = self.scene.schedule.position(item['target'])
        schedule = self.scene.schedule
        activity = schedule.activities.get(item['job_id'])
        if activity and schedule.pids[cid] in activity.ground:
            activity.arrived.discard(schedule.pids[cid])
            activity.returning.add(schedule.pids[cid])
        schedule._notify('interaction_end',item['job_id'],now,source_car_id=cid,
                         target_car_id=item['target'],reason=reason)
        if (self.scene._available(cid) and cid in schedule.groups.get(item['job_id'],())
                and schedule.tasks[item['job_id']].task_type in AREA_TASKS):
            schedule._notify('resume',item['job_id'],now,source_car_id=cid,
                             phase=item['resume'])

    def release(self, now):
        s = self.scene.schedule
        for cid,item in list(self.current.items()):
            if (cid not in s.groups.get(item['job_id'],()) or
                    (s.tasks[item['job_id']].task_type in AREA_TASKS and item['job_id'] not in s.activities)):
                self._end(cid,now,'task_released')
        for cid,end in list(self.hidden.items()):
            if end<=now:
                self.scene._emit('virtual_disappeared',now,dict(pid=s.pids[cid],target_car_id=cid))
                del self.hidden[cid]

    def _assault(self, jid, target, distances, now, shots, replies):
        # A separate clip clock per participant, independent of group arrival.
        scene = self.scene
        schedule = scene.schedule
        for distance, cid in distances:
            if not scene.can_damage(cid, target):
                continue
            pid = schedule.pids[cid]
            radius = (schedule.radius[jid, cid] if scene.models[cid]['kind'] == 'PLANE'
                      else GROUND_CONTACT_M)
            if distance > radius or not scene.fleet.platforms[pid].get('active'):
                if cid in self.current:
                    self._end(cid, now, 'out_of_range')
                continue
            if cid not in self.current:
                self.current[cid] = dict(job_id=jid, target=target, start=now)
                for phase in ('interaction_start', 'interaction_active'):
                    schedule._notify(phase, jid, now, source_car_id=cid, target_car_id=target)
            age = now - self.current[cid]['start']
            if age % 2 == 0:
                shots[cid] = (jid, target)
            elif scene.can_damage(target, cid):
                replies.setdefault(target, (jid, cid))

    def _resolve_frame(self, now, shots, replies):
        # Record all simultaneous animations before applying the frame's impacts.
        impacts = []
        for cid, (jid, target) in (replies | shots).items():
            self._effect(jid, now, cid, target, 'hit', impacts)
        for event in impacts:
            self.scene.apply_impact(event, now)
            target = event['target_car_id']
            if self.scene.health[target] == 0:
                self.hidden[target] = now + 1

    def advance(self, now):
        scene = self.scene
        s = scene.schedule
        points = {c:s.position(c) for c in scene.models if scene._available(c)}
        shots, replies = {}, {}
        occupied = {item['target'] for item in self.current.values()
                    if s.tasks[item['job_id']].task_type in AREA_TASKS}
        for jid,group in s.groups.items():
            task = s.tasks[jid]
            job = scene.core.jobs[jid]
            if job.status in ('succeeded','failed','excluded') or now >= job.window[1]:
                continue
            typ = task.task_type
            activity = s.activities.get(jid)
            if typ in AREA_TASKS and not activity:
                continue
            for target in s.links[jid]['targets']:
                if target not in points:
                    continue
                distances = [(math.dist(points[c],points[target]),c) for c in group
                             if c in points and scene.models[c]['team_id']!=scene.models[target]['team_id']]
                visible = [(d,c) for d,c in distances if d<=s.radius[jid,c]]
                if visible and target not in scene.discovered:
                    self._effect(jid,now,min(visible)[1],target,'discover')
                if typ == 'T-ASL':
                    self._assault(jid, target, distances, now, shots, replies)
                    continue
                # Patrol and recon keep their observation subtask until handover.
                if not visible:
                    self.deferred.pop((jid, target), None)
                    continue
                if typ in ('T-PTL','T-RCN') or target in occupied:
                    continue
                # A stationary contact outside the animation envelope should
                # not cause repeated departures from the same marker.
                key = (jid, target)
                if key in self.deferred:
                    if math.dist(points[target], self.deferred[key]) < 1.:
                        continue
                    del self.deferred[key]
                candidates = []
                for d,c in distances:
                    if c in self.current or now<self.cooldown.get(c,0) or not scene.can_damage(c, target):
                        continue
                    pid = s.pids[c]
                    if activity and pid not in activity.arrived:
                        continue
                    if activity and activity.hold and pid not in activity.posts:
                        continue
                    if scene.models[c]['kind']=='PLANE' and (d,c) not in visible:
                        continue
                    candidates.append((d,c))
                if not candidates:
                    continue
                _,cid = min(candidates)
                self.current[cid] = dict(job_id=jid,target=target,start=now,
                    origin=points[cid],resume={'T-HLD':'返回原点位','T-SEC':'恢复巡游'}.get(typ,'继续任务'))
                occupied.add(target)
                s._notify('interaction_start',jid,now,source_car_id=cid,target_car_id=target)
        if shots or replies:
            self._resolve_frame(now, shots, replies)
        for cid,item in list(self.current.items()):
            jid,target = item['job_id'],item['target']
            if not scene._available(cid) or not scene._available(target):
                self._end(cid,now,'platform_unavailable')
                continue
            if s.tasks[jid].task_type == 'T-ASL':
                continue
            pid = s.pids[cid]
            activity = s.activities.get(jid)
            air = scene.models[cid]['kind']=='PLANE'
            age = now-item['start']
            a,b = points[cid],points[target]
            d = math.dist(a,b)
            visible = any(c in points and math.dist(points[c], b) <= s.radius[jid,c]
                          for c in s.groups[jid])
            if age>=12 or not visible:
                self._end(cid,now,'scene_timeout' if age>=12 else 'out_of_view')
                continue
            # Local contact animation. Ground actors always return to their
            # original marker or loop cursor when this short clip ends.
            if activity and not air:
                limit = 10 if activity.hold else 20
                if activity.offset(pid,a)>=limit:
                    self._end(cid,now,'offset_limit')
                    continue
                if d > GROUND_CONTACT_M:
                    origin = activity.posts[pid] if activity.hold else item['origin']
                    delta = math.dist(origin,b)
                    span = max(0,delta-6)
                    if activity.hold:
                        span = min(span,limit)
                    else:
                        # Bound the animation by distance to the polygon, including
                        # the initial inside offset when moving across an edge.
                        span = min(span, limit+activity.offset(pid,origin))
                    def point(distance):
                        u = distance/max(delta,1e-6)
                        return tuple(x+u*(y-x) for x,y in zip(origin,b))
                    if not activity.hold and activity.offset(pid,point(span))>limit:
                        lo,hi = 0.,span
                        for _ in range(10):
                            mid = (lo+hi)/2
                            if activity.offset(pid,point(mid))<=limit:
                                lo = mid
                            else:
                                hi = mid
                        span = lo
                    self.excursions[cid] = point(span)
                    if math.dist(a,self.excursions[cid])<.6:
                        self._end(cid,now,'offset_limit')
                    continue
                self.excursions[cid] = a
            if not air and d > GROUND_CONTACT_M:
                continue
            if 'contact' not in item:
                item['contact'] = now
                s._notify('interaction_active',jid,now,source_car_id=cid,target_car_id=target)
            frame = now-item['contact']
            if frame in (1,3):
                self._effect(jid,now,cid,target,'hit')
            elif frame==2 and scene.can_damage(target, cid):
                self._effect(jid,now,target,cid,'hit')
            if not scene._available(cid) or not scene._available(target) or frame>=4:
                self._end(cid,now,'platform_unavailable' if frame<4 else 'complete')
