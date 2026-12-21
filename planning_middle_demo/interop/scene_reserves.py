"""Exclusive reserve slots for locally simulated scene tasks."""

from collections import defaultdict


def pool(spec, blue, red_configs, tasks):
    bindings = spec.get('bindings', {})
    if not any(tasks[jid].params.get('platform_replacement') for jid in bindings):
        return ()
    assigned = {cid for link in bindings.values() for cid in link['members']}
    idle = [100 + p.robot_id for p in blue]
    idle.extend(row['car_id'] for row in red_configs if row['behavior'] == 'hold')
    return tuple(cid for cid in sorted(idle) if cid not in assigned)


class Reserves:
    def __init__(self, schedule):
        self.schedule = schedule
        self.by_class = defaultdict(list)
        self.members = {}
        self.used = set()
        self.reported = set()
        self.prior_slots = defaultdict(dict)
        self.predecessor = {}
        for cid in schedule.scene.reserve_ids:
            model = schedule.scene.models[cid]
            self.by_class[model['team_id'], model['kind']].append(cid)

    def update(self, jid, busy, now):
        s = self.schedule
        link = s.links[jid]
        members = self.members.setdefault(jid, list(link['members']))
        previous = s.groups.get(jid, ())
        if not s.tasks[jid].params.get('platform_replacement') or not previous:
            return members
        activity = s.activities.get(jid)
        for index, old in enumerate(members):
            if old not in previous or s.scene._available(old):
                continue
            model = s.scene.models[old]
            choices = self.by_class[model['team_id'], model['kind']]
            new = next((cid for cid in choices if cid not in self.used and cid not in busy
                        and s.scene._available(cid)
                        and not s.fleet.platforms[s.pids[cid]].get('active')), None)
            if new is None:
                if (jid, old) not in self.reported:
                    self.reported.add((jid, old))
                    s._notify('replacement_unavailable', jid, now, source_car_id=old,
                              slot=index+1, platform_class=model['kind'], reason='no_available_reserve')
                continue
            members[index] = new
            self.used.add(new)
            self.predecessor[new] = old
            # Keep physical poses with their entities. Carry only logical slot data.
            if activity:
                pid = s.pids[old]
                slot = self.prior_slots[jid].pop(pid, {})
                if pid in activity.posts:
                    slot['post'] = activity.posts[pid]
                if pid in activity.offsets:
                    slot['offset'] = activity.offsets[pid]
                self.prior_slots[jid][s.pids[new]] = slot
            s._notify('replaced', jid, now, source_car_id=old, target_car_id=new,
                      old_pid=s.pids[old], new_pid=s.pids[new], slot=index+1,
                      platform_class=model['kind'])
        return members

    def keep_slots(self, jid, activity):
        saved = self.prior_slots[jid]
        for pid, point in activity.posts.items():
            saved.setdefault(pid, {})['post'] = point
        for pid, offset in activity.offsets.items():
            saved.setdefault(pid, {})['offset'] = offset
