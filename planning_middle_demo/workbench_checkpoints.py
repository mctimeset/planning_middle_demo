"""Indexed editor state for completed runs. Only JSON data crosses processes."""
import json
import logging
import zlib
from collections import OrderedDict
from threading import Lock
from types import SimpleNamespace

BLOCK = 30
INDEX = '.editor-index.json'
DATA = '.editor-states.z'
_CACHE = OrderedDict()
_LOCK = Lock()


def signature(directory):
    return [(s.st_size, s.st_mtime_ns) for s in
            ((directory / name).stat() for name in ('.replay_seed.json', 'trace.jsonl', 'desktop_input.json')
             if name != 'desktop_input.json' or (directory / name).is_file())]


def cached(key, compute):
    # Cache serialized values: feedback decoration must never alter a future read.
    with _LOCK:
        data = _CACHE.get(key)
        if data is not None:
            _CACHE.move_to_end(key)
    if data is not None:
        return json.loads(data)
    result = compute()
    data = json.dumps(result, ensure_ascii=False, separators=(',', ':')).encode()
    if len(data) <= 4*1024*1024:
        with _LOCK:
            _CACHE[key] = data
            while len(_CACHE) > 12 or sum(map(len, _CACHE.values())) > 16*1024*1024:
                _CACHE.popitem(last=False)
    return result


def tick_state(core, fleet):
    units = []
    for pid, p in core.platforms.items():
        state = fleet.platforms.get(pid, {})
        units.append((pid, p.robot_no, list(state.get('pos', p.pos)), state.get('yaw', p.yaw),
                      state.get('battery', p.battery), p.alive, state.get('z')))
    return dict(units=units, jobs=[(j.job_id, j.status) for j in core.jobs.values()],
                active=[(c.job_id, c.worker_id, max(c.expected_end_sim_s, getattr(core, 'dynamic_ends', {}).get(c.command_id, 0)))
                        for c in core.active.values()],
                deleted=sorted(core.deleted_job_ids), objective=core.custom_planner.objective)


def restore(editor, state, tick):
    platforms, report = {}, dict(platforms=[], jobs=[])
    for pid, number, pos, yaw, battery, alive, z in state['units']:
        platforms[pid] = SimpleNamespace(pos=pos, yaw=yaw, battery=battery, alive=alive)
        row = dict(pid=pid, robot_no=number)
        if z is not None:
            row['z'] = z
        report['platforms'].append(row)
    report['jobs'] = [dict(job_id=j, status=s) for j,s in state['jobs']]
    active = {i:SimpleNamespace(job_id=j, worker_id=p, expected_end_sim_s=end, command_id=i)
              for i,(j,p,end) in enumerate(state['active'])}
    core = SimpleNamespace(platforms=platforms, active=active, deleted_job_ids=state['deleted'],
                           custom_planner=SimpleNamespace(objective=state['objective']))
    return editor._edit_config(core, SimpleNamespace(platforms={}), tick+1, report)


class EditorIndex:
    def __init__(self, directory):
        self.directory = directory
        self.pending = []
        self.blocks = []
        self.disabled = False
        self.revisions = {}

    def _append(self, data):
        packed = zlib.compress(json.dumps(data, ensure_ascii=False, allow_nan=False,
                               separators=(',', ':')).encode(), 1)
        with (self.directory / DATA).open('ab') as stream:
            offset = stream.tell()
            stream.write(packed)
        return offset, len(packed)

    def record(self, core, fleet, tick, scenario, revision=0):
        if self.disabled:
            return
        try:
            if revision and revision not in self.revisions:
                self.revisions[revision] = self._append(scenario['_meta']['interop'])
            self.pending.append([tick, revision, tick_state(core, fleet)])
            if len(self.pending) == BLOCK:
                self.blocks.append(self._append(self.pending))
                self.pending.clear()
        except (ValueError, TypeError, OSError, AttributeError, KeyError):
            self.disabled = True
            logging.warning('配置索引不可用，沿用回放恢复', exc_info=True)

    def finish(self):
        if self.disabled:
            return
        try:
            if self.pending:
                self.blocks.append(self._append(self.pending))
            index = dict(version=1, source=signature(self.directory),
                         blocks=self.blocks, revisions=self.revisions)
            (self.directory / INDEX).write_text(json.dumps(index), encoding='utf8')
        except (OSError, ValueError, TypeError):
            logging.warning('配置索引保存失败，沿用回放恢复', exc_info=True)


def lookup(directory, tick, editor):
    if not (directory / INDEX).is_file():
        return None
    try:
        index = json.loads((directory / INDEX).read_bytes())
        if index['version'] != 1 or [list(pair) for pair in signature(directory)] != index['source']:
            return None
        with (directory / DATA).open('rb') as stream:
            def read(pair):
                offset, size = pair
                if offset < 0 or not 0 < size <= 32*1024*1024:
                    raise ValueError('配置索引范围错误')
                stream.seek(offset)
                decoder = zlib.decompressobj()
                data = decoder.decompress(stream.read(size), 64*1024*1024)
                if not decoder.eof:
                    raise ValueError('配置块不完整')
                return json.loads(data)
            at, revision, state = read(index['blocks'][tick//BLOCK])[tick%BLOCK]
            if at != tick:
                return None
            if revision:
                editor.scenario['_meta']['interop'] = read(index['revisions'][str(revision)])
        return restore(editor, state, tick)
    except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError, zlib.error, OverflowError):
        return None
