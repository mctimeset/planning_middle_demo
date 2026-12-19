"""Worker-local timings. Nested intervals are reported independently."""
from contextvars import ContextVar
from functools import wraps
from time import perf_counter

_active = ContextVar('worker_performance', default=None)


def timed(name):
    def decorate(function):
        @wraps(function)
        def call(*args, **kwargs):
            stats = _active.get()
            if stats is None:
                return function(*args, **kwargs)
            start = perf_counter()
            try:
                return function(*args, **kwargs)
            finally:
                item = stats.setdefault(name, dict(calls=0, seconds=0.0))
                item['calls'] += 1
                item['seconds'] += perf_counter() - start
        return call
    return decorate


def measure(worker):
    @wraps(worker)
    def run(out, **kwargs):
        import logging
        from workbench_live import write_json
        stats = {}
        token = _active.set(stats)
        try:
            return worker(out, **kwargs)
        finally:
            _active.reset(token)
            try:
                write_json(out / 'performance.json', stats)
            except OSError:
                logging.warning('无法保存本轮性能记录', exc_info=True)
    return run
