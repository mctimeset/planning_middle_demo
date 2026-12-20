"""Write plain command files atomically with bounded JSON encoding buffers."""
from contextlib import contextmanager
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

NAMES = frozenset(('motion_commands.json', 'motion_commands.csv', 'ue5_motion_commands.json'))


@contextmanager
def output(path):
    temporary = NamedTemporaryFile(mode='w', dir=path.parent, suffix='.part', delete=False,
                                  encoding='utf8', newline='', buffering=256*1024)
    stage = Path(temporary.name)
    try:
        with temporary as stream:
            yield stream
        stage.replace(path)
    finally:
        stage.unlink(missing_ok=True)


def write_plan(path, data):
    with output(path) as stream:
        # Bound temporary strings even for long multi-platform recordings.
        header = {k: v for k, v in data.items() if k != 'commands'}
        encode = json.JSONEncoder(ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode
        stream.write(encode(header)[:-1] + (',' if header else '') + '"commands":[')
        rows = data['commands']
        for i in range(0, len(rows), 1024):
            if i:
                stream.write(',')
            stream.write(encode(rows[i:i+1024])[1:-1])
        stream.write(']}')
