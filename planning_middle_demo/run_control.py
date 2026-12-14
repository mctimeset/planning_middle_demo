"""Cooperative termination requests shared by the workbench and workers."""
from datetime import datetime
import json
import os
from pathlib import Path
from uuid import uuid4


STOP_FILE = 'stop.request'


def stop_path(directory):
    return Path(directory) / STOP_FILE


def request_stop(directory, source='workbench'):
    """Publish one idempotent request without exposing a partial file."""
    directory = Path(directory)
    path = stop_path(directory)
    if path.is_file():
        try:
            payload = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            payload = {}
        return dict(schema='run-stop/v1', request_id=payload.get('request_id'),
                    requested_at=payload.get('requested_at'), source=payload.get('source'),
                    already_requested=True)
    payload = dict(
        schema='run-stop/v1',
        request_id=uuid4().hex,
        requested_at=datetime.now().astimezone().isoformat(timespec='milliseconds'),
        source=source,
    )
    temporary = directory / ('.stop-request-%s.tmp' % uuid4().hex)
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
    try:
        os.replace(temporary, path)
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass
    return dict(payload, already_requested=False)


def read_stop_request(directory):
    path = stop_path(directory)
    if not path.is_file():
        return None
    try:
        value = json.loads(path.read_text(encoding='utf-8'))
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def stop_requested(directory):
    return stop_path(directory).is_file()
