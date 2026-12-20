"""Checked, non-executable navigation cache shared by worker processes."""
import hashlib
import json
import marshal
import os
from pathlib import Path
import sys
from uuid import uuid4
import zlib

FORMAT = 1
MAGIC = b'MARLNAV1'
MAX_BYTES = 128*1024*1024
MAX_ENTRIES = 128


def identity(kind, evidence, implementations=()):
    code=[hashlib.sha256(marshal.dumps(getattr(function, '__wrapped__', function).__code__)).hexdigest()
          for function in implementations]
    return hashlib.sha256(json.dumps([FORMAT,sys.implementation.cache_tag,kind,evidence,code],
        sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')).hexdigest()


def directory():
    configured=os.environ.get('MARL_NAV_CACHE_DIR')
    if configured == 'off':
        return None
    return Path(configured) if configured else Path(__file__).resolve().parents[2]/'.work/cache/navigation/v1'


def read(key, *, group=None):
    root=directory()
    if root is None:
        return None
    try:
        if group:
            root = root / group
        path=root/(key+'.navz')
        if path.stat().st_size > MAX_BYTES:
            return None
        raw=path.read_bytes()
        if raw[:8]!=MAGIC:
            return None
        decoder=zlib.decompressobj()
        payload=decoder.decompress(raw[40:],MAX_BYTES+1)
        if len(payload)>MAX_BYTES or not decoder.eof or decoder.unused_data:
            return None
        if hashlib.sha256(payload).digest()!=raw[8:40]:
            return None
        document=json.loads(payload)
        return document['data'] if document['key']==key and document['format']==FORMAT else None
    except (OSError,ValueError,KeyError,zlib.error):
        return None


def write(key, data, *, group=None):
    root=directory()
    if root is None:
        return
    temporary=None
    try:
        if group:
            root = root / group
        root.mkdir(parents=True,exist_ok=True)
        payload=json.dumps(dict(format=FORMAT,key=key,data=data),
                           separators=(',',':'),allow_nan=False).encode('utf-8')
        if len(payload)>MAX_BYTES:
            return
        # Keep staging names shorter than the final key on long Windows paths.
        temporary=root/(uuid4().hex+'.tmp')
        temporary.write_bytes(MAGIC+hashlib.sha256(payload).digest()+zlib.compress(payload,1))
        os.replace(temporary,root/(key+'.navz'))
        # A full cache must keep admitting new maps. Only rotate our own
        # hashed entries; never touch arbitrary files in a configured directory.
        entries = [p for p in root.glob('*.navz') if len(p.stem)==64
                   and all(c in '0123456789abcdef' for c in p.stem) and not p.is_symlink()]
        if len(entries) > MAX_ENTRIES:
            for old in sorted(entries, key=lambda p:p.stat().st_mtime_ns)[:-MAX_ENTRIES]:
                with old.open('rb') as stream:
                    owned = stream.read(8) == MAGIC
                if owned and old.stem != key:
                    old.unlink(missing_ok=True)
    except (OSError,ValueError):
        pass  # An unavailable optional cache never changes routing results.
    finally:
        if temporary is not None:
            try:temporary.unlink(missing_ok=True)
            except OSError:pass
