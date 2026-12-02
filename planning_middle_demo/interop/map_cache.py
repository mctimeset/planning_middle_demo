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


def identity(kind, evidence, implementations=()):
    code=[hashlib.sha256(marshal.dumps(function.__code__)).hexdigest()
          for function in implementations]
    return hashlib.sha256(json.dumps([FORMAT,sys.implementation.cache_tag,kind,evidence,code],
        sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')).hexdigest()


def directory():
    configured=os.environ.get('MARL_NAV_CACHE_DIR')
    if configured == 'off':
        return None
    return Path(configured) if configured else Path(__file__).resolve().parents[2]/'.work/cache/navigation/v1'


def read(key):
    root=directory()
    if root is None:
        return None
    try:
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


def write(key, data):
    root=directory()
    if root is None:
        return
    temporary=None
    try:
        root.mkdir(parents=True,exist_ok=True)
        payload=json.dumps(dict(format=FORMAT,key=key,data=data),
                           separators=(',',':'),allow_nan=False).encode('utf-8')
        if len(payload)>MAX_BYTES:
            return
        # Bounded storage: stale entries can be explicitly cleared without
        # touching source, published assets or run records.
        if not (root/(key+'.navz')).exists() and len(list(root.glob('*.navz')))>=128:
            return
        temporary=root/(key+'.'+uuid4().hex+'.tmp')
        temporary.write_bytes(MAGIC+hashlib.sha256(payload).digest()+zlib.compress(payload,1))
        os.replace(temporary,root/(key+'.navz'))
    except (OSError,ValueError):
        pass  # An unavailable optional cache never changes routing results.
    finally:
        if temporary is not None:
            try:temporary.unlink(missing_ok=True)
            except OSError:pass
