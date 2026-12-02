"""Serve only versioned runtime assets and authored 3D presentation modules."""
import json
import mimetypes
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def map_binding(geometry):
    """Reuse original meshes only for an exactly matching frozen map geometry."""
    try:
        return _map_binding(geometry)
    except (OSError, ValueError, KeyError):
        # A missing optional 3D package must not break ordinary 2D run loading.
        return None


def _map_binding(geometry):
    from interop.urban_maps import _map_items
    map_id = geometry.get('id') or geometry.get('map_id')
    if map_id not in ('overture_full', 'overture_local'):
        return None
    canonical = _map_items(map_id)
    keys = ('buildings', 'roads', 'surfaces', 'obstacles', 'bounds', 'scale', 'offset')
    if any(geometry.get(key) != canonical.get(key) for key in keys):
        return None
    manifest = json.loads(resource('/assets3d/manifest.json')[0])
    source = ROOT / 'interop/urban_maps/overture_local/map.json'
    if hashlib.sha256(source.read_bytes()).hexdigest() != manifest['provenance']['shared_map_sha256']:
        return None
    from interop.urban_maps import load_map
    provenance = load_map(map_id).get('provenance', {})
    if provenance.get('source_package_sha256') != manifest['provenance']['shared_source_package_sha256']:
        return None
    return manifest['maps']['full' if map_id == 'overture_full' else 'local']


def city_view():
    from interop.urban_maps import _map_items
    geometry = _map_items('overture_full')
    return dict(geometry=geometry, asset=map_binding(geometry))


def resource(url):
    if url.startswith('/scene3d/'):
        base = ROOT / 'workbench/scene3d'
        relative = url[len('/scene3d/'):]
    elif url.startswith('/assets3d/'):
        config = json.loads((ROOT.parent / 'configs/visualization3d/build.json').read_text(encoding='utf8'))
        base = ROOT.parent / config['runtime_bundle']
        relative = url[len('/assets3d/'):]
    else:
        raise FileNotFoundError(url)
    base = base.resolve()
    target = (base / relative).resolve()
    if base not in target.parents or not target.is_file():
        raise FileNotFoundError(url)
    mime = {'.mjs':'text/javascript', '.glb':'model/gltf-binary',
            '.json':'application/json', '.css':'text/css'}.get(target.suffix)
    return target.read_bytes(), mime or mimetypes.guess_type(target.name)[0] or 'application/octet-stream'
