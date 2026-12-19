# -*- coding: utf-8 -*-
"""Map resources, planning constraints and display share native world coordinates."""

from copy import deepcopy
import hashlib
import gzip
import base64
from functools import lru_cache
import json
import math
from pathlib import Path
from typing import Any, Dict, Iterable, List, Sequence, Tuple


MAP_ROOT = Path(__file__).resolve().parent / "urban_maps"
Point = Tuple[float, float]

# Resources declare world bounds; all coordinates use one world frame.
MAP_IDS = tuple(sorted(z.name for z in MAP_ROOT.iterdir() if z.is_dir() and (z/'map.json').is_file()))
if 'overture_full' not in MAP_IDS:MAP_IDS += ('overture_full',)


def _geometry_hash(geometry):
    return hashlib.sha256(json.dumps(geometry, sort_keys=True, ensure_ascii=False,
                                    separators=(',', ':'), allow_nan=False).encode('utf8')).hexdigest()


@lru_cache(maxsize=1)
def _full_snapshot():
    geometry = _map_items('overture_full')
    # Serialize the canonical geometry only once for both the snapshot and its digest.
    payload = json.dumps(geometry, sort_keys=True, ensure_ascii=False,
                         separators=(',', ':'), allow_nan=False).encode('utf8')
    return base64.b64encode(gzip.compress(payload, compresslevel=1, mtime=0)).decode('ascii'), hashlib.sha256(payload).hexdigest()


def map_resource(map_id):
    if map_id == 'overture_full':
        return MAP_ROOT / 'overture_local' / 'full_map.json.gz'
    return MAP_ROOT / map_id / 'map.json'


@lru_cache(maxsize=8)
def load_map(map_id: str) -> Dict[str, Any]:
    """Load one packaged map and validate the fields used by the runtime."""
    if map_id not in MAP_IDS:
        raise FileNotFoundError("未知城市地图：%s" % map_id)
    resource = map_resource(map_id)
    content = resource.read_bytes()
    if resource.suffix == '.gz':
        content = gzip.decompress(content)
    data = json.loads(content.decode('utf-8-sig'))
    from map_coordinates import validate_resource
    data['coordinate_system']=validate_resource(data)
    if map_id == 'overture_full':
        data['runtime'] = dict(grid_cell_m=1.0, grid_margin_m=1.5,
                               grid_max_cells=25000000)
        nodes = {tuple(point) for point in data['nodes']}
        occupied = {(math.floor(point[0]/25), math.floor(point[1]/25)) for point in nodes}
        for road in data['roads']:
            polygon = road['polygon']
            point = tuple(round(sum(vertex[axis] for vertex in polygon)/len(polygon), 3)
                          for axis in (0, 1))
            cell = (math.floor(point[0]/25), math.floor(point[1]/25))
            if cell not in occupied:
                nodes.add(point)
                occupied.add(cell)
        data['nodes'] = [list(point) for point in sorted(nodes)]
    if (
        data.get("schema") not in ("neutral-urban-map/v1", "mesh-urban-map/v1")
        or data.get("units") != "m"
        or len(data.get("bounds") or []) != 4
    ):
        raise ValueError("地图格式不受支持：%s" % map_id)
    return data


def _frame(map_id: str) -> Dict[str, Any]:
    data = load_map(map_id)
    scale=1.0;offset_x=offset_y=0.0
    source=list(data["bounds"]);scene_bounds=list(source)
    return dict(
        map_id=map_id,
        doc=data,
        scale=scale,
        offset_x=offset_x,
        offset_y=offset_y,
        source_bounds=source,
        scene_bounds=scene_bounds,
    )


def _point(point: Sequence[float], frame: Dict[str, Any]) -> List[float]:
    return [point[0],point[1]]


def _box_polygon(
    box: Sequence[float], frame: Dict[str, Any]
) -> List[List[float]]:
    x, y, width, height = map(float, box)
    half_w, half_h = width / 2.0, height / 2.0
    return [
        _point((x - half_w, y - half_h), frame),
        _point((x + half_w, y - half_h), frame),
        _point((x + half_w, y + half_h), frame),
        _point((x - half_w, y + half_h), frame),
    ]


def _road_polygon(
    road: Dict[str, Any], nodes: Sequence[Sequence[float]],
    frame: Dict[str, Any],
) -> List[List[float]]:
    a = tuple(map(float, nodes[int(road["a"])]))
    b = tuple(map(float, nodes[int(road["b"])]))
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return []
    half = float(road["width_m"]) / 2.0
    nx, ny = -dy / length * half, dx / length * half
    return [
        _point((a[0] + nx, a[1] + ny), frame),
        _point((b[0] + nx, b[1] + ny), frame),
        _point((b[0] - nx, b[1] - ny), frame),
        _point((a[0] - nx, a[1] - ny), frame),
    ]


@lru_cache(maxsize=8)
def _map_items(map_id: str) -> Dict[str, Any]:
    frame = _frame(map_id)
    doc = frame["doc"]
    if doc.get("schema") == "mesh-urban-map/v1":
        return _mesh_map_items(doc, frame)
    nodes = doc.get("nodes") or []
    roads = []
    for item in doc.get("roads") or []:
        polygon = _road_polygon(item, nodes, frame)
        if polygon:
            roads.append(
                dict(
                    id=item.get("id"),
                    label=item.get("role") or item.get("id"),
                    polygon=polygon,
                    width_m=round(float(item.get("width_m", 0)) * frame["scale"], 3),
                )
            )
    buildings = [
        dict(
            id=item.get("id"),
            label=item.get("category") or item.get("id"),
            category=item.get("category") or "建筑",
            height_m=float(item.get("height_m", 0.0)),
            polygon=_box_polygon(item["box"], frame),
        )
        for item in doc.get("buildings") or []
    ]
    obstacles = [
        dict(
            id=item.get("id"),
            label=item.get("category") or item.get("id"),
            category=item.get("category") or "路侧障碍",
            height_m=float(item.get("height_m", 0.0)),
            polygon=_box_polygon(item["box"], frame),
        )
        for item in doc.get("obstacles") or []
    ]
    surfaces = [
        dict(
            id=item.get("id"),
            label="公园绿地",
            category="park",
            polygon=_box_polygon(item["box"], frame),
        )
        for item in doc.get("parks") or []
    ]
    landmarks = [
        dict(kind="tree", pose=[*_point(point, frame), 0.0])
        for point in doc.get("trees") or []
    ]
    return dict(
        id=map_id,
        label=doc.get("label") or map_id,
        bounds=frame["scene_bounds"],
        source_bounds=frame["source_bounds"],
        scale=frame["scale"],
        offset=[frame["offset_x"], frame["offset_y"]],
        roads=roads,
        obstacles=buildings + obstacles,
        surfaces=surfaces,
        landmarks=landmarks,
        buildings=buildings,
        roadside_obstacles=obstacles,
        trees=landmarks,
        note=(
            "本底图为真实规划约束：建筑和路侧障碍已写入 no_go，"
            "地面 A* 必须绕行；物高低于空中巡航高度时允许空中越顶。"
        ),
    )


def _mesh_map_items(doc, frame):
    """Use exported occupied polygons directly; never replace them with AABBs."""
    def items(key, building=False):
        result = []
        for raw in doc.get(key, []):
            row = dict(raw, source='sdf_obj', polygon=[_point(p, frame) for p in raw['polygon']])
            if building:
                row.update(is_building=True, top_z=raw['height_m'],
                           label=raw.get('building_id', raw['id']))
            result.append(row)
        return result
    buildings, obstacles = items('buildings', True), items('obstacles')
    return dict(id=doc['id'], label=doc['label'], bounds=frame['scene_bounds'],
                source_bounds=frame['source_bounds'], scale=1.0, offset=[0.0, 0.0],
                roads=items('roads'), surfaces=items('parks'), landmarks=[], trees=[],
                buildings=buildings, roadside_obstacles=obstacles,
                obstacles=buildings+obstacles, provenance=doc['provenance'],
                note=('SDF/OBJ 实际占地 · 原始米制坐标 · '
                      + ('全图约3.76×4.82公里' if doc['id'] == 'overture_full' else '中心500×500米')
                      + '；建筑与水域参与规划和运动避障，内院保留；平坦地面，本地模拟。'))


def append_map_constraints(constraints, map_id, geometry):
    existing = {
        str(item.get("constraint_id"))
        for item in constraints
        if isinstance(item, dict)
    }
    prefix = "URBAN-%s-" % map_id.upper()
    for index, item in enumerate(geometry["buildings"]):
        constraint_id = "%sBUILDING-%04d" % (prefix, index)
        if constraint_id in existing:
            continue
        constraints.append(
            {
                "constraint_id": constraint_id,
                "type": "no_go",
                "applies_to": item.get("applies_to", "all"),
                "height_m": item["height_m"],
                "area": {"polygon": item["polygon"]},
                "source": "urban_map:%s" % map_id,
            }
        )
    for index, item in enumerate(geometry["roadside_obstacles"]):
        constraint_id = "%sROADSIDE-%04d" % (prefix, index)
        if constraint_id in existing:
            continue
        constraints.append(
            {
                "constraint_id": constraint_id,
                "type": "no_go",
                "applies_to": item.get("applies_to", "all"),
                "height_m": item["height_m"],
                "area": {"polygon": item["polygon"]},
                "source": "urban_map:%s" % map_id,
            }
        )


def apply_map_to_formation(
    formation: Dict[str, Any], map_id: str, *, place_fleet=True, share_geometry=False
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Return a copied formation enriched with map constraints and metadata."""
    result = deepcopy(formation)
    previous_map = result.get('meta', {}).get('map_id')
    geometry = _map_items(map_id)
    if not share_geometry:
        geometry = deepcopy(geometry)
    frame = _frame(map_id)
    constraints = result.setdefault("constraints", [])
    # A user can change the map in the configuration window. Remove only
    # constraints generated by an earlier urban-map choice; task-authored
    # no-go and threat constraints remain untouched.
    constraints[:] = [
        item for item in constraints
        if not (
            isinstance(item, dict)
            and str(item.get("source") or "").startswith("urban_map:")
        )
    ]
    append_map_constraints(constraints, map_id, geometry)
    meta = result.setdefault("meta", {})
    if frame['doc'].get('schema') != 'mesh-urban-map/v1':
        for key in ('map_geometry_snapshot','map_geometry_snapshot_gzip','map_geometry_sha256','map_provenance','mesh_deployment'):
            meta.pop(key, None)
    map_path = map_resource(map_id)
    source_bytes = map_path.read_bytes()
    meta.update(
        {
            "coordinate_system": frame["doc"]["coordinate_system"],
            "cell_size_m": 1,
            "scene": "urban_%s" % map_id,
            "map_id": map_id,
            "map_label": frame["doc"].get("label") or map_id,
            "map_source": str(map_path.relative_to(MAP_ROOT.parent.parent)),
            "map_sha256": hashlib.sha256(source_bytes).hexdigest(),
            "map_scale": frame["scale"],
            "map_offset": [frame["offset_x"], frame["offset_y"]],
            "map_source_bounds": frame["source_bounds"],
            "map_scene_bounds": frame["scene_bounds"],
            "map_constraint_count": (
                len(geometry["buildings"]) + len(geometry["roadside_obstacles"])
            ),
            "map_geometry_authority": "planning_and_display",
            # The maps add hundreds of static obstacles.  Rebuilding every
            # twenty simulated seconds still spent most of a long run inside
            # the global planner.  Static geometry does not need that
            # frequency; task hand-offs and explicit failures still trigger an
            # immediate replan, so a one-minute safety refresh is sufficient.
            "runtime_replan_period_s": 60,
            # No failures or hand-offs means the static city geometry and task
            # set have not changed.  The coordinator can reuse the first plan
            # and refresh each pending job's actual dispatch time.
            "reuse_stable_plan": True,
        }
    )
    if frame['doc'].get('schema') == 'mesh-urban-map/v1':
        meta.update(frame['doc']['runtime'])
        meta['scene_bounds'] = list(geometry['bounds'])
        meta['map_provenance'] = frame['doc']['provenance']
        # A compact immutable snapshot makes playback independent of later
        # edits to the installed map or the original desktop source directory.
        if map_id == 'overture_full':
            meta.pop('map_geometry_snapshot', None)
            meta['map_geometry_snapshot_gzip'], meta['map_geometry_sha256'] = _full_snapshot()
        else:
            meta.pop('map_geometry_snapshot_gzip', None)
            meta['map_geometry_snapshot'] = geometry
            meta['map_geometry_sha256'] = _geometry_hash(geometry)
        if place_fleet and not meta.get('interface_world_coordinates') and (previous_map != map_id
                or not result.get('meta', {}).get('mesh_deployment')):
            # A legacy formation can already name a mesh map without having
            # been deployed on it (the old template did). Treat the missing
            # deployment marker as unvalidated input and place it once.
            from .mesh_maps import deploy_fleet
            deploy_fleet(result, frame['doc'])
    return result, geometry


def scene_geometry(meta: Dict[str, Any]) -> Dict[str, Any]:
    """Return transformed geometry from a run's authoritative formation meta."""
    map_id = str(meta.get("map_id") or "")
    if meta.get('map_geometry_snapshot') or meta.get('map_geometry_snapshot_gzip'):
        if meta.get('map_geometry_snapshot_gzip'):
            geometry = json.loads(gzip.decompress(base64.b64decode(meta['map_geometry_snapshot_gzip'])))
        else:
            geometry = deepcopy(meta['map_geometry_snapshot'])
        if meta.get('map_geometry_sha256') and _geometry_hash(geometry) != meta['map_geometry_sha256']:
            raise ValueError('运行记录中的地图几何快照校验失败')
        geometry.update(sha256=meta.get('map_sha256'), source=meta.get('map_source'), map_id=map_id)
        return geometry
    if map_id not in MAP_IDS:
        return {}
    geometry = dict(_map_items(map_id))
    if meta.get("map_scale") is not None:
        expected_scale = float(meta["map_scale"])
        expected_offset = list(meta.get("map_offset") or [])
        if (
            abs(expected_scale - float(geometry["scale"])) > 1e-9
            or len(expected_offset) != 2
            or any(
                abs(float(a) - float(b)) > 1e-9
                for a, b in zip(expected_offset, geometry["offset"])
            )
        ):
            raise ValueError("运行记录中的地图形变与地图资源不一致")
    geometry["sha256"] = meta.get("map_sha256")
    geometry["source"] = meta.get("map_source")
    geometry["map_id"] = map_id
    return geometry


def map_catalog(map_ids=None) -> List[Dict[str, Any]]:
    result = []
    for map_id in (MAP_IDS if map_ids is None else map_ids):
        doc = load_map(map_id)
        result.append(
            {
                "id": map_id,
                "label": doc.get("label") or map_id,
                "bounds": doc["bounds"],
                "coordinate_system": doc["coordinate_system"],
                "buildings": len({item.get('building_id', item.get('id'))
                                  for item in doc.get('buildings', [])}),
                "roads": len(doc.get("roads") or []),
                "obstacles": len(doc.get("obstacles") or []),
            }
        )
    return result
