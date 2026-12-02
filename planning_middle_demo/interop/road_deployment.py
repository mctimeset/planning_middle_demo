"""Explicit new-run ground placement on the frozen road surface."""
import math

from .platform_profiles import envelope_for
from .road_surface import road_surface


def position(unit):
    point=unit['position']
    return (float(point['x']),float(point['y'])) if isinstance(point,dict) else tuple(map(float,point[:2]))


def deploy_ground_roads(formation,geometry,reposition=False):
    meta=formation.setdefault('meta',{})
    bounds=geometry.get('bounds')
    if not bounds or not geometry.get('roads'):
        raise ValueError('当前地图缺少道路面，无法启用严格沿路模式')
    cell=float(meta.get('grid_cell_m',1))
    meta['grid_cell_m']=cell
    if not meta.get('grid_bounds_m'):
        meta['grid_bounds_m']=[bounds[0]-20,bounds[1]-20,bounds[2]+20,bounds[3]+20]
    grid=meta['grid_bounds_m']
    columns=math.ceil((grid[2]-grid[0])/cell)+1
    rows=math.ceil((grid[3]-grid[1])/cell)+1
    if columns*rows>25_000_000:
        raise ValueError('严格沿路部署栅格过大')
    surface=road_surface(meta)
    from .random_tasks import _prepare_obstacles,_point_is_clear
    obstacles=_prepare_obstacles([zone['area']['polygon'] for zone in formation.get('constraints',[])
        if zone.get('type')=='no_go' and zone.get('applies_to','ground') in ('ground','all')])
    units=formation['formation']['units'];occupied=[];candidates={};changes=[]
    for unit in units:
        if unit['platform_class'] in ('UGV','TANK'):continue
        shape=envelope_for(unit['platform_class'])
        occupied.append((position(unit),shape['footprint_radius_m'],float(unit.get('altitude_m') or 0),
                         shape['height_m']/2+shape['vertical_margin_m']))
    for unit in units:
        if unit['platform_class'] not in ('UGV','TANK'):continue
        shape=envelope_for(unit['platform_class']);radius=float(shape['footprint_radius_m'])
        mask=surface.blocked(grid,cell,columns,rows,radius+cell*math.sqrt(2)/2+1e-6)
        centre_z=shape['height_m']/2;vertical=centre_z+shape['vertical_margin_m']
        def static_clear(point):
            column=math.floor((point[0]-grid[0])/cell);row=math.floor((point[1]-grid[1])/cell)
            return (0<=column<columns and 0<=row<rows and not mask[row*columns+column]
                and bounds[0]+radius<=point[0]<=bounds[2]-radius
                and bounds[1]+radius<=point[1]<=bounds[3]-radius
                and _point_is_clear(point,obstacles,radius+cell*math.sqrt(2)+1e-6))
        def separated(point):
            return all(math.dist(point,other)>=max(4.5,radius+other_radius
                if abs(centre_z-other_z)<=vertical+other_vertical else 0)
                for other,other_radius,other_z,other_vertical in occupied)
        before=position(unit);chosen=before
        if not static_clear(chosen) or not separated(chosen):
            if not reposition:
                raise ValueError('平台 %s 的初始位置不满足道路及安全净空；请修改新运行编成' % unit['unit_id'])
            if radius not in candidates:
                step=max(1,math.ceil(max(4,2*radius)/cell));points=[]
                for row in range(0,rows,step):
                    cursor=row*columns;limit=cursor+columns
                    while cursor<limit:
                        begin=mask.find(b'\x00',cursor,limit)
                        if begin<0:break
                        end=mask.find(b'\x01',begin,limit)
                        if end<0:end=limit
                        for index in range(begin,end,step):
                            point=(grid[0]+(index%columns+.5)*cell,grid[1]+(row+.5)*cell)
                            if static_clear(point):points.append(point)
                        cursor=end
                candidates[radius]=points
            chosen=min((point for point in candidates[radius] if separated(point)),
                       key=lambda point:(math.dist(point,before),point),default=None)
            if chosen is None:
                raise ValueError('道路安全净空不足，无法部署平台 %s' % unit['unit_id'])
            changes.append(dict(unit_id=unit['unit_id'],before=list(before),after=list(chosen)))
            unit['position']=dict(x=chosen[0],y=chosen[1])
        occupied.append((chosen,radius,centre_z,vertical))
    if changes or 'ground_road_deployment' not in meta:
        meta['ground_road_deployment']=dict(algorithm='road-union-clearance-v1',cell_m=cell,changes=changes)
    return formation
