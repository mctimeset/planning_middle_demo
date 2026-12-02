"""Frozen road-surface unions and conservative ground-only clearance grids."""
import hashlib
import base64
import json
import math

_SURFACES={}


def road_surface(meta):
    if meta.get('ground_road_mode','free') not in ('free','strict'):
        raise ValueError('ground_road_mode 只能是 free 或 strict')
    if meta.get('ground_road_mode','free')!='strict':
        return None
    explicit=meta.get('ground_road_polygons')
    evidence=explicit if explicit is not None else (
        meta.get('map_geometry_snapshot_gzip') or meta.get('map_geometry_snapshot') or
        [meta.get('map_id'),meta.get('map_sha256'),meta.get('map_scale'),meta.get('map_offset')])
    serialized=evidence if isinstance(evidence,str) else json.dumps(evidence,sort_keys=True,allow_nan=False)
    key=hashlib.sha256((serialized+str(meta.get('map_geometry_sha256') or '')).encode('utf8')).hexdigest()
    if key not in _SURFACES:
        if explicit is None:
            from .urban_maps import scene_geometry
            polygons=[row['polygon'] for row in scene_geometry(meta).get('roads',[])]
        else:
            polygons=explicit
        if not polygons:
            raise ValueError('严格沿路模式缺少道路面几何，不能按自由通行降级')
        if len(_SURFACES)>=4:
            _SURFACES.clear()
        _SURFACES[key]=RoadSurface(polygons,key)
    return _SURFACES[key]


class RoadSurface:
    def __init__(self,polygons,identity='test'):
        self.polygons=polygons
        self.identity=identity
        self._rows={}
        self._masks={}
        self.disk_hits=0
        for polygon in polygons:
            if len(polygon)<3 or any(len(point)<2 or not all(math.isfinite(value) for value in point[:2]) for point in polygon):
                raise ValueError('道路面必须是有限米制坐标多边形')

    def rows(self,bounds,cell,columns,rows):
        key=(tuple(bounds),cell,columns,rows)
        if key in self._rows:
            return self._rows[key]
        left,bottom=bounds[:2]
        covered=bytearray(columns*rows)
        for polygon in self.polygons:
            edges=list(zip(polygon,polygon[1:]+polygon[:1]))
            first=max(0,math.floor((min(point[1] for point in polygon)-bottom)/cell))
            last=min(rows-1,math.ceil((max(point[1] for point in polygon)-bottom)/cell))
            for row in range(first,last+1):
                height=bottom+(row+.5)*cell
                crossings=sorted(start[0]+(height-start[1])*(end[0]-start[0])/(end[1]-start[1])
                    for start,end in edges if (start[1]>height)!=(end[1]>height))
                for begin,end in zip(crossings[::2],crossings[1::2]):
                    low=max(0,math.ceil((begin-left)/cell-.5))
                    high=min(columns-1,math.floor((end-left)/cell-.5))
                    if low<=high:
                        covered[row*columns+low:row*columns+high+1]=b'\x01'*(high-low+1)
        result=[]
        for row in range(rows):
            offset=row*columns;limit=offset+columns;cursor=offset;intervals=[]
            while cursor<limit:
                begin=covered.find(b'\x01',cursor,limit)
                if begin<0:break
                end=covered.find(b'\x00',begin,limit)
                if end<0:end=limit
                intervals.append((begin-offset,end-offset-1));cursor=end
            result.append(intervals)
        if len(self._rows)>=3:self._rows.clear()
        self._rows[key]=result
        return result

    def blocked(self,bounds,cell,columns,rows,clearance):
        key=(tuple(bounds),cell,columns,rows,clearance)
        if key in self._masks:return self._masks[key]
        from . import map_cache
        disk_key=map_cache.identity('road-clearance',(
            self.identity,self.polygons,key),(RoadSurface.rows,RoadSurface.blocked,RoadSurface.intersection))
        saved=map_cache.read(disk_key)
        if saved is not None:
            try:
                mask=bytearray(base64.b64decode(saved,validate=True))
                if len(mask)!=columns*rows or mask.count(0)+mask.count(1)!=len(mask):
                    raise ValueError('invalid cached road mask')
                self._masks[key]=mask
                self.disk_hits+=1
                return mask
            except (ValueError,TypeError):
                pass
        intervals=self.rows(bounds,cell,columns,rows)
        radius=clearance+cell*math.sqrt(2)/2
        reach=math.ceil(radius/cell)
        offsets=[(offset,math.floor(math.sqrt(max(0,radius*radius-(offset*cell)**2))/cell))
                 for offset in range(-reach,reach+1) if abs(offset*cell)<=radius]
        result=bytearray(b'\x01')*(columns*rows)
        for row in range(rows):
            valid=intervals[row]
            for offset,padding in offsets:
                neighbour=row+offset
                if not 0<=neighbour<rows:valid=[];break
                other=[(begin+padding,end-padding) for begin,end in intervals[neighbour] if begin+padding<=end-padding]
                valid=self.intersection(valid,other)
                if not valid:break
            for begin,end in valid:
                result[row*columns+begin:row*columns+end+1]=b'\x00'*(end-begin+1)
        if len(self._masks)>=5:self._masks.clear()
        self._masks[key]=result
        map_cache.write(disk_key,base64.b64encode(result).decode('ascii'))
        return result

    @staticmethod
    def intersection(first,second):
        result=[];left=0;right=0
        while left<len(first) and right<len(second):
            begin=max(first[left][0],second[right][0]);end=min(first[left][1],second[right][1])
            if begin<=end:result.append((begin,end))
            if first[left][1]<second[right][1]:left+=1
            else:right+=1
        return result

    def apply(self,blocked,bounds,cell,columns,rows,clearance):
        mask=self.blocked(bounds,cell,columns,rows,clearance)
        for row in range(rows):
            cursor=row*columns;limit=cursor+columns
            while cursor<limit:
                begin=mask.find(b'\x01',cursor,limit)
                if begin<0:break
                end=mask.find(b'\x00',begin,limit)
                if end<0:end=limit
                blocked[begin:end]=b'\x01'*(end-begin);cursor=end
