"""One metre-based world frame shared by resources, tasks and telemetry."""
import math

STANDARD = dict(id='map-world-m/v1', units='m', x='east', y='north', z='up',
                origin=[0, 0, 0], altitude='world_z')


def point(value, name='coordinate'):
    values = [value.get(k, 0 if k == 'z' else None) for k in ('x','y','z')] if isinstance(value,dict) else value
    if not isinstance(values,(tuple,list)) or len(values)<2:
        raise ValueError(name+' 必须包含 x、y')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
        raise ValueError(name+' 必须为有限数值')
    return list(values)


def check_point(value, bounds, name='coordinate'):
    values=point(value,name)
    if not bounds[0]<=values[0]<=bounds[2] or not bounds[1]<=values[1]<=bounds[3]:
        raise ValueError('%s (%s, %s) 超出地图范围 %s' % (name,values[0],values[1],list(bounds)))
    return values


def validate_message(message, bounds):
    """Check authored target geometry only; retain all input coordinates."""
    def visit(value,label):
        if isinstance(value,dict):
            if 'x' in value and 'y' in value:check_point(value,bounds,label)
            else:
                for k,v in value.items():visit(v,label+'.'+k)
        elif isinstance(value,(tuple,list)):
            if len(value)>=2 and all(type(v) in (int,float) for v in value):check_point(value,bounds,label)
            else:
                for i,v in enumerate(value):visit(v,label+'[%d]'%i)
    for task in message.get('tasks',[]):visit(task.get('target',{}),str(task.get('task_id','task'))+'.target')


def validate_resource(data):
    if data.get('units')!='m':raise ValueError('地图空间单位必须为 m')
    declared=data.get('coordinate_system')
    if declared is not None and any(declared.get(k)!=v for k,v in STANDARD.items() if k in ('id','units','x','y','z','origin')):
        raise ValueError('地图坐标标准必须为 map-world-m/v1：x东、y北、z上、原点(0,0,0)')
    b=data.get('bounds')
    if not isinstance(b,list) or len(b)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) for v in b) or b[0]>=b[2] or b[1]>=b[3]:
        raise ValueError('地图 bounds 必须为 [xmin,ymin,xmax,ymax]')
    return dict(STANDARD,bounds=list(b))
