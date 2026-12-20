"""Canonical 50-platform identifiers with copy-on-import legacy conversion."""
from copy import deepcopy
import re


def canonical_robot_no(value):
    return value-10 if type(value) is int and 51<=value<=60 else value


def normalize_robot_document(value):
    """Convert retired quadrotor IDs on an input copy, retaining source files."""
    id_pattern=re.compile(r"(?:robot_|rover_|QUAV[-_])0?(?:5[1-9]|60)",re.I)
    topic_pattern=re.compile(r'(?<=/)(robot_)(0?)(5[1-9]|60)(?=/|$)',re.I)
    names={}
    legacy=False
    def scan(node):
        nonlocal legacy
        if isinstance(node,dict):
            old=node.get('robot_id',node.get('robot_no'))
            if type(old) is int and 51<=old<=60:
                legacy=True
                name=node.get('unit_id')
                if isinstance(name,str) and re.fullmatch(r'QUAV[-_]0*'+str(old),name,re.I):
                    names[name]=re.sub(str(old)+r'$',str(old-10),name)
            for key,item in node.items():
                if isinstance(key,str) and id_pattern.fullmatch(key):legacy=True
                scan(item)
        elif isinstance(node,list):
            for item in node:scan(item)
        elif isinstance(node,str) and ('_' in node or '-' in node):
            if id_pattern.fullmatch(node) or topic_pattern.search(node):legacy=True
    scan(value)
    if not legacy:return deepcopy(value)
    def text(s):
        if s in names:return names[s]
        s=topic_pattern.sub(lambda m:m[1]+m[2]+str(int(m[3])-10),s)
        m=re.fullmatch(r'(robot_|rover_|QUAV[-_])(0?)(5[1-9]|60)',s,re.I)
        return m[1]+m[2]+str(int(m[3])-10) if m else s
    def convert(node):
        if isinstance(node,dict):
            return {text(k) if isinstance(k,str) else k:
                canonical_robot_no(v) if k in ('robot_id','robot_no') else convert(v)
                for k,v in node.items()}
        if isinstance(node,list):return [convert(v) for v in node]
        return text(node) if isinstance(node,str) else node
    return convert(value)
