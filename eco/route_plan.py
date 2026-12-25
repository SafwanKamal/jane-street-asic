"""Build a local ECO from extracted check failures and actual detailed routes.
Use only legal empty row sites. No rip-up of unrelated nets or global placement.
"""
from collections import defaultdict
from hashlib import sha256
from pathlib import Path
import argparse
import json
import re
from compare import sections, require


def digest(path):
    with path.open('rb') as f:
        return sha256(f.read()).hexdigest()


def failures(run):
    issues=defaultdict(set)
    for rpt in run.glob('*-openroad-stapostpnr/nom_*/checks.rpt'):
        kind=None
        for line in rpt.read_text().splitlines():
            if line.strip() in ('max slew','max fanout','max capacitance'):
                kind=line.strip().split()[-1]
            if '(VIOLATED)' in line:
                require(kind is not None, 'unexpected timing failure')
                issues[line.split()[0]].add(kind)
    return issues


def geometry(text, lef):
    sizes={}
    for name,w,h in re.findall(r'^MACRO (\S+)\s.*?^  SIZE (\S+) BY (\S+) ;',lef,re.M|re.S):
        sizes[name]=(round(float(w)*1000),round(float(h)*1000))
    rows={int(y):(int(x),orient,int(count),int(step)) for x,y,orient,count,step in re.findall(
        r'^ROW \S+ CoreSite (\d+) (\d+) (N|FS) DO (\d+) BY 1 STEP (\d+) 0 ;',text,re.M)}
    require(rows and sizes['sg13cmos5l_buf_8']==(6240,3780),'unexpected row or PDK')
    occupied=defaultdict(list);coords={}
    for name,cell in sections(text,'COMPONENTS').items():
        w,h=sizes[cell.split()[0]]
        x,y=map(int,re.search(r'(?:FIXED|PLACED) \( (\d+) (\d+) \)',cell).groups())
        coords[name]=(x+w//2,y+h//2)
        if h==3780:
            require(y in rows,'off-row '+name)
            occupied[y].append((x,x+w))
        else:
            for ry in rows:
                if y-12000<ry<y+h+12000:occupied[ry].append((x-12000,x+w+12000))
    return rows,occupied,coords


def nearest(rows,occupied,point):
    # One site of clearance so that neighboring pin access is not consumed.
    tx,ty=point;choices=[]
    for y,(x,orient,n,step) in rows.items():
        cursor=x;end=x+n*step
        for lo,hi in sorted(occupied[y])+[(end,end)]:
            a=(cursor-x+step-1)//step+1;b=(lo-6240-x)//step-1
            if a<=b:
                pos=x+step*max(a,min(b,round((tx-3120-x)/step)))
                choices.append((abs(pos+3120-tx)+abs(y+1890-ty),pos,y,orient))
            cursor=max(cursor,hi)
    distance,x,y,orient=min(choices)
    require(distance<85000, 'no local vacancy near '+str(point))
    occupied[y].append((x,x+6240))
    return [x,y,orient]


def route_points(row):
    # Sample the actual metal length, not the direct driver-to-load vector.
    points=[];length=0
    for a,b,c,d in re.findall(r'\( (\d+) (\d+) \) \( ([\d*]+) ([\d*]+) \)',row):
        x,y=int(a),int(b);u=x if c=='*' else int(c);v=y if d=='*' else int(d)
        size=abs(u-x)+abs(v-y);length+=size
        for i in range(0,size,480):
            t=(i+min(240,(size-i)//2))/size
            points.append((round(x+(u-x)*t),round(y+(v-y)*t)))
    require(length>0,'missing route')
    return points,length


def dist(a,b):return abs(a[0]-b[0])+abs(a[1]-b[1])


def select(kind,driver,loads,coords,points):
    def xy(pin):return coords[pin.rsplit('/',1)[0]]
    start=xy(driver)
    if kind=='fanout':
        # A driver needs headroom for the new buffer input. Keep nearby
        # antenna diodes with the protected sink cluster, never delete them.
        groups={p:[p] for p in loads if not p.startswith('ANTENNA_')}
        for d in sorted(set(loads)-set(groups)):
            nearest_pin=min(groups,key=lambda p:(dist(xy(d),xy(p)),p))
            groups[nearest_pin].append(d)
        candidates=[]
        for seed in groups:
            move=[]
            for pin in sorted(groups,key=lambda p:(dist(xy(seed),xy(p)),p)):
                move.extend(groups[pin])
                if len(loads)-len(move)+1<=7:break
            if len(move)>7:continue
            extent=max(dist(xy(a),xy(b)) for a in move for b in move)
            candidates.append((extent,sorted(move)))
        require(bool(candidates),'fanout requires multiple levels')
        move=min(candidates)[1]
        target=tuple(round((s+sum(xy(p)[i] for p in move)/len(move))/2) for i,s in enumerate(start))
    elif kind=='capacitance':
        # A median along the major detour isolates both halves of long routes.
        move=loads
        target=min(points,key=lambda p:(sum(dist(p,q) for q in points[::16]),p))
    else:
        move=loads
        target=start
    # Snap towards a point on the old routed path, then find whitespace.
    return move,min(points,key=lambda p:(dist(p,target),p))


def plan(base,control):
    ref=base/control;run=ref/'runs/wokwi'
    drt,=run.glob('*-openroad-detailedrouting');path,=drt.glob('*.def');odb,=drt.glob('*.odb')
    std=base/'pdk/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lef/sg13cmos5l_stdcell.lef'
    text=path.read_text();rows,used,coords=geometry(text,std.read_text()+'\n'+(ref/'sram-power.lef').read_text())
    bad=failures(run);seen=set();changes=[]
    for net,row in sections(text,'NETS').items():
        pins=sorted(a+'/'+b for a,b in re.findall(r'\( (\S+) (\S+) \)',row.split(' + ',1)[0]))
        failed=bad.keys() & set(pins)
        if not failed:continue
        seen.update(failed)
        kinds=set.union(*(bad[k] for k in failed))
        require(len(kinds)==1 and ' + USE SIGNAL' in row,'not a simple signal: '+net)
        kind,=kinds
        drivers=[p for p in pins if p.endswith(('/X','/Y'))]
        require(len(drivers)==1 and drivers[0] in failed,'ambiguous driver on '+net)
        driver,=drivers;loads=sorted(set(pins)-{driver})
        points,length=route_points(row)
        move,target=select(kind,driver,loads,coords,points)
        site=nearest(rows,used,target)
        changes.append(dict(name='local'+str(len(changes)),net=net,driver=driver,loads=loads,move=move,
                            kind=kind,failures=sorted(failed),wire_um=length/1000,target_dbu=target,site=site))
    require(seen==set(bad) and seen,'unmapped failures')
    return dict(control=control,odb_sha256=digest(odb),def_sha256=digest(path),changes=changes)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('base',type=Path);p.add_argument('control')
    args=p.parse_args();print(json.dumps(plan(args.base,args.control),indent=2))
