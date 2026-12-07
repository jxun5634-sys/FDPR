"""Independent geometry/objective checks. No packing search or repair."""
import csv
import io
import math
from pathlib import Path

VEHICLES = [(8000,5.5,7.2,2.3),(14000,6.5,9.1,2.3),(24000,9,12.1,2.5),(27000,10,16.1,2.5)]

def read_csv(path):
    raw = Path(path).read_bytes()
    for encoding in ('utf-8-sig','gb18030'):
        try:
            return list(csv.reader(io.StringIO(raw.decode(encoding))))
        except UnicodeDecodeError:
            pass
    raise ValueError('input is neither UTF-8 nor GB18030')

def contract(orders, distances, legacy_split=False):
    fixed=[]
    for row in read_csv(orders)[1:]:
        if not row: continue
        if len(row)<11: raise ValueError('short order record')
        n,weight,length,width=int(row[5]),float(row[6]),float(row[8]),float(row[9])
        if n<=0 or not all(math.isfinite(v) and v>0 for v in (weight,length,width)):
            raise ValueError('invalid order')
        cap=n
        if legacy_split:
            cap=min(n,math.floor(27000/(weight/n)),math.floor(16.1*2.5/(length*width)),
                    max(math.floor(16.1/length)*math.floor(2.5/width),math.floor(16.1/width)*math.floor(2.5/length)))
        if cap<1: raise ValueError('unloadable order')
        for offset in range(0,n,cap):
            quantity=min(cap,n-offset)
            fixed.append(dict(start=row[2],end=row[3],quantity=quantity,weight=quantity*weight/n,length=length,width=width))
    matrix={}
    for row in read_csv(distances)[1:]:
        if not row: continue
        distance=float(row[2])
        if not math.isfinite(distance) or distance<0: raise ValueError('invalid distance')
        matrix[row[0],row[1]]=matrix[row[1],row[0]]=distance
    return fixed,matrix

def require(condition,message):
    if not condition: raise ValueError(message)

def verify(event, data, rotate=True):
    orders,distances=data
    require(event['customers']==len(orders),'order count mismatch')
    coverage=[]; total=0.; count=0
    for route in event['routes']:
        ids=route['customers']; vi=route['vehicle_index']
        require(type(vi) is int and 0<=vi<4,'invalid vehicle')
        require(1<=len(ids)<=4,'route cardinality')
        require(all(type(i) is int and 0<=i<len(orders) for i in ids),'bad order index')
        capacity,rate,length,width=VEHICLES[vi]
        require(sum(orders[i]['weight'] for i in ids)<=capacity+1e-6,'overweight')
        distance=0.; previous=orders[ids[0]]['start']; items=[]
        for i in ids:
            o=orders[i]; dest=o['end']
            distance+=distances.get((previous,dest),0.) if previous==dest else distances[previous,dest]
            previous=dest
            dims=[o['width'],o['length']]
            if rotate: dims.sort()
            items.extend([dims]*o['quantity'])
        rectangles=route['rectangles']
        require(all(len(p)==4 and all(math.isfinite(v) for v in p) for p in rectangles),'invalid rectangle')
        actual=sorted(sorted(p[2:]) if rotate else p[2:] for p in rectangles)
        items.sort()
        require(len(items)==len(actual),'item count mismatch')
        require(all(math.isclose(a,b,rel_tol=1e-10,abs_tol=1e-8) for item,rect in zip(items,actual) for a,b in zip(item,rect)),
                'item dimensions mismatch')
        for j,(x,y,w,l) in enumerate(rectangles):
            require(min(w,l)>0 and min(x,y)>=-1e-6 and x+w<=width+1e-6 and y+l<=length+1e-6,'out of bounds')
            for xx,yy,ww,ll in rectangles[:j]:
                require(min(x+w,xx+ww)-max(x,xx)<=1e-6 or min(y+l,yy+ll)-max(y,yy)<=1e-6,'overlap')
        total+=rate*distance+500*(len(ids)-1)
        coverage.extend(ids); count+=len(rectangles)
    require(sorted(coverage)==list(range(len(orders))),'coverage mismatch')
    require(math.isfinite(event['cost']) and math.isclose(total,event['cost'],rel_tol=1e-10,abs_tol=1e-5),'objective mismatch')
    return dict(status='passed',orders=len(orders),routes=len(event['routes']),rectangles=count,cost=total)
