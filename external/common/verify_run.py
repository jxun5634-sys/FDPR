"""Post-run audit of fixed assignments; no routing or vehicle changes."""
from pathlib import Path
import ctypes as ct, json, os, sys, time, importlib.util
R=Path(__file__).resolve().parents[2]
from verify_timed import load_contract,verify,VEHICLES

PACKING_POLICY = "full64_9003"


def require_full64(paths):
    # The loader resolves this exact entry point with dlsym. Check every
    # solver and replay binary before opening an output directory.
    for path in paths:
        if b"full64_uncached_pack\0" not in path.read_bytes():
            raise RuntimeError(f"Stale packing interface in {path}. Run python build.py all")


class Packing:
    def __init__(self,dll='decoder_fast'):
        os.environ['MSHPRP_COMBO_DIR']=str(R/'build/packing')
        path = R / f'fdpr/native/bin/{dll}.so'
        require_full64([path])
        self.dll = ct.CDLL(str(path))
        self.fn=self.dll.combo_pack_cm
        self.fn.argtypes=[ct.POINTER(ct.c_int),ct.c_int,ct.c_int,ct.c_int,ct.POINTER(ct.c_int)]
        self.fn.restype=ct.c_int
    def pack(self,items,L,W):
        items=[sorted(p) for p in items];items.sort()
        n=len(items);dims=(ct.c_int*(2*n))(*(v for p in items for v in p));out=(ct.c_int*(4*n))()
        flag=self.fn(dims,n,L,W,out)
        if flag<0:raise ValueError(f'Native combo error {flag}')
        return [list(out[i*4:(i+1)*4]) for i in range(n)] if flag else None

def integer_cm(x):
    n=round(x*100)
    if abs(x*100-n)>1e-8:raise ValueError('Input is not exact integer cm')
    return n

def certify(event,contract,packing):
    event=json.loads(json.dumps(event));fixed=contract[0]
    if event.get('customers') != len(fixed):
        raise ValueError(f'fixed-order count mismatch: event={event.get("customers")}, input={len(fixed)}')
    for route in event['routes']:
        cs=route['customers'];v=route['vehicle_index']
        if type(v) is not int or v < 0 or v >= len(VEHICLES):
            raise ValueError('invalid vehicle index')
        _,_,L,W=VEHICLES[v]
        if any(type(i) is not int or i < 0 or i >= len(fixed) for i in cs):
            raise ValueError('invalid fixed-order index')
        items=[(integer_cm(fixed[i]['length']),integer_cm(fixed[i]['width'])) for i in cs for _ in range(fixed[i]['quantity'])]
        layout=packing.pack(items,integer_cm(L),integer_cm(W))
        if layout is None:raise ValueError('UNKNOWN under new combination for submitted vehicle/items')
        # Native x is vehicle length axis; independent verifier uses width-axis x.
        route['rectangles']=[[y/100,x/100,h/100,w/100] for x,y,w,h in layout]
        route['packing_policy']=PACKING_POLICY
    audit=verify(event,contract)
    audit['certificate_source']='deterministic_replay_of_same_cpp_oracle_fixed_assignments'
    return event,audit

